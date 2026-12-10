"""
sim_jump.py — 原地跳躍的閉迴路模擬 (不需要實車)

受控體、關節驅動、假 Teensy 都沿用 sim_standup.py；PC 端跑真正的 mpc_serial_bridge.Bridge
(連按兩次 b 的同一段程式)。S 封包帶關節電流 (由驅動扭矩換算)，所以腿受力 / 離地 / 著地判斷也一起驗證。

流程：t=0 站在鎖定姿勢 (l -> p -> e)，平衡 T_JUMP 秒後按 b。

用法
  python sim_jump.py            慣量 x0.5 / x1 / x1.5、驅動器速度迴路增益 3 / 10 各跑一次
  python sim_jump.py --plot     加畫圖 (慣量 x1，增益 10)
"""
import contextlib
import math
import os
import sys
import tempfile
import warnings

import numpy as np

import mpc_serial_bridge as bridge_mod
import sim_standup as sim
from leg_model import DELTA_LOCK, HIP_SIGN, JOINT_KT, KNEE_SIGN, LOCK_DEG, SIDE, body_state_from_joints
from mpc_serial_bridge import PITCH_SIGN, Bridge, TeensyState
from sim_standup import R, TS, DT, FakeTeensy, JointDrive, Plant, kinematics

T_JUMP = 1.0          # 站穩多久後按 b


def standing_plant(inertia_scale):
    """鎖定姿勢、倒單擺角 0、輪子剛好著地"""
    plant = Plant(inertia_scale)
    plant.q[3:5] = np.radians(LOCK_DEG["L"])
    plant.q[2] = -DELTA_LOCK                               # theta_pend = pitch + delta = 0
    plant.q[1] += R - kinematics(plant.q)[sim.Y_WHEEL_Z]
    return plant


def joint_currents(tau_geom):
    """兩腿合計的幾何扭矩 (髖, 膝) -> S 封包的四個關節電流 (A，馬達座標，右腿鏡像)"""
    out = []
    for side in ("L", "R"):
        out += [tau_geom[0] / 2 / (JOINT_KT * HIP_SIGN * SIDE[side]),
                tau_geom[1] / 2 / (JOINT_KT * KNEE_SIGN * SIDE[side])]
    return tuple(out)


def simulate(inertia_scale=1.0, joint_kv=3.0, t_end=4.5, seed=0, verbose=False):
    sim.JOINT_KV = 2 * joint_kv
    rng = np.random.default_rng(seed)
    plant = standing_plant(inertia_scale)
    drive = JointDrive(plant.q[3:5])
    teensy = FakeTeensy(drive)

    os.chdir(tempfile.gettempdir())
    bridge_mod.PRINT_EVERY = 10**9
    warnings.filterwarnings("ignore")
    out = sys.stdout if verbose else open(os.devnull, "w")
    with contextlib.redirect_stdout(out):
        br = Bridge(teensy)
        br.on_system_command("l")          # 站姿自鎖 (假 Teensy 已經在站姿)
        br.on_key("p")                     # 姿態模式
        br.on_system_command("e")          # 啟動輪子
    teensy.process(0.0)

    tau_w = 0.0
    log = []
    pressed = False
    n_ctrl = int(round(TS / DT))
    for i in range(int(t_end / DT)):
        t = i * DT
        if i % n_ctrl == 0:
            with contextlib.redirect_stdout(out):
                while teensy.acks:
                    br.on_ack(*teensy.acks.popleft())
                if t >= T_JUMP and not pressed:
                    pressed = True
                    br.on_system_command("jump")
                    teensy.process(t)
            pitch_deg = math.degrees(plant.q[2])
            teensy.check_fall(pitch_deg)
            if teensy.wheels:
                wheel_dps = math.degrees(plant.qd[5])
                s = TeensyState(int(round(t * 1000)), pitch_deg / PITCH_SIGN,
                                (math.degrees(plant.qd[2]) + rng.normal(0, sim.GYRO_NOISE_DPS)) / PITCH_SIGN,
                                wheel_dps, wheel_dps, 0.0, 0.0, roll_deg=0.0,
                                joints_deg=tuple(round(x, 3) for x in plant.joints_deg),
                                joint_current_A=joint_currents(drive.tau))
                with contextlib.redirect_stdout(out):
                    br.control_step(s, 0)
                teensy.process(t)
            drive.teensy_update(t, plant.q[3:5])
            state = br.jump.state if br.jump is not None else br.mode
            log.append(dict(t=t - T_JUMP, theta=math.degrees(plant.theta_pend), pitch=pitch_deg,
                            v=plant.qd[5] * R, x=plant.q[0], state=state, wheels=teensy.wheels,
                            h=body_state_from_joints(plant.joints_deg)["h"], tau_w=tau_w,
                            fn=plant.wheel_fn, fz=sum(br.fz) if br.fz else None,
                            clearance=kinematics(plant.q)[sim.Y_WHEEL_Z] - R))

        tau_w = teensy.wheel_torque(t, tau_w)
        plant.step(drive.torque(plant.qd[3:5]), tau_w)
        if abs(plant.q[2]) > math.radians(120):
            break
    br.log.close()
    return summarize(log, inertia_scale, joint_kv)


def summarize(log, inertia_scale, joint_kv):
    t = np.array([r["t"] for r in log])
    air = np.array([r["fn"] == 0 for r in log]) & (t > 0)
    flight_ms = air.sum() * TS * 1000
    clear_cm = max(r["clearance"] for r in log) * 100
    th = np.array([r["theta"] for r in log])
    after = t > 0
    end = log[-1]
    ok = end["wheels"] and end["state"] == "balance" and abs(end["theta"]) < 3.0
    print(f"慣量 x{inertia_scale} 關節速度迴路 KV {joint_kv:>4}: {'成功' if ok else '失敗'}  "
          f"輪子最高離地 {clear_cm:.1f} cm  騰空 {flight_ms:.0f} ms  "
          f"跳躍後 |倒單擺角| 最大 {np.max(np.abs(th[after])):.1f}°  前後移動 {min(r['x'] for r in log):+.2f}~"
          f"{max(r['x'] for r in log):+.2f} m  最後倒單擺角 {end['theta']:+.1f}°")
    return {"ok": ok, "log": log, "clear_cm": clear_cm, "flight_ms": flight_ms}


def plot(log):
    import matplotlib.pyplot as plt
    t = [r["t"] for r in log]
    fig, ax = plt.subplots(4, 1, sharex=True, figsize=(9, 10))
    ax[0].plot(t, [r["theta"] for r in log], label="倒單擺角 (deg)")
    ax[0].plot(t, [r["pitch"] for r in log], label="機身 pitch (deg)"); ax[0].legend()
    ax[1].plot(t, [r["clearance"] * 100 for r in log], label="輪子離地 (cm)")
    ax[1].plot(t, [r["h"] * 100 for r in log], label="腿高 h (cm)"); ax[1].legend()
    ax[2].plot(t, [r["fn"] for r in log], label="實際地面力 (N)")
    ax[2].plot(t, [r["fz"] if r["fz"] is not None else np.nan for r in log], label="估計腿受力合計 (N)")
    ax[2].legend()
    ax[3].plot(t, [r["tau_w"] for r in log], label="輪扭矩合計 (Nm)")
    ax[3].plot(t, [r["v"] for r in log], label="v (m/s)"); ax[3].legend(); ax[3].set_xlabel("t (s)")
    plt.tight_layout(); plt.show()


if __name__ == "__main__":
    if "--plot" in sys.argv:
        plot(simulate(1.0, 10.0)["log"])
    else:
        for kv in (3.0, 10.0):
            for k in (0.5, 1.0, 1.5):
                simulate(k, kv)
