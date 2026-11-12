"""
sim_whole.py — 上下兩層 MPC 的閉迴路模擬 (不需要實車)

受控體：線性化輪式倒單擺 + yaw (wbr_mpc.continuous_model)，擺長隨姿態連續變化，1 ms 積分，
        含 24 ms 通訊延遲；PC 端流程與 mpc_serial_bridge.py 相同：
          每 10 ms：平衡 MPC (依 l 切換格點)
          每 20 ms：姿態 MPC + IK (用平衡 MPC 的預測 v / psi_dot 算過彎傾斜)
情境：
  0.0 s  初始 pitch 3°
  1.0 s  高度 0.200 -> 0.150 m
  2.5 s  roll 指令 +5°
  4.0 s  roll 回 0，前進 0.4 m/s 並以 1.0 rad/s 左轉 (自動傾斜)
  7.0 s  停止轉彎、高度 -> 0.225 m
  9.0 s  結束
用法：python sim_whole.py   (會印出各段統計，加 --plot 畫圖)
"""
import math
import sys
from collections import deque

import numpy as np

from balance_bank import BalanceMPCBank, l_model_from_fk
from leg_model import DELTA_LOCK
from posture_ctrl import PostureController
from wbr_mpc import RobotParams, continuous_model, discretize

TS = 0.01
DT = 0.001
DELAY_S = 0.024
T_END = 9.0
N_BAL = 8


def main(plot=False):
    p = RobotParams()
    bank = BalanceMPCBank(p, N=N_BAL, Ts=TS)
    post = PostureController(Ts=0.02)

    x = np.array([0.0, 0.0, math.radians(3.0), 0.0, 0.0, 0.0])
    u_queue = deque()                       # (生效時間, u)
    u_applied = np.zeros(2)
    plant_cache = {}
    last_X = None
    out = {"posture": {"h": 0.200, "phi": 0.0, "l_fk": post.l_fk, "lean": 0.0}}
    log = []
    v_ref, psid_ref = 0.0, 0.0
    psi_target = 0.0
    steps = int(round(T_END / DT))
    ctrl_every = int(round(TS / DT))
    for i in range(steps):
        t = i * DT
        # ---- 情境 ----
        if abs(t - 1.0) < DT / 2: post.h_cmd = 0.150
        if abs(t - 2.5) < DT / 2: post.roll_cmd = math.radians(5)
        if abs(t - 4.0) < DT / 2: post.roll_cmd, v_ref, psid_ref = 0.0, 0.4, 1.0
        if abs(t - 7.0) < DT / 2: v_ref, psid_ref, post.h_cmd = 0.0, 0.0, 0.225

        # ---- 控制器 (每 10 ms) ----
        if i % ctrl_every == 0:
            k = i // ctrl_every
            psi_target += psid_ref * TS          # 與 bridge 相同：yaw 目標跟著 yaw rate 指令走
            if k % 2 == 0:
                out["posture"] = post.update(x[2], roll_meas_rad=None, bal_X=last_X, bal_Ts=TS,
                                             v_now=x[1], psid_now=x[5], v_ref=v_ref, psid_ref=psid_ref)
            l_mod = l_model_from_fk(post.l_fk)
            x0 = x.copy()
            x0[2] += post.delta - DELTA_LOCK
            x0[4] = x[4] - psi_target
            X_ref = np.zeros((6, N_BAL))
            X_ref[1, :] = v_ref
            X_ref[5, :] = psid_ref
            X_ref[0, :] = x[0] + v_ref * TS * np.arange(1, N_BAL + 1)   # 位置跟著速度參考走
            u0, dbg, tm = bank.solve(x0, l_mod, X_ref, delay_s=DELAY_S)
            if dbg is not None:
                last_X = dbg[0]
            u_queue.append((t + DELAY_S, np.array(u0)))
            log.append((t, math.degrees(x[2]), x[1], x[5], out["posture"]["h"],
                        math.degrees(out["posture"]["phi"]), math.degrees(out["posture"]["lean"]),
                        l_mod, tm["l_bin"], u0[0], u0[1], tm["total_ms"]))

        while u_queue and u_queue[0][0] <= t + 1e-9:
            u_applied = u_queue.popleft()[1]

        # ---- 受控體 (真實擺長 = 目前姿態) ----
        l_true = round(l_model_from_fk(post.l_fk), 4)
        if l_true not in plant_cache:
            plant_cache[l_true] = discretize(*continuous_model(p, l_true), DT)
        Ad, Bd = plant_cache[l_true]
        x = Ad @ x + Bd @ u_applied
        if abs(x[2]) > math.radians(30):
            print(f"!!! t={t:.2f}s 傾倒"); break

    L = np.array(log)
    segs = [(0, 1, "初始 3° 回正"), (1, 2.5, "降高度到 0.15"), (2.5, 4, "roll +5°"),
            (4, 7, "0.4 m/s + 1 rad/s 左轉"), (7, 9, "停止、升高到 0.225")]
    print(f"\n平衡格點切換 {bank.switch_count} 次，重建 {bank.rebuild_count} 次 (應為 0)")
    print("時段                    |pitch|max(°)  v末(m/s)  yaw rate末  h末(m)  roll末(°)  傾斜末(°)  |u|max(Nm)  solve中位(ms)")
    for a, b, name in segs:
        m = (L[:, 0] >= a) & (L[:, 0] < b)
        s = L[m]
        print(f"{name:<22} {np.max(np.abs(s[:, 1])):8.2f}   {s[-1, 2]:+7.3f}   {s[-1, 3]:+7.3f}    "
              f"{s[-1, 4]:.4f}   {s[-1, 5]:+6.2f}    {s[-1, 6]:+6.2f}     {np.max(np.abs(s[:, 9:11])):6.2f}     "
              f"{np.median(s[:, 11]):.2f}")
    if plot:
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(4, 1, sharex=True, figsize=(9, 9))
        ax[0].plot(L[:, 0], L[:, 1]); ax[0].set_ylabel("pitch (deg)")
        ax[1].plot(L[:, 0], L[:, 2], label="v"); ax[1].plot(L[:, 0], L[:, 3], label="yaw rate"); ax[1].legend()
        ax[2].plot(L[:, 0], L[:, 4], label="h"); ax[2].plot(L[:, 0], L[:, 7], label="l_model")
        ax[2].step(L[:, 0], L[:, 8], label="l_bin", where="post"); ax[2].legend()
        ax[3].plot(L[:, 0], L[:, 5], label="roll"); ax[3].plot(L[:, 0], L[:, 6], label="lean ref"); ax[3].legend()
        ax[3].set_xlabel("t (s)")
        plt.tight_layout(); plt.show()


if __name__ == "__main__":
    main(plot="--plot" in sys.argv)
