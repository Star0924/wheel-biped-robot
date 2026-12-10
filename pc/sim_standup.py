"""
sim_standup.py — 從趴地彈起站立的閉迴路模擬 (不需要實車)

PC 端跑的是「真正的」mpc_serial_bridge.Bridge (連按兩次 7 的同一段程式)，序列埠換成 FakeTeensy：
  FakeTeensy 照韌體的規則處理 U / J / C 封包 (起立模式、傾倒保護、指令延遲)，再把受控體的狀態包成 S 封包。

受控體 (矢狀面，左右腿合併成一條)
  剛體：機身 (200 x 155 mm 盒子，髖在側面中心)、大腿、小腿、輪子
  廣義座標 q = [髖 x, 髖 z, 機身 pitch(往前為正), a1, a2, 輪轉角(往前滾為正)]
  質量矩陣用數值 Jacobian 組 (M = Jᵀ D J)，速度項用二階方向差分。
  地面：輪子、機身四個角、膝馬達外殼 (Φ106) 都用彈簧阻尼 + 平滑化庫倫摩擦。
  機身轉動慣量：盒子本身 + standup.BODY_INERTIA_EXTRA，讓鎖定姿勢的線性化與平衡 MPC 的實測模型一致
  (只用點質量的話，受控體比實車快約 3 倍，連平衡 MPC 都穩不住)。
關節馬達 MG10015E-i10 (減速比 10)
  峰值 45 Nm、最高 185 rpm (48 V)，扭矩隨轉速線性下降；轉子慣量 5.668e-4 kg m² x 10² 反映到輸出端。
  驅動器速度迴路 τ = KV·(ω_cmd - ω)；Teensy 每 10 ms 算 ω_cmd = qd + 15·(q_ref - q) (與韌體相同)。
輪子
  PC -> 馬達延遲 24 ms，單輪上限 12 Nm (7.5 A)。

用法
  python sim_standup.py            慣量 x0.5 / x1 / x1.5 各跑一次 (實車慣量不確定)
  python sim_standup.py --plot     加畫圖 (x1)
"""
import contextlib
import math
import os
import sys
import tempfile
import warnings
from collections import deque

import numpy as np

import mpc_serial_bridge as bridge_mod
from leg_model import L1, L2, MP, body_state_from_joints
from mpc_serial_bridge import PITCH_SIGN, Bridge, TeensyState
from standup import BODY_INERTIA_EXTRA, FOLDED_DEG, mirror

# ---------------------------------------------------------------- 受控體參數
R = 0.108
BOX_X, BOX_Z = 0.100, 0.0775            # 機身半長 / 半高 (髖在側面中心)
I_BODY = 3.28 * (0.2**2 + 0.155**2) / 12 + BODY_INERTIA_EXTRA
I_THIGH = 2 * 0.003
I_SHANK = 2 * 0.0005
M_WHEEL, I_WHEEL = 3.165, 0.0256        # 兩輪合計 (同 RobotParams)
KNEE_RADIUS = 0.053                     # 膝馬達外殼半徑

GEAR = 10.0
J_ROTOR = 5.668e-4 * GEAR**2 * 2        # 兩腿合計，反映到輸出端
JOINT_TAU_PEAK = 45.0 * 2               # 兩腿合計
JOINT_KV = 2 * 3.0                      # 驅動器速度迴路增益 (Nm per rad/s，兩腿合計；未知，取保守值)
JOINT_NO_LOAD = 185 / 60 * 2 * math.pi  # 輸出端無載轉速 (rad/s，48 V)
WHEEL_TAU_MAX = 2 * 12.0

K_GROUND, C_GROUND = 1.5e5, 1.5e3
MU_WHEEL, MU_BODY = 0.8, 0.4
G = 9.81

DT = 2e-4                               # 受控體積分步長
TS = 0.01                               # Teensy / PC 週期
WHEEL_DELAY = 0.024
JOINT_DELAY = 0.012
JOINT_VEL_KP = 15.0
JOINT_SPEED_MAX_DPS, JOINT_SPEED_MAX_JUMP_DPS = 450.0, 1100.0     # 與韌體相同 (跳躍模式 y 放寬)
FALL_LIMIT_DEG, FALL_LIMIT_STANDUP_DEG = 30.0, 80.0    # 與韌體相同
GYRO_NOISE_DPS = 0.3
T_START = 0.3                           # 靜置多久後按 7

MASS_DIAG = np.array([3.28, 3.28, I_BODY,
                      2 * MP.m_t, 2 * MP.m_t, I_THIGH,
                      2 * MP.m_c, 2 * MP.m_c, I_SHANK,
                      M_WHEEL, M_WHEEL, I_WHEEL])
P_BODY = (MP.p_b[0], MP.p_b[2])
N_INERTIA = 12
# kinematics() 輸出的索引
Y_WHEEL_X, Y_WHEEL_Z, Y_CONTACT_X, Y_KNEE_X, Y_KNEE_Z, Y_CORNERS = 9, 10, 12, 14, 15, 16


# ======================================================================= 受控體
def kinematics(q):
    """q -> 向量 y：12 個慣性座標 (各剛體質心 x, z, 角度) + 輪接地點 + 膝 + 機身四角"""
    xh, zh, b, a1, a2, phi = q
    cb, sb = math.cos(b), math.sin(b)

    def world(px, pz):                       # 機身座標 -> 世界 (pitch 往前為正)
        return xh + px * cb + pz * sb, zh - px * sb + pz * cb

    s1, c1 = math.sin(a1), math.cos(a1)
    s12, c12 = math.sin(a1 + a2), math.cos(a1 + a2)
    knee = (L1 * s1, -L1 * c1)
    wheel = (knee[0] + L2 * s12, knee[1] - L2 * c12)
    m_t = (MP.r_t * s1, -MP.r_t * c1)
    m_c = (wheel[0] - MP.r_c_from_wheel * s12, wheel[1] + MP.r_c_from_wheel * c12)

    bx, bz = world(*P_BODY)
    tx, tz = world(*m_t)
    sx, sz = world(*m_c)
    wx, wz = world(*wheel)
    kx, kz = world(*knee)
    # 角度一律取逆時針 (x 往 z) 為正；輪接地點 x 用「材料點」(x_輪軸 - R·phi) 才能得到滑動速度
    y = [bx, bz, -b, tx, tz, -b + a1, sx, sz, -b + a1 + a2, wx, wz, -phi,
         wx - R * phi, wz, kx, kz]
    for cx, cz in ((BOX_X, -BOX_Z), (-BOX_X, -BOX_Z), (BOX_X, BOX_Z), (-BOX_X, BOX_Z)):
        y += list(world(cx, cz))
    return np.array(y)


def jacobian(q, eps=1e-6):
    J = np.empty((24, 6))
    for i in range(6):
        d = np.zeros(6)
        d[i] = eps
        J[:, i] = (kinematics(q + d) - kinematics(q - d)) / (2 * eps)
    return J


def jdot_qdot(q, qd, h=1e-4):
    return (kinematics(q + h * qd) - 2 * kinematics(q) + kinematics(q - h * qd)) / h**2


def contact_force(pen, vn, vt, mu):
    """穿透量 pen (>0 才有力)、法向速度 vn (往上為正)、切向滑動速度 vt -> (Fn, Ft)"""
    if pen <= 0:
        return 0.0, 0.0
    fn = max(0.0, K_GROUND * pen - C_GROUND * vn)
    return fn, -mu * fn * math.tanh(vt / 0.01)


class Plant:
    def __init__(self, inertia_scale=1.0):
        a0 = np.radians(FOLDED_DEG)
        self.q = np.array([0.0, BOX_Z, 0.0, a0[0], a0[1], 0.0])      # 機身平放
        wz = kinematics(self.q)[Y_WHEEL_Z]
        if wz < R:
            self.q[1] += R - wz                                       # 輪子剛好碰地
        self.qd = np.zeros(6)
        self.f_ext = np.zeros(6)                                      # 加在廣義座標上的外力
        self.mass = MASS_DIAG.copy()
        self.mass[[2, 5, 8]] *= inertia_scale
        self.wheel_fn = 0.0

    def step(self, tau_joint, tau_wheel):
        q, qd, m = self.q, self.qd, self.mass
        y = kinematics(q)
        J = jacobian(q)
        Ji = J[:N_INERTIA]
        M = Ji.T @ (m[:, None] * Ji)
        M[3, 3] += J_ROTOR
        M[4, 4] += J_ROTOR
        bias = Ji.T @ (m * jdot_qdot(q, qd)[:N_INERTIA])
        yd = J @ qd

        f = np.zeros(6)
        for k in (1, 4, 7, 10):                                       # 重力
            f -= m[k] * G * J[k]
        f[3] += tau_joint[0]                                          # 髖、膝
        f[4] += tau_joint[1]
        f[5] += tau_wheel                                             # 輪扭矩，反作用在小腿 -> a1、a2、pitch
        f[2] -= tau_wheel
        f[3] += tau_wheel
        f[4] += tau_wheel
        fn, ft = contact_force(R - y[Y_WHEEL_Z], yd[Y_WHEEL_Z], yd[Y_CONTACT_X], MU_WHEEL)
        f += fn * J[Y_WHEEL_Z] + ft * J[Y_CONTACT_X]
        self.wheel_fn = fn
        fn, ft = contact_force(KNEE_RADIUS - y[Y_KNEE_Z], yd[Y_KNEE_Z], yd[Y_KNEE_X], MU_BODY)
        f += fn * J[Y_KNEE_Z] + ft * J[Y_KNEE_X]
        for k in range(Y_CORNERS, Y_CORNERS + 8, 2):
            fn, ft = contact_force(-y[k + 1], yd[k + 1], yd[k], MU_BODY)
            f += fn * J[k + 1] + ft * J[k]

        f += self.f_ext                                               # 外力 (例如用手把車抬起來)
        self.qd = qd + DT * np.linalg.solve(M, f - bias)
        self.q = q + DT * self.qd

    @property
    def joints_deg(self):
        return mirror(np.degrees(self.q[3:5]))

    @property
    def theta_pend(self):
        return self.q[2] + body_state_from_joints(self.joints_deg)["delta"]


class JointDrive:
    """Teensy (每 10 ms) + LK 驅動器 (連續) 的關節速度迴路，合併後的 (a1, a2)"""

    def __init__(self, a0):
        self.queue = deque()
        self.ref, self.ref_dot, self.ref_t = np.array(a0, float), np.zeros(2), 0.0
        self.w_cmd = np.zeros(2)
        self.speed_max = math.radians(JOINT_SPEED_MAX_DPS)
        self.tau = np.zeros(2)                     # 最近一次輸出的扭矩 (兩腿合計，幾何座標)

    def command(self, t, a_ref, a_dot):
        self.queue.append((t + JOINT_DELAY, np.array(a_ref), np.array(a_dot)))

    def teensy_update(self, t, a_meas):
        while self.queue and self.queue[0][0] <= t:
            self.ref_t, self.ref, self.ref_dot = self.queue.popleft()
        age = min(t - self.ref_t, 0.04)
        w_cmd = self.ref_dot + JOINT_VEL_KP * (self.ref + self.ref_dot * age - a_meas)
        self.w_cmd = np.clip(w_cmd, -self.speed_max, self.speed_max)

    def torque(self, w):
        tau = JOINT_KV * (self.w_cmd - w)
        lim = JOINT_TAU_PEAK * np.clip(1.0 - np.abs(w) / JOINT_NO_LOAD, 0.0, 1.0)
        lim = np.where(tau * w < 0, JOINT_TAU_PEAK, lim)           # 減速不受反電動勢限制
        self.tau = np.clip(tau, -lim, lim)
        return self.tau


# ======================================================================= 假 Teensy
class FakeTeensy:
    """當成 Bridge 的序列埠：收 U / J / C 封包、照韌體規則回 A 封包"""

    def __init__(self, drive: JointDrive):
        self.drive = drive
        self.rx = []
        self.acks = deque()
        self.locked, self.posture, self.standup, self.wheels = True, False, False, False
        self.wheel_queue = deque()

    # ---- Bridge 呼叫的序列埠介面
    def write(self, data):
        self.rx += data.decode("ascii").strip().split("\n")

    def close(self):
        pass

    # ---- 韌體行為
    def process(self, t):
        for line in self.rx:
            f = line.split(",")
            if f[0] == "U" and self.wheels:
                self.wheel_queue.append((t + WHEEL_DELAY, float(f[2]) + float(f[3])))
            elif f[0] == "J" and self.posture:
                v = [float(x) for x in f[2:]]
                self.drive.command(t, np.radians(v[0:2]), np.radians(v[4:6]))
            elif f[0] == "C":
                self.acks.append((f[2], int(self.execute(f[2]))))
        self.rx.clear()

    def execute(self, c):
        if c == "p":
            self.posture = not self.posture
        elif c == "g":
            if not (self.locked and self.posture):
                return False
            self.standup = True
        elif c == "h":
            self.standup = False
            self.drive.speed_max = math.radians(JOINT_SPEED_MAX_DPS)
        elif c == "y":
            if not (self.locked and self.posture and self.wheels):
                return False
            self.drive.speed_max = math.radians(JOINT_SPEED_MAX_JUMP_DPS)
        elif c == "e":
            self.wheels = True
        elif c == "d":
            self.disable()
        return True

    def disable(self):
        self.wheels = self.standup = False
        self.drive.speed_max = math.radians(JOINT_SPEED_MAX_DPS)
        self.wheel_queue.clear()

    def check_fall(self, pitch_deg):
        lim = FALL_LIMIT_STANDUP_DEG if self.standup else FALL_LIMIT_DEG
        if self.wheels and abs(pitch_deg) > lim:
            self.disable()
            self.acks.append(("F", 1))

    def wheel_torque(self, t, current):
        while self.wheel_queue and self.wheel_queue[0][0] <= t:
            current = float(np.clip(self.wheel_queue.popleft()[1], -WHEEL_TAU_MAX, WHEEL_TAU_MAX))
        return current if self.wheels else 0.0


# ======================================================================= 模擬
def simulate(inertia_scale=1.0, t_end=5.0, seed=0, verbose=True):
    rng = np.random.default_rng(seed)
    plant = Plant(inertia_scale)
    drive = JointDrive(plant.q[3:5])
    teensy = FakeTeensy(drive)

    os.chdir(tempfile.gettempdir())                       # Bridge 的 CSV 寫到暫存資料夾
    bridge_mod.PRINT_EVERY = 10**9
    warnings.filterwarnings("ignore")
    out = sys.stdout if verbose else open(os.devnull, "w")    # verbose=False：不印 Bridge 的訊息
    with contextlib.redirect_stdout(out):
        br = Bridge(teensy)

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
                if t >= T_START and not pressed:          # 連按兩次 7
                    pressed = True
                    br.on_system_command("standup")
                    teensy.process(t)
            pitch_deg = math.degrees(plant.q[2])
            teensy.check_fall(pitch_deg)
            if teensy.wheels:                             # 韌體只在輪子啟動時送 S 封包
                wheel_dps = math.degrees(plant.qd[5])
                s = TeensyState(int(round(t * 1000)), pitch_deg / PITCH_SIGN,
                                (math.degrees(plant.qd[2]) + rng.normal(0, GYRO_NOISE_DPS)) / PITCH_SIGN,
                                wheel_dps, wheel_dps, 0.0, 0.0, roll_deg=0.0,
                                joints_deg=tuple(round(x, 3) for x in plant.joints_deg))
                with contextlib.redirect_stdout(out):
                    br.control_step(s, 0)
                teensy.process(t)
            drive.teensy_update(t, plant.q[3:5])
            log.append((t - T_START, pitch_deg, math.degrees(plant.theta_pend), plant.qd[5] * R,
                        plant.q[0], br.mode, teensy.wheels, br.legs_standing,
                        body_state_from_joints(plant.joints_deg)["h"], tau_w, plant.wheel_fn if i else 0.0))

        tau_w = teensy.wheel_torque(t, tau_w)
        plant.step(drive.torque(plant.qd[3:5]), tau_w)
        if abs(plant.q[2]) > math.radians(120):
            break
    br.log.close()
    return summarize(log, inertia_scale)


def summarize(log, inertia_scale):
    t = np.array([r[0] for r in log])
    th = np.array([r[2] for r in log])
    x = np.array([r[4] for r in log])
    v = np.array([r[3] for r in log])
    end = log[-1]
    ok = end[6] and end[7] and end[5] == "balance" and abs(end[2]) < 3.0
    settle = t > t[-1] - 1.0
    print(f"慣量 x{inertia_scale}: {'成功' if ok else '失敗'}  "
          f"最後 倒單擺角 {end[2]:+.1f}° 機身 {end[1]:+.1f}° 腿高 {end[8]*1000:.0f} mm  "
          f"最後 1 s |倒單擺角| 最大 {np.max(np.abs(th[settle])):.1f}°  "
          f"最遠後退 {x.min():+.2f} m  最快 {v.min():+.2f} m/s")
    return {"ok": ok, "log": log}


def plot(log):
    import matplotlib.pyplot as plt
    t = [r[0] for r in log]
    fig, ax = plt.subplots(4, 1, sharex=True, figsize=(9, 10))
    ax[0].plot(t, [r[2] for r in log], label="倒單擺角")
    ax[0].plot(t, [r[1] for r in log], label="機身 pitch")
    ax[0].set_ylabel("deg"); ax[0].legend()
    ax[1].plot(t, [r[9] for r in log], label="輪扭矩合計 (Nm)"); ax[1].legend()
    ax[2].plot(t, [r[3] for r in log], label="v (m/s)"); ax[2].plot(t, [r[4] for r in log], label="x (m)")
    ax[2].legend()
    ax[3].plot(t, [r[8] for r in log], label="腿高 h (m)"); ax[3].legend(); ax[3].set_xlabel("t (s)")
    plt.tight_layout(); plt.show()


if __name__ == "__main__":
    if "--plot" in sys.argv:
        plot(simulate(1.0, verbose=False)["log"])
    else:
        for k in (0.5, 1.0, 1.5):
            simulate(k, verbose=False)
