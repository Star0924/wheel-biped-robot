"""
sim_whole.py — 上下兩層的閉迴路模擬 (不需要實車)

受控體
  倒單擺 + yaw：wbr_mpc.continuous_model，狀態的 theta 是「輪軸 -> 重心」連線的角度 (theta_pend)，
  擺長隨姿態變化，1 ms 積分，輪扭矩有 24 ms 通訊延遲。
  機身 pitch = theta_pend - (delta_實際 - DELTA_LOCK)。
  關節改變 delta 時，機身相對重心連線轉動，反作用力矩 I_C·delta_ddot 作用在倒單擺上。
關節
  Teensy 速度迴路：PC 指令延遲 12 ms 到達，速度 = 前饋 + KP·(參考 - 實際)，馬達速度響應 20 ms。
  這裡直接在 (h, phi, delta) 空間模擬，等同四顆關節各自追蹤。
PC 端直接使用 mpc_serial_bridge.StateEstimator 與 PostureController，流程與 Bridge.control_step 相同：
  感測 (IMU 量機身、編碼器量關節) -> 狀態估測 -> 姿態層 -> 平衡 MPC。

情境
  0.0 s  初始倒單擺角 3°
  1.0 s  離地高度 -> 0.258 m (腿高 0.150)
  2.5 s  roll +5°
  3.5 s  roll 回 0，前進 0.4 m/s (bridge 的速度參考斜坡 0.5 m/s²)
  4.5 s  左轉 1.0 rad/s (自動傾斜)
  5.5 s  停止轉彎
  6.0 s  停車
  7.0 s  離地高度 -> 0.333 m (腿高 0.225)
  9.0 s  結束

用法
  python sim_whole.py            機身水平開啟，並和關閉時比較
  python sim_whole.py --plot     加畫圖
"""
import math
import sys
from collections import deque

import numpy as np

from balance_bank import BalanceMPCBank, l_model_from_fk, pendulum_correction
from leg_model import DELTA_LOCK, H_LOCK, MP, PostureIK, body_state_from_joints
from mpc_serial_bridge import PITCH_SIGN, StateEstimator, TeensyState
from posture_ctrl import WHEEL_RADIUS, BalancePlan, PostureController, PostureMeasurement
from wbr_mpc import RobotParams, continuous_model, discretize

TS = 0.01                 # PC 控制週期
DT = 0.001                # 受控體積分步長
WHEEL_DELAY_S = 0.024     # 輪扭矩延遲 (PC -> Teensy -> 馬達)
JOINT_DELAY_S = 0.012     # 關節指令延遲 (PC -> Teensy)
JOINT_KP = 15.0           # 與韌體 JOINT_VEL_KP 相同 (1/s)
MOTOR_TAU_S = 0.02        # 關節馬達速度響應
I_C = 0.03                # 輪子以上對合成重心的轉動慣量 (kg m²)，leg_model 點質量估計約 0.027
GYRO_NOISE = math.radians(0.3)   # 陀螺儀雜訊 (rad/s, 1σ)
T_END = 9.0
N_BAL = 8

SEGMENTS = [(0.0, 1.0, "初始 3° 回正"), (1.0, 2.5, "降到離地 0.258 m"), (2.5, 3.5, "roll +5°"),
            (3.5, 4.5, "加速到 0.4 m/s"), (4.5, 6.0, "0.4 m/s 左轉"), (6.0, 7.0, "停車"),
            (7.0, 9.0, "升到離地 0.333 m")]


def scenario(t, post):
    """回傳 (v_cmd, yaw_rate_cmd)；姿態指令直接改 post"""
    if t >= 1.0: post.h_cmd = 0.150
    if t >= 2.5: post.roll_cmd = math.radians(5)
    if t >= 3.5: post.roll_cmd = 0.0
    if t >= 7.0: post.h_cmd = 0.225
    v_cmd = 0.4 if 3.5 <= t < 6.0 else 0.0
    yaw_cmd = 1.0 if 4.5 <= t < 5.5 else 0.0
    return v_cmd, yaw_cmd


class JointServo:
    """Teensy 關節速度迴路在 (h, phi, delta) 空間的等效模型"""

    def __init__(self, y0):
        self.y = np.array(y0, float)          # 實際 [h, phi, delta]
        self.ydot = np.zeros(3)
        self.queue = deque()                  # (生效時間, 參考位置, 參考速度)
        self.ref, self.ref_dot, self.ref_t = self.y.copy(), np.zeros(3), 0.0

    def command(self, t, y_ref, ydot_ref):
        self.queue.append((t + JOINT_DELAY_S, np.array(y_ref, float), np.array(ydot_ref, float)))

    def step(self, t, dt):
        while self.queue and self.queue[0][0] <= t:
            self.ref_t, self.ref, self.ref_dot = self.queue.popleft()
        age = min(t - self.ref_t, 0.04)
        y_ref = self.ref + self.ref_dot * age
        v_cmd = self.ref_dot + JOINT_KP * (y_ref - self.y)
        ydd = (v_cmd - self.ydot) / MOTOR_TAU_S
        self.ydot += ydd * dt
        self.y += self.ydot * dt
        return ydd


def run(level_body=True, verbose=True):
    p = RobotParams()
    bank = BalanceMPCBank(p, N=N_BAL, Ts=TS, verbose=False)
    post = PostureController(Ts=TS)
    post.level_body = level_body
    servo = JointServo([H_LOCK, 0.0, DELTA_LOCK])
    ik_actual = PostureIK()                  # 實際 (h, phi, delta) -> 關節角，模擬 S 封包回傳的關節角

    est = StateEstimator(p, MP.m_total)      # 與 bridge 相同的狀態估測 (S 封包 -> 平衡 MPC 狀態)
    rng = np.random.default_rng(0)

    x = np.array([0.0, 0.0, math.radians(3.0), 0.0, 0.0, 0.0])   # [p, v, theta_pend, omega_pend, psi, psi_dot]
    u_queue, u_applied = deque(), np.zeros(2)
    plants = {}
    plan = BalancePlan(Ts=TS)
    log = []

    for i in range(int(round(T_END / DT))):
        t = i * DT
        # ---------------- PC 端 (每 10 ms)
        if i % int(round(TS / DT)) == 0:
            est.v_cmd, est.yaw_rate_cmd = scenario(t, post)

            # 感測 (= S 封包)：IMU 量到的是「機身」pitch / pitch rate，關節角量到實際姿態
            h_act, phi_act, delta_act = servo.y
            body_pitch = x[2] - (delta_act - DELTA_LOCK)
            body_rate = x[3] - servo.ydot[2] + rng.normal(0.0, GYRO_NOISE)
            act = ik_actual.solve(h_act, phi_act, delta_act)
            joints_deg = tuple(round(q, 2) for q in (*act["qL_deg"], *act["qR_deg"]))   # 編碼器 0.01° 解析度
            body = body_state_from_joints(joints_deg)
            wheel_dps = math.degrees(x[1] / p.r)
            s_pkt = TeensyState(int(t * 1000), math.degrees(body_pitch) / PITCH_SIGN,
                                math.degrees(body_rate) / PITCH_SIGN, wheel_dps, wheel_dps,
                                math.degrees(x[4]), math.degrees(x[5]), joints_deg=joints_deg)

            # 狀態估測 -> 上層姿態 -> 下層平衡 (與 Bridge.control_step 相同順序)
            x0, aux = est.update(s_pkt, body["delta"] - DELTA_LOCK)
            delta_cmd_prev = post.delta
            plan.theta_offset = est.theta_off
            meas = PostureMeasurement(pitch=aux["theta_body"], roll=None, joints_deg=joints_deg,
                                      v=aux["v"], psi_dot=est.psi_dot, v_ref=est.v_ref, psi_dot_ref=est.yaw_rate_ref)
            post.update(meas, plan)
            delta_dot = (post.delta - delta_cmd_prev) / TS
            servo.command(t, [post.z[0], post.z[2], post.delta], [post.z[1], post.z[3], delta_dot])

            X_ref = np.zeros((6, N_BAL))
            X_ref[1, :] = est.v_ref
            X_ref[5, :] = est.yaw_rate_ref
            u0, dbg, tm = bank.solve(x0, l_model_from_fk(body["l"]), X_ref, delay_s=WHEEL_DELAY_S)
            if dbg is not None:
                plan = BalancePlan(X=dbg[0], Ts=TS, theta_offset=est.theta_off)
            u_queue.append((t + WHEEL_DELAY_S, np.array(u0)))

            log.append((t, math.degrees(body_pitch), math.degrees(x[2]), x[1], x[5],
                        h_act + WHEEL_RADIUS, math.degrees(phi_act), math.degrees(delta_act - DELTA_LOCK),
                        body["l"] * math.sin(x[2]) * 1000, u0[0], u0[1]))

        # ---------------- 受控體 (每 1 ms)
        while u_queue and u_queue[0][0] <= t + 1e-9:
            u_applied = u_queue.popleft()[1]
        delta_ddot = servo.step(t, DT)

        l_true = round(l_model_from_fk(post.l_fk), 4)
        if l_true not in plants:
            # 「真實」受控體：原本的模型 + 依擺長的物理修正 (balance_bank.pendulum_correction)
            k = pendulum_correction(l_true, p)
            A, B = continuous_model(p, l_true)
            A[1, 2] *= k; A[3, 2] *= k; B[3, :] *= k
            a = p.m_w + p.m_b + p.I_w / p.r ** 2
            b, c = p.m_b * l_true, p.I_b + p.m_b * l_true ** 2
            det = a * c - b * b
            body_torque = k * np.array([0.0, -b / det, 0.0, a / det, 0.0, 0.0])   # 作用在倒單擺上的力矩 -> 狀態導數
            Ad, Bd = discretize(A, B, DT)
            plants[l_true] = (Ad, Bd, body_torque * DT)
        Ad, Bd, Bt = plants[l_true]
        x = Ad @ x + Bd @ u_applied + Bt * (I_C * delta_ddot[2])
        if abs(x[2]) > math.radians(30):
            print(f"!!! t={t:.2f}s 傾倒")
            break

    L = np.array(log)
    if verbose:
        print(f"\n===== 機身水平 {'開啟' if level_body else '關閉'} =====")
        print("時段                   |機身pitch|max  |倒單擺角|max   重心-輪軸末(mm)  v末(m/s)  離地高末(m)  roll末(°)  delta偏移末(°)")
        for a, b, name in SEGMENTS:
            s = L[(L[:, 0] >= a) & (L[:, 0] < b)]
            print(f"{name:<20} {np.max(np.abs(s[:, 1])):9.2f}°  {np.max(np.abs(s[:, 2])):9.2f}°  "
                  f"{s[-1, 8]:+12.1f}     {s[-1, 3]:+7.3f}    {s[-1, 5]:.4f}     {s[-1, 6]:+6.2f}     {s[-1, 7]:+7.2f}")
    return L


def main(plot=False):
    L_on = run(level_body=True)
    L_off = run(level_body=False)
    if plot:
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(4, 1, sharex=True, figsize=(9, 10))
        ax[0].plot(L_on[:, 0], L_on[:, 1], label="機身 pitch (水平開)")
        ax[0].plot(L_off[:, 0], L_off[:, 1], "--", label="機身 pitch (水平關)")
        ax[0].plot(L_on[:, 0], L_on[:, 2], label="倒單擺角 (水平開)"); ax[0].set_ylabel("deg"); ax[0].legend()
        ax[1].plot(L_on[:, 0], L_on[:, 3], label="v"); ax[1].plot(L_on[:, 0], L_on[:, 4], label="yaw rate"); ax[1].legend()
        ax[2].plot(L_on[:, 0], L_on[:, 5], label="離地高度 (m)"); ax[2].legend()
        ax[3].plot(L_on[:, 0], L_on[:, 7], label="delta - delta_lock (deg)")
        ax[3].plot(L_on[:, 0], L_on[:, 8], label="重心領先輪軸 (mm)"); ax[3].legend(); ax[3].set_xlabel("t (s)")
        plt.tight_layout(); plt.show()


if __name__ == "__main__":
    main(plot="--plot" in sys.argv)
