"""
posture_ctrl.py — 上層姿態控制：離地高度、roll (相對重力水平)、機身 pitch 水平

每 POSTURE_TS 呼叫一次 update()，依序做五件事：
  1. 地面坡度估計   IMU roll - 腿長差造成的 roll = 地面坡度 (讓機身在斜坡上仍相對重力水平)
  2. 過彎傾斜       由平衡 MPC 預測的 v、psi_dot：phi_lean = -atan(v·psi_dot / g)
  3. 高度 / roll    PostureMPC 規劃 (h, phi)，滿足每條腿的長度 / 速度 / 加速度限制
  4. 機身水平       決定重心偏角 delta 的目標 (見下方)
  5. IK + Jacobian  (h, phi, delta) -> 四個關節角 q 與角速度 qd，交給 bridge 送 J 封包

機身水平的原理
  關節決定「機身」與「腿」之間的夾角；倒單擺角 theta_pend (輪軸 -> 重心連線相對重力) 由輪子的平衡決定。
    機身 pitch = theta_pend - (delta - DELTA_LOCK)        (平衡 MPC 的 theta 慣例：鎖定姿勢時 theta = 機身 pitch)
  所以只要讓 delta = theta_pend + DELTA_LOCK，機身 pitch 就是 0。
    追蹤：theta_pend 先經過 LEVEL_TAU_S 的低通，腿只跟「慢的」倒單擺角 (加減速時的 a/g)，
          快的晃動 (平衡本身的修正) 交給輪子。兩個迴路頻寬分開，腿和輪子才不會互相追著跑。
    回授：IMU 機身 pitch 的積分修正 (模型誤差、IMU 零點)
  (2026-11-20 實車：原本用平衡 MPC 預測的 theta 直接當目標、速度上限 90°/s，腿和輪子互相放大，
   約 8 Hz 的震盪越來越大直到倒下。現在改成低通 + 30°/s。)
  結果：靜止 / 等速時重心在輪軸正上方、機身水平；加減速時腿把輪子擺到重心前後，機身仍然水平。
  加速時重心必須領先輪軸 (theta_pend ≈ a/g)，這個角度一樣由輪子的平衡 MPC 決定，腿只負責讓機身不跟著傾斜。

姿態狀態
  高度 / roll 用「上一拍 MPC 規劃出的下一狀態」當目前狀態 (reference governor)，
  Teensy 端的關節速度迴路負責讓實際角度追上。實際關節角拿來估坡度、算平衡層的 l 與 theta_pend。
"""
import math
from dataclasses import dataclass
from typing import Optional

import numpy as np

from leg_model import DELTA_LOCK, H_LOCK, L_LOCK, LOCK_DEG, PostureIK, body_state_from_joints
from posture_mpc import HLEG_MAX, HLEG_MIN, PHI_MAX, PostureMPC

G = 9.81
WHEEL_RADIUS = 0.108           # m，離地高度 = 腿高 (髖到輪軸的垂直距離) + 輪半徑

# ---- 過彎傾斜 ----
LEAN_MAX = math.radians(6.0)

# ---- 地面坡度估計 ----
SLOPE_TAU_S = 0.5              # 低通時間常數
SLOPE_MAX = math.radians(6.0)
SLOPE_FREEZE_ACC = 0.3         # |v·psi_dot| 超過此值 (m/s^2) 時暫停 (加速度計含向心加速度)
SERVO_TAU_S = 0.05             # 沒有關節實際角時，用指令延遲這麼久當作實際腿長差

# ---- 機身水平 ----
LEVEL_TAU_S = 0.15             # theta_pend 低通時間常數：越大腿越慢、越穩，但加減速時機身會先傾斜一下
LEVEL_KI = 1.0                 # 機身 pitch 積分修正 (1/s)
LEVEL_INT_MAX = math.radians(3.0)
DELTA_RANGE = math.radians(12.0)     # delta 相對鎖定值最多偏多少 (腿的前後行程；12° ≈ 輪子前後 4 cm)
DELTA_RATE_MAX = math.radians(30.0)  # delta 變化速度上限 (rad/s)

# ---- 保護 ----
HOLD_PITCH_DEG = 20.0          # 倒單擺角超過這個值時姿態凍結，先讓平衡救回來；機身水平同時自動關閉


@dataclass
class BalancePlan:
    """平衡 MPC 這一拍的預測，給姿態層用"""
    X: Optional[np.ndarray] = None   # 6 x (N+1)：[p, v, theta, omega, psi_err, psi_dot]
    Ts: float = 0.01
    theta_offset: float = 0.0        # bridge 的平衡點補償 (MPC 裡的 theta = theta_pend - theta_offset)


@dataclass
class PostureMeasurement:
    pitch: float                          # 機身 pitch (rad，平衡 MPC 的符號，前傾為正)
    roll: Optional[float] = None          # 機身 roll (rad，左側高為正)；None = 沒有 IMU roll
    joints_deg: Optional[tuple] = None    # 四個關節實際馬達角；None = 舊韌體沒有回傳
    v: float = 0.0                        # 前進速度 (m/s)
    psi_dot: float = 0.0                  # yaw rate (rad/s)
    v_ref: float = 0.0
    psi_dot_ref: float = 0.0


class PostureController:
    def __init__(self, Ts=0.01, N=30):
        self.Ts, self.N = Ts, N
        self.mpc = PostureMPC(N=N, Ts=Ts)
        self.ik = PostureIK()
        self.auto_lean = True        # 過彎自動往內傾
        self.level_body = True       # 機身 pitch 保持水平 (False = 舊行為：delta 固定在鎖定值)
        self.reset()

    def reset(self):
        """回到鎖定姿勢 (與 Teensy 'l' 自鎖同步)"""
        # 指令
        self.h_cmd = H_LOCK                          # 腿高 (髖到輪軸的垂直距離)
        self.roll_cmd = 0.0
        # 狀態
        self.z = np.array([H_LOCK, 0.0, 0.0, 0.0])   # [h, h_dot, phi, phi_dot]
        self.delta = DELTA_LOCK
        self.theta_pend_slow = 0.0                   # 低通後的倒單擺角 (機身水平迴路的目標)
        self.level_int = 0.0
        self.phi_ground = 0.0
        self.phi_kin_lag = 0.0
        self.lean = 0.0
        self.held = False
        self.level_tripped = False                   # 機身水平被保護自動關閉 (bridge 印出警告後清掉)
        self.ok = True
        self.clipped = False
        # 輸出
        self.q_cmd = {"L": LOCK_DEG["L"], "R": LOCK_DEG["R"]}
        self.qd_cmd = {"L": (0.0, 0.0), "R": (0.0, 0.0)}    # deg/s
        self.l_fk = L_LOCK
        self._x_wheel_prev = None

    # ------------------------------------------------------------ 使用者指令
    @property
    def ground_height(self):
        """目標離地高度 (m) = 腿高 + 輪半徑"""
        return self.h_cmd + WHEEL_RADIUS

    def nudge_height(self, dh):
        self.h_cmd = float(np.clip(self.h_cmd + dh, HLEG_MIN, HLEG_MAX))

    def nudge_roll(self, dphi):
        self.roll_cmd = float(np.clip(self.roll_cmd + dphi, -PHI_MAX, PHI_MAX))

    def go_home(self):
        self.h_cmd, self.roll_cmd = H_LOCK, 0.0

    # ------------------------------------------------------------ 主更新
    def update(self, meas: PostureMeasurement, plan: BalancePlan):
        joints = body_state_from_joints(meas.joints_deg) if meas.joints_deg is not None else None
        delta_now = joints["delta"] if joints is not None else self.delta
        theta_pend = meas.pitch + (delta_now - DELTA_LOCK)
        # 保護看的是「偏離平衡點」多少：頂坡時阻力前饋會讓車刻意前傾 (plan.theta_offset)，那不算要倒
        self.held = abs(math.degrees(theta_pend - plan.theta_offset)) > HOLD_PITCH_DEG

        self._update_ground_slope(meas, joints)
        self.lean = float(self._turn_lean(meas, plan)[0]) if self.auto_lean else 0.0

        if self.held:                            # 平衡優先：倒單擺角太大時姿態停在原地
            self.z[1] = self.z[3] = 0.0
            if self.level_body:                  # 機身水平可能是造成晃動的原因：關掉，救回來後 delta 慢慢回鎖定值
                self.level_body = False
                self.level_tripped = True
        else:
            self._plan_height_roll(meas, plan)
            self.delta = self._level_delta(meas, theta_pend)

        self._solve_joints()

    # ------------------------------------------------------------ 1. 地面坡度
    def _update_ground_slope(self, meas, joints):
        """IMU roll = 地面坡度 + 腿長差造成的 roll"""
        if joints is not None:
            phi_kin = joints["phi_kin"]
        else:                                    # 沒有實際關節角：用延遲過的指令代替
            self.phi_kin_lag += (self.Ts / (SERVO_TAU_S + self.Ts)) * (self.z[2] - self.phi_kin_lag)
            phi_kin = self.phi_kin_lag

        turning = abs(meas.v * meas.psi_dot) > SLOPE_FREEZE_ACC
        if meas.roll is None or turning:
            return
        slope = meas.roll - phi_kin
        self.phi_ground += (self.Ts / SLOPE_TAU_S) * (slope - self.phi_ground)
        self.phi_ground = float(np.clip(self.phi_ground, -SLOPE_MAX, SLOPE_MAX))

    # ------------------------------------------------------------ 2. 過彎傾斜
    def _turn_lean(self, meas, plan):
        """未來 N 拍的傾斜角：平衡 MPC 預測視窗內用預測值，之外以 0.2 s 時間常數趨近指令值"""
        t = self.Ts * np.arange(1, self.N + 1)
        if plan.X is not None:
            tb = plan.Ts * np.arange(plan.X.shape[1])
            v = np.interp(t, tb, plan.X[1])
            pd = np.interp(t, tb, plan.X[5])
            v_end, pd_end, t_end = plan.X[1, -1], plan.X[5, -1], tb[-1]
        else:
            v, pd = np.full_like(t, meas.v), np.full_like(t, meas.psi_dot)
            v_end, pd_end, t_end = meas.v, meas.psi_dot, 0.0
        beyond = t > t_end
        k = np.exp(-(t[beyond] - t_end) / 0.2)
        v[beyond] = meas.v_ref + (v_end - meas.v_ref) * k
        pd[beyond] = meas.psi_dot_ref + (pd_end - meas.psi_dot_ref) * k
        return np.clip(-np.arctan(v * pd / G), -LEAN_MAX, LEAN_MAX)

    # ------------------------------------------------------------ 3. 高度 / roll
    def _plan_height_roll(self, meas, plan):
        lean = self._turn_lean(meas, plan) if self.auto_lean else np.zeros(self.N)
        phi_ref = self.roll_cmd + lean - self.phi_ground     # 腿長差要做出的 roll (扣掉坡度 -> 相對重力)
        h_ref = np.full(self.N, self.h_cmd)

        Z, _, ok = self.mpc.solve(self.z, h_ref, phi_ref)
        self.ok = ok
        if ok:
            self.z = Z[:, 1].copy()
        else:                                    # 求解失敗：停在原地
            self.z[1] = self.z[3] = 0.0

    # ------------------------------------------------------------ 4. 機身水平
    def _level_delta(self, meas, theta_pend_now):
        # 低通一直跑 (關著也跑)，打開機身水平時才不會從 0 跳到目前的倒單擺角
        self.theta_pend_slow += (self.Ts / (LEVEL_TAU_S + self.Ts)) * (theta_pend_now - self.theta_pend_slow)

        if self.level_body:
            self.level_int += LEVEL_KI * meas.pitch * self.Ts
            self.level_int = float(np.clip(self.level_int, -LEVEL_INT_MAX, LEVEL_INT_MAX))
            target = self.theta_pend_slow + DELTA_LOCK + self.level_int
        else:
            target = DELTA_LOCK
            self.level_int = 0.0

        target = float(np.clip(target, DELTA_LOCK - DELTA_RANGE, DELTA_LOCK + DELTA_RANGE))
        max_step = DELTA_RATE_MAX * self.Ts
        return self.delta + float(np.clip(target - self.delta, -max_step, max_step))

    # ------------------------------------------------------------ 5. IK + Jacobian
    def _solve_joints(self):
        h, h_dot, phi, phi_dot = self.z
        r = self.ik.solve(h, phi, self.delta)
        self.q_cmd = {"L": r["qL_deg"], "R": r["qR_deg"]}
        self.clipped = r["clipped"]
        self.l_fk = r["state"]["l"]

        x = r["x_wheel"]
        x_dot = 0.0 if self._x_wheel_prev is None else (x - self._x_wheel_prev) / self.Ts
        self._x_wheel_prev = x
        self.qd_cmd = self.ik.joint_rates(h_dot, phi_dot, x_dot)
