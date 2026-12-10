"""
standup.py — 從趴地姿勢直接彈起站立 (PC 端，Bridge 與 sim_standup 共用)

流程 (StandUpSequence 的狀態)
  PUSH   腿從趴姿快速推到「推離點」(髖到輪軸 h_push，重心已在輪軸正上方的姿勢)。
         只有這一段重心沒有對準輪軸，所以要快。
  RISE   沿著「重心一直在輪軸正上方」的路徑 (PostureIK，delta = DELTA_LOCK) 把 h 升到鎖定高度。
         這一段重力幾乎不產生傾倒力矩，就是「垂直往上站」。
  (輪子) 重心升到輪軸上方後，輪子用 PopUpTorque (非線性計算扭矩) 把 theta_pend 推回 0；
         |theta_pend| 和角速度都夠小時交給平衡 MPC (handoff)。
  DONE   腿到鎖定姿勢、輪子已交給 MPC。
  ABORT  逾時或倒向超過 ABORT 角度：輪子扭矩歸零，腿停在目前位置。

角度約定
  theta_pend  輪軸 -> 重心 連線相對重力的角度，重心在輪軸前方為正 (與平衡 MPC 相同)
  關節角      馬達角 (deg)，順序 (左髖, 左膝, 右髖, 右膝)，右腿鏡像
  輪扭矩      兩輪「合計」，往前推為正；送出時左右各一半
"""
import math
from dataclasses import dataclass
from typing import Optional

import numpy as np

from leg_model import DELTA_LOCK, H_LOCK, MP, PostureIK, body_state_from_joints
from wbr_mpc import RobotParams

# leg_model 的點質量只算出對重心轉動慣量 0.027 kg m²，但平衡 MPC 用實車 log 辨識出的模型
# (wbr_mpc 的 A、B，鎖定姿勢) 反推回去約 0.24 kg m²。起立扭矩律用 log 反推的值，差額加在這裡。
BODY_INERTIA_EXTRA = 0.217

# 趴地姿勢 (左腿馬達角；右腿鏡像)：機身平放、輪子剛好碰地 (2026-11-30 實車)
FOLDED_DEG = (-87.8, 193.227)


@dataclass
class StandUpConfig:
    # ---- 腿 ----
    h_push: float = 0.05          # 推離點：髖到輪軸的垂直距離 (m)，在這之上重心可以對準輪軸
    t_push: float = 0.40          # 趴姿 -> 推離點 (s)
    h_end: float = H_LOCK         # 最後高度 (鎖定姿勢 0.200)
    t_rise: float = 0.60          # 推離點 -> 鎖定高度 (s)
    # ---- 輪子 (PopUpTorque) ----
    kp: float = 60.0              # 目標角加速度 = -kp·theta - kd·omega  (1/s², 1/s)
    kd: float = 12.0
    kv: float = 0.40              # 速度回授：目標角 theta_ref = -kv·v (rad per m/s)，讓輪子邊起身邊煞車
    theta_ref_max_deg: float = 12.0
    wheel_torque_max: float = 10.0   # 兩輪合計上限 (Nm)；太大會在機身離地瞬間讓輪子空轉打滑
    engage_deg: float = 180.0     # |theta_pend| 小於此值才開始用輪子；180 = 一開始就用
                                  # (趴姿時重心在輪軸後下方，輪子往後扭的反作用力矩能防止機身往後翻)
    # ---- 交棒 / 中止 ----
    handoff_deg: float = 12.0     # |theta_pend| 小於此值 ...
    handoff_dps: float = 90.0     # ... 且 |omega| 小於此值 ...
    handoff_v: float = 0.4        # ... 且 |v| 小於此值 (m/s) -> 交給平衡 MPC (太快就交棒，MPC 會為了煞車大幅前傾)
    handoff_min_s: float = 0.0    # 開始後至少多久才允許交棒
    timeout_s: float = 2.5        # 開始後這麼久還沒交棒 -> 中止
    abort_margin_deg: float = 15.0   # 輪子介入後 |theta_pend| 比起始值再大這麼多 -> 中止 (越倒越多)


def min_jerk(s):
    """0..1 -> (位置比例, 對 s 的導數)"""
    s = min(max(s, 0.0), 1.0)
    return 10 * s**3 - 15 * s**4 + 6 * s**5, 30 * s**2 - 60 * s**3 + 30 * s**4


def mirror(q_left):
    """左腿 (髖, 膝) -> 四個馬達角 (左髖, 左膝, 右髖, 右膝)"""
    return np.array([q_left[0], q_left[1], -q_left[0], -q_left[1]], float)


# ======================================================================= 腿的軌跡
class StandUpTrajectory:
    """時間 -> 四個關節的 (角度, 角速度)。PUSH 段在關節空間內插，RISE 段沿 PostureIK 的 h 路徑。"""

    def __init__(self, q_start_deg, cfg: StandUpConfig):
        self.cfg = cfg
        self.q_start = np.array(q_start_deg, float)
        # RISE 路徑表：從鎖定高度往下解 (PostureIK 由上一個解熱啟動，往下解最穩)
        ik = PostureIK()
        self.h_table = np.linspace(cfg.h_end, cfg.h_push, 61)
        self.q_table = np.array([mirror(ik.solve(h, 0.0)["qL_deg"]) for h in self.h_table])
        self.h_table, self.q_table = self.h_table[::-1], self.q_table[::-1]      # 改成 h 遞增
        self.q_push = self.q_table[0]
        self.q_end = self.q_table[-1]
        self.duration = cfg.t_push + cfg.t_rise

    def _q_of_h(self, h):
        q = np.array([np.interp(h, self.h_table, self.q_table[:, i]) for i in range(4)])
        dq_dh = np.array([np.interp(h, self.h_table, np.gradient(self.q_table[:, i], self.h_table))
                          for i in range(4)])
        return q, dq_dh

    def sample(self, t):
        """回傳 (q_deg[4], qd_dps[4], 段名)"""
        c = self.cfg
        if t < c.t_push:
            s, ds = min_jerk(t / c.t_push)
            dq = self.q_push - self.q_start
            return self.q_start + dq * s, dq * ds / c.t_push, "PUSH"
        if t < self.duration:
            s, ds = min_jerk((t - c.t_push) / c.t_rise)
            h = c.h_push + (c.h_end - c.h_push) * s
            h_dot = (c.h_end - c.h_push) * ds / c.t_rise
            q, dq_dh = self._q_of_h(h)
            return q, dq_dh * h_dot, "RISE"
        return self.q_end.copy(), np.zeros(4), "HOLD"


# ======================================================================= 輪子
class PopUpTorque:
    """
    大角度用的非線性輪扭矩律 (平衡 MPC 是線性模型且限制 theta 約 20°，彈起時不能用)。

    平面輪式倒單擺 (輪子以上視為一個剛體，質量 m、對輪軸轉動慣量 I_a、擺長 l)：
      Ma·x_dd + m·l·cosθ·θ_dd - m·l·sinθ·ω²      = τ / r
      m·l·cosθ·x_dd + I_a·θ_dd - m·g·l·sinθ       = -τ          (τ：輪扭矩，反作用在機身上)
    先決定想要的角加速度 θ_dd = -kp·(θ - θ_ref) - kd·ω (θ_ref = -kv·v，順便把輪速煞住)，再解出需要的 τ：
      τ = [m·g·l·sinθ - (I_a - (m·l·cosθ)²/Ma)·θ_dd - m²·l²·sinθ·cosθ·ω²/Ma] / (1 + m·l·cosθ/(r·Ma))
    重心往前倒 (θ > 0) 時 τ > 0：輪子往重心那一邊衝，同時反作用力矩把機身轉回直立。
    """

    def __init__(self, cfg: StandUpConfig, params: Optional[RobotParams] = None):
        p = params or RobotParams()
        self.cfg, self.r, self.g = cfg, p.r, p.g
        self.m = MP.m_total
        self.Ma = p.m_w + p.I_w / p.r**2 + self.m

    def __call__(self, theta, omega, v, l, I_axle):
        c = self.cfg
        m, Ma, r = self.m, self.Ma, self.r
        s, co = math.sin(theta), math.cos(theta)
        lim = math.radians(c.theta_ref_max_deg)
        theta_ref = min(max(-c.kv * v, -lim), lim)       # 往後衝 (v<0) -> 稍微前傾讓輪子往前加速煞車
        th_dd = -c.kp * (theta - theta_ref) - c.kd * omega
        num = (m * self.g * l * s - (I_axle - (m * l * co) ** 2 / Ma) * th_dd
               - m * m * l * l * s * co * omega**2 / Ma)
        tau = num / (1.0 + m * l * co / (r * Ma))
        return float(np.clip(tau, -c.wheel_torque_max, c.wheel_torque_max))


# ======================================================================= 狀態機
@dataclass
class StandUpOutput:
    q_deg: np.ndarray              # 四個關節目標角
    qd_dps: np.ndarray             # 四個關節目標角速度
    wheel_torque: Optional[float]  # 兩輪合計扭矩；None = 交給平衡 MPC
    state: str                     # PUSH / RISE / HOLD / ABORT
    wheel_mode: str                # off / popup / mpc


class StandUpSequence:
    """
    用法 (每個控制週期)：
      seq = StandUpSequence(q_meas_deg, t_now)
      out = seq.step(t_now, theta_pend, omega_pend, v, joints_deg)
      -> 送 out.q_deg / out.qd_dps 給關節；out.wheel_torque 不是 None 就直接送輪子，否則跑平衡 MPC
      seq.done  腿到位且已交棒       seq.aborted  已中止 (輪子 0、腿停住)
    """

    def __init__(self, q_start_deg, t_start, cfg: Optional[StandUpConfig] = None):
        self.cfg = cfg or StandUpConfig()
        self.traj = StandUpTrajectory(q_start_deg, self.cfg)
        self.popup = PopUpTorque(self.cfg)
        self.t0 = t_start
        self.wheel_mode = "off"
        self.aborted = False
        self.abort_reason = ""
        self.q_hold = None
        self.theta_abort = None        # 第一次 step() 時依起始角決定

    @property
    def done(self):
        return self.wheel_mode == "mpc" and not self.aborted and self._t >= self.traj.duration

    def step(self, t, theta, omega, v, joints_deg):
        c = self.cfg
        self._t = t - self.t0
        if self.aborted:
            return StandUpOutput(self.q_hold, np.zeros(4), 0.0, "ABORT", "off")

        q, qd, seg = self.traj.sample(self._t)
        if self.theta_abort is None:
            self.theta_abort = abs(theta) + math.radians(c.abort_margin_deg)

        # ---- 輪子模式切換
        if self.wheel_mode == "off" and abs(theta) < math.radians(c.engage_deg):
            self.wheel_mode = "popup"
        if (self.wheel_mode == "popup" and self._t >= c.handoff_min_s
                and abs(theta) < math.radians(c.handoff_deg) and abs(omega) < math.radians(c.handoff_dps)
                and abs(v) < c.handoff_v):
            self.wheel_mode = "mpc"

        # ---- 中止條件
        if self.wheel_mode != "mpc" and self._t > c.timeout_s:
            return self._abort(joints_deg, f"{c.timeout_s:.1f} s 內沒有站穩")
        if self.wheel_mode != "off" and abs(theta) > self.theta_abort:
            return self._abort(joints_deg, f"倒單擺角 {math.degrees(theta):+.0f}° 越倒越多")

        # ---- 輪扭矩
        if self.wheel_mode == "popup":
            body = body_state_from_joints(joints_deg)
            tau = self.popup(theta, omega, v, body["l"], body["I_axle"] + BODY_INERTIA_EXTRA)
        elif self.wheel_mode == "off":
            tau = 0.0
        else:
            tau = None
        return StandUpOutput(q, qd, tau, seg, self.wheel_mode)

    def _abort(self, joints_deg, reason):
        self.aborted = True
        self.abort_reason = reason
        self.q_hold = np.array(joints_deg, float)
        return StandUpOutput(self.q_hold, np.zeros(4), 0.0, "ABORT", "off")
