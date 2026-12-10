"""
jump.py — 原地跳躍 (PC 端狀態機，Bridge 與 sim_jump 共用)

流程 (JumpSequence 的狀態)
  CROUCH   腿沿著「重心在輪軸正上方」的路徑 (PostureIK，delta = DELTA_LOCK) 慢慢蹲到 h_crouch，輪子照常跑平衡 MPC
  SETTLE   蹲著停一下，讓平衡 MPC 把擺動收掉 (蹬地前倒單擺角要夠小，否則會斜著跳)
  THRUST   腿沿同一條路徑全速伸到 h_top (約 0.11 s)。重心一直在輪軸正上方 = 地面反作用力垂直向上。
           輪子繼續跑平衡 MPC，直到真的離地 (2026-11-30 實車：腿只跟到約 430°/s，沒有離地，
           原本這段輪扭矩 0，0.3 s 沒人管平衡就往前倒了)。
           蹬地軌跡結束後還沒偵測到離地 -> 判定「沒跳起來」，不收腿，直接進 LAND 站回去。
  FLIGHT   腿受力掉到接近 0 (輪子離地) -> 立刻收腿到 h_fly，把輪子往上拉 (離地高度主要靠這一下)。輪扭矩 0。
  LAND     腿受力回升 (輪子著地) -> 平衡 MPC 接手 (像起立交棒一樣，從當下輪速斜坡降到 0)，
           腿從 h_fly 慢慢升回 h_end。著地的衝擊由關節速度迴路的柔順吸收。
  DONE     腿回到 h_end。
  ABORT    倒單擺角太大：輪扭矩 0，腿停在目前位置 (Bridge 會關輪子)。

時間都是「蹬地前」準備好的固定軌跡，不在 PC 上解 QP。著地 / 離地用 leg_model.legs_ground_force (關節電流估的腿受力) 判斷。

48 V、MG10015E-i10 的估計 (sim_jump.py，多體模擬 + 關節扭矩-轉速曲線)：
  輪子最高離地約 2 cm、騰空約 0.15 s。關節轉速 (無載 1110°/s) 是瓶頸，伸腿末段機身速度只有約 1.5 m/s，
  再帶起 3.2 kg 的輪子後整台只剩約 1 m/s 的一半能量能用。
"""
import math
from dataclasses import dataclass
from typing import Optional

import numpy as np

from leg_model import H_LOCK, PostureIK, body_state_from_joints
from standup import min_jerk, mirror


@dataclass
class JumpConfig:
    # ---- 腿 (h = 髖到輪軸的垂直距離，m) ----
    h_crouch: float = 0.10        # 蹲低的高度 (再低平衡 MPC 的模型格點沒有涵蓋，0.08 也只多 0.1 cm)
    t_crouch: float = 0.80        # 蹲下所需時間 (s)
    t_settle: float = 0.40        # 蹲著停多久 (s)
    h_top: float = 0.24           # 蹬地終點 (膝 43.7°，再直下去槓桿太差)
    t_thrust: float = 0.11        # 蹬地軌跡時間 (s)；實際關節會落後，靠速度上限自然飽和
    thrust_power: float = 2.0     # 蹬地軌跡 h(t) = h_crouch + Δh·(t/T)^p；2 = 等加速度
    h_fly: float = 0.14           # 騰空時收腿到的高度：把輪子往上拉
    t_retract: float = 0.06       # 收腿時間 (s)
    h_end: float = H_LOCK         # 著地後升回的高度 (鎖定姿勢 0.200)
    t_recover: float = 0.80       # 著地後升回所需時間 (s)
    # ---- 離地 / 著地判斷 (兩腿受力合計，N；站著約 55、掛空約 -20) ----
    fz_takeoff: float = 10.0      # 蹬地中合計受力低於此值 -> 離地
    fz_touchdown: float = 30.0    # 騰空中合計受力高於此值 -> 著地
    min_flight_s: float = 0.12    # 騰空至少這麼久才接受著地訊號：收腿 (t_retract) 加上停下來的時間。
                                  # 腿受力是靜力估計，收腿加減速時腿的慣性力會讓它在空中跳到 ±1000 N，
                                  # 所以實際上著地時間主要由這個值決定 (模擬騰空約 0.15 s)
    land_soft_s: float = 0.05     # 著地後這段時間內輪扭矩先限制在 land_soft_torque：萬一其實還在空中，
    land_soft_torque: float = 3.0 # 輪子不會被平衡 MPC 猛轉 (兩輪合計，Nm)
    touchdown_ticks: int = 2      # 受力連續幾拍高於 fz_touchdown 才算著地
    max_thrust_extra_s: float = 0.05   # 蹬地軌跡結束後這麼久還沒偵測到離地 -> 沒跳起來，直接站回去
    max_flight_s: float = 0.35    # 騰空超過這麼久還沒偵測到著地 -> 當作已著地
    land_lost_ticks: int = 10     # 著地 land_lost_after_s 之後，受力合計連續這麼多拍低於 fz_takeoff -> 輪子其實沒著地，中止
    land_lost_after_s: float = 0.20   # (著地瞬間的彈跳也會讓估計值短暫變負)
    # ---- 開始條件 / 中止 ----
    start_max_deg: float = 5.0    # 開始時 |倒單擺角| 上限
    start_max_v: float = 0.10     # 開始時 |輪速| 上限 (m/s)
    jump_max_deg: float = 4.0     # 蹬地前一刻 |倒單擺角| 上限 (超過就不跳，直接站回去)
    abort_deg: float = 25.0       # |倒單擺角| 超過就中止


@dataclass
class JumpOutput:
    q_deg: np.ndarray              # 四個關節目標角
    qd_dps: np.ndarray             # 四個關節目標角速度
    wheel: str                     # "mpc" = 跑平衡 MPC，"zero" = 輪扭矩 0
    state: str                     # CROUCH / SETTLE / THRUST / FLIGHT / LAND / DONE / ABORT
    handoff: bool = False          # 這一拍剛從輪扭矩 0 交回平衡 MPC (Bridge 要重設 MPC 的扭矩歷史與速度參考)
    wheel_limit: Optional[float] = None   # 兩輪合計扭矩上限 (None = 不額外限制)


class HeightPath:
    """h -> 四個關節角：沿 PostureIK 的路徑 (重心偏角 = DELTA_LOCK，roll 0)，預先算好表"""

    def __init__(self, h_min=0.09, h_max=0.245, n=121):
        ik = PostureIK()
        hs = np.linspace(H_LOCK, h_min, n // 2)                 # 從鎖定高度往兩邊解 (熱啟動最穩)
        q_down = [mirror(ik.solve(h, 0.0)["qL_deg"]) for h in hs]
        ik = PostureIK()
        hs_up = np.linspace(H_LOCK, h_max, n // 2)[1:]
        q_up = [mirror(ik.solve(h, 0.0)["qL_deg"]) for h in hs_up]
        self.h = np.concatenate([hs[::-1], hs_up])
        self.q = np.array(q_down[::-1] + q_up)
        self.dq_dh = np.gradient(self.q, self.h, axis=0)

    def __call__(self, h, h_dot=0.0):
        """回傳 (q_deg[4], qd_dps[4])"""
        q = np.array([np.interp(h, self.h, self.q[:, i]) for i in range(4)])
        dq = np.array([np.interp(h, self.h, self.dq_dh[:, i]) for i in range(4)])
        return q, dq * h_dot


class JumpSequence:
    """
    用法 (每個控制週期)：
      seq = JumpSequence(joints_deg, t_now)
      out = seq.step(t_now, theta_pend, fz_total, joints_deg)
      -> 送 out.q_deg / out.qd_dps 給關節；out.wheel == "mpc" 就跑平衡 MPC，否則輪扭矩 0
      seq.done 完成   seq.aborted 已中止 (seq.abort_reason)
    """
    PATH = None                    # HeightPath 只建一次 (IK 表約 0.1 s)

    def __init__(self, joints_deg, t_start, cfg: Optional[JumpConfig] = None):
        self.cfg = cfg or JumpConfig()
        if JumpSequence.PATH is None:
            JumpSequence.PATH = HeightPath()
        self.path = JumpSequence.PATH
        self.h0 = body_state_from_joints(joints_deg)["h"]
        self.state = "CROUCH"
        self.t_state = t_start         # 進入目前狀態的時間
        self.h_from = self.h0          # 目前這段軌跡的起點高度
        self.wheel = "mpc"
        self.aborted = False
        self.abort_reason = ""
        self.q_hold = None
        self.flight_time = None        # 實際騰空時間 (記錄用)
        self.no_liftoff = False        # 蹬地結束還沒離地 (腿太慢 / 推力不夠)
        self.low_fz_ticks = 0
        self.touch_ticks = 0
        self.h_cmd = self.h0           # 上一拍送出的高度

    @property
    def done(self):
        return self.state == "DONE"

    def _go(self, state, t, h_from):
        self.state, self.t_state, self.h_from = state, t, h_from

    def _ramp(self, t, h_to, duration):
        """從 h_from 以 min-jerk 移到 h_to -> (h, h_dot, 是否結束)"""
        s, ds = min_jerk((t - self.t_state) / duration)
        dh = h_to - self.h_from
        return self.h_from + dh * s, dh * ds / duration, t - self.t_state >= duration

    def step(self, t, theta, fz_total, joints_deg):
        c = self.cfg
        if self.aborted:
            return JumpOutput(self.q_hold, np.zeros(4), "zero", "ABORT")
        handoff = False
        dt = t - self.t_state

        if abs(theta) > math.radians(c.abort_deg) and self.state not in ("THRUST", "FLIGHT"):
            return self._abort(joints_deg, f"倒單擺角 {math.degrees(theta):+.0f}° 太大")

        if self.state == "CROUCH":
            h, hd, end = self._ramp(t, c.h_crouch, c.t_crouch)
            if end:
                self._go("SETTLE", t, c.h_crouch)
        elif self.state == "SETTLE":
            h, hd = c.h_crouch, 0.0
            if dt >= c.t_settle:
                if abs(theta) > math.radians(c.jump_max_deg):
                    print(f"[jump] 蹬地前倒單擺角 {math.degrees(theta):+.1f}° 太大，取消跳躍，站回去")
                    self._go("LAND", t, c.h_crouch)          # 直接升回 (輪子本來就是 MPC)
                else:
                    self._go("THRUST", t, c.h_crouch)
        elif self.state == "THRUST":
            s = min(dt / c.t_thrust, 1.0)
            dh = c.h_top - c.h_crouch
            h = c.h_crouch + dh * s ** c.thrust_power
            hd = c.thrust_power * dh * s ** (c.thrust_power - 1) / c.t_thrust if dt < c.t_thrust else 0.0
            if fz_total < c.fz_takeoff and dt > 0.03:                  # 離地：輪扭矩 0，收腿
                self._go("FLIGHT", t, body_state_from_joints(joints_deg)["h"])
                self.wheel = "zero"
            elif dt > c.t_thrust + c.max_thrust_extra_s:                 # 沒跳起來：從目前的腿高站回去
                self.no_liftoff = True
                self._go("LAND", t, body_state_from_joints(joints_deg)["h"])
        elif self.state == "FLIGHT":
            h, hd, _ = self._ramp(t, c.h_fly, c.t_retract)
            self.touch_ticks = self.touch_ticks + 1 if fz_total > c.fz_touchdown else 0
            if (self.touch_ticks >= c.touchdown_ticks and dt > c.min_flight_s) or dt > c.max_flight_s:
                self.flight_time = dt
                self._go("LAND", t, self.h_cmd)            # 從收腿的指令高度慢慢升回 (不從量測值，免得腿突然彈)
                self.wheel, handoff = "mpc", True
        elif self.state == "LAND":
            low = fz_total < c.fz_takeoff and dt > c.land_lost_after_s
            self.low_fz_ticks = self.low_fz_ticks + 1 if low else 0
            if self.low_fz_ticks >= c.land_lost_ticks:
                return self._abort(joints_deg, "著地後腿受力一直很低，輪子沒有著地")
            h, hd, end = self._ramp(t, c.h_end, c.t_recover)
            if end:
                self._go("DONE", t, c.h_end)
        else:                                                  # DONE
            h, hd = c.h_end, 0.0

        self.h_cmd = h
        q, qd = self.path(h, hd)
        soft = self.state == "LAND" and self.flight_time is not None and t - self.t_state < c.land_soft_s
        return JumpOutput(q, qd, self.wheel, self.state, handoff, c.land_soft_torque if soft else None)

    def _abort(self, joints_deg, reason):
        self.aborted = True
        self.abort_reason = reason
        self.q_hold = np.array(joints_deg, float)
        return JumpOutput(self.q_hold, np.zeros(4), "zero", "ABORT")
