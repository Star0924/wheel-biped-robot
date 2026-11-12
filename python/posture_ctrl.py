"""
posture_ctrl.py — 上層姿態控制器：把 PostureMPC、IK、過彎傾斜、地面坡度估計包在一起

每 POSTURE_TS (預設 20 ms) 呼叫一次 update()，回傳四個關節馬達角 (deg) 與給平衡 MPC 用的 l / delta。

與下層平衡 / yaw MPC 的配合：
  上 -> 下：l_fk (姿態改變擺長，平衡 MPC 切換對應格點)、delta (重心偏角，修正 theta)
  下 -> 上：平衡 MPC 預測的 v、psi_dot 軌跡 -> 過彎傾斜 phi_lean = -atan(v * psi_dot / g)
            (左轉 psi_dot > 0 時往左傾，左腿縮短)
  保護   ：機身 pitch 超過 HOLD_PITCH_DEG 時凍結姿態 (參考值改成目前狀態)，先讓平衡救回來

狀態回授：關節是位置伺服且限速，這裡把「上一拍 MPC 規劃出的下一狀態」當成目前姿態 (reference governor)，
不需要讀關節編碼器。roll 由 IMU 量測，只用來估地面坡度 (慢速)，讓機身在斜坡上仍保持水平。
"""
import math

import numpy as np

from leg_model import DELTA_LOCK, H_LOCK, L_LOCK, LOCK_DEG, PostureIK
from posture_mpc import PHI_MAX, PostureMPC

G = 9.81
LEAN_MAX = math.radians(6.0)
HOLD_PITCH_DEG = 10.0
SLOPE_TAU_S = 1.5              # 地面坡度估計時間常數
SLOPE_MAX = math.radians(6.0)
SLOPE_FREEZE_ACC = 0.3         # |v*psi_dot| 超過此值 (m/s^2) 時停止估坡度 (加速度計含向心加速度)
SERVO_TAU_S = 0.05             # 關節伺服追蹤延遲 (估坡度時把指令延遲對齊)


class PostureController:
    def __init__(self, Ts=0.02, N=15):
        self.Ts, self.N = Ts, N
        self.mpc = PostureMPC(N=N, Ts=Ts)
        self.ik = PostureIK()
        self.auto_lean = True
        self.reset()

    def reset(self):
        """回到鎖定姿勢 (與 Teensy 'l' 自鎖同步)"""
        self.z = np.array([H_LOCK, 0.0, 0.0, 0.0])
        self.h_cmd = H_LOCK
        self.roll_cmd = 0.0
        self.phi_ground = 0.0
        self.phi_kin_lag = 0.0
        self.q_cmd = {"L": LOCK_DEG["L"], "R": LOCK_DEG["R"]}
        self.l_fk, self.delta = L_LOCK, DELTA_LOCK
        self.lean = 0.0
        self.held = False
        self.ok = True

    # ------------------------------------------------------------ 使用者指令
    def nudge_height(self, dh):
        self.h_cmd = float(np.clip(self.h_cmd + dh, 0.13, 0.235))

    def nudge_roll(self, dphi):
        self.roll_cmd = float(np.clip(self.roll_cmd + dphi, -PHI_MAX, PHI_MAX))

    # ------------------------------------------------------------ 過彎傾斜 (由平衡 MPC 預測)
    def _lean_traj(self, bal_X, bal_Ts, v_now, psid_now, v_ref, psid_ref):
        t = self.Ts * np.arange(1, self.N + 1)
        if bal_X is not None:
            tb = bal_Ts * np.arange(bal_X.shape[1])
            v = np.interp(t, tb, bal_X[1])
            pd = np.interp(t, tb, bal_X[5])
            v_end, pd_end, t_end = bal_X[1, -1], bal_X[5, -1], tb[-1]
        else:
            v, pd = np.full_like(t, v_now), np.full_like(t, psid_now)
            v_end, pd_end, t_end = v_now, psid_now, 0.0
        # 平衡 MPC 預測視窗之外：從最後預測值以 0.2 s 時間常數趨近指令值
        beyond = t > t_end
        k = np.exp(-(t[beyond] - t_end) / 0.2)
        v[beyond] = v_ref + (v_end - v_ref) * k
        pd[beyond] = psid_ref + (pd_end - psid_ref) * k
        return np.clip(-np.arctan(v * pd / G), -LEAN_MAX, LEAN_MAX)

    # ------------------------------------------------------------ 主更新
    def update(self, theta_rad, roll_meas_rad=None, bal_X=None, bal_Ts=0.01,
               v_now=0.0, psid_now=0.0, v_ref=0.0, psid_ref=0.0):
        # 地面坡度：IMU roll = 坡度 + 腿長差造成的 roll
        a_c = abs(v_now * psid_now)
        self.phi_kin_lag += (self.Ts / (SERVO_TAU_S + self.Ts)) * (self.z[2] - self.phi_kin_lag)
        if roll_meas_rad is not None and a_c < SLOPE_FREEZE_ACC:
            est = roll_meas_rad - self.phi_kin_lag
            self.phi_ground += (self.Ts / SLOPE_TAU_S) * (est - self.phi_ground)
            self.phi_ground = float(np.clip(self.phi_ground, -SLOPE_MAX, SLOPE_MAX))

        lean = self._lean_traj(bal_X, bal_Ts, v_now, psid_now, v_ref, psid_ref) if self.auto_lean \
            else np.zeros(self.N)
        self.lean = float(lean[0])
        phi_ref = self.roll_cmd + lean - self.phi_ground        # 腿長差要做出的 roll
        h_ref = np.full(self.N, self.h_cmd)

        self.held = abs(math.degrees(theta_rad)) > HOLD_PITCH_DEG
        if self.held:                                             # 平衡優先：姿態停在原地
            h_ref[:] = self.z[0]
            phi_ref = np.full(self.N, self.z[2])

        Z, W, ok = self.mpc.solve(self.z, h_ref, phi_ref)
        self.ok = ok
        if ok:
            self.z = Z[:, 1].copy()
        else:                                                     # 求解失敗：停住 (速度歸零)
            self.z[1] = self.z[3] = 0.0

        r = self.ik.solve(self.z[0], self.z[2])
        self.q_cmd = {"L": r["qL_deg"], "R": r["qR_deg"]}
        self.l_fk, self.delta = r["state"]["l"], r["state"]["delta"]
        return {"qL": r["qL_deg"], "qR": r["qR_deg"], "l_fk": self.l_fk, "delta": self.delta,
                "h": self.z[0], "phi": self.z[2], "lean": self.lean, "phi_ground": self.phi_ground,
                "held": self.held, "ok": ok, "clipped": r["clipped"], "mpc_ms": self.mpc.last_ms}
