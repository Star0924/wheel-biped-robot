"""
balance_bank.py — 下層平衡 + yaw MPC 的「腿長格點」版本

wbr_mpc.BalanceMPC 在 l 改變時會整個重建 (CVXPY 重新編譯，數百 ms)，腿一動就卡住控制迴圈。
這裡啟動時對每個 l 格點各建一個 BalanceMPC，執行時只「切換」：
  - 格點一定包含 L_MODEL_NOMINAL (0.17)，鎖定姿勢下行為與原本單一 MPC 完全相同
  - 有遲滯，避免在兩格之間來回跳
  - 切換時把指令歷史 (u_prev / u_hist) 交給新的 MPC，延遲補償與 du 限制不會斷

姿態 -> 平衡模型的 l：
  l_model = L_MODEL_NOMINAL * l_fk / L_LOCK
  l_fk 是 leg_model 用實際質量算出的擺長 (鎖定姿勢 0.161 m)。原本的 MPC 是用 0.17 + 實測增益整定的，
  用「比例」換算可以讓鎖定姿勢下模型不變，只反映姿態造成的相對變化。

依擺長修正模型 (2026-11-20 加入)：
  原本的模型 (m_b 7.6 kg、I_b 0.308) 在鎖定姿勢用實測增益校正過，但擺長變短時，
  實車 (輪子以上 6.42 kg、對重心的轉動慣量約 0.027) 的反應比模型「快很多」：
    l_fk 0.120 (最低)：扭矩 -> 角加速度、重力不穩定項都比模型大 34%
    l_fk 0.183 (最高)：小 12%
  模型低估實車 -> MPC 出力過猛 -> 延遲裕度變小，實車低姿態時出現 6~7 Hz 的晃動。
  修正方式：每個格點的 A[1,2]、A[3,2]、B[3,:] (都和 1/det 成正比) 乘上 pendulum_correction(l)，
  鎖定姿勢的係數 = 1，所以原本調好的行為不變。
"""
import dataclasses
import time
from collections import deque

import numpy as np

from leg_model import L_LOCK, LOCK, MP
from wbr_mpc import BalanceMPC, RobotParams, continuous_model, discretize

L_MODEL_NOMINAL = 0.170
CORRECT_MODEL_BY_LENGTH = True     # False = 舊行為 (所有格點都只換 l)


def l_model_from_fk(l_fk):
    return L_MODEL_NOMINAL * l_fk / L_LOCK


def pendulum_correction(l_model, params: RobotParams):
    """
    實車 / 模型 的倒單擺增益比，以鎖定姿勢為 1。
    實車用 leg_model 的質量：輪子以上總質量、對合成重心的轉動慣量 (鎖定姿勢的值)。
    """
    I_com = LOCK["I_axle"] - MP.m_total * LOCK["l"] ** 2
    real = dataclasses.replace(params, m_b=MP.m_total, I_b=I_com)

    def gain(p, l):                         # 扭矩 -> 角加速度 (不含實測增益)
        A, B = continuous_model(dataclasses.replace(p, pitch_input_gain=1.0), l)
        return B[3, 0]

    def ratio(l_mod):
        l_fk = l_mod * L_LOCK / L_MODEL_NOMINAL
        return gain(real, l_fk) / gain(params, l_mod)

    return ratio(l_model) / ratio(L_MODEL_NOMINAL)


class CorrectedBalanceMPC(BalanceMPC):
    """BalanceMPC + 依擺長修正倒單擺的反應快慢 (k = pendulum_correction)"""

    def __init__(self, params, N, Ts, l_nominal, k=1.0):
        self.k = k                          # 要在 super().__init__ 之前設好 (它會建模型)
        super().__init__(params, N=N, Ts=Ts, l_nominal=l_nominal)

    def _update_model(self, l):
        A_c, B_c = continuous_model(self.p, l)
        A_c[1, 2] *= self.k                 # 重力 -> 輪子加速度
        A_c[3, 2] *= self.k                 # 重力 -> 倒單擺角加速度 (不穩定項)
        B_c[3, :] *= self.k                 # 扭矩 -> 倒單擺角加速度
        self.A_c, self.B_c = A_c, B_c
        self.A_d, self.B_d = discretize(A_c, B_c, self.Ts)
        self._l_current = l
        self._delay_cache.clear()


class BalanceMPCBank:
    def __init__(self, params: RobotParams, N=8, Ts=0.01, l_min=0.12, l_max=0.20, step=0.01,
                 hyst=0.003, verbose=True):
        self.N, self.Ts, self.step, self.hyst = N, Ts, step, hyst
        k_lo = int(np.floor((L_MODEL_NOMINAL - l_min) / step + 1e-9))
        k_hi = int(np.floor((l_max - L_MODEL_NOMINAL) / step + 1e-9))
        self.grid = np.round(L_MODEL_NOMINAL + step * np.arange(-k_lo, k_hi + 1), 4)
        t0 = time.perf_counter()
        self.mpcs = {}
        self.correction = {}
        for l in map(float, self.grid):
            k = pendulum_correction(l, params) if CORRECT_MODEL_BY_LENGTH else 1.0
            self.correction[l] = k
            m = CorrectedBalanceMPC(params, N=N, Ts=Ts, l_nominal=l, k=k)
            m.solve(np.zeros(6), l, np.zeros((6, N)))     # 暖機 (第一次求解含 CVXPY 編譯)
            m.set_applied_u(0.0, 0.0)
            self.mpcs[l] = m
        if verbose:
            print(f"[BalanceBank] {len(self.grid)} 個 BalanceMPC (l = {self.grid[0]:.2f} ~ {self.grid[-1]:.2f} m)，"
                  f"建置 {time.perf_counter() - t0:.1f} s")
            print("[BalanceBank] 依擺長修正係數 " + "  ".join(f"{l:.2f}:{k:.2f}" for l, k in self.correction.items()))
        self.l_active = float(self._nearest(L_MODEL_NOMINAL))
        self.switch_count = 0
        self.nx, self.nu = 6, 2

    @property
    def active(self) -> BalanceMPC:
        return self.mpcs[self.l_active]

    @property
    def rebuild_count(self):
        return sum(m.rebuild_count for m in self.mpcs.values())

    def _nearest(self, l):
        return self.grid[int(np.argmin(np.abs(self.grid - l)))]

    def _select(self, l):
        if abs(l - self.l_active) <= 0.5 * self.step + self.hyst:
            return False
        new = float(self._nearest(l))
        if new == self.l_active:
            return False
        old = self.active
        self.l_active = new
        m = self.active
        m.u_prev = old.u_prev.copy()
        m.u_hist = deque([u.copy() for u in old.u_hist], maxlen=old.u_hist.maxlen)
        m._needs_cold_start = True
        self.switch_count += 1
        return True

    def set_applied_u(self, u_l, u_r):
        if u_l == 0.0 and u_r == 0.0:
            for m in self.mpcs.values():
                m.set_applied_u(0.0, 0.0)
        else:
            self.active.set_applied_u(u_l, u_r)

    def solve(self, x0, l_model, X_ref, delay_s=0.0):
        switched = self._select(float(l_model))
        u0, debug, timing = self.active.solve(x0, self.l_active, X_ref, delay_s=delay_s)
        timing["l_bin"] = self.l_active
        timing["switched"] = switched
        return u0, debug, timing
