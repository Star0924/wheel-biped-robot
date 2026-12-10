"""
posture_mpc.py — 上層姿態 MPC：機身高度 h 與 roll

狀態 z = [h, h_dot, phi, phi_dot]
  h    兩腿「輪軸在髖下方的垂直距離」平均 (m)
  phi  腿長差造成的機身 roll (rad，左側高為正) ：tan(phi) = (hL - hR) / TRACK
輸入 w = [h_ddot, phi_ddot]   (腿的位置伺服速度夠快，視為加速度輸入的雙積分器)

限制 (MPC 的價值主要在這裡：高度與 roll 共用同一段腿長行程)：
  每腿長度   hL = h + (TRACK/2) phi,  hR = h - (TRACK/2) phi   在 [HLEG_MIN, HLEG_MAX]
  每腿速度   |h_dot ± (TRACK/2) phi_dot| <= V_LEG_MAX
  每腿加速度 |h_ddot ± (TRACK/2) phi_ddot| <= A_LEG_MAX
  (tan(phi) ≈ phi，6° 時誤差 0.4%；送給 IK 時用精確式)

參考軌跡 (每拍由 PostureController 給)：
  h_ref[k]   使用者指令
  phi_ref[k] = 使用者 roll 指令 + 過彎傾斜 (由平衡/yaw MPC 的預測 v、psi_dot 算) - 地面坡度估計

求解：直接用 OSQP (矩陣只建一次，每拍只更新線性項與初始條件)。
  CVXPY 版本同一個 QP 要 3.5 ms (OSQP 本身 0.14 ms，其餘是 CVXPY 開銷)，
  跟平衡 MPC 擠在同一個 10 ms 迴圈裡太貴，所以這層直接寫矩陣。
"""
import time

import numpy as np
import osqp
import scipy.sparse as sp
from scipy.linalg import solve_discrete_are

from leg_model import TRACK

# ---------------------------------------------------------------- 調參區
HLEG_MIN = 0.130          # m  單腿最短 (膝彎約 115°)  TODO 依實車機構干涉調整
HLEG_MAX = 0.235          # m  單腿最長 (避開打直奇異點)
V_LEG_MAX = 0.12          # m/s 單腿伸縮速度 (關節伺服跟得上的範圍)
A_LEG_MAX = 1.0           # m/s^2
PHI_MAX = np.radians(8.0)

#             [h,     h_dot, phi,   phi_dot]
Q_DIAG = [3000.0, 40.0, 400.0, 8.0]
R_DIAG = [1.0, 0.5]       # [h_ddot, phi_ddot]

OSQP_EPS = 1e-4


class PostureMPC:
    def __init__(self, N=15, Ts=0.02):
        self.N, self.Ts, self.nx, self.nu = N, Ts, 4, 2
        a = 0.5 * TRACK
        nx, nu = 4, 2

        Ad1 = np.array([[1.0, Ts], [0.0, 1.0]])
        Bd1 = np.array([[0.5 * Ts * Ts], [Ts]])
        A = np.zeros((4, 4)); A[:2, :2] = Ad1; A[2:, 2:] = Ad1
        B = np.zeros((4, 2)); B[:2, 0:1] = Bd1; B[2:, 1:2] = Bd1
        self.A, self.B = A, B
        Q, R = np.diag(Q_DIAG), np.diag(R_DIAG)
        P = solve_discrete_are(A, B, Q, R)
        self.W = [Q] * (N - 1) + [P]                    # z_1 .. z_N 的權重 (最後一拍用 DARE 終端權重)

        # 決策變數 x = [z_1 .. z_N, w_0 .. w_{N-1}]
        nz = nx * N
        self.nz, self.nvar = nz, nz + nu * N
        Pq = sp.block_diag(self.W + [R] * N, format="csc") * 2.0

        # 動態等式：z_{k+1} - A z_k - B w_k = 0  (k = 0 時右邊是 A z_0)
        Aeq = sp.lil_matrix((nz, self.nvar))
        for k in range(N):
            Aeq[k * nx:(k + 1) * nx, k * nx:(k + 1) * nx] = np.eye(nx)
            if k > 0:
                Aeq[k * nx:(k + 1) * nx, (k - 1) * nx:k * nx] = -A
            Aeq[k * nx:(k + 1) * nx, nz + k * nu:nz + (k + 1) * nu] = -B

        # 不等式 (常數上下限)
        Cz = np.array([[1, 0, a, 0], [1, 0, -a, 0], [0, 1, 0, a], [0, 1, 0, -a], [0, 0, 1, 0]], float)
        lz = np.array([HLEG_MIN, HLEG_MIN, -V_LEG_MAX, -V_LEG_MAX, -PHI_MAX])
        uz = np.array([HLEG_MAX, HLEG_MAX, V_LEG_MAX, V_LEG_MAX, PHI_MAX])
        Cw = np.array([[1, a], [1, -a]], float)
        Ain = sp.block_diag([sp.kron(sp.eye(N), Cz), sp.kron(sp.eye(N), Cw)], format="csc")
        lin = np.concatenate([np.tile(lz, N), np.full(2 * N, -A_LEG_MAX)])
        uin = np.concatenate([np.tile(uz, N), np.full(2 * N, A_LEG_MAX)])

        self.Acon = sp.vstack([Aeq.tocsc(), Ain], format="csc")
        self.l = np.concatenate([np.zeros(nz), lin])
        self.u = np.concatenate([np.zeros(nz), uin])
        self.solver = osqp.OSQP()
        self.solver.setup(Pq, np.zeros(self.nvar), self.Acon, self.l, self.u, eps_abs=OSQP_EPS,
                          eps_rel=OSQP_EPS, max_iter=4000, polish=False, warm_start=True, verbose=False)
        self.last_ms = 0.0

    @staticmethod
    def clamp_refs(h_ref, phi_ref):
        """把參考值夾到可行範圍內 (先保 roll，高度讓位)，避免 MPC 去追不可能的目標"""
        a = 0.5 * TRACK
        phi = np.clip(phi_ref, -PHI_MAX, PHI_MAX)
        phi = np.clip(phi, -(HLEG_MAX - HLEG_MIN) / (2 * a), (HLEG_MAX - HLEG_MIN) / (2 * a))
        h = np.clip(h_ref, HLEG_MIN + a * np.abs(phi), HLEG_MAX - a * np.abs(phi))
        return h, phi

    def solve(self, z0, h_ref, phi_ref):
        """z0: 目前 [h, h_dot, phi, phi_dot]；h_ref / phi_ref: 長度 N 的陣列或常數。回傳 (Z, W, ok)，Z 含 z_0"""
        N, nx, nu = self.N, self.nx, self.nu
        h_ref = np.broadcast_to(np.asarray(h_ref, float), (N,))
        phi_ref = np.broadcast_to(np.asarray(phi_ref, float), (N,))
        h_ref, phi_ref = self.clamp_refs(h_ref, phi_ref)
        z0 = np.asarray(z0, float)

        q = np.zeros(self.nvar)
        for k in range(N):
            r = np.array([h_ref[k], 0.0, phi_ref[k], 0.0])
            q[k * nx:(k + 1) * nx] = -2.0 * self.W[k] @ r
        b0 = self.A @ z0
        self.l[:nx] = b0
        self.u[:nx] = b0

        t0 = time.perf_counter()
        self.solver.update(q=q, l=self.l, u=self.u)
        res = self.solver.solve()
        self.last_ms = (time.perf_counter() - t0) * 1000.0
        ok = res.info.status_val in (1, 2) and res.x is not None and np.all(np.isfinite(res.x))
        if not ok:
            return None, None, False
        Z = np.column_stack([z0, res.x[:self.nz].reshape(N, nx).T])
        Wu = res.x[self.nz:].reshape(N, nu).T
        return Z, Wu, True
