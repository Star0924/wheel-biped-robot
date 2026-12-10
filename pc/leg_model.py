"""
leg_model.py — 整車腿部運動學 + 合成重心 (給姿態 MPC 與平衡 MPC 用)

來源：wbr_dh/dh_body_root.py 的機身為根 DH (方案 A)，這裡改成「整車」版本：
  機身座標 B：原點在兩髖軸連線中點，x 前、y 左、z 上 (FLU)。
  左腿 side=+1 在 y>0，右腿 side=-1 在 y<0。矢狀面 (x-z) 的公式兩腿相同。

幾何角 (rad)，繞 -y_B 為正 (腿往前擺為正)：
  a1  髖：大腿相對機身正下方
  a2  膝：小腿相對大腿延長線
  a1 = a2 = 0：腿打直垂直向下 (= 馬達零點)

馬達角 (deg) <-> 幾何角：
  a1 = HIP_SIGN  * SIDE * q_hip_motor
  a2 = KNEE_SIGN * SIDE * q_knee_motor      SIDE: 左 +1、右 -1 (右腿馬達鏡像)
  以 HIP_SIGN = KNEE_SIGN = +1 代入鎖定姿勢 (左 -50.24/76.22)，機身水平時合成重心
  正好在輪軸正上方 (delta = -0.04°)，所以判定為這組符號：大腿往後、膝蓋朝後。
  ※ 第一次上機前請用 check_signs() 印出來的值對照實車確認。

尺寸 (m)：大腿 / 小腿 0.130；側向 髖 -> 膝 0.046、膝 -> 輪 0.072；輪距 0.441
  => 髖軸在 y = ±(0.441/2 - 0.118) = ±0.1025
質量 (kg)：機身 3.28 (在你圖上 {H} 的 (3.4, 105.7, 3.1) mm，換到中點座標為 (3.4, 3.2, 3.1) mm)
           大腿 1.40 (含膝馬達，髖下 121 mm)   小腿 0.17 (不含輪馬達，輪軸上 85.74 mm)
"""
import math
from dataclasses import dataclass, field

import numpy as np

L1 = 0.130            # 大腿
L2 = 0.130            # 小腿
TRACK = 0.441         # 輪距
HIP_Y = TRACK / 2 - 0.046 - 0.072
D_HIP_KNEE = 0.046
D_KNEE_WHEEL = 0.072

HIP_SIGN = 1.0
KNEE_SIGN = 1.0
SIDE = {"L": 1.0, "R": -1.0}

LOCK_DEG = {"L": (-50.24, 76.22), "R": (50.24, -76.22)}   # (hip, knee) 馬達角，與 wbr_control.ino 一致


@dataclass
class MassParams:
    m_b: float = 3.28
    m_t: float = 1.40
    m_c: float = 0.17
    p_b: np.ndarray = field(default_factory=lambda: np.array([0.0034, 0.0032, 0.0031]))
    r_t: float = 0.121          # 大腿質心離髖
    r_c_from_wheel: float = 0.08574

    @property
    def m_total(self):
        return self.m_b + 2.0 * (self.m_t + self.m_c)


MP = MassParams()


# ---------------------------------------------------------------- 角度換算
def motor_to_geom(q_hip_deg, q_knee_deg, side):
    s = SIDE[side]
    return (HIP_SIGN * s * math.radians(q_hip_deg), KNEE_SIGN * s * math.radians(q_knee_deg))


def geom_to_motor(a1, a2, side):
    s = SIDE[side]
    return (math.degrees(a1) / (HIP_SIGN * s), math.degrees(a2) / (KNEE_SIGN * s))


# ---------------------------------------------------------------- 單腿 (矢狀面，相對髖軸)
def leg_fk(a1, a2):
    """回傳 dict：knee / wheel / m_t / m_c 的 (x, z)，相對髖軸、機身座標"""
    s1, c1 = math.sin(a1), math.cos(a1)
    s12, c12 = math.sin(a1 + a2), math.cos(a1 + a2)
    knee = np.array([L1 * s1, -L1 * c1])
    wheel = knee + np.array([L2 * s12, -L2 * c12])
    m_t = np.array([MP.r_t * s1, -MP.r_t * c1])
    m_c = wheel - MP.r_c_from_wheel * np.array([s12, -c12])
    return {"knee": knee, "wheel": wheel, "m_t": m_t, "m_c": m_c}


def leg_ik(x, z, reach=0.97):
    """輪軸目標 (x, z) 相對髖 -> (a1, a2)，膝蓋朝後 (a2 > 0) 的解。回傳 (a1, a2, clipped)"""
    D = math.hypot(x, z)
    d_max, d_min = reach * (L1 + L2), 0.05
    clipped = False
    if D > d_max or D < d_min:
        k = (d_max if D > d_max else d_min) / max(D, 1e-9)
        x, z, D = x * k, z * k, D * k
        clipped = True
    c2 = (D * D - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    a2 = math.acos(max(-1.0, min(1.0, c2)))
    a1 = math.atan2(x, -z) - math.atan2(L2 * math.sin(a2), L1 + L2 * math.cos(a2))
    return a1, a2, clipped


def leg_jacobian(a1, a2):
    """
    輪軸速度對關節角速度的 Jacobian (矢狀面，相對髖軸)：[x_dot, z_dot]ᵀ = J · [a1_dot, a2_dot]ᵀ
      x = L1 sin a1 + L2 sin(a1+a2)
      z = -L1 cos a1 - L2 cos(a1+a2)
    det J = L1 L2 sin a2，腿打直 (a2 -> 0) 時奇異；HLEG_MAX 讓膝角保持在 45° 以上
    """
    c1, s1 = math.cos(a1), math.sin(a1)
    c12, s12 = math.cos(a1 + a2), math.sin(a1 + a2)
    return np.array([[L1 * c1 + L2 * c12, L2 * c12],
                     [L1 * s1 + L2 * s12, L2 * s12]])


def leg_joint_rates(a1, a2, x_dot, z_dot):
    """輪軸速度 (m/s) -> 關節角速度 (rad/s)"""
    return np.linalg.solve(leg_jacobian(a1, a2), np.array([x_dot, z_dot]))


# ---------------------------------------------------------------- 腿的受力 (由關節電流估計)
JOINT_KT = 1.4              # MG10015E-i10 輸出端扭矩常數 (Nm/A)
JOINT_TORQUE_SIGN = 1.0     # 站著時 leg_ground_force 應為正 (每腿約 +31 N)；2026-11-30 實車確認方向正確
WHEEL_REACTION_SIGN = 1.0   # 輪扭矩 (往前為正) 反作用在小腿上，對髖、膝的廣義力方向 (與 sim_standup 受控體一致)


def leg_ground_force(a1, a2, tau_hip, tau_knee, pitch, tau_wheel=0.0):
    """
    單腿：關節扭矩 (幾何座標，Nm) -> 地面推輪軸的力，回傳 (水平, 垂直) N，世界座標、往上為正。
    靜力平衡：τ_馬達 + τ_重力(大腿、小腿) + Jᵀ F = 0  ->  F = -J⁻ᵀ (τ_馬達 + τ_重力)
    輪子 (含輪馬達) 的重量不補償：著地時由地面直接撐住；離地時會讓結果變成約 -15 N。
    忽略腿的加速度，所以快速動作時只能當參考。
    pitch：機身 pitch (往前為正，rad)，用來把重力轉到機身座標。
    tau_wheel：這一側輪子的扭矩 (往前為正，Nm)。輪馬達裝在小腿上，反作用力矩也會讓關節電流改變，
               不扣掉的話每 1 Nm 輪扭矩約讓結果偏 5 N。
    """
    g_body = 9.81 * np.array([math.sin(pitch), -math.cos(pitch)])     # 重力加速度在機身座標

    def gravity_work(b1, b2):                       # 大腿、小腿重力位能的負值 (對角度微分 = 重力廣義力)
        f = leg_fk(b1, b2)
        return MP.m_t * g_body @ f["m_t"] + MP.m_c * g_body @ f["m_c"]

    eps = 1e-5
    tau_g = np.array([(gravity_work(a1 + eps, a2) - gravity_work(a1 - eps, a2)) / (2 * eps),
                      (gravity_work(a1, a2 + eps) - gravity_work(a1, a2 - eps)) / (2 * eps)])
    tau = JOINT_TORQUE_SIGN * np.array([tau_hip, tau_knee]) + WHEEL_REACTION_SIGN * tau_wheel * np.ones(2)
    F_body = -np.linalg.solve(leg_jacobian(a1, a2).T, tau + tau_g)
    c, s = math.cos(pitch), math.sin(pitch)
    return F_body[0] * c + F_body[1] * s, -F_body[0] * s + F_body[1] * c


def legs_ground_force_xz(q4_deg, i4_A, pitch, wheel_tau=(0.0, 0.0)):
    """S 封包的四個關節角 / 電流 (+ 左右輪扭矩) -> ((左 Fx, 左 Fz), (右 Fx, 右 Fz)) N
    Fx：地面推輪軸的水平力，往前為正 (輪子被斜坡 / 台階擋住時會變負)；Fz：垂直力，往上為正"""
    out = []
    for (side, k), tw in zip((("L", 0), ("R", 2)), wheel_tau):
        a1, a2 = motor_to_geom(q4_deg[k], q4_deg[k + 1], side)
        s = HIP_SIGN * SIDE[side], KNEE_SIGN * SIDE[side]           # 馬達扭矩 -> 幾何扭矩 (右腿鏡像)
        out.append(leg_ground_force(a1, a2, s[0] * JOINT_KT * i4_A[k], s[1] * JOINT_KT * i4_A[k + 1], pitch, tw))
    return tuple(out)


def legs_ground_force(q4_deg, i4_A, pitch, wheel_tau=(0.0, 0.0)):
    """S 封包的四個關節角 / 電流 (+ 左右輪扭矩) -> (左腿垂直力, 右腿垂直力) N"""
    (_, fz_l), (_, fz_r) = legs_ground_force_xz(q4_deg, i4_A, pitch, wheel_tau)
    return fz_l, fz_r


# ---------------------------------------------------------------- 整車
def body_state(aL, aR, mp: MassParams = MP):
    """
    aL, aR = (a1, a2) 左右腿幾何角。回傳 dict (單位 m / rad)：
      com      合成重心 (輪子以上全部) 在機身座標
      axle     兩輪軸中點
      l        矢狀面擺長 |(com - axle)_xz|
      delta    重心相對機身 z 軸的前傾角 (重心在輪軸前方為正)
      hL, hR   左右輪軸在髖下方的垂直距離 (>0)
      phi_kin  腿長差造成的機身 roll (相對兩輪接地線，左側高為正) = atan((hL - hR) / TRACK)
      I_axle   點質量對輪軸的轉動慣量 (矢狀面)
    """
    L, R = leg_fk(*aL), leg_fk(*aR)
    y = {"hip": HIP_Y, "knee": HIP_Y + D_HIP_KNEE, "wheel": TRACK / 2}

    def p3(xz, side, plane):
        return np.array([xz[0], SIDE[side] * y[plane], xz[1]])

    pts = [(mp.m_b, mp.p_b),
           (mp.m_t, p3(L["m_t"], "L", "hip")), (mp.m_t, p3(R["m_t"], "R", "hip")),
           (mp.m_c, p3(L["m_c"], "L", "knee")), (mp.m_c, p3(R["m_c"], "R", "knee"))]
    m = sum(w for w, _ in pts)
    com = sum(w * p for w, p in pts) / m
    wL, wR = p3(L["wheel"], "L", "wheel"), p3(R["wheel"], "R", "wheel")
    axle = 0.5 * (wL + wR)
    r = com - axle
    I = sum(w * ((p - axle)[0] ** 2 + (p - axle)[2] ** 2) for w, p in pts)
    hL, hR = -L["wheel"][1], -R["wheel"][1]
    return {"com": com, "axle": axle, "wheel_L": wL, "wheel_R": wR,
            "l": math.hypot(r[0], r[2]), "delta": math.atan2(r[0], r[2]),
            "hL": hL, "hR": hR, "h": 0.5 * (hL + hR),
            "phi_kin": math.atan2(hL - hR, TRACK), "I_axle": I, "m": m}


def body_state_motor(qL_deg, qR_deg):
    return body_state(motor_to_geom(*qL_deg, "L"), motor_to_geom(*qR_deg, "R"))


def body_state_from_joints(q4_deg):
    """S 封包的四個關節實際馬達角 (左髖, 左膝, 右髖, 右膝) -> body_state()"""
    return body_state_motor(q4_deg[0:2], q4_deg[2:4])


LOCK = body_state_motor(LOCK_DEG["L"], LOCK_DEG["R"])
H_LOCK = LOCK["h"]
X_LOCK = 0.5 * (LOCK["wheel_L"][0] + LOCK["wheel_R"][0])
DELTA_LOCK = LOCK["delta"]
L_LOCK = LOCK["l"]


# ---------------------------------------------------------------- 姿態 -> 關節
class PostureIK:
    """
    (h, phi_kin, delta) -> 四個關節角。
      h, phi_kin  決定左右輪軸在髖下方的垂直距離 hL / hR
      delta       重心相對機身 z 軸的偏角 (重心在輪軸前方為正)；由輪子的前後位置 x 決定
    兩腿共用同一個 x，用割線法調整 x 讓 body_state()["delta"] = delta。

    delta 怎麼選：
      機身 pitch (相對重力) = theta_pend - delta，theta_pend 是「輪軸 -> 重心」連線相對重力的角度。
      - 想讓機身水平：delta = theta_pend (posture_ctrl 的機身水平迴路)
      - 不指定：delta = DELTA_LOCK，跟鎖定姿勢一樣，機身跟著倒單擺一起傾斜
    """

    def __init__(self, tol=math.radians(0.01), max_iter=8):
        self.tol, self.max_iter = tol, max_iter
        self._x = X_LOCK

    def solve(self, h, phi_kin, delta=DELTA_LOCK):
        dh = 0.5 * TRACK * math.tan(phi_kin)
        hL, hR = h + dh, h - dh

        def eval_x(x):
            a1L, a2L, cL = leg_ik(x, -hL)
            a1R, a2R, cR = leg_ik(x, -hR)
            st = body_state((a1L, a2L), (a1R, a2R))
            return st["delta"] - delta, (a1L, a2L), (a1R, a2R), st, (cL or cR)

        x0, x1 = self._x, self._x + 0.002
        f0, *_ = eval_x(x0)
        out = None
        for _ in range(self.max_iter):
            f1, aL, aR, st, clipped = out = eval_x(x1)
            if abs(f1) < self.tol or abs(f1 - f0) < 1e-12:
                break
            x0, x1, f0 = x1, x1 - f1 * (x1 - x0) / (f1 - f0), f1
        f1, aL, aR, st, clipped = out
        self._x = x1
        qL = geom_to_motor(*aL, "L")
        qR = geom_to_motor(*aR, "R")
        self._aL, self._aR, self._phi = aL, aR, phi_kin
        return {"qL_deg": qL, "qR_deg": qR, "aL": aL, "aR": aR, "state": st, "x_wheel": x1,
                "clipped": clipped, "delta_err": f1}

    def joint_rates(self, h_dot, phi_dot, x_dot=0.0):
        """
        用 Jacobian 把姿態速度換成四個馬達角速度 (deg/s)，以最近一次 solve() 的姿態為線性化點。
          h_dot, phi_dot  姿態 MPC 規劃的高度 / roll 速度
          x_dot           輪軸前後移動速度 (由相鄰兩拍的 x_wheel 差分；機身水平迴路改 delta 時這項最大)
        hL = h + (TRACK/2) tan(phi)  ->  hL_dot = h_dot + (TRACK/2) sec²(phi) phi_dot ；輪軸 z = -h
        """
        k = 0.5 * TRACK / math.cos(self._phi) ** 2
        out = {}
        for side, a, hd in (("L", self._aL, h_dot + k * phi_dot), ("R", self._aR, h_dot - k * phi_dot)):
            ad = leg_joint_rates(a[0], a[1], x_dot, -hd)
            out[side] = (math.degrees(ad[0]) / (HIP_SIGN * SIDE[side]),
                         math.degrees(ad[1]) / (KNEE_SIGN * SIDE[side]))
        return out


def check_signs():
    """上機前對照：印出鎖定姿勢的幾何結果，請實際量測確認"""
    for side in ("L", "R"):
        a1, a2 = motor_to_geom(*LOCK_DEG[side], side)
        f = leg_fk(a1, a2)
        print(f"{side} 腿 鎖定 a1={math.degrees(a1):+.2f}° a2={math.degrees(a2):+.2f}°  "
              f"膝在髖 {'後' if f['knee'][0] < 0 else '前'}方 {abs(f['knee'][0])*1000:.0f} mm，"
              f"輪軸在髖 {'後' if f['wheel'][0] < 0 else '前'}方 {abs(f['wheel'][0])*1000:.0f} mm、下方 {-f['wheel'][1]*1000:.0f} mm")
    print(f"鎖定姿勢：h={H_LOCK*1000:.1f} mm  l={L_LOCK*1000:.1f} mm  delta={math.degrees(DELTA_LOCK):+.2f}°  "
          f"總質量(輪以上) {MP.m_total:.2f} kg")
    print("  -> 實車鎖定時，膝蓋應朝後、輪子應在髖的後下方；若相反，把 HIP_SIGN / KNEE_SIGN 都改成 -1")


if __name__ == "__main__":
    check_signs()
    ik = PostureIK()
    print("\n  h(mm)  roll(°)   左(髖,膝)°          右(髖,膝)°          l(mm)  delta(°)")
    for h in (0.14, 0.16, 0.18, H_LOCK, 0.22, 0.235):
        for phi in (0.0, math.radians(6)):
            r = ik.solve(h, phi)
            st = r["state"]
            print(f"  {h*1000:5.1f}  {math.degrees(phi):5.1f}   ({r['qL_deg'][0]:+7.2f},{r['qL_deg'][1]:+7.2f})"
                  f"   ({r['qR_deg'][0]:+7.2f},{r['qR_deg'][1]:+7.2f})   {st['l']*1000:6.1f}  "
                  f"{math.degrees(st['delta']):+.3f}{'  CLIP' if r['clipped'] else ''}")
