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


LOCK = body_state_motor(LOCK_DEG["L"], LOCK_DEG["R"])
H_LOCK = LOCK["h"]
X_LOCK = 0.5 * (LOCK["wheel_L"][0] + LOCK["wheel_R"][0])
DELTA_LOCK = LOCK["delta"]
L_LOCK = LOCK["l"]


# ---------------------------------------------------------------- 姿態 -> 關節 (保持 delta)
class PostureIK:
    """
    (h, phi_kin) -> 四個關節角。
    左右輪軸的垂直距離 hL/hR 由 h 與 roll 決定，水平位置 x 兩腿共用，
    用割線法調整 x 讓整車重心偏角 delta 維持 delta_target (預設 = 鎖定姿勢的值)，
    所以改高度 / roll 時平衡點的機身 pitch 不變，平衡 MPC 不需要另外追新的平衡角。
    """

    def __init__(self, delta_target=DELTA_LOCK, tol=math.radians(0.01), max_iter=8):
        self.delta_target, self.tol, self.max_iter = delta_target, tol, max_iter
        self._x = X_LOCK

    def solve(self, h, phi_kin):
        dh = 0.5 * TRACK * math.tan(phi_kin)
        hL, hR = h + dh, h - dh

        def eval_x(x):
            a1L, a2L, cL = leg_ik(x, -hL)
            a1R, a2R, cR = leg_ik(x, -hR)
            st = body_state((a1L, a2L), (a1R, a2R))
            return st["delta"] - self.delta_target, (a1L, a2L), (a1R, a2R), st, (cL or cR)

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
        return {"qL_deg": qL, "qR_deg": qR, "state": st, "x_wheel": x1, "clipped": clipped,
                "delta_err": f1}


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
