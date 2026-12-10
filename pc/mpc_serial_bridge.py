"""
mpc_serial_bridge.py — PC 端主程式：Teensy <-> 姿態控制 + 平衡 / yaw MPC

每收到一個 S 封包 (Teensy 每 10 ms 送一次) 跑一次 Bridge.control_step()：
  1. 狀態估測   S 封包 -> 平衡 MPC 的狀態 [p, v, theta_pend, omega, psi_err, psi_dot]
  2. 姿態層     PostureController：離地高度、roll、機身水平 -> J 封包 (四個關節角 + 角速度)
  3. 平衡層     BalanceMPCBank：依目前擺長切換模型 -> U 封包 (左右輪扭矩)
  4. 記錄       CSV 一列 + 每 PRINT_EVERY 拍印一次狀態
起立 (連按兩次 7) 期間第 2、3 步改由 standup.StandUpSequence 負責，站穩後自動回到上面的流程。
跳躍 (連按兩次 b) 期間第 2 步改由 jump.JumpSequence 負責，輪子在蹬地 / 騰空時扭矩 0，其餘時間照常跑平衡 MPC。

模式 (Bridge.mode)
  balance        一般平衡 (腿站立時才跑姿態層)
  standup_wait   已送出 p / g / e，等 Teensy 回覆，輪扭矩 0
  standup        起立中：腿跟著起立軌跡，輪子先用 PopUpTorque、站穩後交給平衡 MPC
  jump_wait      已送出 y (跳躍模式：放寬關節速度上限)，等 Teensy 回覆，照常平衡
  jump           跳躍中

檔案結構
  設定 -> 按鍵 -> 通訊協定 (TeensyLink) -> 鍵盤 (Keyboard) -> 狀態估測 (StateEstimator)
  -> CSV 記錄 (CsvLog) -> 主程式 (Bridge)
"""
import csv
import datetime
import math
import sys
import time
from dataclasses import dataclass
from typing import Optional

import numpy as np
import serial

from balance_bank import BalanceMPCBank, l_model_from_fk
from jump import JumpConfig, JumpSequence
from leg_model import DELTA_LOCK, MP, body_state_from_joints, legs_ground_force_xz
from posture_ctrl import WHEEL_RADIUS, BalancePlan, PostureController, PostureMeasurement
from standup import StandUpConfig, StandUpSequence
from wbr_mpc import RobotParams

try:
    import msvcrt
except ImportError:
    msvcrt = None
    import select

# ======================================================================= 設定
# ---- 序列埠 ----
MPC_PORT = "COM6"
MPC_BAUD = 2000000

# ---- 感測器方向 ----
PITCH_SIGN = -1.0
YAW_SIGN = +1.0
ROLL_SIGN = -1.0           # 左側抬高時 roll 要為正 (實車確認：Teensy 送上來的方向相反，所以取 -1)

# ---- 平衡 MPC ----
MPC_N = 8                  # 預測步數
MPC_TS = 0.01              # 控制週期
FIXED_LINK_DELAY_S = 0.024 # 通訊延遲 (延遲補償用)
DELAY_CAP_S = 0.050
MPC_TIMEOUT_S = 0.3

OMEGA_LPF_ALPHA = 0.7      # pitch rate 一階低通
YAW_RATE_LPF_ALPHA = 0.85  # yaw rate 一階低通

TRACK_POSITION = True
POS_LIMIT_M = 0.4
# 平衡點慢速補償：輪速持續偏一邊 -> 平衡點比假設的更前 / 更後，慢慢移動 theta 零點
THETA_OFF_KI = 0.1               # 0 = 關閉
THETA_OFF_LIMIT_DEG = 3.0
THETA_OFF_FREEZE_DEG = 6.0
# 持續阻力前饋 (斜坡、單邊頂到坡)：輪子要持續往前推 F，機身就得持續前傾 asin(F·r / (m·g·l))。
# ResistanceEstimator 由「輪扭矩 - 加速整台車需要的扭矩」估出阻力，換成前傾角加到平衡點。
# 2026-12-02 實車：一直開著會造成約 0.4 Hz、±10° 的慢速前後晃 (log 20261202_165930)。
#   實車的扭矩 -> 加速度關係和模型不同 (MPC 辨識出的增益比是 1.3 / 2.9)，平衡本身的扭矩被誤認成阻力，
#   前傾 -> 扭矩 -> 更大的「阻力」，形成正回授。所以改成：
#   - 預設關閉，按 r 開 / 關 (頂坡時才開)
#   - 只有「有速度指令、但車速明顯跟不上」(被擋住) 時才累積，否則慢慢歸零
#   - 低通更慢、有死區
RESIST_FF_DEFAULT = False
RESIST_TAU_S = 1.0               # 阻力估計的低通時間常數 (s)
RESIST_DEADBAND_N = 3.0          # 小於此值的阻力不補
RESIST_MIN_VREF = 0.05           # 速度指令至少這麼大 (m/s) 才可能判定被擋住
RESIST_STUCK_RATIO = 0.5         # 實際車速低於 指令 x 此比例 -> 被擋住
RESIST_LEAN_MAX_DEG = 10.0       # 前饋前傾角上限
# ---- 輪子離地 (車被抬起) 保護 ----
# 主要判斷：腿受力 (關節電流估計)。站著每腿約 +26 N、抬起來約 -10 N (2026-11-30 實車 log)。
#   兩腿都低於 LIFT_FZ_N 連續 LIFT_FZ_TICKS 拍 -> 離地：扭矩歸零並關輪子。
# 備用判斷 (舊韌體沒有關節電流時)：輪子加速度。著地時每 Nm 約 1.2 m/s²，離地空轉實測每 Nm 約 3 m/s²。
LIFT_FZ_N = 8.0            # N：單腿受力門檻
LIFT_FZ_TICKS = 3          # 連續幾拍 (10 ms) 才判定
LIFT_ACC_BASE = 3.0        # m/s²：門檻的固定部分 (容許雜訊、地面不平)
LIFT_ACC_PER_NM = 2.0      # m/s² per Nm：門檻隨最近扭矩增加的部分 (2026-11-30 log：原本 3.5 太高，抬起時沒觸發)
LIFT_TICKS = 3             # 連續幾拍 (10 ms) 才判定
V_RUNAWAY = 2.5            # m/s：輪速超過這個值一律關輪子 (起立中除外)
# 一般平衡模式下倒單擺角超過這個值就關輪子 (例如趴著時誤按 2 啟動輪子：趴姿的倒單擺角約 -124°)
THETA_PEND_CUTOFF_DEG = 35.0

# 摩擦前饋 (與 Teensy 相同，只用來估計實際輸出寫進 CSV)
FRICTION_LEFT_NM = 0.25
FRICTION_RIGHT_NM = 0.25
FRICTION_SPEED_EPS_DPS = 20.0
FRICTION_CMD_EPS_NM = 0.12

# ---- 姿態層 ----
POSTURE_TS = 0.01          # 姿態層週期 (每個 S 封包都跑：機身水平迴路需要跟平衡同步)
H_STEP_M = 0.01            # i/k 每按一次改變的離地高度
ROLL_STEP_DEG = 2.0        # j/l 每按一次改變的 roll
JOINT_SEND_EPS_DEG = 0.05  # 關節目標變化小於此值、且速度皆為 0 時不重送
JOINT_MISMATCH_DEG = 5.0   # 實際關節角算出的重心偏角與指令差超過此值時警告 (關節卡住 / 角度座標不一致)
USE_IMU_ROLL = True        # 用 IMU roll 估地面坡度 (舊韌體沒有 roll 欄位時自動停用)

# ---- 速度 / 轉向指令 ----
V_STEP = 0.05              # w/s 每按一次改變的前進速度 (m/s)
YAW_RATE_STEP = 0.2        # a/d 每按一次改變的 yaw rate (rad/s)
V_MAX, YAW_RATE_MAX = 0.6, 1.5
V_SLEW = 0.5               # m/s^2：速度參考斜坡，避免階躍造成大 pitch
STANDUP_V_SLEW = 1.0       # m/s^2：起立交棒後，速度參考從當下輪速斜坡降到 0 (不讓 MPC 一次猛煞、前傾過大)
YAW_RATE_SLEW = 2.0        # rad/s^2

# ---- 輸出 ----
PRINT_EVERY = 20
LOG_PATH = f"mpc_bridge_log_{datetime.datetime.now():%Y%m%d_%H%M%S}.csv"
LOG_FLUSH_EVERY = 20

# ======================================================================= 按鍵
# 原則：
#   左手 (W A S D Q)    = 移動      右手 (I J K L O P T N) = 姿態      兩者都只改參考值，按錯也不會出事
#   數字列              = 系統指令，一律要「1 秒內連按兩次」才執行，避免誤觸讓車倒下或腿變軟
#   緊急停止：Ctrl+C (立即送扭矩 0 並關閉輪子)
SYSTEM_KEYS = {           # 按鍵 -> (送給 Teensy 的指令, 說明)
    "1": ("l", "關節自鎖 (站姿)"),
    "2": ("e", "啟動輪子"),
    "0": ("d", "關閉輪子"),
    "8": ("u", "關節解鎖 (腿會變軟！)"),
    "3": ("z", "偏航歸零"),
    "4": ("x", "XY 靜態校正 (輪子須關閉)"),
    "5": ("c", "加速度校正 (輪子須關閉)"),
    "6": ("6", "IMU 六軸模式"),
    "9": ("9", "IMU 九軸模式"),
    "7": ("standup", "趴姿 / 起立 (腿在站姿 -> 自鎖到趴姿；腿在趴姿 -> 起立，往後需約 2 m 空間)"),
    "b": ("jump", "原地跳躍 (需在平衡中、姿態模式開、車子靜止)"),
}
CONFIRM_WINDOW_S = 1.0

KEY_HELP = (
    "[bridge] ===== 按鍵 =====\n"
    "  移動 (左手)： w/s 前進速度 +/-    a/d 左轉/右轉 (yaw rate +/-)    q 停止 (速度、轉向歸零)\n"
    "  姿態 (右手)： i/k 離地高度 +/-1cm  j/l 機身往左/往右傾 (roll 2°)  o 姿態回鎖定\n"
    "                p 姿態模式開/關 (需先自鎖)   t 自動過彎傾斜開/關   n 機身水平開/關\n"
    "  系統 (數字列，1 秒內連按兩次才執行)：\n"
    "                1 關節自鎖(站姿)  2 啟動輪子   0 關閉輪子   8 關節解鎖(腿會變軟)\n"
    "                3 偏航歸零   4 XY 校正    5 加速度校正  6/9 六軸/九軸\n"
    "                7 趴姿 / 起立：第一次 77 收腿到趴姿，放到地上後再 77 起立 (起立中按 00 或 Ctrl+C 中止)\n"
    "  跳躍：        b 連按兩次 (平衡中、姿態模式開、車子靜止)：蹲 -> 蹬地 -> 收腿 -> 著地後升回鎖定高度\n"
    "  頂坡：        r 阻力前饋開/關 (預設關；有速度指令但被擋住時自動前傾推上去)\n"
    "  緊急停止：Ctrl+C        h 顯示說明"
)


# ======================================================================= 通訊協定
@dataclass
class TeensyState:
    """一個 S 封包 (欄位定義見 firmware/wbr_control/MPCLink.h)"""
    t_ms: int
    pitch_deg: float
    pitch_rate_dps: float
    vL_dps: float
    vR_dps: float
    yaw_deg: float
    yaw_rate_dps: float
    motor: Optional[tuple] = None         # (iL, iR, cmdL, cmdR, wL, wR, fresh)，15 欄以上才有
    roll_deg: Optional[float] = None      # 17 欄以上才有 (已乘 ROLL_SIGN)
    joints_deg: Optional[tuple] = None    # 21 欄以上才有：左髖、左膝、右髖、右膝 實際馬達角
    joint_current_A: Optional[tuple] = None   # 25 欄才有：同順序的關節轉矩電流 (A)


def parse_state_line(line: str) -> Optional[TeensyState]:
    parts = line.strip().split(",")
    if parts[0] != "S" or len(parts) not in (8, 15, 17, 21, 25):
        return None
    try:
        v = [float(x) for x in parts[2:]]
    except ValueError:
        return None
    n = len(parts)
    return TeensyState(
        int(parts[1]), *v[0:6],
        motor=tuple(v[6:13]) if n >= 15 else None,
        roll_deg=v[13] * ROLL_SIGN if n >= 17 else None,
        joints_deg=tuple(v[15:19]) if n >= 21 else None,
        joint_current_A=tuple(v[19:23]) if n >= 25 else None,
    )


def parse_ack_line(line: str):
    """A,<cmd>,<result> -> (cmd, result)；不是 A 封包回傳 None"""
    parts = line.strip().split(",")
    if len(parts) != 3 or parts[0] != "A" or len(parts[1]) != 1:
        return None
    try:
        return parts[1], int(parts[2])
    except ValueError:
        return None


class TeensyLink:
    """序列埠收發：U (扭矩)、J (關節)、C (指令)"""

    def __init__(self, ser):
        self.ser = ser
        self.seq_u = self.seq_j = self.seq_c = 0
        self.q_sent = None
        self.u_sent = (0.0, 0.0)

    def read_lines(self):
        """阻塞到收到至少一行 (或 timeout)，再把緩衝區剩下的行一起讀出"""
        lines = []
        raw = self.ser.readline().decode("ascii", errors="ignore")
        if raw:
            lines.append(raw)
            while self.ser.in_waiting > 0:
                lines.append(self.ser.readline().decode("ascii", errors="ignore"))
        return lines

    def send_torque(self, u_l, u_r):
        self.u_sent = (u_l, u_r)          # 估腿受力時要扣掉輪扭矩的反作用
        self.seq_u += 1
        self.ser.write(f"U,{self.seq_u},{u_l:.4f},{u_r:.4f}\n".encode("ascii"))

    def send_command(self, cmd: str):
        self.seq_c += 1
        self.ser.write(f"C,{self.seq_c},{cmd}\n".encode("ascii"))
        print(f"[bridge] -> 送出指令 '{cmd}'")

    def send_joints(self, q, qd=None, force=False):
        """J,<seq>,<4 個關節角 deg>,<4 個角速度 deg/s>；靜止且角度沒變時不重送"""
        angles = [q["L"][0], q["L"][1], q["R"][0], q["R"][1]]
        rates = [0.0] * 4 if qd is None else [qd["L"][0], qd["L"][1], qd["R"][0], qd["R"][1]]
        moving = max(abs(r) for r in rates) > 0.05
        unchanged = (self.q_sent is not None
                     and max(abs(a - b) for a, b in zip(angles, self.q_sent)) < JOINT_SEND_EPS_DEG)
        if not force and not moving and unchanged:
            return
        self.seq_j += 1
        self.ser.write(("J,%d,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f\n"
                        % (self.seq_j, *angles, *rates)).encode("ascii"))
        self.q_sent = angles


# ======================================================================= 鍵盤
def poll_keys():
    keys = []
    if msvcrt is not None:
        while msvcrt.kbhit():
            keys.append(msvcrt.getwch().lower())
    else:
        while select.select([sys.stdin], [], [], 0)[0]:
            line = sys.stdin.readline()
            if not line:
                break
            keys.extend(line.strip().lower())
    return keys


class Keyboard:
    """系統鍵 (數字列) 要 CONFIRM_WINDOW_S 內連按兩次；其他鍵直接通過"""

    def __init__(self):
        self.pending_key, self.pending_t = None, 0.0

    def events(self):
        """回傳 [(kind, value)]：('system', Teensy 指令字元) 或 ('key', 按鍵)"""
        out = []
        for k in poll_keys():
            if k not in SYSTEM_KEYS:
                self.pending_key = None          # 按了其他鍵 -> 取消待確認的系統指令
                out.append(("key", k))
                continue
            now = time.time()
            if self.pending_key == k and now - self.pending_t <= CONFIRM_WINDOW_S:
                self.pending_key = None
                out.append(("system", SYSTEM_KEYS[k][0]))
            else:
                self.pending_key, self.pending_t = k, now
                print(f"[bridge] 再按一次 {k} 確認：{SYSTEM_KEYS[k][1]}")
        return out


# ======================================================================= 狀態估測
def wrap_pi(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def friction_ff(u_wheel_nm: float, speed_dps: float, fc_nm: float) -> float:
    dir_speed = math.tanh(speed_dps / FRICTION_SPEED_EPS_DPS)
    dir_cmd = math.tanh(u_wheel_nm / FRICTION_CMD_EPS_NM)
    w = abs(dir_speed)
    return u_wheel_nm + fc_nm * (w * dir_speed + (1.0 - w) * dir_cmd)


class StateEstimator:
    """S 封包 -> 平衡 MPC 狀態；也負責速度 / yaw rate 參考的斜坡"""

    def __init__(self, params, m_above):
        self.r = params.r
        self.resist = ResistanceEstimator(params, m_above)
        self.reset()

    def reset(self):
        self.resist.reset()
        self.theta_ff = 0.0                      # 持續阻力前饋的前傾角 (rad)
        self.omega = 0.0
        self.delta_rate = 0.0
        self.delta_prev = None
        self.psi_dot = 0.0
        self.pos = 0.0
        self.theta_off = 0.0
        self.psi_target = None
        self.v_cmd = self.yaw_rate_cmd = 0.0     # 鍵盤指令
        self.v_ref = self.yaw_rate_ref = 0.0     # 斜坡後實際給 MPC 的參考
        self.v_slew = V_SLEW
        self.t_teensy_prev = None

    @property
    def theta_bias(self):
        """平衡 MPC 的平衡點：theta_pend 要穩定在這個角度 (慢速補償 + 阻力前饋)"""
        return self.theta_off + self.theta_ff

    def update(self, s: TeensyState, delta_change: float, u_total: float = 0.0, l: float = 0.17,
               resist_ff: bool = False):
        """delta_change = 重心偏角相對鎖定姿勢的變化 (由關節角算)；回傳 (x0, 中間量 dict)
        u_total：上一拍送出的輪扭矩合計，l：擺長，resist_ff：是否啟用持續阻力前饋 (一般平衡時才開)

        平衡 MPC 的 theta / omega 是「倒單擺」(輪軸 -> 重心連線) 的角度與角速度：
          theta_pend = 機身 pitch + delta_change
          omega_pend = 機身 pitch rate (陀螺儀) + delta_change 的變化率
        腿在動時機身會往反方向轉，陀螺儀量到的是機身而不是倒單擺；少了第二項，
        MPC 會把腿的動作誤認為快要倒下而猛出扭矩 (2026-11-20 實車震盪的主因)。
        """
        theta_body = math.radians(s.pitch_deg) * PITCH_SIGN
        theta_pend = theta_body + delta_change
        if self.delta_prev is None:
            self.delta_prev = delta_change
        delta_rate_raw = (delta_change - self.delta_prev) / MPC_TS
        self.delta_prev = delta_change
        self.delta_rate = OMEGA_LPF_ALPHA * delta_rate_raw + (1.0 - OMEGA_LPF_ALPHA) * self.delta_rate
        omega_raw = math.radians(s.pitch_rate_dps) * PITCH_SIGN
        self.omega = OMEGA_LPF_ALPHA * omega_raw + (1.0 - OMEGA_LPF_ALPHA) * self.omega
        omega_pend = self.omega + self.delta_rate
        v = math.radians(0.5 * (s.vL_dps + s.vR_dps)) * self.r

        # 參考：斜坡逼近鍵盤指令
        self.v_ref += np.clip(self.v_cmd - self.v_ref, -self.v_slew * MPC_TS, self.v_slew * MPC_TS)
        if self.v_ref == self.v_cmd:
            self.v_slew = V_SLEW                 # 起立後的快速斜坡用完就恢復
        self.yaw_rate_ref += np.clip(self.yaw_rate_cmd - self.yaw_rate_ref,
                                     -YAW_RATE_SLEW * MPC_TS, YAW_RATE_SLEW * MPC_TS)

        # 位置誤差 = 實際位移 - 參考位移
        if TRACK_POSITION:
            self.pos = float(np.clip(self.pos + (v - self.v_ref) * MPC_TS, -POS_LIMIT_M, POS_LIMIT_M))
        else:
            self.pos = 0.0

        # yaw：目標跟著 yaw rate 參考走
        psi = math.radians(s.yaw_deg) * YAW_SIGN
        psi_dot_raw = math.radians(s.yaw_rate_dps) * YAW_SIGN
        self.psi_dot = YAW_RATE_LPF_ALPHA * psi_dot_raw + (1.0 - YAW_RATE_LPF_ALPHA) * self.psi_dot
        if self.psi_target is None:
            self.psi_target = psi
        self.psi_target = wrap_pi(self.psi_target + self.yaw_rate_ref * MPC_TS)
        psi_err = wrap_pi(psi - self.psi_target)

        # 持續阻力前饋 (斜坡 / 頂到障礙)
        if resist_ff:
            self.theta_ff = self.resist.update(v, self.v_ref, u_total, l)
        else:
            self.resist.reset()
            self.theta_ff = 0.0

        # 平衡點補償 (扣掉前饋後還剩的慢速偏差)
        if THETA_OFF_KI > 0.0 and abs(math.degrees(theta_pend - self.theta_ff)) < THETA_OFF_FREEZE_DEG:
            lim = math.radians(THETA_OFF_LIMIT_DEG)
            self.theta_off = float(np.clip(self.theta_off - THETA_OFF_KI * (v - self.v_ref) * MPC_TS, -lim, lim))

        x0 = np.array([self.pos, v, theta_pend - self.theta_bias, omega_pend, psi_err, self.psi_dot])
        return x0, {"theta_body": theta_body, "theta_pend": theta_pend, "v": v, "psi_err": psi_err}

    def link_delay(self, s: TeensyState, dropped: int, solve_s: float):
        """延遲補償時間 = 求解時間 + 固定通訊延遲 + 積壓的封包"""
        backlog_s = 0.0
        if dropped > 0 and self.t_teensy_prev is not None:
            backlog_s = max(0.0, (s.t_ms - self.t_teensy_prev) * 1e-3 - MPC_TS)
        self.t_teensy_prev = s.t_ms
        return min(DELAY_CAP_S, solve_s + FIXED_LINK_DELAY_S + backlog_s)


class ResistanceEstimator:
    """
    外加的水平阻力 F (往後為正) 與抵抗它需要的前傾角。
      準靜態：(輪子以上 + 輪子 + 輪慣量等效質量) · a = 輪扭矩合計 / r - F
      -> F = u / r - M·a，低通 RESIST_TAU_S
      平衡：m·g·l·sin(θ) = F·r  ->  θ_ff = asin(F·r / (m·g·l))
    平地上 F ≈ 0 (加速用掉的扭矩已經扣掉)，所以平常不影響平衡。
    """

    def __init__(self, params, m_above):
        self.r, self.g, self.m = params.r, params.g, m_above
        self.M = m_above + params.m_w + params.I_w / params.r**2
        self.reset()

    def reset(self):
        self.force = 0.0
        self.v_prev = None
        self.acc = 0.0

    def update(self, v, v_ref, u_total, l):
        """v：輪速，v_ref：速度參考 (m/s)，u_total：上一拍送出的兩輪扭矩合計 (Nm)，l：擺長 -> 前饋前傾角 (rad)"""
        if self.v_prev is None:
            self.v_prev = v
        self.acc += 0.5 * ((v - self.v_prev) / MPC_TS - self.acc)       # 微分後先輕微低通
        self.v_prev = v
        stuck = (abs(v_ref) > RESIST_MIN_VREF and v * v_ref >= 0.0
                 and abs(v) < RESIST_STUCK_RATIO * abs(v_ref))
        # 被擋住：更新估計值；還在走但沒被擋住：維持 (推上去的途中不要放掉)；沒有速度指令：慢慢歸零
        k = MPC_TS / (RESIST_TAU_S + MPC_TS)
        if stuck:
            self.force += k * (u_total / self.r - self.M * self.acc - self.force)
        elif abs(v_ref) <= RESIST_MIN_VREF:
            self.force -= k * self.force
        f = math.copysign(max(abs(self.force) - RESIST_DEADBAND_N, 0.0), self.force)
        if f * v_ref < 0.0:                      # 只補「擋住前進方向」的阻力
            f = 0.0
        s = f * self.r / (self.m * self.g * max(l, 0.05))
        lim = math.sin(math.radians(RESIST_LEAN_MAX_DEG))
        return math.asin(float(np.clip(s, -lim, lim)))


class LiftDetector:
    """
    輪子離地偵測 (車被抬起、或之後的跳躍)：
      著地時，輪扭矩要推動整台車，輪子加速度很小；離地時輪子只剩自己的慣量，同樣扭矩會讓它猛轉。
      所以比較「量到的輪子加速度」和「最近的扭矩在著地時最多能造成的加速度」。
    扭矩到馬達有約 24 ms 延遲，所以門檻用最近 4 拍的最大扭矩。
    """

    def __init__(self, wheel_radius_m):
        self.r = wheel_radius_m
        self.reset()

    def reset(self):
        self.v_prev = None
        self.u_hist = [0.0] * 4
        self.count = 0
        self.fz_count = 0
        self.acc = (0.0, 0.0)

    def update(self, s: TeensyState, u_l, u_r, fz=None):
        """回傳 True = 判定離地。u_l / u_r 是這一拍要送出的扭矩，fz = (左腿, 右腿) 受力 (沒有就 None)"""
        v = (math.radians(s.vL_dps) * self.r, math.radians(s.vR_dps) * self.r)
        self.u_hist = self.u_hist[1:] + [max(abs(u_l), abs(u_r))]
        if self.v_prev is None:
            self.v_prev = v
        self.acc = tuple((a - b) / MPC_TS for a, b in zip(v, self.v_prev))
        self.v_prev = v
        if fz is not None:                       # 有腿受力就只用腿受力 (加速度判斷在腿動作時會誤判)
            self.fz_count = self.fz_count + 1 if max(fz) < LIFT_FZ_N else 0
            return self.fz_count >= LIFT_FZ_TICKS
        limit = LIFT_ACC_BASE + LIFT_ACC_PER_NM * max(self.u_hist)
        self.count = self.count + 1 if max(abs(a) for a in self.acc) > limit else 0
        return self.count >= LIFT_TICKS


# ======================================================================= CSV 記錄
LOG_COLUMNS = [
    "seq", "t_wall_s", "t_teensy_ms", "pitch_deg", "pitch_rate_dps",
    "vL_dps", "vR_dps", "v_mps", "pos_m", "yaw_deg", "yaw_rate_dps", "psi_err_rad",
    "u_l", "u_r", "u_l_applied", "u_r_applied",
    "delay_ms", "solve_total_ms", "solve_qp_ms", "dropped", "rebuilt", "status",
    "iL_A", "iR_A", "cmdL_A", "cmdR_A", "wL_raw_dps", "wR_raw_dps", "motor_fresh",
    "theta_off_deg", "theta_ff_deg", "resist_N", "theta_pend_deg", "v_ref", "yaw_rate_ref",
    "mode", "standup_state", "standup_wheel", "jump_state",
    # 姿態層
    "posture_on", "level_body", "roll_deg", "ground_h_cmd_m", "h_m", "phi_deg", "lean_deg", "phi_ground_deg",
    "delta_cmd_deg", "delta_meas_deg", "l_fk_m", "l_bin_m",
    "hipL_cmd", "kneeL_cmd", "hipR_cmd", "kneeR_cmd",
    "hipL_dps", "kneeL_dps", "hipR_dps", "kneeR_dps",
    "hipL_meas", "kneeL_meas", "hipR_meas", "kneeR_meas",
    # 腿的受力 (關節電流估計，著地時每腿約 +31 N、離地約 -15 N) / 離地偵測
    "hipL_A", "kneeL_A", "hipR_A", "kneeR_A", "leg_fz_L", "leg_fz_R", "leg_fx_L", "leg_fx_R",
    "wheel_acc_L", "wheel_acc_R", "lift_count",
]


class CsvLog:
    def __init__(self, path):
        self.f = open(path, "w", newline="")
        self.w = csv.DictWriter(self.f, fieldnames=LOG_COLUMNS, extrasaction="raise")
        self.w.writeheader()
        self.n = 0

    def write(self, row: dict):
        self.w.writerow(row)
        self.n += 1
        if self.n % LOG_FLUSH_EVERY == 0:
            self.f.flush()

    def close(self):
        self.f.close()


def fmt(x, digits=4):
    return "" if x is None else f"{x:.{digits}f}"


# ======================================================================= 主程式
class Bridge:
    def __init__(self, ser):
        self.link = TeensyLink(ser)
        self.keyboard = Keyboard()
        params = RobotParams()
        print("[bridge] 建立各腿長的平衡 MPC (含暖機) ...")
        self.mpc = BalanceMPCBank(params, N=MPC_N, Ts=MPC_TS)
        self.est = StateEstimator(params, MP.m_total)
        self.lift = LiftDetector(params.r)
        self.posture = PostureController(Ts=POSTURE_TS)
        self.log = CsvLog(LOG_PATH)

        self.posture_on = False      # Teensy 回覆 A,p,1 後才開始送 J
        self.posture_req = False
        self.wheels_requested = False
        self.legs_standing = False   # 腿在站姿 (1 自鎖或起立完成) 才跑姿態層；7 收到趴姿後為 False
        self.mode = "balance"        # balance / standup_wait / standup (見檔頭說明)
        self.standup = None          # 起立中的 StandUpSequence
        self.standup_ready = False   # Teensy 已回覆 A,g,1 (起立模式：放寬傾倒保護)
        self.standup_cfg = StandUpConfig()
        self.jump = None             # 跳躍中的 JumpSequence
        self.jump_cfg = JumpConfig()
        self.fz = None               # 這一拍的 (左腿, 右腿) 垂直受力 N；韌體沒送關節電流時為 None
        self.resist_on = RESIST_FF_DEFAULT   # 頂坡阻力前饋 (按 r 開 / 關)
        self.fx = None               # 同上，水平受力 (往前為正；輪子被斜坡擋住時變負)
        self.plan = BalancePlan(Ts=MPC_TS)
        self.solve_s = 0.001
        self.seq = 0
        self.last_rx_time = time.time()
        self.warned_timeout = False
        self.t_start = time.time()
        self.last_mismatch_warn = 0.0

    # ------------------------------------------------------------ 主迴圈
    def run(self):
        print(KEY_HELP)
        print(f"[bridge] 資料將同時記錄到 {LOG_PATH}")
        print("[bridge] 開始運行，Ctrl+C 結束")
        try:
            while True:
                for kind, value in self.keyboard.events():
                    if kind == "system":
                        self.on_system_command(value)
                    else:
                        self.on_key(value)

                state, dropped = self.read_teensy()
                if state is None:
                    self.check_link_timeout()
                    continue
                self.last_rx_time = time.time()
                self.warned_timeout = False
                self.control_step(state, dropped)
        except KeyboardInterrupt:
            self.emergency_stop()
        finally:
            self.link.ser.close()
            self.log.close()
            print(f"[bridge] 資料已存至 {LOG_PATH}")

    def read_teensy(self):
        """讀出所有行：A 封包立即處理，S 封包只留最新一筆 (回傳被丟棄的筆數)"""
        state, dropped = None, 0
        for line in self.link.read_lines():
            ack = parse_ack_line(line)
            if ack is not None:
                self.on_ack(*ack)
                continue
            s = parse_state_line(line)
            if s is not None:
                if state is not None:
                    dropped += 1
                state = s
        return state, dropped

    def warn_joint_mismatch(self, delta_meas):
        err = math.degrees(delta_meas - self.posture.delta)
        if abs(err) > JOINT_MISMATCH_DEG and time.time() - self.last_mismatch_warn > 1.0:
            self.last_mismatch_warn = time.time()
            print(f"[bridge] 警告：實際關節角算出的重心偏角和指令差 {err:+.1f}°，"
                  f"檢查關節是否卡住、或 S 封包的關節角座標是否和自鎖角一致")

    def check_link_timeout(self):
        if self.wheels_requested and not self.warned_timeout and time.time() - self.last_rx_time > MPC_TIMEOUT_S:
            print("[bridge] !!! 已送出啟動指令，但一段時間沒收到姿態資料，"
                  "請確認 Teensy 是否已自鎖關節、序列埠是否正確 !!!")
            self.warned_timeout = True

    # ------------------------------------------------------------ 每 10 ms 的控制
    def control_step(self, s: TeensyState, dropped: int):
        # 1. 實際關節角 -> 重心偏角 / 擺長 (舊韌體沒有關節角時用姿態層的指令值)
        if s.joints_deg is not None:
            body = body_state_from_joints(s.joints_deg)
            delta_meas, l_fk = body["delta"], body["l"]
            if self.mode == "balance":               # 起立 / 跳躍時腿本來就會落後軌跡
                self.warn_joint_mismatch(delta_meas)
        else:
            delta_meas, l_fk = self.posture.delta, self.posture.l_fk

        # 2. 狀態估測 (含腿受力：扣掉上一拍送出的輪扭矩的反作用)
        x0, aux = self.est.update(s, delta_meas - DELTA_LOCK, sum(self.link.u_sent), l_fk,
                                  resist_ff=(self.resist_on and self.mode == "balance" and self.legs_standing))
        self.fx = self.fz = None
        if s.joint_current_A is not None and s.joints_deg is not None:
            (fx_l, fz_l), (fx_r, fz_r) = legs_ground_force_xz(s.joints_deg, s.joint_current_A, aux["theta_body"],
                                                              self.link.u_sent)
            self.fx, self.fz = (fx_l, fx_r), (fz_l, fz_r)

        if self.mode in ("standup_wait", "standup"):
            self.standup_step(s, x0, aux, dropped, delta_meas, l_fk)
            return
        if self.mode == "jump":
            self.jump_step(s, x0, aux, dropped, delta_meas, l_fk)
            return
        if abs(aux["theta_pend"]) > math.radians(THETA_PEND_CUTOFF_DEG):
            self.link.send_torque(0.0, 0.0)
            self.link.send_command("d")
            self.wheels_requested = False
            print(f"[bridge] !!! 倒單擺角 {math.degrees(aux['theta_pend']):+.0f}° 超過 {THETA_PEND_CUTOFF_DEG:.0f}°，"
                  f"已關閉輪子。趴著時請用 7 起立，不要直接按 2 !!!")
            return

        # 3. 姿態層：用上一拍平衡 MPC 的預測 (腿站起來之後才跑)
        if self.posture_on and self.legs_standing:
            self.plan.theta_offset = self.est.theta_bias
            meas = PostureMeasurement(
                pitch=aux["theta_body"],
                roll=math.radians(s.roll_deg) if (USE_IMU_ROLL and s.roll_deg is not None) else None,
                joints_deg=s.joints_deg, v=aux["v"], psi_dot=self.est.psi_dot,
                v_ref=self.est.v_ref, psi_dot_ref=self.est.yaw_rate_ref)
            self.posture.update(meas, self.plan)
            self.link.send_joints(self.posture.q_cmd, self.posture.qd_cmd)
            if self.posture.clipped:
                print("[bridge] 警告：IK 夾到可達範圍邊界")
            if self.posture.level_tripped:
                self.posture.level_tripped = False
                print("[bridge] !!! 倒單擺角超過保護值，機身水平已自動關閉 (腿會慢慢回到鎖定偏角)，"
                      "穩定後可按 n 重新開啟 !!!")

        # 4. 平衡層
        u_l, u_r, delay_s, timing = self.balance_mpc(s, x0, dropped, l_fk)
        if self.check_lifted(s, aux, u_l, u_r):
            return
        self.link.send_torque(u_l, u_r)
        self.seq += 1

        # 5. 記錄 / 顯示
        self.write_log(s, x0, aux, u_l, u_r, delay_s, timing, dropped, delta_meas, l_fk)
        if self.seq % PRINT_EVERY == 0:
            self.print_status(s, aux, u_l, u_r, delay_s, timing, dropped)
        self.check_solve(timing)

    def check_lifted(self, s, aux, u_l, u_r):
        """輪子離地 / 輪速失控 -> 扭矩 0 並關輪子，回傳 True"""
        lifted = self.lift.update(s, u_l, u_r, self.fz)
        runaway = abs(aux["v"]) > V_RUNAWAY
        if not (lifted or runaway):
            return False
        self.link.send_torque(0.0, 0.0)
        self.link.send_command("d")
        self.wheels_requested = False
        if not lifted:
            why = f"輪速 {aux['v']:+.2f} m/s 超過 {V_RUNAWAY} m/s"
        elif self.lift.fz_count >= LIFT_FZ_TICKS:
            why = f"兩腿受力都低於 {LIFT_FZ_N:.0f} N"
        else:
            why = f"輪子加速度 {max(map(abs, self.lift.acc)):.0f} m/s² 遠大於著地時的值"
        print(f"[bridge] !!! 輪子離地 (車被抬起？)：{why}，已關閉輪子。放回地上扶正後連按兩次 2 重新啟動 !!!")
        return True

    def balance_mpc(self, s, x0, dropped, l_fk):
        """平衡 / yaw MPC 求解一次 -> (u_l, u_r, delay_s, timing)"""
        X_ref = np.zeros((self.mpc.nx, self.mpc.N))
        X_ref[1, :] = self.est.v_ref
        X_ref[5, :] = self.est.yaw_rate_ref
        delay_s = self.est.link_delay(s, dropped, self.solve_s)
        u0, debug, timing = self.mpc.solve(x0, l_model_from_fk(l_fk), X_ref, delay_s=delay_s)
        if debug is not None:
            self.plan = BalancePlan(X=debug[0], Ts=MPC_TS, theta_offset=self.est.theta_bias)
        self.solve_s = 0.7 * self.solve_s + 0.3 * timing["total_ms"] * 1e-3
        return float(u0[0]), float(u0[1]), delay_s, timing

    def check_solve(self, timing):
        if timing["rebuilt"]:
            print(f"[bridge] !!! 第{self.seq}次求解觸發重新建模 (rebuild_count={self.mpc.rebuild_count})，"
                  f"格點切換時不該發生 !!!")
        if timing["total_ms"] > 8:
            print(f"[bridge] 警告：求解耗時 {timing['total_ms']:.1f}ms，已接近控制週期 {MPC_TS*1000:.0f}ms，"
                  f"建議調小 MPC_N (目前 {self.mpc.N})")

    # ------------------------------------------------------------ 起立
    def start_standup(self):
        """
        連按兩次 7：
          腿在站姿 -> 送 f，關節以自鎖速度收到趴姿 (輪子須關閉)
          腿在趴姿 -> 開姿態模式 -> 起立模式 (g) -> 啟動輪子 (e)，之後由 standup_step 接手
        """
        if self.wheels_requested or self.mode != "balance":
            print("[bridge] 輪子已啟動或正在起立，先連按兩次 0 關閉輪子")
            return
        if self.legs_standing:
            print("[bridge] 收腿到趴姿 (f)。請把車放平在地上，腿到位後再連按兩次 7 起立")
            self.on_system_command("f")
            return
        print("[bridge] ===== 開始起立：腿會快速伸直，輪子會先往後衝，請確認後方淨空 =====")
        self.mode = "standup_wait"
        self.standup = None
        self.standup_ready = False
        if not self.posture_on:
            self.posture_req = True
            self.link.send_command("p")
        self.link.send_command("g")
        self.on_system_command("e")

    def standup_step(self, s, x0, aux, dropped, delta_meas, l_fk):
        """起立期間每 10 ms：腿跟著起立軌跡；輪子先用 PopUpTorque，站穩後交給平衡 MPC"""
        t = s.t_ms * 1e-3
        out = None
        timing = {"total_ms": 0.0, "qp_ms": 0.0, "rebuilt": False, "l_bin": self.mpc.l_active, "status": "standup"}
        delay_s = 0.0
        u_l = u_r = 0.0

        if self.mode == "standup_wait":
            if s.joints_deg is None:
                print("[bridge] !!! S 封包沒有關節角 (舊韌體)，無法起立 !!!")
                self.abort_standup()
                return
            if self.posture_on and self.standup_ready:
                self.standup = StandUpSequence(s.joints_deg, t, self.standup_cfg)
                self.mode = "standup"
                print("[bridge] 起立開始")

        if self.mode == "standup":
            out = self.standup.step(t, aux["theta_pend"], x0[3], aux["v"], s.joints_deg)
            self.link.send_joints({"L": tuple(out.q_deg[0:2]), "R": tuple(out.q_deg[2:4])},
                                  {"L": tuple(out.qd_dps[0:2]), "R": tuple(out.qd_dps[2:4])}, force=True)
            # 起立期間不追位置、不估平衡點偏移：往後衝的距離不要求 MPC 開回去
            self.est.pos = 0.0
            self.est.theta_off = 0.0
            x0[0] = 0.0
            x0[2] = aux["theta_pend"]
            if out.wheel_torque is not None:
                u_l = u_r = 0.5 * out.wheel_torque
                self.mpc.set_applied_u(u_l, u_r)      # 交棒時 MPC 的延遲補償 / 扭矩變化限制接得上
                # 交棒時速度參考從「當下輪速」斜坡降到 0，MPC 才不會為了立刻煞停而大幅前傾
                self.est.v_cmd = 0.0
                self.est.v_ref = aux["v"]
                self.est.v_slew = STANDUP_V_SLEW
            else:
                u_l, u_r, delay_s, timing = self.balance_mpc(s, x0, dropped, l_fk)

        self.link.send_torque(u_l, u_r)
        self.seq += 1
        self.write_log(s, x0, aux, u_l, u_r, delay_s, timing, dropped, delta_meas, l_fk, out)
        if self.seq % 5 == 0 and out is not None:
            print(f"[bridge] 起立 {out.state:<5} 輪子={out.wheel_mode:<5} 倒單擺角={math.degrees(aux['theta_pend']):+6.1f}° "
                  f"機身={math.degrees(aux['theta_body']):+6.1f}° v={aux['v']:+.2f}m/s u={u_l + u_r:+.1f}Nm")

        if self.standup is not None and self.standup.aborted:
            print(f"[bridge] !!! 起立中止：{self.standup.abort_reason} !!!")
            self.abort_standup()
        elif self.standup is not None and self.standup.done:
            self.finish_standup()

    def finish_standup(self):
        self.link.send_command("h")                  # Teensy 傾倒保護回到一般值
        self.legs_standing = True
        self.posture.reset()                         # 姿態層從鎖定姿勢 (= 起立軌跡終點) 接手
        self.est.v_cmd = self.est.yaw_rate_cmd = 0.0
        self.mode = "balance"
        self.standup = None
        print("[bridge] ===== 起立完成，回到一般平衡 (可用 i/k 調高度) =====")

    def abort_standup(self):
        self.link.send_torque(0.0, 0.0)
        self.link.send_command("d")
        self.link.send_command("h")
        self.wheels_requested = False
        self.mode = "balance"
        self.standup = None
        print("[bridge] 輪子已關閉，腿停在目前位置。扶正 / 放回趴姿後：連按兩次 1 自鎖，再連按兩次 7 重試")

    # ------------------------------------------------------------ 跳躍
    def start_jump(self):
        """連按兩次 b：檢查條件 -> 送 y (Teensy 放寬關節速度上限)，收到 A,y,1 後在 balance 模式的下一拍開始"""
        c = self.jump_cfg
        problems = []
        if not self.wheels_requested or self.mode != "balance":
            problems.append("要在平衡中 (輪子已啟動)")
        if not (self.posture_on and self.legs_standing):
            problems.append("要先開姿態模式 (p) 且腿在站姿")
        if self.fz is None:
            problems.append("韌體沒有送關節電流，無法判斷離地 / 著地")
        if abs(self.est.v_ref) > 1e-3 or abs(self.est.yaw_rate_ref) > 1e-3:
            problems.append("速度 / 轉向指令要先歸零 (q)")
        if problems:
            print("[bridge] 不能跳躍：" + "；".join(problems))
            return
        print("[bridge] ===== 準備跳躍：蹲下 -> 蹬地 -> 收腿 -> 著地，請確認上方與周圍淨空 =====")
        self.mode = "jump_wait"
        self.link.send_command("y")

    def jump_step(self, s, x0, aux, dropped, delta_meas, l_fk):
        """跳躍期間每 10 ms：腿跟著跳躍軌跡；輪子平衡 MPC 或扭矩 0"""
        t = s.t_ms * 1e-3
        c = self.jump_cfg
        if self.jump is None:
            if abs(aux["theta_pend"]) > math.radians(c.start_max_deg) or abs(aux["v"]) > c.start_max_v:
                print(f"[bridge] 車子還沒站穩 (倒單擺角 {math.degrees(aux['theta_pend']):+.1f}°、"
                      f"v {aux['v']:+.2f} m/s)，跳躍取消")
                self.end_jump()
                return
            self.jump = JumpSequence(s.joints_deg, t, c)
            print("[bridge] 跳躍開始")
        fz_total = sum(self.fz) if self.fz is not None else 0.0
        out = self.jump.step(t, aux["theta_pend"], fz_total, s.joints_deg)
        self.link.send_joints({"L": tuple(out.q_deg[0:2]), "R": tuple(out.q_deg[2:4])},
                              {"L": tuple(out.qd_dps[0:2]), "R": tuple(out.qd_dps[2:4])}, force=True)

        timing = {"total_ms": 0.0, "qp_ms": 0.0, "rebuilt": False, "l_bin": self.mpc.l_active, "status": "jump"}
        delay_s = 0.0
        if out.handoff:
            # 著地：MPC 的扭矩歷史從 0 開始，速度參考從當下輪速斜坡降到 0，不追騰空前的位置
            self.mpc.set_applied_u(0.0, 0.0)
            self.est.pos = 0.0
            self.est.v_ref = aux["v"]
            self.est.v_slew = STANDUP_V_SLEW
            x0[0] = 0.0
        if out.wheel == "mpc":
            u_l, u_r, delay_s, timing = self.balance_mpc(s, x0, dropped, l_fk)
            if out.wheel_limit is not None:              # 剛著地：先限制扭矩
                lim = 0.5 * out.wheel_limit
                u_l, u_r = float(np.clip(u_l, -lim, lim)), float(np.clip(u_r, -lim, lim))
                self.mpc.set_applied_u(u_l, u_r)
        else:
            u_l = u_r = 0.0
            self.mpc.set_applied_u(0.0, 0.0)
        self.link.send_torque(u_l, u_r)
        self.seq += 1
        self.write_log(s, x0, aux, u_l, u_r, delay_s, timing, dropped, delta_meas, l_fk, jump_out=out)
        if out.state in ("THRUST", "FLIGHT") or self.seq % 10 == 0:
            fz_txt = "" if self.fz is None else f" 腿受力={self.fz[0]:+.0f}/{self.fz[1]:+.0f}N"
            print(f"[bridge] 跳躍 {out.state:<6} 倒單擺角={math.degrees(aux['theta_pend']):+6.1f}° "
                  f"v={aux['v']:+.2f}m/s u={u_l + u_r:+.1f}Nm{fz_txt}")

        if self.jump.aborted:
            print(f"[bridge] !!! 跳躍中止：{self.jump.abort_reason}，已關閉輪子 !!!")
            self.link.send_torque(0.0, 0.0)
            self.link.send_command("d")
            self.wheels_requested = False
            self.end_jump()
        elif self.jump.done:
            ft = self.jump.flight_time
            if self.jump.no_liftoff:
                print("[bridge] ===== 沒有跳起來 (蹬地結束時腿受力沒有掉下來)，已站回鎖定高度。"
                      "看 CSV 的 *_meas 是否跟得上 *_cmd =====")
            else:
                print(f"[bridge] ===== 跳躍完成" + (f"，騰空約 {ft*1000:.0f} ms" if ft else "") + " =====")
            self.end_jump()

    def end_jump(self):
        """回到一般平衡：Teensy 關節速度上限恢復，姿態層從鎖定姿勢 (= 跳躍終點) 接手"""
        self.link.send_command("h")
        self.mode = "balance"
        self.jump = None
        self.posture.reset()
        self.lift.reset()

    # ------------------------------------------------------------ 按鍵
    def on_system_command(self, cmd):
        if cmd == "standup":
            self.start_standup()
            return
        if cmd == "jump":
            self.start_jump()
            return
        if cmd == "d" and self.mode != "balance":
            self.mode = "balance"
            self.standup = None
            self.jump = None
            self.link.send_command("h")
        if cmd == "e":                           # 啟動輪子：狀態估測與 MPC 歷史從零開始
            self.mpc.set_applied_u(0.0, 0.0)
            self.est.reset()
            self.lift.reset()
            self.last_rx_time = time.time()
            self.wheels_requested = True
        if cmd in ("d", "u"):
            self.wheels_requested = False
        if cmd in ("l", "f", "u"):               # 自鎖 (站姿 / 趴姿) / 解鎖：Teensy 端姿態模式會關閉
            self.posture_on = False
            self.legs_standing = (cmd == "l")
            self.posture.reset()
            self.link.q_sent = None
        self.link.send_command(cmd)

    def on_key(self, k):
        est, post = self.est, self.posture
        # ---- 移動 (左手) ----
        if k in ("w", "s"):
            est.v_cmd = float(np.clip(est.v_cmd + (V_STEP if k == "w" else -V_STEP), -V_MAX, V_MAX))
            print(f"[bridge] 速度指令 {est.v_cmd:+.2f} m/s")
        elif k in ("a", "d"):
            step = YAW_RATE_STEP if k == "a" else -YAW_RATE_STEP
            est.yaw_rate_cmd = float(np.clip(est.yaw_rate_cmd + step, -YAW_RATE_MAX, YAW_RATE_MAX))
            turn = "左轉" if est.yaw_rate_cmd > 0 else "右轉" if est.yaw_rate_cmd < 0 else "直行"
            print(f"[bridge] yaw rate 指令 {est.yaw_rate_cmd:+.2f} rad/s ({turn})")
        elif k == "q":
            est.v_cmd = est.yaw_rate_cmd = 0.0
            print("[bridge] 停止：速度 / yaw rate 指令歸零")
        # ---- 姿態 (右手) ----
        elif k in ("i", "k"):
            post.nudge_height(H_STEP_M if k == "i" else -H_STEP_M)
            print(f"[bridge] 離地高度目標 {post.ground_height*1000:.0f} mm")
        elif k in ("j", "l"):                    # roll 正 = 左側抬高；j 往左傾 = 左側降低 = roll 減少
            post.nudge_roll(math.radians(-ROLL_STEP_DEG if k == "j" else ROLL_STEP_DEG))
            print(f"[bridge] roll 目標 {math.degrees(post.roll_cmd):+.0f}° (正 = 左側高)")
        elif k == "o":
            post.go_home()
            print("[bridge] 姿態目標回鎖定 (高度 / roll 歸位)")
        elif k == "p":
            self.posture_req = not self.posture_on
            self.link.send_command("p")
        elif k == "t":
            post.auto_lean = not post.auto_lean
            print(f"[bridge] 自動過彎傾斜 {'開' if post.auto_lean else '關'}")
        elif k == "n":
            post.level_body = not post.level_body
            print(f"[bridge] 機身水平 {'開 (腿自動擺動，機身 pitch 保持 0)' if post.level_body else '關 (重心偏角固定)'}")
        elif k == "r":
            self.resist_on = not self.resist_on
            print(f"[bridge] 頂坡阻力前饋 {'開 (有速度指令但被擋住時才會前傾)' if self.resist_on else '關'}")
        elif k == "h":
            print(KEY_HELP)

    # ------------------------------------------------------------ Teensy 回覆
    def on_ack(self, cmd, ok):
        if cmd in ("F", "T"):
            if cmd == "F":
                print("[bridge] !!! Teensy 傾倒保護觸發，輪子已關閉 (重新扶正後連按兩次 2 啟動) !!!")
            else:
                print("[bridge] !!! Teensy 判定 PC 逾時，輪子已關閉 !!!")
            self.wheels_requested = False
            if self.mode != "balance":
                print("[bridge] !!! 起立 / 跳躍中止 !!!")
                self.mode = "balance"
                self.standup = None
                self.jump = None
        elif cmd == "g":
            if ok:
                self.standup_ready = True
            else:
                print("[bridge] <- 起立模式被拒絕 (需先連按兩次 1 自鎖)，起立取消")
                self.abort_standup()
        elif cmd == "y":
            if ok and self.mode == "jump_wait":
                self.mode = "jump"
                self.jump = None             # 下一拍 jump_step 檢查站穩後建立 JumpSequence
            elif not ok:
                print("[bridge] <- 跳躍模式被拒絕 (需自鎖、姿態模式開、輪子啟動)，跳躍取消")
                self.mode = "balance"
        elif cmd == "J":
            print("[bridge] !!! Teensy 讀不到關節角，姿態模式已關閉，關節停在原地 !!!")
            self.posture_on = False
        elif cmd == "p":
            if ok:
                self.posture_on = self.posture_req
                if self.posture_on and self.legs_standing:
                    self.link.send_joints(self.posture.q_cmd, force=True)
                elif self.posture_on and self.mode == "balance":
                    print("[bridge] 腿還在趴姿，姿態層不會動腿 (要站起來請連按兩次 7)")
                print(f"[bridge] <- 姿態控制 {'開啟' if self.posture_on else '關閉 (關節停在目前角度)'}")
            else:
                print("[bridge] <- 姿態控制被拒絕 (關節需先自鎖：連按兩次 1)")
        else:
            print(f"[bridge] <- Teensy 回覆 '{cmd}': {'已執行' if ok else '被拒絕 (看 Teensy Serial 訊息)'}")
            if cmd == "e" and not ok:
                self.wheels_requested = False
                if self.mode != "balance":
                    print("[bridge] 輪子啟動被拒絕，起立取消")
                    self.mode = "balance"
                    self.link.send_command("h")

    def emergency_stop(self):
        print("\n[bridge] 收到 Ctrl+C，送出扭矩=0 並關閉輪子後結束")
        try:
            self.link.send_torque(0.0, 0.0)
            for _ in range(3):
                self.link.send_command("d")
                time.sleep(0.02)
        except Exception:
            pass

    # ------------------------------------------------------------ 輸出
    def write_log(self, s, x0, aux, u_l, u_r, delay_s, timing, dropped, delta_meas, l_fk, standup_out=None,
                  jump_out=None):
        post = self.posture
        u_l_app = friction_ff(u_l, s.vL_dps, FRICTION_LEFT_NM)     # 僅供記錄，絕不可回寫進 mpc.set_applied_u
        u_r_app = friction_ff(u_r, s.vR_dps, FRICTION_RIGHT_NM)
        motor = s.motor if s.motor is not None else (None,) * 7
        joints = s.joints_deg if s.joints_deg is not None else (None,) * 4
        traj_out = standup_out if standup_out is not None else jump_out
        if traj_out is not None:
            q_cmd, qd_cmd = tuple(traj_out.q_deg), tuple(traj_out.qd_dps)
        else:
            q_cmd = (*post.q_cmd["L"], *post.q_cmd["R"])
            qd_cmd = (*post.qd_cmd["L"], *post.qd_cmd["R"])
        row = {
            "seq": self.seq, "t_wall_s": fmt(time.time() - self.t_start), "t_teensy_ms": s.t_ms,
            "pitch_deg": fmt(s.pitch_deg), "pitch_rate_dps": fmt(s.pitch_rate_dps),
            "vL_dps": fmt(s.vL_dps), "vR_dps": fmt(s.vR_dps), "v_mps": fmt(aux["v"], 5), "pos_m": fmt(x0[0], 5),
            "yaw_deg": fmt(s.yaw_deg), "yaw_rate_dps": fmt(s.yaw_rate_dps), "psi_err_rad": fmt(aux["psi_err"], 5),
            "u_l": fmt(u_l, 5), "u_r": fmt(u_r, 5), "u_l_applied": fmt(u_l_app, 5), "u_r_applied": fmt(u_r_app, 5),
            "delay_ms": fmt(delay_s * 1000, 2), "solve_total_ms": fmt(timing["total_ms"], 3),
            "solve_qp_ms": fmt(timing["qp_ms"], 3), "dropped": dropped, "rebuilt": int(timing["rebuilt"]),
            "status": timing.get("status", ""),
            "iL_A": fmt(motor[0], 3), "iR_A": fmt(motor[1], 3), "cmdL_A": fmt(motor[2], 3), "cmdR_A": fmt(motor[3], 3),
            "wL_raw_dps": fmt(motor[4], 3), "wR_raw_dps": fmt(motor[5], 3),
            "motor_fresh": "" if motor[6] is None else int(motor[6]),
            "theta_off_deg": fmt(math.degrees(self.est.theta_off), 3),
            "theta_ff_deg": fmt(math.degrees(self.est.theta_ff), 3), "resist_N": fmt(self.est.resist.force, 2),
            "theta_pend_deg": fmt(math.degrees(aux["theta_pend"]), 3),
            "v_ref": fmt(self.est.v_ref, 3), "yaw_rate_ref": fmt(self.est.yaw_rate_ref, 3),
            "mode": self.mode,
            "standup_state": "" if standup_out is None else standup_out.state,
            "standup_wheel": "" if standup_out is None else standup_out.wheel_mode,
            "jump_state": "" if jump_out is None else jump_out.state,
            "posture_on": int(self.posture_on), "level_body": int(post.level_body), "roll_deg": fmt(s.roll_deg, 3),
            "ground_h_cmd_m": fmt(post.ground_height), "h_m": fmt(post.z[0]),
            "phi_deg": fmt(math.degrees(post.z[2]), 3), "lean_deg": fmt(math.degrees(post.lean), 3),
            "phi_ground_deg": fmt(math.degrees(post.phi_ground), 3),
            "delta_cmd_deg": fmt(math.degrees(post.delta), 3), "delta_meas_deg": fmt(math.degrees(delta_meas), 3),
            "l_fk_m": fmt(l_fk), "l_bin_m": fmt(timing["l_bin"], 3),
        }
        for name, val in zip(("hipL", "kneeL", "hipR", "kneeR"), q_cmd):
            row[f"{name}_cmd"] = fmt(val, 3)
        for name, val in zip(("hipL", "kneeL", "hipR", "kneeR"), qd_cmd):
            row[f"{name}_dps"] = fmt(val, 2)
        for name, val in zip(("hipL", "kneeL", "hipR", "kneeR"), joints):
            row[f"{name}_meas"] = fmt(val, 3)
        if s.joint_current_A is not None:
            for name, val in zip(("hipL", "kneeL", "hipR", "kneeR"), s.joint_current_A):
                row[f"{name}_A"] = fmt(val, 3)
        if self.fz is not None:
            row["leg_fz_L"], row["leg_fz_R"] = fmt(self.fz[0], 1), fmt(self.fz[1], 1)
            row["leg_fx_L"], row["leg_fx_R"] = fmt(self.fx[0], 1), fmt(self.fx[1], 1)
        row["wheel_acc_L"], row["wheel_acc_R"] = fmt(self.lift.acc[0], 2), fmt(self.lift.acc[1], 2)
        row["lift_count"] = self.lift.count
        self.log.write(row)

    def print_status(self, s, aux, u_l, u_r, delay_s, timing, dropped):
        note = f"  (丟棄{dropped}筆過期資料)" if dropped > 0 else ""
        print(f"[{self.seq}] pitch={s.pitch_deg:+.2f}deg  倒單擺角={math.degrees(aux['theta_pend']):+.2f}deg  "
              f"v={aux['v']:+.3f}m/s  uL={u_l:+.3f} uR={u_r:+.3f}Nm  yawerr={math.degrees(aux['psi_err']):+.1f}deg  "
              f"delay={delay_s*1000:.0f}ms  solve={timing['total_ms']:.2f}ms{note}")
        if self.posture_on:
            post = self.posture
            print(f"      姿態 離地={(post.z[0] + WHEEL_RADIUS)*1000:.0f}mm "
                  f"roll={math.degrees(post.z[2]):+.1f}° 傾斜={math.degrees(post.lean):+.1f}° "
                  f"坡度={math.degrees(post.phi_ground):+.1f}° delta={math.degrees(post.delta):+.1f}° "
                  f"l={post.l_fk*1000:.0f}mm (模型格點 {timing['l_bin']:.2f})"
                  f"{' [凍結]' if post.held else ''}{'' if post.level_body else ' [機身水平關]'}")


def main():
    print(f"[bridge] 開啟序列埠 {MPC_PORT} @ {MPC_BAUD} baud ...")
    ser = serial.Serial(MPC_PORT, MPC_BAUD, timeout=0.05)
    time.sleep(1.0)
    Bridge(ser).run()


if __name__ == "__main__":
    main()
