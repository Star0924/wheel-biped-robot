import csv
import math
import sys
import time
import datetime
import numpy as np
import serial

from wbr_mpc import RobotParams
from balance_bank import BalanceMPCBank, l_model_from_fk
from posture_ctrl import PostureController
from leg_model import DELTA_LOCK, H_LOCK

try:
    import msvcrt
except ImportError:
    msvcrt = None
    import select

# ================= 使用者需要確認/調整的設定 =================
MPC_PORT = "COM6"
MPC_BAUD = 2000000

PITCH_SIGN = -1.0
YAW_SIGN = +1.0
ROLL_SIGN = -1.0           # 左側抬高時 roll 要為正；方向反了改 -1 (見 README 的上機檢查)

# ---- 姿態層 (上層 MPC) ----
POSTURE_DIV = 2            # 每 2 拍 (20 ms) 跑一次姿態 MPC
POSTURE_TS = 0.02
H_STEP_M = 0.01            # w/s 每按一次改變的高度
ROLL_STEP_DEG = 2.0        # a/f 每按一次改變的 roll
JOINT_SEND_EPS_DEG = 0.05  # 關節目標變化小於此值就不重送
USE_IMU_ROLL = True        # 用 IMU roll 估地面坡度 (舊韌體沒有 roll 欄位時自動停用)

# ---- 速度 / 轉向指令 (鍵盤) ----
V_STEP = 0.05              # i/k 每按一次改變的前進速度 (m/s)
YAW_RATE_STEP = 0.2        # j/n 每按一次改變的 yaw rate (rad/s)
V_MAX, YAW_RATE_MAX = 0.6, 1.5
V_SLEW = 0.5               # m/s^2：速度參考斜坡，避免階躍造成大 pitch
YAW_RATE_SLEW = 2.0        # rad/s^2

MPC_TIMEOUT_S = 0.3
PRINT_EVERY = 20

MPC_N = 8                 # 預測步數
MPC_TS = 0.01              # MPC 控制週期

FIXED_LINK_DELAY_S = 0.024 # 狀態取樣週期
DELAY_CAP_S = 0.050

FRICTION_LEFT_NM  = 0.25     # 摩擦前饋
FRICTION_RIGHT_NM = 0.25     # 摩擦前饋
FRICTION_SPEED_EPS_DPS = 20.0   
FRICTION_CMD_EPS_NM    = 0.12

OMEGA_LPF_ALPHA = 0.7      # pitch_rate 一階低通
YAW_RATE_LPF_ALPHA = 0.85  # yaw rate 一階低通

TRACK_POSITION = True

# [OPT] 平衡點 (pitch 零點 / 重心偏移) 慢速補償：theta_off 以輪速積分，夾限、傾斜過大時凍結
THETA_OFF_KI = 0.1               # 0 = 關閉；模擬中 0.1~0.2 可降低位置游走，過大反而拖慢
THETA_OFF_LIMIT_DEG = 3.0
THETA_OFF_FREEZE_DEG = 6.0
POS_LIMIT_M = 0.4


LOG_PATH = f"mpc_bridge_log_{datetime.datetime.now():%Y%m%d_%H%M%S}.csv"
LOG_FLUSH_EVERY = 20


COMMAND_KEYS = "dluzxc69"
KEY_HELP = (
    "[bridge] 按鍵：  e 啟動輪子   d 關閉輪子   l 關節自鎖   u 關節解鎖\n"
    "                z 偏航歸零   x XY歸零     c 加速度校正(輪子須關閉)   6/9 六軸/九軸\n"
    "         姿態： p 姿態控制開/關 (需先 l、e)   w/s 高度 +/-1cm   a/f roll +/-2°\n"
    "                r 姿態回鎖定 (高度/roll 歸位)   t 自動過彎傾斜開/關\n"
    "         移動： i/k 前進速度 +/-   j/n 左轉/右轉 yaw rate +/-   b 停止 (v、yaw rate 歸零)\n"
    "                h 顯示說明"
)


def parse_state_line(line: str):
    parts = line.strip().split(",")
    if len(parts) not in (8, 15, 17) or parts[0] != "S":
        return None
    try:
        return (int(parts[1]), *[float(x) for x in parts[2:]])
    except ValueError:
        return None


def parse_ack_line(line: str):
    parts = line.strip().split(",")
    if len(parts) != 3 or parts[0] != "A" or len(parts[1]) != 1:
        return None
    try:
        return parts[1], int(parts[2])
    except ValueError:
        return None


class CmdSender:
    def __init__(self, ser):
        self.ser = ser
        self.seq = 0

    def send(self, cmd: str):
        self.seq += 1
        self.ser.write(f"C,{self.seq},{cmd}\n".encode("ascii"))
        print(f"[bridge] -> 送出指令 '{cmd}'")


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


def wrap_pi(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def friction_ff(u_wheel_nm: float, speed_dps: float, fc_nm: float) -> float:
    dir_speed = math.tanh(speed_dps / FRICTION_SPEED_EPS_DPS)
    dir_cmd = math.tanh(u_wheel_nm / FRICTION_CMD_EPS_NM)
    w = abs(dir_speed)
    return u_wheel_nm + fc_nm * (w * dir_speed + (1.0 - w) * dir_cmd)


def estimate_applied(u_l: float, u_r: float, vL_dps: float, vR_dps: float):
    aL = friction_ff(u_l, vL_dps, FRICTION_LEFT_NM)
    aR = friction_ff(u_r, vR_dps, FRICTION_RIGHT_NM)
    return aL, aR


def main():
    print(f"[bridge] 開啟序列埠 {MPC_PORT} @ {MPC_BAUD} baud ...")
    ser = serial.Serial(MPC_PORT, MPC_BAUD, timeout=0.05)
    time.sleep(1.0)

    params = RobotParams()
    print("[bridge] 建立各腿長的平衡 MPC (含暖機) ...")
    mpc = BalanceMPCBank(params, N=MPC_N, Ts=MPC_TS)
    wheel_radius_m = params.r
    posture = PostureController(Ts=POSTURE_TS)
    posture_on = False          # Teensy 回覆 A,p,1 後才開始送 J
    posture_req = False
    jseq = 0
    q_sent = None
    last_X = None
    post_out = None
    v_cmd = yaw_rate_cmd = 0.0          # 鍵盤指令
    v_ref = yaw_rate_ref = 0.0          # 斜坡後實際給 MPC 的參考
    roll_deg = None

    seq = 0
    last_rx_time = time.time()
    warned_timeout = False
    t_wall_start = time.time()

    last_solve_s = 0.001
    t_teensy_prev = None
    omega_filt_prev = 0.0
    psi_dot_filt_prev = 0.0
    pos = 0.0
    theta_off = 0.0
    psi_target = None
    tick = 0

    def send_joints(q, force=False):
        nonlocal jseq, q_sent
        flat = [q["L"][0], q["L"][1], q["R"][0], q["R"][1]]
        if not force and q_sent is not None and max(abs(a - b) for a, b in zip(flat, q_sent)) < JOINT_SEND_EPS_DEG:
            return
        jseq += 1
        ser.write(("J,%d,%.3f,%.3f,%.3f,%.3f\n" % (jseq, *flat)).encode("ascii"))
        q_sent = flat

    sender = CmdSender(ser)
    wheels_requested = False
    print(KEY_HELP)

    print(f"[bridge] 資料將同時記錄到 {LOG_PATH}")
    with open(LOG_PATH, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow([
            "seq", "t_wall_s", "t_teensy_ms", "pitch_deg", "pitch_rate_dps",
            "vL_dps", "vR_dps", "v_mps", "pos_m", "yaw_deg", "yaw_rate_dps", "psi_err_rad",
            "u_l", "u_r", "u_l_applied", "u_r_applied",
            "delay_ms", "solve_total_ms", "solve_qp_ms",
            "dropped", "rebuilt", "status",
            "iL_A", "iR_A", "cmdL_A", "cmdR_A", "wL_raw_dps", "wR_raw_dps", "motor_fresh",
            "theta_off_deg",
            "roll_deg", "posture_on", "h_m", "phi_deg", "lean_deg", "phi_ground_deg", "l_fk_m", "l_bin_m",
            "delta_deg", "hipL_deg", "kneeL_deg", "hipR_deg", "kneeR_deg", "posture_ms", "v_ref", "yaw_rate_ref",
        ])

        print("[bridge] 開始運行，Ctrl+C 結束")
        try:
            while True:
                for k in poll_keys():
                    if k == 'p':
                        posture_req = not posture_on
                        sender.send('p')
                    elif k == 'r':
                        posture.h_cmd, posture.roll_cmd = H_LOCK, 0.0
                        print("[bridge] 姿態目標回鎖定 (高度/roll 歸位)")
                    elif k == 'w':
                        posture.nudge_height(+H_STEP_M); print(f"[bridge] 高度目標 {posture.h_cmd*1000:.0f} mm")
                    elif k == 's':
                        posture.nudge_height(-H_STEP_M); print(f"[bridge] 高度目標 {posture.h_cmd*1000:.0f} mm")
                    elif k == 'a':
                        posture.nudge_roll(math.radians(+ROLL_STEP_DEG)); print(f"[bridge] roll 目標 {math.degrees(posture.roll_cmd):+.0f}°")
                    elif k == 'f':
                        posture.nudge_roll(math.radians(-ROLL_STEP_DEG)); print(f"[bridge] roll 目標 {math.degrees(posture.roll_cmd):+.0f}°")
                    elif k == 't':
                        posture.auto_lean = not posture.auto_lean
                        print(f"[bridge] 自動過彎傾斜 {'開' if posture.auto_lean else '關'}")
                    elif k in ('i', 'k'):
                        v_cmd = max(-V_MAX, min(V_MAX, v_cmd + (V_STEP if k == 'i' else -V_STEP)))
                        print(f"[bridge] 速度指令 {v_cmd:+.2f} m/s")
                    elif k in ('j', 'n'):
                        yaw_rate_cmd = max(-YAW_RATE_MAX, min(YAW_RATE_MAX, yaw_rate_cmd + (YAW_RATE_STEP if k == 'j' else -YAW_RATE_STEP)))
                        print(f"[bridge] yaw rate 指令 {yaw_rate_cmd:+.2f} rad/s")
                    elif k == 'b':
                        v_cmd = yaw_rate_cmd = 0.0
                        print("[bridge] 停止：速度 / yaw rate 指令歸零")
                    elif k == 'e':
                        mpc.set_applied_u(0.0, 0.0)
                        pos = 0.0
                        v_cmd = yaw_rate_cmd = v_ref = yaw_rate_ref = 0.0
                        theta_off = 0.0
                        psi_target = None
                        omega_filt_prev = 0.0
                        psi_dot_filt_prev = 0.0
                        t_teensy_prev = None
                        last_rx_time = time.time()
                        wheels_requested = True
                        sender.send('e')
                    elif k in COMMAND_KEYS:
                        if k in ('d', 'u'):
                            wheels_requested = False
                        if k in ('l', 'u'):              # 重新自鎖 / 解鎖：Teensy 端姿態模式會關閉
                            posture_on = False
                            posture.reset()
                            q_sent = None
                        sender.send(k)
                    elif k == 'h':
                        print(KEY_HELP)

                parsed = None
                dropped = 0
                lines = []
                raw = ser.readline().decode("ascii", errors="ignore")
                if raw:
                    lines.append(raw)
                    while ser.in_waiting > 0:
                        lines.append(ser.readline().decode("ascii", errors="ignore"))
                for ln in lines:
                    ack = parse_ack_line(ln)
                    if ack is not None:
                        a_cmd, a_res = ack
                        if a_cmd == 'F':
                            print("[bridge] !!! Teensy 傾倒保護觸發，輪子已關閉 (重新扶正後按 e) !!!")
                            wheels_requested = False
                        elif a_cmd == 'T':
                            print("[bridge] !!! Teensy 判定 PC 逾時，輪子已關閉 !!!")
                            wheels_requested = False
                        elif a_cmd == 'p':
                            if a_res == 1:
                                posture_on = posture_req
                                if posture_on:
                                    send_joints(posture.q_cmd, force=True)
                                print(f"[bridge] <- 姿態控制 {'開啟' if posture_on else '關閉 (關節停在目前目標)'}")
                            else:
                                print("[bridge] <- 姿態控制被拒絕 (關節需先自鎖 l)")
                        else:
                            print(f"[bridge] <- Teensy 回覆 '{a_cmd}': "
                                  f"{'已執行' if a_res == 1 else '被拒絕 (看 Teensy Serial 訊息)'}")
                            if a_cmd == 'e' and a_res != 1:
                                wheels_requested = False
                        continue
                    p = parse_state_line(ln)
                    if p is not None:
                        if parsed is not None:
                            dropped += 1
                        parsed = p

                if parsed is None:
                    if (wheels_requested and not warned_timeout
                            and time.time() - last_rx_time > MPC_TIMEOUT_S):
                        print("[bridge] !!! 已送出啟動指令，但一段時間沒收到姿態資料，"
                              "請確認 Teensy 是否已自鎖關節、序列埠是否正確 !!!")
                        warned_timeout = True
                    continue

                warned_timeout = False
                last_rx_time = time.time()
                t_ms, pitch_deg, pitch_rate_dps, vL_dps, vR_dps, yaw_deg, yaw_rate_dps, *motor_x = parsed
                roll_deg = None
                if len(motor_x) == 9:                      # 新韌體：馬達遙測 7 欄 + roll + roll rate
                    roll_deg = motor_x[7] * ROLL_SIGN
                    motor_x = motor_x[:7]
                wheel_speed_dps = 0.5 * (vL_dps + vR_dps)

                theta = np.radians(pitch_deg) * PITCH_SIGN
                omega_raw = np.radians(pitch_rate_dps) * PITCH_SIGN
                v = np.radians(wheel_speed_dps) * wheel_radius_m

                omega = OMEGA_LPF_ALPHA * omega_raw + (1.0 - OMEGA_LPF_ALPHA) * omega_filt_prev
                omega_filt_prev = omega

                if TRACK_POSITION:
                    # 位置誤差 = 實際位移 - 參考位移 (移動時位置參考跟著 v_ref 走)
                    pos += (v - v_ref) * MPC_TS
                    pos = max(-POS_LIMIT_M, min(POS_LIMIT_M, pos))
                else:
                    pos = 0.0

                psi = math.radians(yaw_deg) * YAW_SIGN
                psi_dot_raw = math.radians(yaw_rate_dps) * YAW_SIGN
                psi_dot = YAW_RATE_LPF_ALPHA * psi_dot_raw + (1.0 - YAW_RATE_LPF_ALPHA) * psi_dot_filt_prev
                psi_dot_filt_prev = psi_dot

                if psi_target is None:
                    psi_target = psi
                # 速度 / yaw rate 參考：斜坡逼近鍵盤指令
                v_ref += max(-V_SLEW * MPC_TS, min(V_SLEW * MPC_TS, v_cmd - v_ref))
                yaw_rate_ref += max(-YAW_RATE_SLEW * MPC_TS, min(YAW_RATE_SLEW * MPC_TS, yaw_rate_cmd - yaw_rate_ref))
                psi_target = wrap_pi(psi_target + yaw_rate_ref * MPC_TS)
                psi_err = wrap_pi(psi - psi_target)

                # [OPT] 平衡點補償：輪速持續為正 -> 真正的平衡點比目前假設更「前」，慢慢移動 theta 零點
                if THETA_OFF_KI > 0.0 and abs(math.degrees(theta)) < THETA_OFF_FREEZE_DEG:
                    lim = math.radians(THETA_OFF_LIMIT_DEG)
                    theta_off = max(-lim, min(lim, theta_off - THETA_OFF_KI * (v - v_ref) * MPC_TS))

                # ---- 上層：姿態 MPC (每 POSTURE_DIV 拍) ----
                tick += 1
                if tick % POSTURE_DIV == 0:
                    if posture_on:
                        post_out = posture.update(
                            theta, roll_meas_rad=(math.radians(roll_deg) if (USE_IMU_ROLL and roll_deg is not None) else None),
                            bal_X=last_X, bal_Ts=MPC_TS, v_now=v, psid_now=psi_dot,
                            v_ref=v_ref, psid_ref=yaw_rate_ref)
                        send_joints(posture.q_cmd)
                        if post_out["clipped"]:
                            print("[bridge] 警告：IK 夾到可達範圍邊界")
                l_model = l_model_from_fk(posture.l_fk)
                # 姿態改變造成的重心偏角變化 -> 擺桿角 (IK 會盡量維持 delta = delta_lock，此項通常很小)
                theta_pend = theta + (posture.delta - DELTA_LOCK)

                x0 = np.array([pos, v, theta_pend - theta_off, omega, psi_err, psi_dot])
                X_ref_traj = np.zeros((mpc.nx, mpc.N))
                X_ref_traj[1, :] = v_ref
                X_ref_traj[5, :] = yaw_rate_ref

                backlog_s = 0.0
                if dropped > 0 and t_teensy_prev is not None:
                    backlog_s = max(0.0, (t_ms - t_teensy_prev) * 1e-3 - MPC_TS)
                t_teensy_prev = t_ms

                delay_s = min(DELAY_CAP_S, last_solve_s + FIXED_LINK_DELAY_S + backlog_s)

                u0, _debug, timing = mpc.solve(x0, l_model, X_ref_traj, delay_s=delay_s)
                if _debug is not None:
                    last_X = _debug[0]
                u_l, u_r = float(u0[0]), float(u0[1])
                last_solve_s = 0.7 * last_solve_s + 0.3 * timing["total_ms"] * 1e-3

                seq += 1
                ser.write(f"U,{seq},{u_l:.4f},{u_r:.4f}\n".encode("ascii"))

                # 僅計算包含摩擦前饋的估計值供 CSV 記錄，絕不可回寫進 mpc.set_applied_u！
                u_l_app, u_r_app = estimate_applied(u_l, u_r, vL_dps, vR_dps)

                writer.writerow([
                    seq,
                    f"{time.time() - t_wall_start:.4f}",
                    t_ms,
                    f"{pitch_deg:.4f}",
                    f"{pitch_rate_dps:.4f}",
                    f"{vL_dps:.4f}",
                    f"{vR_dps:.4f}",
                    f"{v:.5f}",
                    f"{pos:.5f}",
                    f"{yaw_deg:.4f}",
                    f"{yaw_rate_dps:.4f}",
                    f"{psi_err:.5f}",
                    f"{u_l:.5f}",
                    f"{u_r:.5f}",
                    f"{u_l_app:.5f}",
                    f"{u_r_app:.5f}",
                    f"{delay_s * 1000:.2f}",
                    f"{timing['total_ms']:.3f}",
                    f"{timing['qp_ms']:.3f}",
                    dropped,
                    int(timing["rebuilt"]),
                    timing.get("status", ""),
                    *([f"{motor_x[0]:.3f}", f"{motor_x[1]:.3f}", f"{motor_x[2]:.3f}",
                       f"{motor_x[3]:.3f}", f"{motor_x[4]:.3f}", f"{motor_x[5]:.3f}",
                       int(motor_x[6])] if len(motor_x) == 7 else [""] * 7),
                    f"{math.degrees(theta_off):.3f}",
                    "" if roll_deg is None else f"{roll_deg:.3f}",
                    int(posture_on),
                    f"{posture.z[0]:.4f}", f"{math.degrees(posture.z[2]):.3f}",
                    f"{math.degrees(posture.lean):.3f}", f"{math.degrees(posture.phi_ground):.3f}",
                    f"{posture.l_fk:.4f}", f"{timing['l_bin']:.3f}", f"{math.degrees(posture.delta):.3f}",
                    *[f"{a:.3f}" for a in (*posture.q_cmd["L"], *posture.q_cmd["R"])],
                    f"{post_out['mpc_ms']:.3f}" if post_out else "",
                    f"{v_ref:.3f}", f"{yaw_rate_ref:.3f}",
                ])
                if seq % LOG_FLUSH_EVERY == 0:
                    f.flush()

                if seq % PRINT_EVERY == 0:
                    note = f"  (丟棄{dropped}筆過期資料)" if dropped > 0 else ""
                    print(f"[{seq}] pitch={pitch_deg:+.2f}deg  v={v:+.3f}m/s  "
                          f"uL={u_l:+.3f} uR={u_r:+.3f}Nm  yawerr={math.degrees(psi_err):+.1f}deg  delay={delay_s*1000:.0f}ms  "
                          f"solve={timing['total_ms']:.2f}ms{note}")
                    if posture_on:
                        print(f"      姿態 h={posture.z[0]*1000:.0f}mm roll={math.degrees(posture.z[2]):+.1f}° "
                              f"傾斜={math.degrees(posture.lean):+.1f}° 坡度={math.degrees(posture.phi_ground):+.1f}° "
                              f"l={posture.l_fk*1000:.0f}mm (模型格點 {timing['l_bin']:.2f}){' [凍結]' if posture.held else ''}")

                if timing["rebuilt"]:
                    print(f"[bridge] !!! 第{seq}次求解觸發重新建模"
                          f"(rebuild_count={mpc.rebuild_count})，格點切換時不該發生 !!!")

                if timing["total_ms"] > 8:
                    print(f"[bridge] 警告：求解耗時 {timing['total_ms']:.1f}ms，"
                          f"已接近控制週期 {MPC_TS*1000:.0f}ms，建議調小 MPC_N (目前 {mpc.N})")

        except KeyboardInterrupt:
            print("\n[bridge] 收到 Ctrl+C，送出扭矩=0 並關閉輪子後結束")
            try:
                ser.write(b"U,0,0.0,0.0\n")
                for _ in range(3):
                    sender.send('d')
                    time.sleep(0.02)
            except Exception:
                pass
        finally:
            ser.close()
            print(f"[bridge] 資料已存至 {LOG_PATH}")


if __name__ == "__main__":
    main()