#pragma once
#include <Arduino.h>

// ============================================================
// PC <-> Teensy 通訊 (SerialUSB1，ASCII，一行一個封包)
//
// 跟下 e/d/l/u 等人工指令的 Serial 分開，避免協定字元互相衝突。
//
// Teensy -> PC
//   S,<t_ms>,<pitch>,<pitchRate>,<vL>,<vR>,<yaw>,<yawRate>,                 (8 欄：姿態 / 輪速，deg、deg/s)
//     <iL_A>,<iR_A>,<cmdL_A>,<cmdR_A>,<wL_dps>,<wR_dps>,<fresh>,            (+7 欄：輪馬達遙測)
//     <roll>,<rollRate>,                                                   (+2 欄：IMU roll)
//     <hipL>,<kneeL>,<hipR>,<kneeR>,                                       (+4 欄：關節實際馬達角 deg)
//     <iHipL>,<iKneeL>,<iHipR>,<iKneeR>                                    (+4 欄：關節轉矩電流 A，馬達座標)
//     共 25 欄。PC 端也接受舊格式的 8 / 15 / 17 / 21 欄。
//   A,<cmd>,<result>    指令回覆：1 = 已執行、0 = 被拒絕。
//                       另有 Teensy 主動送的：F 傾倒保護、T PC 逾時 (兩者都代表輪子已關閉)、
//                       J 關節角讀不到 (姿態模式已關閉，關節停在原地)
//
// PC -> Teensy
//   U,<seq>,<u_l_Nm>,<u_r_Nm>                         左右輪扭矩 (前進為正)
//   J,<seq>,<hipL>,<kneeL>,<hipR>,<kneeR>,            關節目標：馬達角 deg (與自鎖角同座標)
//          <dhipL>,<dkneeL>,<dhipR>,<dkneeR>          + 角速度前饋 deg/s (可省略，視為 0)
//   C,<seq>,<cmd>                                     操作指令 (單一字元)：
//        e 啟動輪子  d 關閉輪子  l 關節自鎖 (站姿)  f 關節自鎖 (趴姿)  u 關節解鎖  p 姿態模式開/關
//        g 起立模式開 (放寬傾倒保護，需自鎖 + 姿態模式)  h 起立 / 跳躍模式關
//        y 跳躍模式開 (關節速度上限放寬到 1100°/s，需自鎖 + 姿態模式 + 輪子啟動)
//        z 偏航歸零  x XY 校正  c 加速度校正  6 六軸  9 九軸
// ============================================================

// 輪馬達遙測 (全部是「前進為正」的座標)
struct MotorTelemetry {
  double iL_A = 0, iR_A = 0;        // 回授轉矩電流 (A)
  double cmdL_A = 0, cmdR_A = 0;    // 最近一次實際送出的電流指令 (A，已夾限)
  double wL_dps = 0, wR_dps = 0;    // 未濾波輪速 (deg/s)
  uint8_t fresh = 0;                // bit0 = 左輪、bit1 = 右輪：自上一個 S 封包起有收到新的狀態回覆
};

// 一個 S 封包的完整內容
struct StateReport {
  uint32_t t_ms = 0;
  double pitch_deg = 0, pitchRate_dps = 0;
  double vL_dps = 0, vR_dps = 0;            // 左右輪速 (前進為正)
  double yaw_deg = 0, yawRate_dps = 0;
  MotorTelemetry motor;
  double roll_deg = 0, rollRate_dps = 0;
  double joint_deg[4] = {0, 0, 0, 0};       // 左髖、左膝、右髖、右膝 (實際馬達角)
  double joint_current_A[4] = {0, 0, 0, 0}; // 同順序的轉矩電流 (A；用來估腿的受力 / 是否著地)
};

class MPCLink {
  public:
    void begin(unsigned long baud = 2000000);

    // ---- Teensy -> PC ----
    void sendState(const StateReport& s);
    void sendAck(char cmd, int result);

    // ---- PC -> Teensy：每次 loop 呼叫 poll() 解析收到的資料 ----
    // 回傳 true = 收到新的扭矩指令 (U)
    bool poll();

    // 扭矩 (U)
    double lastTorqueL() const { return _torqueL; }
    double lastTorqueR() const { return _torqueR; }
    void clearTorqueCmd() { _torqueL = 0.0; _torqueR = 0.0; }   // 重新啟動輪子時清掉殘留值

    // 斷線偵測：距離上次收到 U 是否還在 timeoutMs 之內
    bool isFresh(uint32_t timeoutMs) const { return (millis() - _lastTorqueMs) < timeoutMs; }
    void resetWatchdog() { _lastTorqueMs = millis(); }           // 啟動輪子時呼叫，避免 PC 還沒開始送就被判逾時

    // 關節目標 (J)：有新的一筆時回傳 true，並填入 q[4] (deg)、qd[4] (deg/s)
    bool takeJointTarget(double q[4], double qd[4]);

    // 操作指令 (C)：有指令時回傳 true 並交出一個字元
    bool takeCommand(char& cmd);

  private:
    void handleLine(char* line);
    void pushCommand(char c);

    char     _rxBuf[128];
    uint8_t  _rxLen = 0;

    double   _torqueL = 0.0, _torqueR = 0.0;    // Nm，前進為正
    uint32_t _lastTorqueMs = 0;
    bool     _torqueNew = false;

    double   _jointTarget[4] = {0, 0, 0, 0};
    double   _jointRate[4]   = {0, 0, 0, 0};
    bool     _jointNew = false;

    static const uint8_t CMD_QUEUE_SIZE = 8;
    char     _cmdQueue[CMD_QUEUE_SIZE];
    uint8_t  _cmdHead = 0, _cmdTail = 0;
};

extern MPCLink mpcLink;
