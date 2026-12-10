#include "MPCLink.h"
#include <string.h>
#include <stdlib.h>

MPCLink mpcLink;

void MPCLink::begin(unsigned long baud) {
  SerialUSB1.begin(baud);
  _rxLen = 0;
}

// ================================================================
// Teensy -> PC
// ================================================================
static void printField(double v, int digits) {
  SerialUSB1.print(',');
  SerialUSB1.print(v, digits);
}

void MPCLink::sendState(const StateReport& s) {
  SerialUSB1.print('S');
  SerialUSB1.print(',');
  SerialUSB1.print(s.t_ms);
  // 姿態 / 輪速
  printField(s.pitch_deg, 4);
  printField(s.pitchRate_dps, 4);
  printField(s.vL_dps, 4);
  printField(s.vR_dps, 4);
  printField(s.yaw_deg, 4);
  printField(s.yawRate_dps, 4);
  // 輪馬達遙測
  printField(s.motor.iL_A, 3);
  printField(s.motor.iR_A, 3);
  printField(s.motor.cmdL_A, 3);
  printField(s.motor.cmdR_A, 3);
  printField(s.motor.wL_dps, 3);
  printField(s.motor.wR_dps, 3);
  SerialUSB1.print(',');
  SerialUSB1.print((int)s.motor.fresh);
  // roll
  printField(s.roll_deg, 4);
  printField(s.rollRate_dps, 4);
  // 關節實際角度
  for (int i = 0; i < 4; i++) printField(s.joint_deg[i], 3);
  // 關節轉矩電流
  for (int i = 0; i < 4; i++) printField(s.joint_current_A[i], 3);
  SerialUSB1.println();
}

void MPCLink::sendAck(char cmd, int result) {
  SerialUSB1.print('A');
  SerialUSB1.print(',');
  SerialUSB1.print(cmd);
  SerialUSB1.print(',');
  SerialUSB1.println(result);
}

// ================================================================
// PC -> Teensy
// ================================================================
bool MPCLink::poll() {
  _torqueNew = false;
  while (SerialUSB1.available() > 0) {
    char c = SerialUSB1.read();
    if (c == '\r') continue;
    if (c == '\n') {
      _rxBuf[_rxLen] = '\0';
      handleLine(_rxBuf);
      _rxLen = 0;
    } else if (_rxLen < sizeof(_rxBuf) - 1) {
      _rxBuf[_rxLen++] = c;
    } else {
      _rxLen = 0;            // 超長：異常資料，丟棄重來
    }
  }
  return _torqueNew;
}

// 把 "X,<seq>,<v0>,<v1>,..." 的數值部分 (seq 之後) 讀進 values，回傳個數
static int parseValues(char* line, double* values, int maxCount) {
  char* tok = strtok(line + 2, ",");        // 跳過 "X,"，第一個 token 是 seq (目前不使用)
  int n = 0;
  while (tok != nullptr && n < maxCount) {
    tok = strtok(nullptr, ",");
    if (tok == nullptr) break;
    values[n++] = atof(tok);
  }
  return n;
}

void MPCLink::handleLine(char* line) {
  if (strlen(line) < 3 || line[1] != ',') return;

  switch (line[0]) {
    case 'U': {                              // U,<seq>,<u_l>,<u_r>
      double v[2];
      if (parseValues(line, v, 2) == 2) {
        _torqueL = v[0];
        _torqueR = v[1];
        _lastTorqueMs = millis();
        _torqueNew = true;
      }
      break;
    }
    case 'J': {                              // J,<seq>,<4 個角度>[,<4 個角速度>]
      double v[8];
      int n = parseValues(line, v, 8);
      if (n == 4 || n == 8) {
        for (int i = 0; i < 4; i++) {
          _jointTarget[i] = v[i];
          _jointRate[i]   = (n == 8) ? v[4 + i] : 0.0;
        }
        _jointNew = true;
      }
      break;
    }
    case 'C': {                              // C,<seq>,<cmd>
      strtok(line + 2, ",");                 // seq
      char* cmdTok = strtok(nullptr, ",");
      if (cmdTok != nullptr && cmdTok[0] != '\0') pushCommand(cmdTok[0]);
      break;
    }
  }
}

bool MPCLink::takeJointTarget(double q[4], double qd[4]) {
  if (!_jointNew) return false;
  for (int i = 0; i < 4; i++) {
    q[i]  = _jointTarget[i];
    qd[i] = _jointRate[i];
  }
  _jointNew = false;
  return true;
}

bool MPCLink::takeCommand(char& cmd) {
  if (_cmdHead == _cmdTail) return false;
  cmd = _cmdQueue[_cmdTail];
  _cmdTail = (_cmdTail + 1) % CMD_QUEUE_SIZE;
  return true;
}

void MPCLink::pushCommand(char c) {
  uint8_t next = (_cmdHead + 1) % CMD_QUEUE_SIZE;
  if (next == _cmdTail) return;              // 佇列滿了就丟棄
  _cmdQueue[_cmdHead] = c;
  _cmdHead = next;
}
