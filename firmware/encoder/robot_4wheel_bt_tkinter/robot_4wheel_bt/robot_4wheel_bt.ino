#include <Arduino.h>
#include "BluetoothSerial.h"

// ======================================================
// ROBOT 4 MECANUM - BLUETOOTH TEST FIRMWARE
// ESP32 classic Bluetooth SPP
// ======================================================
//
// Bluetooth name: ROBOT-4WHEEL-BT
//
// Protocol (newline terminated):
//   SPD,60
//   MAN,FWD
//   MAN,BACK
//   MAN,LEFT
//   MAN,RIGHT
//   MAN,CW
//   MAN,CCW
//   MAN,STOP
//
//   MOVE,FWD,1000
//   MOVE,BACK,1000
//   MOVE,LEFT,1000
//   MOVE,RIGHT,1000
//
//   TURN,CW,45
//   TURN,CCW,45
//
//   STOP
//   ZERO
//   STATUS
//
// ======================================================

BluetoothSerial SerialBT;

// ======================================================
// MOTOR PINS - ĐÃ TEST THỰC TẾ TRÊN XE
// ======================================================

#define FL_IN1 25
#define FL_IN2 26

#define FR_IN1 32
#define FR_IN2 33

#define RL_IN1 18
#define RL_IN2 19

#define RR_IN1 16
#define RR_IN2 17

// Wiring hiện tại của xe, đã test đúng
const bool FL_INV = true;
const bool FR_INV = false;
const bool RL_INV = false;
const bool RR_INV = true;

// ======================================================
// ENCODER PINS
// ======================================================

#define FL_ENC_A 34
#define FL_ENC_B 35

#define FR_ENC_A 36   // VP trên nhiều board ESP32 38-pin
#define FR_ENC_B 39   // VN

#define RL_ENC_A 13
#define RL_ENC_B 14

#define RR_ENC_A 23
#define RR_ENC_B 27

volatile int32_t encFL = 0;
volatile int32_t encFR = 0;
volatile int32_t encRL = 0;
volatile int32_t encRR = 0;

// ======================================================
// ROBOT / ENCODER CONSTANTS
// ======================================================

// 11 pulse/kênh/vòng motor × 30 gearbox × quadrature x4
// = 1320 count/vòng trục bánh (giá trị lý thuyết, cần hiệu chuẩn)
float COUNTS_PER_REV = 1320.0f;

// Bánh 80 mm
float WHEEL_DIAMETER_MM = 80.0f;

// PHẢI đo trên xe thật để quay góc chính xác.
float WHEELBASE_MM = 200.0f;    // tâm bánh trước -> sau
float TRACK_WIDTH_MM = 200.0f;  // tâm bánh trái -> phải

// Mecanum thực tế thường cần hệ số hiệu chuẩn khi đi ngang
float STRAFE_FACTOR = 1.0f;

// ======================================================
// SOFTWARE PWM ACTIVE-LOW / OPEN-DRAIN
// ======================================================
//
// Driver hiện tại:
// LOW  = active
// HIGH = release/high-Z
//
// PWM software 500 Hz để tránh lệ thuộc thay đổi API LEDC giữa
// các bản Arduino-ESP32 và vẫn giữ đúng hành vi open-drain.
//

const uint32_t PWM_PERIOD_US = 2000;  // 500 Hz

struct Motor {
  uint8_t in1;
  uint8_t in2;
  bool invert;
  int8_t dir;      // normalized vehicle wheel direction: -1,0,+1
  uint8_t duty;    // 0..100
};

Motor motors[4] = {
  {FL_IN1, FL_IN2, FL_INV, 0, 0},
  {FR_IN1, FR_IN2, FR_INV, 0, 0},
  {RL_IN1, RL_IN2, RL_INV, 0, 0},
  {RR_IN1, RR_IN2, RR_INV, 0, 0}
};

enum WheelIndex { FL = 0, FR = 1, RL = 2, RR = 3 };

uint8_t speedPercent = 60;

// ======================================================
// ENCODER ISR
// Không dùng IRAM_ATTR để tránh linker issue trên core 3.3.12
// ======================================================

void isrFLA() {
  bool A = digitalRead(FL_ENC_A);
  bool B = digitalRead(FL_ENC_B);
  encFL += (A == B) ? 1 : -1;
}
void isrFLB() {
  bool A = digitalRead(FL_ENC_A);
  bool B = digitalRead(FL_ENC_B);
  encFL += (A != B) ? 1 : -1;
}

void isrFRA() {
  bool A = digitalRead(FR_ENC_A);
  bool B = digitalRead(FR_ENC_B);
  encFR += (A == B) ? 1 : -1;
}
void isrFRB() {
  bool A = digitalRead(FR_ENC_A);
  bool B = digitalRead(FR_ENC_B);
  encFR += (A != B) ? 1 : -1;
}

void isrRLA() {
  bool A = digitalRead(RL_ENC_A);
  bool B = digitalRead(RL_ENC_B);
  encRL += (A == B) ? 1 : -1;
}
void isrRLB() {
  bool A = digitalRead(RL_ENC_A);
  bool B = digitalRead(RL_ENC_B);
  encRL += (A != B) ? 1 : -1;
}

void isrRRA() {
  bool A = digitalRead(RR_ENC_A);
  bool B = digitalRead(RR_ENC_B);
  encRR += (A == B) ? 1 : -1;
}
void isrRRB() {
  bool A = digitalRead(RR_ENC_A);
  bool B = digitalRead(RR_ENC_B);
  encRR += (A != B) ? 1 : -1;
}

// ======================================================
// ENCODER HELPERS
// ======================================================

void readEncoders(int32_t &fl, int32_t &fr, int32_t &rl, int32_t &rr) {
  noInterrupts();
  fl = encFL;
  fr = encFR;
  rl = encRL;
  rr = encRR;
  interrupts();
}

void zeroEncoders() {
  noInterrupts();
  encFL = encFR = encRL = encRR = 0;
  interrupts();
}

float countsPerMM() {
  float circumference = PI * WHEEL_DIAMETER_MM;
  return COUNTS_PER_REV / circumference;
}

// ======================================================
// MOTOR LOW-LEVEL
// ======================================================

void releasePin(uint8_t pin) {
  digitalWrite(pin, HIGH);
}

void activePin(uint8_t pin) {
  digitalWrite(pin, LOW);
}

void setWheel(uint8_t idx, int dir, int duty) {
  if (idx > 3) return;
  motors[idx].dir = constrain(dir, -1, 1);
  motors[idx].duty = constrain(duty, 0, 100);
}

void stopAll() {
  for (int i = 0; i < 4; i++) {
    motors[i].dir = 0;
    motors[i].duty = 0;
    releasePin(motors[i].in1);
    releasePin(motors[i].in2);
  }
}

void servicePWM() {
  uint32_t phase = micros() % PWM_PERIOD_US;

  for (int i = 0; i < 4; i++) {
    Motor &m = motors[i];

    if (m.dir == 0 || m.duty == 0) {
      releasePin(m.in1);
      releasePin(m.in2);
      continue;
    }

    int dir = m.dir;
    if (m.invert) dir = -dir;

    uint32_t activeTime = (PWM_PERIOD_US * (uint32_t)m.duty) / 100UL;
    bool on = phase < activeTime;

    uint8_t active = (dir > 0) ? m.in1 : m.in2;
    uint8_t passive = (dir > 0) ? m.in2 : m.in1;

    releasePin(passive);

    if (on) activePin(active);
    else releasePin(active);
  }
}

// ======================================================
// MECANUM COMMANDS
// Normalized wheel direction convention:
// + = wheel rotation corresponding to robot forward
// ======================================================

void commandManual(const String &cmd) {
  int s = speedPercent;

  if (cmd == "FWD") {
    setWheel(FL, +1, s); setWheel(FR, +1, s);
    setWheel(RL, +1, s); setWheel(RR, +1, s);
  }
  else if (cmd == "BACK") {
    setWheel(FL, -1, s); setWheel(FR, -1, s);
    setWheel(RL, -1, s); setWheel(RR, -1, s);
  }
  else if (cmd == "LEFT") {
    setWheel(FL, -1, s); setWheel(FR, +1, s);
    setWheel(RL, +1, s); setWheel(RR, -1, s);
  }
  else if (cmd == "RIGHT") {
    setWheel(FL, +1, s); setWheel(FR, -1, s);
    setWheel(RL, -1, s); setWheel(RR, +1, s);
  }
  else if (cmd == "CW") {
    setWheel(FL, +1, s); setWheel(FR, -1, s);
    setWheel(RL, +1, s); setWheel(RR, -1, s);
  }
  else if (cmd == "CCW") {
    setWheel(FL, -1, s); setWheel(FR, +1, s);
    setWheel(RL, -1, s); setWheel(RR, +1, s);
  }
  else {
    stopAll();
  }
}

// ======================================================
// PRECISE MOVE STATE
// ======================================================

enum MotionType {
  MOTION_IDLE,
  MOTION_DISTANCE,
  MOTION_TURN
};

MotionType motionType = MOTION_IDLE;

int8_t targetDir[4] = {0,0,0,0};
int32_t startCount[4] = {0,0,0,0};
int32_t targetDelta[4] = {0,0,0,0};

uint32_t motionStartMs = 0;

// tránh robot chạy mãi nếu encoder lỗi
const uint32_t MOTION_TIMEOUT_MS = 20000;

// vùng giảm tốc
const float DECEL_START = 0.70f;
const uint8_t MIN_MOVE_DUTY = 28;

// ======================================================
// MOVE SETUP
// ======================================================

void startMotion(const int8_t dirs[4], float wheelTravelMM) {
  stopAll();

  int32_t fl, fr, rl, rr;
  readEncoders(fl, fr, rl, rr);

  startCount[FL] = fl;
  startCount[FR] = fr;
  startCount[RL] = rl;
  startCount[RR] = rr;

  int32_t target = (int32_t)roundf(fabsf(wheelTravelMM) * countsPerMM());

  for (int i = 0; i < 4; i++) {
    targetDir[i] = dirs[i];
    targetDelta[i] = target;
  }

  motionType = MOTION_DISTANCE;
  motionStartMs = millis();

  SerialBT.printf("EVENT,MOTION_START,%ld\n", (long)target);
}

void startDistanceMove(const String &dir, float mm) {
  if (mm <= 0) return;

  int8_t dirs[4];

  if (dir == "FWD") {
    dirs[0]=+1; dirs[1]=+1; dirs[2]=+1; dirs[3]=+1;
  }
  else if (dir == "BACK") {
    dirs[0]=-1; dirs[1]=-1; dirs[2]=-1; dirs[3]=-1;
  }
  else if (dir == "LEFT") {
    dirs[0]=-1; dirs[1]=+1; dirs[2]=+1; dirs[3]=-1;
    mm *= STRAFE_FACTOR;
  }
  else if (dir == "RIGHT") {
    dirs[0]=+1; dirs[1]=-1; dirs[2]=-1; dirs[3]=+1;
    mm *= STRAFE_FACTOR;
  }
  else return;

  startMotion(dirs, mm);
}

void startTurn(const String &dir, float degree) {
  if (degree <= 0) return;

  // Mecanum rotation:
  // wheel path radius = (wheelbase + trackWidth)/2
  // s = theta(rad) * radius
  float theta = degree * PI / 180.0f;
  float radius = (WHEELBASE_MM + TRACK_WIDTH_MM) * 0.5f;
  float wheelMM = theta * radius;

  int8_t dirs[4];

  if (dir == "CW") {
    dirs[0]=+1; dirs[1]=-1; dirs[2]=+1; dirs[3]=-1;
  } else {
    dirs[0]=-1; dirs[1]=+1; dirs[2]=-1; dirs[3]=+1;
  }

  startMotion(dirs, wheelMM);
  motionType = MOTION_TURN;
}

// ======================================================
// CLOSED DISTANCE CONTROL
//
// Đây chưa phải PID tốc độ hoàn chỉnh.
// Nó dùng encoder để:
// - dừng chính xác theo count mục tiêu
// - giảm tốc gần đích
// - đồng bộ tiến độ giữa 4 bánh
// ======================================================

void serviceMotion() {
  if (motionType == MOTION_IDLE) return;

  if (millis() - motionStartMs > MOTION_TIMEOUT_MS) {
    stopAll();
    motionType = MOTION_IDLE;
    SerialBT.println("EVENT,TIMEOUT");
    return;
  }

  int32_t c[4];
  readEncoders(c[0], c[1], c[2], c[3]);

  float progress[4];
  float avgProgress = 0.0f;

  for (int i = 0; i < 4; i++) {
    int32_t travelled = abs(c[i] - startCount[i]);
    if (targetDelta[i] <= 0) progress[i] = 1.0f;
    else progress[i] = min(1.0f, (float)travelled / (float)targetDelta[i]);
    avgProgress += progress[i];
  }

  avgProgress *= 0.25f;

  bool allDone = true;

  for (int i = 0; i < 4; i++) {
    int32_t travelled = abs(c[i] - startCount[i]);
    int32_t remaining = targetDelta[i] - travelled;

    if (remaining <= 0) {
      setWheel(i, 0, 0);
      continue;
    }

    allDone = false;

    float p = progress[i];

    float ramp = 1.0f;
    if (p > DECEL_START) {
      ramp = 1.0f - ((p - DECEL_START) / (1.0f - DECEL_START));
      ramp = constrain(ramp, 0.0f, 1.0f);
    }

    int duty = (int)roundf(MIN_MOVE_DUTY +
      (speedPercent - MIN_MOVE_DUTY) * ramp);

    // Wheel đi nhanh hơn tiến độ trung bình -> giảm duty
    // Wheel đi chậm hơn -> tăng duty
    float syncError = avgProgress - p;
    duty += (int)roundf(syncError * 35.0f);

    duty = constrain(duty, MIN_MOVE_DUTY, speedPercent);

    setWheel(i, targetDir[i], duty);
  }

  if (allDone) {
    stopAll();
    motionType = MOTION_IDLE;
    SerialBT.println("EVENT,MOTION_DONE");
  }
}

// ======================================================
// TELEMETRY
// ======================================================

uint32_t lastTelemMs = 0;
int32_t lastTelemCount[4] = {0,0,0,0};

void sendTelemetry() {
  if (millis() - lastTelemMs < 100) return;

  uint32_t now = millis();
  float dt = (now - lastTelemMs) / 1000.0f;
  lastTelemMs = now;

  int32_t c[4];
  readEncoders(c[0], c[1], c[2], c[3]);

  float rpm[4];

  for (int i = 0; i < 4; i++) {
    int32_t d = c[i] - lastTelemCount[i];
    lastTelemCount[i] = c[i];
    rpm[i] = ((float)d / COUNTS_PER_REV) * (60.0f / dt);
  }

  SerialBT.printf(
    "TEL,%ld,%ld,%ld,%ld,%.1f,%.1f,%.1f,%.1f,%u,%d\n",
    (long)c[0], (long)c[1], (long)c[2], (long)c[3],
    rpm[0], rpm[1], rpm[2], rpm[3],
    speedPercent,
    (int)motionType
  );
}

// ======================================================
// COMMAND PARSER
// ======================================================

String rxLine;

void sendStatus() {
  SerialBT.printf(
    "STATUS,SPD=%u,CPR=%.1f,WHEEL=%.1f,WB=%.1f,TW=%.1f,STRAFE=%.3f\n",
    speedPercent,
    COUNTS_PER_REV,
    WHEEL_DIAMETER_MM,
    WHEELBASE_MM,
    TRACK_WIDTH_MM,
    STRAFE_FACTOR
  );
}

void handleCommand(String line) {
  line.trim();
  if (!line.length()) return;

  Serial.println("BT RX: " + line);

  if (line == "STOP" || line == "MAN,STOP") {
    motionType = MOTION_IDLE;
    stopAll();
    SerialBT.println("EVENT,STOP");
    return;
  }

  if (line == "ZERO") {
    zeroEncoders();
    for (int i = 0; i < 4; i++) lastTelemCount[i] = 0;
    SerialBT.println("EVENT,ZERO");
    return;
  }

  if (line == "STATUS") {
    sendStatus();
    return;
  }

  if (line.startsWith("SPD,")) {
    int comma = line.indexOf(',');
    int v = line.substring(comma + 1).toInt();
    speedPercent = constrain(v, 20, 100);
    SerialBT.printf("EVENT,SPEED,%u\n", speedPercent);
    return;
  }

  if (line.startsWith("MAN,")) {
    motionType = MOTION_IDLE;
    String cmd = line.substring(4);
    commandManual(cmd);
    return;
  }

  if (line.startsWith("MOVE,")) {
    int p1 = line.indexOf(',');
    int p2 = line.indexOf(',', p1 + 1);
    if (p2 > 0) {
      String dir = line.substring(p1 + 1, p2);
      float mm = line.substring(p2 + 1).toFloat();
      startDistanceMove(dir, mm);
    }
    return;
  }

  if (line.startsWith("TURN,")) {
    int p1 = line.indexOf(',');
    int p2 = line.indexOf(',', p1 + 1);
    if (p2 > 0) {
      String dir = line.substring(p1 + 1, p2);
      float deg = line.substring(p2 + 1).toFloat();
      startTurn(dir, deg);
    }
    return;
  }

  SerialBT.println("EVENT,UNKNOWN_CMD");
}

void serviceBluetooth() {
  while (SerialBT.available()) {
    char ch = (char)SerialBT.read();

    if (ch == '\n' || ch == '\r') {
      if (rxLine.length()) {
        handleCommand(rxLine);
        rxLine = "";
      }
    } else {
      if (rxLine.length() < 120) rxLine += ch;
    }
  }
}

// ======================================================
// SETUP
// ======================================================

void setup() {
  Serial.begin(115200);
  delay(300);

  pinMode(FL_IN1, OUTPUT_OPEN_DRAIN);
  pinMode(FL_IN2, OUTPUT_OPEN_DRAIN);
  pinMode(FR_IN1, OUTPUT_OPEN_DRAIN);
  pinMode(FR_IN2, OUTPUT_OPEN_DRAIN);
  pinMode(RL_IN1, OUTPUT_OPEN_DRAIN);
  pinMode(RL_IN2, OUTPUT_OPEN_DRAIN);
  pinMode(RR_IN1, OUTPUT_OPEN_DRAIN);
  pinMode(RR_IN2, OUTPUT_OPEN_DRAIN);

  stopAll();

  pinMode(FL_ENC_A, INPUT);
  pinMode(FL_ENC_B, INPUT);
  pinMode(FR_ENC_A, INPUT);
  pinMode(FR_ENC_B, INPUT);
  pinMode(RL_ENC_A, INPUT);
  pinMode(RL_ENC_B, INPUT);
  pinMode(RR_ENC_A, INPUT);
  pinMode(RR_ENC_B, INPUT);

  attachInterrupt(digitalPinToInterrupt(FL_ENC_A), isrFLA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(FL_ENC_B), isrFLB, CHANGE);

  attachInterrupt(digitalPinToInterrupt(FR_ENC_A), isrFRA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(FR_ENC_B), isrFRB, CHANGE);

  attachInterrupt(digitalPinToInterrupt(RL_ENC_A), isrRLA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RL_ENC_B), isrRLB, CHANGE);

  attachInterrupt(digitalPinToInterrupt(RR_ENC_A), isrRRA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RR_ENC_B), isrRRB, CHANGE);

  SerialBT.begin("ROBOT-4WHEEL-BT");

  Serial.println();
  Serial.println("================================");
  Serial.println(" ROBOT 4WHEEL BLUETOOTH READY");
  Serial.println("================================");
  Serial.println("Bluetooth: ROBOT-4WHEEL-BT");
  Serial.println("Default speed: 60%");
}

// ======================================================
// LOOP
// ======================================================

void loop() {
  serviceBluetooth();
  serviceMotion();
  servicePWM();
  sendTelemetry();
}
