/*
  ==============================================================================
  AGV 4-WHEEL MECANUM + BNO055 COMPREHENSIVE CALIBRATION FIRMWARE FOR ESP32
  ==============================================================================
  Features:
    - 4 Mecanum wheels (XY-160D H-bridge drivers + Quadrature Encoders)
    - Auto-inverts right side encoders (FR, RR) for unified positive forward counts
    - Built-in BNO055 IMU (I2C: SDA=GPIO21, SCL=GPIO22, 100kHz)
    - Auto-loads 22-byte calibration offsets from Flash NVS
    - Closed-loop Heading Lock (BNO055 Yaw PD control for laser-straight travel)
    - Precision Motion Modes:
        * RUN_TURNS: Spin wheel(s) exactly N turns to verify CPR
        * RUN_DIST: Drive straight exactly X meters to calibrate slip factor
        * ROTATE_DEG: Rotate in place by exact degrees using IMU feedback
        * MANUAL_VEL: Jog FWD, BACK, STRAFE_L, STRAFE_R, ROT_L, ROT_R, STOP
    - Telemetry @ 20Hz: 4 wheel counts, speeds, BNO055 heading/roll/pitch
    - Live calibration parameters stored in ESP32 Preferences/NVS
  ==============================================================================
*/

#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <math.h>

// --- PIN ASSIGNMENTS ---
// Motors (XY-160D Drivers)
constexpr uint8_t FL_IN1 = 25, FL_IN2 = 26;
constexpr uint8_t FR_IN1 = 32, FR_IN2 = 33;
constexpr uint8_t RL_IN1 = 18, RL_IN2 = 19;
constexpr uint8_t RR_IN1 = 16, RR_IN2 = 17;

// Invert motor PWM polarities to match forward physical direction
constexpr bool FL_MOTOR_INV = true;
constexpr bool FR_MOTOR_INV = false;
constexpr bool RL_MOTOR_INV = false;
constexpr bool RR_MOTOR_INV = true;

// Encoders (Quadrature Phase A & B)
// Note: GPIO 34, 35, 36, 39 are input-only pins on ESP32
constexpr uint8_t FL_ENC_A = 34, FL_ENC_B = 35;
constexpr uint8_t FR_ENC_A = 36, FR_ENC_B = 39;
constexpr uint8_t RL_ENC_A = 13, RL_ENC_B = 14;
constexpr uint8_t RR_ENC_A = 23, RR_ENC_B = 27;

// BNO055 I2C Pins
constexpr uint8_t BNO_SDA = 21;
constexpr uint8_t BNO_SCL = 22;
constexpr uint8_t BNO_ADDR_A = 0x28;
constexpr uint8_t BNO_ADDR_B = 0x29;

// --- MECHANICAL & CALIBRATION DEFAULTS ---
constexpr float DEFAULT_CPR = 1320.0f;
constexpr float DEFAULT_WHEEL_DIAMETER_M = 0.080f;
constexpr float DEFAULT_TRACK_WIDTH_M = 0.190f;   // 2y = 190mm
constexpr float DEFAULT_WHEELBASE_M = 0.160f;     // 2x = 160mm
constexpr float DEFAULT_COUNTS_PER_M = 5173.75f;  // Calibrated slip scale

// PWM Generation (Software Phase-Slice for XY-160D open-drain / push-pull)
constexpr uint32_t PWM_PERIOD_US = 2000; // 500 Hz

// Wheel Index
enum WheelIndex { FL = 0, FR = 1, RL = 2, RR = 3, WHEEL_COUNT = 4 };
const char *const wheelNames[WHEEL_COUNT] = {"FL", "FR", "RL", "RR"};

// Invert right side encoders so Forward motion = Positive counts for all 4
constexpr int8_t ENC_DIR[WHEEL_COUNT] = {+1, -1, +1, -1};

// Motor State
struct MotorState {
  uint8_t in1, in2;
  bool invert;
  int8_t direction; // +1 = FWD, -1 = REV, 0 = STOP
  uint8_t duty;      // 0..100 %
};
MotorState motors[WHEEL_COUNT] = {
  {FL_IN1, FL_IN2, FL_MOTOR_INV, 0, 0},
  {FR_IN1, FR_IN2, FR_MOTOR_INV, 0, 0},
  {RL_IN1, RL_IN2, RL_MOTOR_INV, 0, 0},
  {RR_IN1, RR_IN2, RR_MOTOR_INV, 0, 0}
};

// Quadrature Decoding Table
volatile int32_t rawEncoderCounts[WHEEL_COUNT] = {0, 0, 0, 0};
volatile uint8_t prevEncState[WHEEL_COUNT] = {0, 0, 0, 0};
const int8_t quadLookup[16] = {0, +1, -1, 0, -1, 0, 0, +1, +1, 0, 0, -1, 0, -1, +1, 0};

// BNO055 Variables
uint8_t bnoAddr = 0;
bool bnoAvailable = false;
float imuHeading = 0.0f;
float imuRoll = 0.0f;
float imuPitch = 0.0f;
float imuTargetYaw = 0.0f;
bool imuHeadingLock = false;

// Calibration Parameters in RAM (loaded from / saved to NVS)
Preferences nvs;
float calibCPR = DEFAULT_CPR;
float calibCountsPerMeter = DEFAULT_COUNTS_PER_M;
float wheelTrim[WHEEL_COUNT] = {1.0087f, 1.0056f, 0.9956f, 0.9903f}; // Per-wheel trim
float imuKp = 1.8f; // Heading lock proportional gain
float calibRefYaw = 0.0f; // Calibrated reference heading for +Y (degrees)

// Motion Mode
enum MotionMode {
  MODE_IDLE = 0,
  MODE_MANUAL = 1,
  MODE_RUN_TURNS = 2,
  MODE_RUN_DIST = 3,
  MODE_ROTATE_DEG = 4,
  MODE_ROS_MOTORS = 5
};
MotionMode currentMode = MODE_IDLE;

// Target Execution State
int32_t targetCounts[WHEEL_COUNT] = {0};
int32_t startCounts[WHEEL_COUNT] = {0};
uint32_t motionStartMs = 0;
uint32_t motionTimeoutMs = 15000;
uint8_t runSpeed = 35;
bool singleWheelActive[WHEEL_COUNT] = {false, false, false, false};
float rotTargetDeg = 0.0f;
float rotAccumulated = 0.0f;
float rotLastYaw = 0.0f;

// Telemetry & Timing
uint32_t lastTelemMs = 0;
uint32_t lastMotorCmdMs = 0;
constexpr uint32_t TELEM_INTERVAL_MS = 50; // 20 Hz
constexpr uint32_t WATCHDOG_TIMEOUT_MS = 400; // 400ms auto-stop if ROS 2 freezes
constexpr uint8_t MIN_ROTATE_PWM = 40; // Floor friction minimum for in-place spin

// --- ISR ENCODER HANDLERS ---
inline void decodeEncoder(uint8_t w, uint8_t a, uint8_t b) {
  uint8_t state = (digitalRead(a) << 1) | digitalRead(b);
  int8_t step = quadLookup[(prevEncState[w] << 2) | state];
  rawEncoderCounts[w] += (step * ENC_DIR[w]);
  prevEncState[w] = state;
}

void IRAM_ATTR isrFLA() { decodeEncoder(FL, FL_ENC_A, FL_ENC_B); }
void IRAM_ATTR isrFLB() { decodeEncoder(FL, FL_ENC_A, FL_ENC_B); }
void IRAM_ATTR isrFRA() { decodeEncoder(FR, FR_ENC_A, FR_ENC_B); }
void IRAM_ATTR isrFRB() { decodeEncoder(FR, FR_ENC_A, FR_ENC_B); }
void IRAM_ATTR isrRLA() { decodeEncoder(RL, RL_ENC_A, RL_ENC_B); }
void IRAM_ATTR isrRLB() { decodeEncoder(RL, RL_ENC_A, RL_ENC_B); }
void IRAM_ATTR isrRRA() { decodeEncoder(RR, RR_ENC_A, RR_ENC_B); }
void IRAM_ATTR isrRRB() { decodeEncoder(RR, RR_ENC_A, RR_ENC_B); }

void getCounts(int32_t *dest) {
  noInterrupts();
  for (uint8_t i = 0; i < WHEEL_COUNT; i++) dest[i] = rawEncoderCounts[i];
  interrupts();
}

// --- LOW-LEVEL MOTOR CONTROL ---
void stopAllMotors() {
  for (uint8_t i = 0; i < WHEEL_COUNT; i++) {
    motors[i].direction = 0;
    motors[i].duty = 0;
    digitalWrite(motors[i].in1, HIGH);
    digitalWrite(motors[i].in2, HIGH);
  }
  currentMode = MODE_IDLE;
}

void setMotor(uint8_t w, int8_t dir, uint8_t duty) {
  if (w >= WHEEL_COUNT) return;
  motors[w].direction = dir;
  motors[w].duty = constrain(duty, 0, 100);
}

void servicePWM() {
  uint32_t phase = micros() % PWM_PERIOD_US;
  for (uint8_t i = 0; i < WHEEL_COUNT; i++) {
    MotorState &m = motors[i];
    if (m.direction == 0 || m.duty == 0) {
      digitalWrite(m.in1, HIGH);
      digitalWrite(m.in2, HIGH);
      continue;
    }
    int8_t effectiveDir = m.invert ? -m.direction : m.direction;
    uint8_t activePin  = (effectiveDir > 0) ? m.in1 : m.in2;
    uint8_t passivePin = (effectiveDir > 0) ? m.in2 : m.in1;

    digitalWrite(passivePin, HIGH);
    // Active low PWM for XY-160D
    digitalWrite(activePin, (phase < (PWM_PERIOD_US * m.duty / 100UL)) ? LOW : HIGH);
  }
}

// --- BNO055 I2C DRIVER ---
bool bnoWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(bnoAddr);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission() == 0);
}

bool bnoRead(uint8_t reg, uint8_t *buf, size_t len) {
  Wire.beginTransmission(bnoAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  size_t n = Wire.requestFrom(static_cast<int>(bnoAddr), static_cast<int>(len));
  if (n != len) return false;
  for (size_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

bool initBNO055() {
  for (uint8_t addr : {BNO_ADDR_B, BNO_ADDR_A}) {
    bnoAddr = addr;
    uint8_t id = 0;
    if (bnoRead(0x00, &id, 1) && id == 0xA0) {
      bnoAvailable = true;
      break;
    }
  }
  if (!bnoAvailable) return false;

  bnoWrite(0x07, 0);    // Page 0
  bnoWrite(0x3D, 0x00); // Config mode
  delay(25);
  bnoWrite(0x3E, 0x00); // Normal power
  bnoWrite(0x3B, 0x00); // Degrees, m/s^2

  // Load 22-byte calibration from NVS
  nvs.begin("bno_calib", false);
  if (nvs.isKey("offsets")) {
    uint8_t calibBuf[22];
    if (nvs.getBytes("offsets", calibBuf, 22) == 22) {
      for (uint8_t i = 0; i < 22; i++) {
        bnoWrite(0x55 + i, calibBuf[i]);
      }
      Serial.println("EVT,BNO_NVS_CALIB_RESTORED");
    }
  }

  bnoWrite(0x3D, 0x0C); // NDOF mode
  delay(20);
  return true;
}

void updateBNO055() {
  if (!bnoAvailable) return;
  uint8_t rawEuler[6];
  if (bnoRead(0x1A, rawEuler, 6)) {
    int16_t h = (int16_t)(rawEuler[0] | (rawEuler[1] << 8));
    int16_t r = (int16_t)(rawEuler[2] | (rawEuler[3] << 8));
    int16_t p = (int16_t)(rawEuler[4] | (rawEuler[5] << 8));
    imuHeading = h / 16.0f;
    imuRoll    = r / 16.0f;
    imuPitch   = p / 16.0f;
  }
}

// Normalize angle difference to [-180, +180]
float diffAngle(float current, float target) {
  float d = current - target;
  while (d > 180.0f)  d -= 360.0f;
  while (d < -180.0f) d += 360.0f;
  return d;
}

// --- CLOSED LOOP HEADING LOCK MOTOR ADJUSTMENT ---
void applyHeadingCorrection(int8_t baseDir, uint8_t baseDuty) {
  float yawError = diffAngle(imuHeading, imuTargetYaw);
  float correction = imuKp * yawError; // Positive error (drifted right) -> turn left

  // Adjust left vs right speeds
  int leftDuty  = (int)baseDuty - (int)correction;
  int rightDuty = (int)baseDuty + (int)correction;

  leftDuty  = constrain(leftDuty, 15, 90);
  rightDuty = constrain(rightDuty, 15, 90);

  // Apply wheel trim
  uint8_t dutyFL = (uint8_t)constrain((int)(leftDuty  * wheelTrim[FL]), 10, 100);
  uint8_t dutyRL = (uint8_t)constrain((int)(leftDuty  * wheelTrim[RL]), 10, 100);
  uint8_t dutyFR = (uint8_t)constrain((int)(rightDuty * wheelTrim[FR]), 10, 100);
  uint8_t dutyRR = (uint8_t)constrain((int)(rightDuty * wheelTrim[RR]), 10, 100);

  setMotor(FL, baseDir, dutyFL);
  setMotor(RL, baseDir, dutyRL);
  setMotor(FR, baseDir, dutyFR);
  setMotor(RR, baseDir, dutyRR);
}

// --- TELEMETRY ---
void outputTelemetry() {
  int32_t counts[WHEEL_COUNT];
  getCounts(counts);

  // Format: TELEM,fl,fr,rl,rr,heading,roll,pitch,mode
  Serial.printf("TELEM,%ld,%ld,%ld,%ld,%.2f,%.2f,%.2f,%d\n",
                (long)counts[FL], (long)counts[FR], (long)counts[RL], (long)counts[RR],
                imuHeading, imuRoll, imuPitch, (int)currentMode);
}

// --- MOTION EXECUTION CONTROLLER ---
void updateMotionController() {
  // Chỉ kiểm soát các chế độ mục tiêu tự hành (RUN_TURNS, RUN_DIST, ROTATE_DEG, MANUAL)
  // MODE_IDLE và MODE_ROS_MOTORS có cơ chế dừng / Watchdog riêng, không chạy khối này!
  if (currentMode != MODE_RUN_TURNS && currentMode != MODE_RUN_DIST && currentMode != MODE_ROTATE_DEG && currentMode != MODE_MANUAL) {
    return;
  }

  // Watchdog / Timeout protection
  if (millis() - motionStartMs > motionTimeoutMs) {
    stopAllMotors();
    Serial.println("EVT,MOTION_TIMEOUT");
    return;
  }

  int32_t counts[WHEEL_COUNT];
  getCounts(counts);

  if (currentMode == MODE_RUN_TURNS) {
    bool allReached = true;
    for (uint8_t i = 0; i < WHEEL_COUNT; i++) {
      if (!singleWheelActive[i]) continue;
      int32_t delta = abs(counts[i] - startCounts[i]);
      if (delta >= abs(targetCounts[i])) {
        setMotor(i, 0, 0);
      } else {
        allReached = false;
      }
    }
    if (allReached) {
      stopAllMotors();
      Serial.println("EVT,RUN_TURNS_DONE");
    }
  }
  else if (currentMode == MODE_RUN_DIST) {
    int32_t avgDelta = 0;
    for (uint8_t i = 0; i < WHEEL_COUNT; i++) {
      avgDelta += abs(counts[i] - startCounts[i]);
    }
    avgDelta /= 4;

    if (avgDelta >= abs(targetCounts[0])) {
      stopAllMotors();
      Serial.println("EVT,RUN_DIST_DONE");
    } else {
      int8_t dir = (targetCounts[0] >= 0) ? 1 : -1;
      if (imuHeadingLock && bnoAvailable) {
        applyHeadingCorrection(dir, runSpeed);
      }
    }
  }
  else if (currentMode == MODE_ROTATE_DEG) {
    // 1. Calculate incremental yaw change from BNO055
    float dYaw = imuHeading - rotLastYaw;
    while (dYaw > 180.0f)  dYaw -= 360.0f;
    while (dYaw < -180.0f) dYaw += 360.0f;
    rotAccumulated += dYaw;
    rotLastYaw = imuHeading;

    // 2. Remaining error to target
    float remaining = rotTargetDeg - rotAccumulated;

    // 3. Stopping condition:
    // If target > 0 (CW): stop when remaining <= 1.5 deg or we crossed target (remaining <= 0)
    // If target < 0 (CCW): stop when remaining >= -1.5 deg or we crossed target (remaining >= 0)
    bool done = false;
    if (fabs(remaining) <= 2.0f) {
      done = true;
    } else if (rotTargetDeg > 0 && remaining <= 0.0f) {
      done = true;
    } else if (rotTargetDeg < 0 && remaining >= 0.0f) {
      done = true;
    }

    if (done) {
      stopAllMotors();
      Serial.println("EVT,ROTATE_DONE");
    } else {
      // 4. Smooth linear deceleration (ramp-down) in the last 30 degrees, floored at MIN_ROTATE_PWM
      float absRem = fabs(remaining);
      uint8_t minSpd = MIN_ROTATE_PWM;
      uint8_t peakSpd = (runSpeed < minSpd) ? minSpd : runSpeed;
      uint8_t rotSpeed;
      if (absRem > 30.0f) {
        rotSpeed = peakSpd;
      } else {
        rotSpeed = (uint8_t)constrain((int)(minSpd + (peakSpd - minSpd) * (absRem / 30.0f)), minSpd, (int)peakSpd);
      }

      // 5. Motor directions for in-place rotation (matching robot_4wheel_uart_debug CW/CCW):
      // CW  (remaining > 0): {FL:+1, FR:-1, RL:-1, RR:+1}
      // CCW (remaining < 0): {FL:-1, FR:+1, RL:+1, RR:-1}
      int8_t dirCW = (remaining > 0) ? +1 : -1;
      setMotor(FL, +dirCW, rotSpeed);
      setMotor(FR, -dirCW, rotSpeed);
      setMotor(RL, -dirCW, rotSpeed);
      setMotor(RR, +dirCW, rotSpeed);
    }
  }
}

// --- COMMAND PARSER ---
void processCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

  if (cmd == "PING") {
    Serial.printf("PONG,%lu\n", millis());
  }
  else if (cmd == "STOP") {
    stopAllMotors();
    lastMotorCmdMs = millis();
    Serial.println("ACK,STOP");
  }
  else if (cmd == "ZERO") {
    noInterrupts();
    for (uint8_t i = 0; i < WHEEL_COUNT; i++) rawEncoderCounts[i] = 0;
    interrupts();
    Serial.println("ACK,ZERO");
  }
  else if (cmd.startsWith("MOTORS,")) {
    // Direct 4-wheel signed PWM control for ROS 2 base controller: MOTORS,fl,fr,rl,rr (-100..+100)
    int fl = 0, fr = 0, rl = 0, rr = 0;
    if (sscanf(cmd.c_str(), "MOTORS,%d,%d,%d,%d", &fl, &fr, &rl, &rr) == 4) {
      fl = constrain(fl, -100, 100);
      fr = constrain(fr, -100, 100);
      rl = constrain(rl, -100, 100);
      rr = constrain(rr, -100, 100);

      setMotor(FL, (fl > 0) ? +1 : ((fl < 0) ? -1 : 0), abs(fl));
      setMotor(FR, (fr > 0) ? +1 : ((fr < 0) ? -1 : 0), abs(fr));
      setMotor(RL, (rl > 0) ? +1 : ((rl < 0) ? -1 : 0), abs(rl));
      setMotor(RR, (rr > 0) ? +1 : ((rr < 0) ? -1 : 0), abs(rr));

      if (fl == 0 && fr == 0 && rl == 0 && rr == 0) {
        currentMode = MODE_IDLE;
      } else {
        currentMode = MODE_ROS_MOTORS;
      }
      lastMotorCmdMs = millis();
    }
  }
  else if (cmd.startsWith("JOG,")) {
    // JOG,dir=FWD|BACK|LEFT|RIGHT|ROT_L|ROT_R|STOP,speed=35
    String dir = "";
    int spd = 35;
    int idxDir = cmd.indexOf("dir=");
    if (idxDir != -1) {
      int comma = cmd.indexOf(',', idxDir);
      dir = (comma == -1) ? cmd.substring(idxDir + 4) : cmd.substring(idxDir + 4, comma);
    }
    int idxSpd = cmd.indexOf("speed=");
    if (idxSpd != -1) {
      spd = cmd.substring(idxSpd + 6).toInt();
    }
    spd = constrain(spd, 15, 100);

    if (dir == "STOP") {
      stopAllMotors();
      lastMotorCmdMs = millis();
    } else {
      currentMode = MODE_MANUAL;
      lastMotorCmdMs = millis();
      motionStartMs = millis();
      motionTimeoutMs = 10000;
      imuTargetYaw = imuHeading;

      if (dir == "FWD") {
        if (imuHeadingLock && bnoAvailable) {
          applyHeadingCorrection(1, spd);
        } else {
          setMotor(FL, +1, spd); setMotor(FR, +1, spd);
          setMotor(RL, +1, spd); setMotor(RR, +1, spd);
        }
      }
      else if (dir == "BACK") {
        if (imuHeadingLock && bnoAvailable) {
          applyHeadingCorrection(-1, spd);
        } else {
          setMotor(FL, -1, spd); setMotor(FR, -1, spd);
          setMotor(RL, -1, spd); setMotor(RR, -1, spd);
        }
      }
      else if (dir == "RIGHT") {
        // Standard Mecanum Strafe Right (from robot_4wheel_uart_debug): {+1, -1, +1, -1}
        setMotor(FL, +1, spd); setMotor(FR, -1, spd);
        setMotor(RL, +1, spd); setMotor(RR, -1, spd);
      }
      else if (dir == "LEFT") {
        // Standard Mecanum Strafe Left (from robot_4wheel_uart_debug): {-1, +1, -1, +1}
        setMotor(FL, -1, spd); setMotor(FR, +1, spd);
        setMotor(RL, -1, spd); setMotor(RR, +1, spd);
      }
      else if (dir == "ROT_R" || dir == "CW") {
        // Standard Mecanum Spin CW / Rotate Right (from robot_4wheel_uart_debug): {+1, -1, -1, +1}
        setMotor(FL, +1, spd); setMotor(FR, -1, spd);
        setMotor(RL, -1, spd); setMotor(RR, +1, spd);
      }
      else if (dir == "ROT_L" || dir == "CCW") {
        // Standard Mecanum Spin CCW / Rotate Left (from robot_4wheel_uart_debug): {-1, +1, +1, -1}
        setMotor(FL, -1, spd); setMotor(FR, +1, spd);
        setMotor(RL, +1, spd); setMotor(RR, -1, spd);
      }
    }
    Serial.printf("ACK,JOG=%s\n", dir.c_str());
  }
  else if (cmd.startsWith("RUN_TURNS,")) {
    // Format: RUN_TURNS,wheel=ALL|FL|FR|RL|RR,turns=7.0,speed=35
    float turns = 7.0f;
    String targetWh = "ALL";
    int spd = 35;

    int idxWh = cmd.indexOf("wheel=");
    if (idxWh != -1) {
      int comma = cmd.indexOf(',', idxWh);
      targetWh = (comma == -1) ? cmd.substring(idxWh + 6) : cmd.substring(idxWh + 6, comma);
    }
    int idxT = cmd.indexOf("turns=");
    if (idxT != -1) {
      int comma = cmd.indexOf(',', idxT);
      turns = (comma == -1) ? cmd.substring(idxT + 6).toFloat() : cmd.substring(idxT + 6, comma).toFloat();
    }
    int idxS = cmd.indexOf("speed=");
    if (idxS != -1) {
      spd = cmd.substring(idxS + 6).toInt();
    }

    runSpeed = constrain(spd, 20, 90);
    int32_t countsNeeded = (int32_t)(turns * calibCPR);
    int8_t dir = (turns >= 0) ? +1 : -1;

    getCounts(startCounts);
    for (uint8_t i = 0; i < WHEEL_COUNT; i++) {
      singleWheelActive[i] = (targetWh == "ALL" || targetWh == wheelNames[i]);
      targetCounts[i] = singleWheelActive[i] ? countsNeeded : 0;
      if (singleWheelActive[i]) {
        setMotor(i, dir, runSpeed);
      } else {
        setMotor(i, 0, 0);
      }
    }
    currentMode = MODE_RUN_TURNS;
    motionStartMs = millis();
    motionTimeoutMs = (uint32_t)(fabs(turns) * 4000) + 3000;
    Serial.printf("ACK,RUN_TURNS,target=%s,turns=%.2f\n", targetWh.c_str(), turns);
  }
  else if (cmd.startsWith("RUN_DIST,")) {
    // Format: RUN_DIST,dist=1.0,speed=35
    float dist = 1.0f;
    int spd = 35;
    int idxD = cmd.indexOf("dist=");
    if (idxD != -1) {
      int comma = cmd.indexOf(',', idxD);
      dist = (comma == -1) ? cmd.substring(idxD + 5).toFloat() : cmd.substring(idxD + 5, comma).toFloat();
    }
    int idxS = cmd.indexOf("speed=");
    if (idxS != -1) spd = cmd.substring(idxS + 6).toInt();

    runSpeed = constrain(spd, 20, 80);
    int32_t needed = (int32_t)(dist * calibCountsPerMeter);
    int8_t dir = (dist >= 0) ? +1 : -1;

    getCounts(startCounts);
    for (uint8_t i = 0; i < WHEEL_COUNT; i++) {
      targetCounts[i] = needed;
      setMotor(i, dir, (uint8_t)(runSpeed * wheelTrim[i]));
    }
    imuTargetYaw = imuHeading;
    currentMode = MODE_RUN_DIST;
    motionStartMs = millis();
    motionTimeoutMs = (uint32_t)(fabs(dist) * 10000) + 4000;
    Serial.printf("ACK,RUN_DIST,dist=%.2f,needed=%ld\n", dist, (long)needed);
  }
  else if (cmd.startsWith("ROTATE,")) {
    // Format: ROTATE,deg=90.0,speed=35
    float deg = 90.0f;
    int spd = 35;
    int idxD = cmd.indexOf("deg=");
    if (idxD != -1) {
      int comma = cmd.indexOf(',', idxD);
      deg = (comma == -1) ? cmd.substring(idxD + 4).toFloat() : cmd.substring(idxD + 4, comma).toFloat();
    }
    int idxS = cmd.indexOf("speed=");
    if (idxS != -1) spd = cmd.substring(idxS + 6).toInt();

    runSpeed = constrain(spd, MIN_ROTATE_PWM, 90);
    rotTargetDeg = deg;
    rotAccumulated = 0.0f;
    rotLastYaw = imuHeading;

    currentMode = MODE_ROTATE_DEG;
    motionStartMs = millis();
    motionTimeoutMs = (uint32_t)(fabs(deg) / 90.0f * 4000) + 6000;
    Serial.printf("ACK,ROTATE,targetDeg=%.2f\n", rotTargetDeg);
  }
  else if (cmd.startsWith("SET_LOCK,")) {
    imuHeadingLock = (cmd.substring(9).toInt() == 1);
    if (imuHeadingLock) imuTargetYaw = imuHeading;
    Serial.printf("ACK,SET_LOCK=%d\n", imuHeadingLock ? 1 : 0);
  }
  else if (cmd.startsWith("SET_TRIM,")) {
    // Format: SET_TRIM,fl=1.0087,fr=1.0056,rl=0.9956,rr=0.9903
    // Save into NVS
    nvs.begin("mecanum_calib", false);
    // Parse
    char buf[128];
    cmd.toCharArray(buf, sizeof(buf));
    char *p = strtok(buf, ",");
    while (p) {
      if (strncmp(p, "fl=", 3) == 0) wheelTrim[FL] = atof(p + 3);
      if (strncmp(p, "fr=", 3) == 0) wheelTrim[FR] = atof(p + 3);
      if (strncmp(p, "rl=", 3) == 0) wheelTrim[RL] = atof(p + 3);
      if (strncmp(p, "rr=", 3) == 0) wheelTrim[RR] = atof(p + 3);
      p = strtok(NULL, ",");
    }
    nvs.putBytes("trim", wheelTrim, sizeof(wheelTrim));
    Serial.printf("ACK,SET_TRIM,%.4f,%.4f,%.4f,%.4f\n",
                  wheelTrim[FL], wheelTrim[FR], wheelTrim[RL], wheelTrim[RR]);
  }
  else if (cmd.startsWith("SET_SCALE,")) {
    calibCountsPerMeter = cmd.substring(10).toFloat();
    nvs.begin("mecanum_calib", false);
    nvs.putFloat("scale", calibCountsPerMeter);
    Serial.printf("ACK,SET_SCALE=%.2f\n", calibCountsPerMeter);
  }
  else if (cmd.startsWith("SET_REF_YAW,")) {
    calibRefYaw = cmd.substring(12).toFloat();
    while (calibRefYaw >= 360.0f) calibRefYaw -= 360.0f;
    while (calibRefYaw < 0.0f)    calibRefYaw += 360.0f;
    nvs.begin("mecanum_calib", false);
    nvs.putFloat("ref_yaw", calibRefYaw);
    Serial.printf("ACK,SET_REF_YAW=%.2f\n", calibRefYaw);
  }
  else if (cmd.startsWith("SET_TARGET_YAW,")) {
    imuTargetYaw = cmd.substring(15).toFloat();
    while (imuTargetYaw >= 360.0f) imuTargetYaw -= 360.0f;
    while (imuTargetYaw < 0.0f)    imuTargetYaw += 360.0f;
    Serial.printf("ACK,SET_TARGET_YAW=%.2f\n", imuTargetYaw);
  }
  else if (cmd == "INFO") {
    Serial.printf("INFO,CPR=%.1f,SCALE=%.2f,REF_YAW=%.2f,BNO=%d,LOCK=%d\n",
                  calibCPR, calibCountsPerMeter, calibRefYaw, bnoAvailable ? 1 : 0, imuHeadingLock ? 1 : 0);
  }
  else {
    Serial.println("ERR,UNKNOWN_CMD");
  }
}

// Non-blocking Serial Command Receiver
char rxBuf[128];
uint8_t rxIndex = 0;

void pollSerial() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') {
      rxBuf[rxIndex] = '\0';
      if (rxIndex > 0) {
        processCommand(String(rxBuf));
      }
      rxIndex = 0;
    } else if (c != '\r') {
      if (rxIndex < sizeof(rxBuf) - 1) {
        rxBuf[rxIndex++] = c;
      } else {
        rxIndex = 0; // buffer overflow protection
      }
    }
  }
}

// --- SETUP & MAIN LOOP ---
void setup() {
  Serial.begin(115200);
  delay(400);
  Serial.println("\n=== AGV MECANUM ADVANCED CALIBRATION FIRMWARE ===");

  // Initialize Motor Pins
  for (uint8_t i = 0; i < WHEEL_COUNT; i++) {
    digitalWrite(motors[i].in1, HIGH);
    digitalWrite(motors[i].in2, HIGH);
    pinMode(motors[i].in1, OUTPUT);
    pinMode(motors[i].in2, OUTPUT);
  }

  // Initialize Encoder Pins
  pinMode(FL_ENC_A, INPUT); pinMode(FL_ENC_B, INPUT);
  pinMode(FR_ENC_A, INPUT); pinMode(FR_ENC_B, INPUT);
  pinMode(RL_ENC_A, INPUT); pinMode(RL_ENC_B, INPUT);
  pinMode(RR_ENC_A, INPUT); pinMode(RR_ENC_B, INPUT);

  prevEncState[FL] = (digitalRead(FL_ENC_A) << 1) | digitalRead(FL_ENC_B);
  prevEncState[FR] = (digitalRead(FR_ENC_A) << 1) | digitalRead(FR_ENC_B);
  prevEncState[RL] = (digitalRead(RL_ENC_A) << 1) | digitalRead(RL_ENC_B);
  prevEncState[RR] = (digitalRead(RR_ENC_A) << 1) | digitalRead(RR_ENC_B);

  attachInterrupt(digitalPinToInterrupt(FL_ENC_A), isrFLA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(FL_ENC_B), isrFLB, CHANGE);
  attachInterrupt(digitalPinToInterrupt(FR_ENC_A), isrFRA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(FR_ENC_B), isrFRB, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RL_ENC_A), isrRLA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RL_ENC_B), isrRLB, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RR_ENC_A), isrRRA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RR_ENC_B), isrRRB, CHANGE);

  // Initialize I2C & BNO055
  Wire.begin(BNO_SDA, BNO_SCL, 100000);
  if (initBNO055()) {
    Serial.printf("BNO055_READY,ADDR=0x%02X\n", bnoAddr);
  } else {
    Serial.println("WARN,BNO055_NOT_FOUND");
  }

  // Load Saved Calib from NVS
  nvs.begin("mecanum_calib", false);
  if (nvs.isKey("scale")) {
    calibCountsPerMeter = nvs.getFloat("scale", DEFAULT_COUNTS_PER_M);
  }
  if (nvs.isKey("trim")) {
    nvs.getBytes("trim", wheelTrim, sizeof(wheelTrim));
  }
  if (nvs.isKey("ref_yaw")) {
    calibRefYaw = nvs.getFloat("ref_yaw", 0.0f);
  }

  stopAllMotors();
  Serial.println("SYSTEM_READY");
}

void loop() {
  // 1. Non-blocking Process Serial Commands
  pollSerial();

  // 2. High-speed Software PWM (continuous loop)
  servicePWM();

  // 3. Update Motion Controller (RUN_TURNS, RUN_DIST, ROTATE_DEG)
  updateMotionController();

  // 4. ROS 2 Watchdog Protection (Auto-stop if MOTORS stream stops arriving)
  if (currentMode == MODE_ROS_MOTORS) {
    if (millis() - lastMotorCmdMs > WATCHDOG_TIMEOUT_MS) {
      stopAllMotors();
    }
  }

  // 5. Update BNO055 IMU & Telemetry (20 Hz)
  uint32_t now = millis();
  if (now - lastTelemMs >= TELEM_INTERVAL_MS) {
    lastTelemMs = now;
    updateBNO055();
    outputTelemetry();
  }
}
