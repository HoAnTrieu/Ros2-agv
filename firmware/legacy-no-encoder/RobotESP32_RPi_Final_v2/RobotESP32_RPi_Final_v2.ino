#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include "driver/gpio.h"
#include "hal/gpio_ll.h"
#include "soc/gpio_struct.h"

/*
  ============================================================
  ROBOT ESP32 - FINAL RASPBERRY PI SERIAL FIRMWARE
  ============================================================

  Arduino-ESP32 Core: 3.x (tested API target: 3.3.x)

  USB Serial:
    Baud: 230400
    Raspberry Pi/PC -> ESP32 over onboard USB-UART

  MOTOR PIN MAP - confirmed physical position:
    FL: GPIO32 / GPIO33
    FR: GPIO25 / GPIO26
    RL: GPIO18 / GPIO19
    RR: GPIO16 / GPIO17

  XY-160D:
    ENA / ENB -> 5V fixed
    Inputs are driven as OPEN-DRAIN:
      LOW  = ESP32 sinks to GND
      HIGH = released / high-Z, XY-160D pulls input high

  MPU6050:
    SDA -> GPIO21
    SCL -> GPIO22
    VCC -> 3.3V
    GND -> GND

  RESERVED FOR FUTURE HC-SR04:
    Front: TRIG 23, ECHO 34
    Rear : TRIG 27, ECHO 35
    Left : TRIG 14, ECHO 36
    Right: TRIG 13, ECHO 39

  ------------------------------------------------------------
  SERIAL COMMANDS (newline terminated)
  ------------------------------------------------------------

  HELLO
  PING
  STOP

  VEL,vx,vy,wz
    vx: -1..+1   (+ forward)
    vy: -1..+1   (+ strafe right)
    wz: -1..+1   (+ rotate right/CW)

  MOTOR,id,value
    id: 0=FL 1=FR 2=RL 3=RR
    value: -1..+1
    Streaming diagnostic command; watchdog still applies.

  MOTOR,id,value,ms
    Timed single-motor test; auto-stops after ms (50..5000).

  MOVE,vx,vy,wz,ms
    Timed mecanum test; auto-stops after ms (50..5000).
    Useful before Raspberry Pi is connected.

  SPEED,value
    value: 0..1, global output limit

  TRIM,fl,fr,rl,rr
    each: 0.50..1.50

  MINPWM,fl,fr,rl,rr
    each: 0..220

  INV,fl,fr,rl,rr
    each: 0 or 1

  RAMP,value
    0..80 PWM counts per 5 ms control tick
    0 = no ramp

  TELEM,hz
    0 = off, 1..100 Hz

  RAW,0|1
    Enable/disable additional IMURAW lines

  ZEROYAW
  CALIMU
  STATUS
  SAVE
  DEFAULT

  ------------------------------------------------------------
  TELEMETRY
  ------------------------------------------------------------

  TEL,ms,flags,fl,fr,rl,rr,ax,ay,az,gx,gy,gz,roll,pitch,yaw

  Units:
    motor: signed PWM -255..255
    accel: g
    gyro : deg/s
    angle: deg

  Optional when RAW=1:
    IMURAW,ms,ax,ay,az,gx,gy,gz,temp

  Flags:
    bit 0 = IMU missing
    bit 1 = IMU read error
    bit 2 = command watchdog timeout
    bit 3 = serial RX overflow

  IMPORTANT:
    While moving, Raspberry Pi should continuously send VEL commands
    at ~20-50 Hz. If no motion command arrives for 300 ms, ESP32
    automatically brakes the robot.
  ============================================================
*/

// ============================================================
// VERSION / SERIAL
// ============================================================

static const char* FW_VERSION = "robot-esp32-1.0";
static const uint32_t SERIAL_BAUD = 230400;

// ============================================================
// MOTOR PINS
// ============================================================

enum MotorID : uint8_t {
  MOTOR_FL = 0,
  MOTOR_FR = 1,
  MOTOR_RL = 2,
  MOTOR_RR = 3,
  MOTOR_COUNT = 4
};

static const uint8_t MOTOR_PIN_A[MOTOR_COUNT] = {
  32,  // FL thật
  25,  // FR thật
  18,  // RL thật
  16   // RR thật
};

static const uint8_t MOTOR_PIN_B[MOTOR_COUNT] = {
  33,  // FL thật
  26,  // FR thật
  19,  // RL thật
  17   // RR thật
};

static const char* MOTOR_NAME[MOTOR_COUNT] = {
  "FL", "FR", "RL", "RR"
};

// ============================================================
// RESERVED PINS - FUTURE HC-SR04
// ============================================================

static const uint8_t US_FRONT_TRIG = 23;
static const uint8_t US_FRONT_ECHO = 34;
static const uint8_t US_REAR_TRIG  = 27;
static const uint8_t US_REAR_ECHO  = 35;
static const uint8_t US_LEFT_TRIG  = 14;
static const uint8_t US_LEFT_ECHO  = 36;
static const uint8_t US_RIGHT_TRIG = 13;
static const uint8_t US_RIGHT_ECHO = 39;

// ============================================================
// MOTOR PWM / CONTROL LOOP
// ============================================================

static const uint32_t MOTOR_PWM_FREQ = 500;   // known-good region for this XY-160D setup
static const uint8_t MOTOR_PWM_BITS = 8;
static const uint16_t PWM_MAX = 255;

static const uint32_t CONTROL_PERIOD_US = 5000;  // 200 Hz
static const uint32_t COMMAND_TIMEOUT_MS = 300;

// ============================================================
// MPU6050
// ============================================================

static const uint8_t I2C_SDA = 21;
static const uint8_t I2C_SCL = 22;
static const uint32_t I2C_FREQ = 400000;

static const uint8_t MPU_ADDR_A = 0x68;
static const uint8_t MPU_ADDR_B = 0x69;

static const uint8_t MPU_REG_SMPLRT_DIV   = 0x19;
static const uint8_t MPU_REG_CONFIG       = 0x1A;
static const uint8_t MPU_REG_GYRO_CONFIG  = 0x1B;
static const uint8_t MPU_REG_ACCEL_CONFIG = 0x1C;
static const uint8_t MPU_REG_ACCEL_XOUT_H = 0x3B;
static const uint8_t MPU_REG_PWR_MGMT_1   = 0x6B;
static const uint8_t MPU_REG_WHO_AM_I     = 0x75;

static const uint32_t IMU_PERIOD_US = 10000; // 100 Hz
static const float GYRO_DEADBAND_DPS = 0.10f;

// ============================================================
// FAULT FLAGS
// ============================================================

enum FaultFlags : uint32_t {
  FAULT_NONE        = 0,
  FAULT_IMU_MISSING = 1UL << 0,
  FAULT_IMU_READ    = 1UL << 1,
  FAULT_CMD_TIMEOUT = 1UL << 2,
  FAULT_RX_OVERFLOW = 1UL << 3
};

uint32_t faultFlags = FAULT_NONE;

// ============================================================
// CONFIG
// ============================================================

struct RobotConfig {
  float trim[MOTOR_COUNT];
  uint8_t minPWM[MOTOR_COUNT];
  bool invert[MOTOR_COUNT];

  float maxSpeed;       // 0..1
  uint8_t rampStep;     // PWM counts / 5ms; 0 = disabled
  uint8_t telemetryHz;  // 0..100
};

RobotConfig cfg;
Preferences prefs;

void setConfigDefaults() {
  for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
    cfg.trim[i] = 1.0f;
    cfg.minPWM[i] = 0;
    cfg.invert[i] = false;
  }

  cfg.maxSpeed = 1.00f;
  cfg.rampStep = 8;
  cfg.telemetryHz = 50;
}

void loadConfig() {
  setConfigDefaults();

  prefs.begin("robot", false);

  cfg.maxSpeed = prefs.getFloat("maxspd", cfg.maxSpeed);
  cfg.rampStep = prefs.getUChar("ramp", cfg.rampStep);
  cfg.telemetryHz = prefs.getUChar("telhz", cfg.telemetryHz);

  for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
    char key[12];

    snprintf(key, sizeof(key), "trim%u", i);
    cfg.trim[i] = prefs.getFloat(key, cfg.trim[i]);

    snprintf(key, sizeof(key), "min%u", i);
    cfg.minPWM[i] = prefs.getUChar(key, cfg.minPWM[i]);

    snprintf(key, sizeof(key), "inv%u", i);
    cfg.invert[i] = prefs.getBool(key, cfg.invert[i]);
  }

  cfg.maxSpeed = constrain(cfg.maxSpeed, 0.0f, 1.0f);
  cfg.rampStep = constrain((int)cfg.rampStep, 0, 80);
  cfg.telemetryHz = constrain((int)cfg.telemetryHz, 0, 100);

  for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
    cfg.trim[i] = constrain(cfg.trim[i], 0.50f, 1.50f);
    cfg.minPWM[i] = constrain((int)cfg.minPWM[i], 0, 220);
  }
}

void saveConfig() {
  prefs.putFloat("maxspd", cfg.maxSpeed);
  prefs.putUChar("ramp", cfg.rampStep);
  prefs.putUChar("telhz", cfg.telemetryHz);

  for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
    char key[12];

    snprintf(key, sizeof(key), "trim%u", i);
    prefs.putFloat(key, cfg.trim[i]);

    snprintf(key, sizeof(key), "min%u", i);
    prefs.putUChar(key, cfg.minPWM[i]);

    snprintf(key, sizeof(key), "inv%u", i);
    prefs.putBool(key, cfg.invert[i]);
  }
}

// ============================================================
// MOTOR STATE
// ============================================================

float requestedVx = 0.0f;
float requestedVy = 0.0f;
float requestedWz = 0.0f;

float motorTarget[MOTOR_COUNT] = {0, 0, 0, 0};
float motorCurrent[MOTOR_COUNT] = {0, 0, 0, 0};
int16_t motorOutput[MOTOR_COUNT] = {0, 0, 0, 0};

bool motionCommandActive = false;
bool timedMotionActive = false;
uint32_t timedMotionEndMs = 0;
uint32_t lastMotionCommandMs = 0;
uint32_t lastControlUs = 0;

// ============================================================
// MOTOR HARDWARE - OPEN DRAIN LEDC
// ============================================================

bool attachOpenDrainPWM(uint8_t pin) {
  // The pin is already held LOW before LEDC is attached, so the driver
  // stays in the safe/brake state while peripherals are configured.
  if (!ledcAttach(pin, MOTOR_PWM_FREQ, MOTOR_PWM_BITS)) {
    return false;
  }

  // Make the GPIO output stage open-drain WITHOUT changing the
  // LEDC GPIO-matrix routing. gpio_set_direction()/pinMode() here
  // would detach or overwrite the LEDC peripheral routing.
  gpio_ll_od_enable(&GPIO, (uint32_t)pin);

  gpio_pullup_dis((gpio_num_t)pin);
  gpio_pulldown_dis((gpio_num_t)pin);

  // 0 = constant LOW -> sink active. Both pins LOW = brake.
  ledcWrite(pin, 0);
  return true;
}

bool initMotors() {
  bool ok = true;

  // Force LOW/LOW on every motor before attaching LEDC.
  // This avoids a brief floating/high state that could twitch a wheel at boot.
  for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
    pinMode(MOTOR_PIN_A[i], OUTPUT);
    pinMode(MOTOR_PIN_B[i], OUTPUT);
    digitalWrite(MOTOR_PIN_A[i], LOW);
    digitalWrite(MOTOR_PIN_B[i], LOW);
  }

  for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
    ok &= attachOpenDrainPWM(MOTOR_PIN_A[i]);
    ok &= attachOpenDrainPWM(MOTOR_PIN_B[i]);
  }

  return ok;
}

inline void releasePin(uint8_t pin) {
  ledcWrite(pin, PWM_MAX);
}

inline void sinkPinFull(uint8_t pin) {
  ledcWrite(pin, 0);
}

inline void sinkPinPWM(uint8_t pin, uint8_t power) {
  // LEDC duty is HIGH fraction.
  // Open-drain HIGH = released, LOW = sinking.
  // Therefore desired motor power is the LOW fraction.
  ledcWrite(pin, PWM_MAX - power);
}

void brakeMotorHardware(uint8_t id) {
  sinkPinFull(MOTOR_PIN_A[id]);
  sinkPinFull(MOTOR_PIN_B[id]);
  motorOutput[id] = 0;
}

void coastMotorHardware(uint8_t id) {
  releasePin(MOTOR_PIN_A[id]);
  releasePin(MOTOR_PIN_B[id]);
  motorOutput[id] = 0;
}

int16_t calibrateMotorPWM(uint8_t id, float signedPWM) {
  signedPWM = constrain(signedPWM, -255.0f, 255.0f);

  if (cfg.invert[id]) {
    signedPWM = -signedPWM;
  }

  if (fabsf(signedPWM) < 0.5f) {
    return 0;
  }

  const bool positive = signedPWM > 0;
  float mag = fabsf(signedPWM) * cfg.trim[id];
  mag = constrain(mag, 0.0f, 255.0f);

  // Map non-zero command into minPWM..255.
  const float minPwm = cfg.minPWM[id];
  mag = minPwm + (mag / 255.0f) * (255.0f - minPwm);

  int16_t out = (int16_t)lroundf(constrain(mag, 0.0f, 255.0f));
  return positive ? out : -out;
}

void writeMotorHardware(uint8_t id, float signedPWM) {
  int16_t out = calibrateMotorPWM(id, signedPWM);
  motorOutput[id] = out;

  if (out == 0) {
    // Final production behavior: brake at zero.
    brakeMotorHardware(id);
    return;
  }

  uint8_t power = (uint8_t)abs(out);

  if (out > 0) {
    // Direction + (same direction definition as the confirmed test firmware):
    // A released, B sinks PWM.
    releasePin(MOTOR_PIN_A[id]);
    sinkPinPWM(MOTOR_PIN_B[id], power);
  } else {
    // Direction -:
    // B released, A sinks PWM.
    sinkPinPWM(MOTOR_PIN_A[id], power);
    releasePin(MOTOR_PIN_B[id]);
  }
}

void hardStop() {
  timedMotionActive = false;
  requestedVx = 0;
  requestedVy = 0;
  requestedWz = 0;
  motionCommandActive = false;

  for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
    motorTarget[i] = 0;
    motorCurrent[i] = 0;
    brakeMotorHardware(i);
  }
}

// ============================================================
// MECANUM MIXER
// ============================================================
//
// Empirically confirmed robot directions:
//   Forward = 1 4 5 8 => [+,-,+,-]
//   Left    = 2 3 5 8 => [-,+,+,-]
//   Right   = 1 4 6 7 => [+,-,-,+]
//
// Coordinates:
//   vx + = forward
//   vy + = right
//   wz + = rotate right / clockwise
//
// Mixer matching this exact robot wiring:
//   FL = +vx +vy +wz
//   FR = -vx -vy +wz
//   RL = +vx -vy +wz
//   RR = -vx +vy +wz
// ============================================================

void setVelocityCommand(float vx, float vy, float wz) {
  timedMotionActive = false;
  vx = constrain(vx, -1.0f, 1.0f);
  vy = constrain(vy, -1.0f, 1.0f);
  wz = constrain(wz, -1.0f, 1.0f);

  requestedVx = vx;
  requestedVy = vy;
  requestedWz = wz;

  float mix[MOTOR_COUNT];

  mix[MOTOR_FL] = -vx - vy + wz;
  mix[MOTOR_FR] =  vx + vy + wz;
  mix[MOTOR_RL] = -vx + vy + wz;
  mix[MOTOR_RR] =  vx - vy + wz;

  float maxMag = 1.0f;
  for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
    maxMag = max(maxMag, fabsf(mix[i]));
  }

  const float scale = 255.0f * cfg.maxSpeed;

  for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
    mix[i] /= maxMag;
    motorTarget[i] = mix[i] * scale;
  }

  const bool moving =
    fabsf(vx) > 0.001f ||
    fabsf(vy) > 0.001f ||
    fabsf(wz) > 0.001f;

  motionCommandActive = moving;
  lastMotionCommandMs = millis();
  faultFlags &= ~FAULT_CMD_TIMEOUT;

  if (!moving) {
    for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
      motorTarget[i] = 0;
    }
  }
}

void setDiagnosticMotor(uint8_t id, float value) {
  timedMotionActive = false;
  value = constrain(value, -1.0f, 1.0f);

  requestedVx = 0;
  requestedVy = 0;
  requestedWz = 0;

  for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
    motorTarget[i] = 0;
  }

  if (id < MOTOR_COUNT) {
    motorTarget[id] = value * 255.0f * cfg.maxSpeed;
  }

  motionCommandActive = fabsf(value) > 0.001f;
  lastMotionCommandMs = millis();
  faultFlags &= ~FAULT_CMD_TIMEOUT;
}


void startTimedVelocity(float vx, float vy, float wz, uint32_t durationMs) {
  durationMs = constrain(durationMs, 50UL, 5000UL);
  setVelocityCommand(vx, vy, wz);
  timedMotionActive = true;
  timedMotionEndMs = millis() + durationMs;
}

void startTimedMotor(uint8_t id, float value, uint32_t durationMs) {
  durationMs = constrain(durationMs, 50UL, 5000UL);
  setDiagnosticMotor(id, value);
  timedMotionActive = true;
  timedMotionEndMs = millis() + durationMs;
}

void updateTimedMotion() {
  if (!timedMotionActive) {
    return;
  }

  if ((int32_t)(millis() - timedMotionEndMs) >= 0) {
    hardStop();
    Serial.println("EVT,TIMED_MOVE_DONE");
  }
}

float rampToward(float current, float target) {
  if (cfg.rampStep == 0) {
    return target;
  }

  float step = cfg.rampStep;

  // Always pass through zero before reversing.
  if ((current > 0 && target < 0) || (current < 0 && target > 0)) {
    if (fabsf(current) <= step) {
      return 0;
    }
    return current > 0 ? current - step : current + step;
  }

  if (current < target) {
    current += step;
    if (current > target) current = target;
  } else if (current > target) {
    current -= step;
    if (current < target) current = target;
  }

  return current;
}

void updateMotorController() {
  uint32_t nowUs = micros();

  if ((uint32_t)(nowUs - lastControlUs) < CONTROL_PERIOD_US) {
    return;
  }

  lastControlUs = nowUs;

  for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
    motorCurrent[i] = rampToward(motorCurrent[i], motorTarget[i]);
    writeMotorHardware(i, motorCurrent[i]);
  }
}

void updateCommandWatchdog() {
  if (timedMotionActive) {
    return;
  }

  if (!motionCommandActive) {
    return;
  }

  if ((uint32_t)(millis() - lastMotionCommandMs) > COMMAND_TIMEOUT_MS) {
    hardStop();
    faultFlags |= FAULT_CMD_TIMEOUT;
  }
}

// ============================================================
// MPU6050 STATE
// ============================================================

uint8_t mpuAddress = MPU_ADDR_A;
bool imuPresent = false;
bool imuInitialized = false;

int16_t rawAx = 0, rawAy = 0, rawAz = 0;
int16_t rawTemp = 0;
int16_t rawGx = 0, rawGy = 0, rawGz = 0;

float ax = 0, ay = 0, az = 0;
float gx = 0, gy = 0, gz = 0;
float imuTempC = 0;

float gyroOffsetX = 0;
float gyroOffsetY = 0;
float gyroOffsetZ = 0;

float rollDeg = 0;
float pitchDeg = 0;
float yawDeg = 0;

uint32_t lastImuUs = 0;
uint32_t lastImuIntegrationUs = 0;

bool imuWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(mpuAddress);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission(true) == 0;
}

uint8_t imuReadByte(uint8_t reg) {
  Wire.beginTransmission(mpuAddress);
  Wire.write(reg);

  if (Wire.endTransmission(false) != 0) {
    return 0xFF;
  }

  if (Wire.requestFrom((uint16_t)mpuAddress, (uint8_t)1, true) != 1) {
    return 0xFF;
  }

  return Wire.read();
}

bool detectMPU() {
  const uint8_t candidates[2] = {MPU_ADDR_A, MPU_ADDR_B};

  for (uint8_t i = 0; i < 2; i++) {
    Wire.beginTransmission(candidates[i]);
    if (Wire.endTransmission(true) == 0) {
      mpuAddress = candidates[i];
      return true;
    }
  }

  return false;
}

bool initMPU() {
  if (!detectMPU()) {
    imuPresent = false;
    faultFlags |= FAULT_IMU_MISSING;
    return false;
  }

  imuPresent = true;
  faultFlags &= ~FAULT_IMU_MISSING;

  // Wake + PLL with X gyro reference
  if (!imuWrite(MPU_REG_PWR_MGMT_1, 0x01)) {
    faultFlags |= FAULT_IMU_READ;
    return false;
  }

  delay(50);

  // DLPF ~44 Hz
  imuWrite(MPU_REG_CONFIG, 0x03);

  // 1kHz / (1 + 9) = 100Hz
  imuWrite(MPU_REG_SMPLRT_DIV, 9);

  // Gyro +/-250 dps
  imuWrite(MPU_REG_GYRO_CONFIG, 0x00);

  // Accel +/-2g
  imuWrite(MPU_REG_ACCEL_CONFIG, 0x00);

  imuInitialized = true;
  return true;
}

bool readMPURaw() {
  if (!imuInitialized) {
    return false;
  }

  Wire.beginTransmission(mpuAddress);
  Wire.write(MPU_REG_ACCEL_XOUT_H);

  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  uint8_t count = Wire.requestFrom((uint16_t)mpuAddress, (uint8_t)14, true);
  if (count != 14) {
    return false;
  }

  rawAx = (int16_t)((Wire.read() << 8) | Wire.read());
  rawAy = (int16_t)((Wire.read() << 8) | Wire.read());
  rawAz = (int16_t)((Wire.read() << 8) | Wire.read());
  rawTemp = (int16_t)((Wire.read() << 8) | Wire.read());
  rawGx = (int16_t)((Wire.read() << 8) | Wire.read());
  rawGy = (int16_t)((Wire.read() << 8) | Wire.read());
  rawGz = (int16_t)((Wire.read() << 8) | Wire.read());

  return true;
}

void convertIMU() {
  ax = rawAx / 16384.0f;
  ay = rawAy / 16384.0f;
  az = rawAz / 16384.0f;

  gx = rawGx / 131.0f - gyroOffsetX;
  gy = rawGy / 131.0f - gyroOffsetY;
  gz = rawGz / 131.0f - gyroOffsetZ;

  if (fabsf(gx) < GYRO_DEADBAND_DPS) gx = 0;
  if (fabsf(gy) < GYRO_DEADBAND_DPS) gy = 0;
  if (fabsf(gz) < GYRO_DEADBAND_DPS) gz = 0;

  imuTempC = rawTemp / 340.0f + 36.53f;
}

bool calibrateGyro(uint16_t samples = 600) {
  if (!imuInitialized) {
    return false;
  }

  hardStop();

  Serial.println("EVT,IMU_CAL_START");

  double sx = 0;
  double sy = 0;
  double sz = 0;
  uint16_t valid = 0;

  for (uint16_t i = 0; i < samples; i++) {
    if (readMPURaw()) {
      sx += rawGx / 131.0f;
      sy += rawGy / 131.0f;
      sz += rawGz / 131.0f;
      valid++;
    }
    delay(2);
  }

  if (valid < samples / 2) {
    faultFlags |= FAULT_IMU_READ;
    Serial.println("ERR,IMU_CAL");
    return false;
  }

  gyroOffsetX = sx / valid;
  gyroOffsetY = sy / valid;
  gyroOffsetZ = sz / valid;

  yawDeg = 0;
  lastImuIntegrationUs = micros();

  faultFlags &= ~FAULT_IMU_READ;
  Serial.println("EVT,IMU_CAL_DONE");
  return true;
}

void initializeOrientation() {
  if (!readMPURaw()) {
    return;
  }

  convertIMU();

  rollDeg = atan2f(ay, az) * 180.0f / PI;
  pitchDeg = atan2f(-ax, sqrtf(ay * ay + az * az)) * 180.0f / PI;
  yawDeg = 0;

  lastImuIntegrationUs = micros();
}

void updateIMU() {
  if (!imuInitialized) {
    return;
  }

  uint32_t nowUs = micros();
  if ((uint32_t)(nowUs - lastImuUs) < IMU_PERIOD_US) {
    return;
  }
  lastImuUs = nowUs;

  if (!readMPURaw()) {
    faultFlags |= FAULT_IMU_READ;
    return;
  }

  faultFlags &= ~FAULT_IMU_READ;
  convertIMU();

  float dt = (nowUs - lastImuIntegrationUs) / 1000000.0f;
  lastImuIntegrationUs = nowUs;

  if (dt <= 0 || dt > 0.1f) {
    dt = 0.01f;
  }

  float accelRoll = atan2f(ay, az) * 180.0f / PI;
  float accelPitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * 180.0f / PI;

  // Complementary filter: accel stabilizes roll/pitch, gyro carries short-term dynamics.
  rollDeg = 0.98f * (rollDeg + gx * dt) + 0.02f * accelRoll;
  pitchDeg = 0.98f * (pitchDeg + gy * dt) + 0.02f * accelPitch;

  // MPU6050 has no magnetometer; yaw is relative and will drift.
  yawDeg += gz * dt;

  while (yawDeg > 180.0f) yawDeg -= 360.0f;
  while (yawDeg < -180.0f) yawDeg += 360.0f;
}

// ============================================================
// SERIAL PROTOCOL
// ============================================================

static const size_t RX_BUFFER_SIZE = 160;
char rxBuffer[RX_BUFFER_SIZE];
size_t rxLength = 0;

bool rawTelemetryEnabled = false;
uint32_t lastTelemetryMs = 0;
uint32_t txDropCount = 0;

void sendAck(const char* what) {
  Serial.print("ACK,");
  Serial.println(what);
}

void sendErr(const char* what) {
  Serial.print("ERR,");
  Serial.println(what);
}

void sendStatus() {
  Serial.printf(
    "STATUS,%s,baud=%lu,pwm=%lu,max=%.3f,ramp=%u,tel=%u,imu=%u,mpu=0x%02X,flags=%lu\n",
    FW_VERSION,
    (unsigned long)SERIAL_BAUD,
    (unsigned long)MOTOR_PWM_FREQ,
    cfg.maxSpeed,
    cfg.rampStep,
    cfg.telemetryHz,
    imuInitialized ? 1 : 0,
    mpuAddress,
    (unsigned long)faultFlags
  );

  Serial.printf(
    "CFG,TRIM,%.3f,%.3f,%.3f,%.3f\n",
    cfg.trim[0], cfg.trim[1], cfg.trim[2], cfg.trim[3]
  );

  Serial.printf(
    "CFG,MINPWM,%u,%u,%u,%u\n",
    cfg.minPWM[0], cfg.minPWM[1], cfg.minPWM[2], cfg.minPWM[3]
  );

  Serial.printf(
    "CFG,INV,%u,%u,%u,%u\n",
    cfg.invert[0], cfg.invert[1], cfg.invert[2], cfg.invert[3]
  );
}

void processCommand(char* line) {
  // Trim leading spaces
  while (*line == ' ' || *line == '\t') line++;

  if (*line == '\0') return;

  if (strcmp(line, "HELLO") == 0) {
    Serial.printf("HELLO,%s,PROTO=1\n", FW_VERSION);
    return;
  }

  if (strcmp(line, "PING") == 0) {
    Serial.printf("PONG,%lu\n", (unsigned long)millis());
    return;
  }

  if (strcmp(line, "STOP") == 0) {
    hardStop();
    sendAck("STOP");
    return;
  }

  if (strcmp(line, "STATUS") == 0) {
    sendStatus();
    return;
  }

  if (strcmp(line, "ZEROYAW") == 0) {
    yawDeg = 0;
    sendAck("ZEROYAW");
    return;
  }

  if (strcmp(line, "CALIMU") == 0) {
    if (calibrateGyro()) {
      initializeOrientation();
      sendAck("CALIMU");
    } else {
      sendErr("CALIMU");
    }
    return;
  }

  if (strcmp(line, "SAVE") == 0) {
    saveConfig();
    sendAck("SAVE");
    return;
  }

  if (strcmp(line, "DEFAULT") == 0) {
    hardStop();
    setConfigDefaults();
    saveConfig();
    sendAck("DEFAULT");
    return;
  }

  float a, b, c, d;
  int ia, ib, ic, id;

  if (sscanf(line, "MOVE,%f,%f,%f,%d", &a, &b, &c, &ia) == 4) {
    startTimedVelocity(a, b, c, (uint32_t)constrain(ia, 50, 5000));
    sendAck("MOVE");
    return;
  }

  if (sscanf(line, "MOTOR,%d,%f,%d", &ia, &a, &ib) == 3) {
    if (ia < 0 || ia >= MOTOR_COUNT) {
      sendErr("MOTOR_ID");
      return;
    }
    startTimedMotor((uint8_t)ia, a, (uint32_t)constrain(ib, 50, 5000));
    sendAck("MOTOR_TIMED");
    return;
  }

  if (sscanf(line, "VEL,%f,%f,%f", &a, &b, &c) == 3) {
    setVelocityCommand(a, b, c);
    return;
  }

  if (sscanf(line, "MOTOR,%d,%f", &ia, &a) == 2) {
    if (ia < 0 || ia >= MOTOR_COUNT) {
      sendErr("MOTOR_ID");
      return;
    }
    setDiagnosticMotor((uint8_t)ia, a);
    return;
  }

  if (sscanf(line, "SPEED,%f", &a) == 1) {
    cfg.maxSpeed = constrain(a, 0.0f, 1.0f);
    sendAck("SPEED");
    return;
  }

  if (sscanf(line, "TRIM,%f,%f,%f,%f", &a, &b, &c, &d) == 4) {
    cfg.trim[0] = constrain(a, 0.50f, 1.50f);
    cfg.trim[1] = constrain(b, 0.50f, 1.50f);
    cfg.trim[2] = constrain(c, 0.50f, 1.50f);
    cfg.trim[3] = constrain(d, 0.50f, 1.50f);
    sendAck("TRIM");
    return;
  }

  if (sscanf(line, "MINPWM,%d,%d,%d,%d", &ia, &ib, &ic, &id) == 4) {
    cfg.minPWM[0] = constrain(ia, 0, 220);
    cfg.minPWM[1] = constrain(ib, 0, 220);
    cfg.minPWM[2] = constrain(ic, 0, 220);
    cfg.minPWM[3] = constrain(id, 0, 220);
    sendAck("MINPWM");
    return;
  }

  if (sscanf(line, "INV,%d,%d,%d,%d", &ia, &ib, &ic, &id) == 4) {
    cfg.invert[0] = ia != 0;
    cfg.invert[1] = ib != 0;
    cfg.invert[2] = ic != 0;
    cfg.invert[3] = id != 0;
    sendAck("INV");
    return;
  }

  if (sscanf(line, "RAMP,%d", &ia) == 1) {
    cfg.rampStep = constrain(ia, 0, 80);
    sendAck("RAMP");
    return;
  }

  if (sscanf(line, "TELEM,%d", &ia) == 1) {
    cfg.telemetryHz = constrain(ia, 0, 100);
    sendAck("TELEM");
    return;
  }

  if (sscanf(line, "RAW,%d", &ia) == 1) {
    rawTelemetryEnabled = ia != 0;
    sendAck("RAW");
    return;
  }

  sendErr("UNKNOWN_CMD");
}

void updateSerialRx() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    if (c == '\r') {
      continue;
    }

    if (c == '\n') {
      rxBuffer[rxLength] = '\0';
      processCommand(rxBuffer);
      rxLength = 0;
      continue;
    }

    if (rxLength < RX_BUFFER_SIZE - 1) {
      rxBuffer[rxLength++] = c;
    } else {
      rxLength = 0;
      faultFlags |= FAULT_RX_OVERFLOW;
      sendErr("RX_OVERFLOW");
    }
  }
}

// ============================================================
// TELEMETRY
// ============================================================

void sendTelemetry() {
  if (cfg.telemetryHz == 0) {
    return;
  }

  const uint32_t periodMs = max(10UL, 1000UL / cfg.telemetryHz);
  uint32_t now = millis();

  if ((uint32_t)(now - lastTelemetryMs) < periodMs) {
    return;
  }
  lastTelemetryMs = now;

  // Avoid stalling the main loop when the host is not reading fast enough.
  if (Serial.availableForWrite() < 64) {
    txDropCount++;
    return;
  }

  Serial.printf(
    "TEL,%lu,%lu,%d,%d,%d,%d,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f\n",
    (unsigned long)now,
    (unsigned long)faultFlags,
    motorOutput[0],
    motorOutput[1],
    motorOutput[2],
    motorOutput[3],
    ax, ay, az,
    gx, gy, gz,
    rollDeg, pitchDeg, yawDeg
  );

  if (rawTelemetryEnabled && Serial.availableForWrite() >= 32) {
    Serial.printf(
      "IMURAW,%lu,%d,%d,%d,%d,%d,%d,%d\n",
      (unsigned long)now,
      rawAx, rawAy, rawAz,
      rawGx, rawGy, rawGz,
      rawTemp
    );
  }
}

// ============================================================
// SETUP
// ============================================================

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(250);

  loadConfig();

  Serial.printf("BOOT,%s\n", FW_VERSION);

  if (!initMotors()) {
    Serial.println("FATAL,MOTOR_PWM_INIT");
    while (true) {
      delay(1000);
    }
  }

  hardStop();

  if (!Wire.begin(I2C_SDA, I2C_SCL, I2C_FREQ)) {
    faultFlags |= FAULT_IMU_MISSING;
    Serial.println("ERR,I2C_INIT");
  } else {
    if (initMPU()) {
      Serial.printf("EVT,MPU_FOUND,0x%02X,WHO=0x%02X\n", mpuAddress, imuReadByte(MPU_REG_WHO_AM_I));
      calibrateGyro();
      initializeOrientation();
    } else {
      Serial.println("ERR,MPU_NOT_FOUND");
    }
  }

  lastControlUs = micros();
  lastImuUs = micros();
  lastImuIntegrationUs = micros();
  lastMotionCommandMs = millis();

  Serial.printf("READY,%s,BAUD=%lu\n", FW_VERSION, (unsigned long)SERIAL_BAUD);
  sendStatus();
}

// ============================================================
// LOOP
// ============================================================

void loop() {
  updateSerialRx();
  updateTimedMotion();
  updateCommandWatchdog();
  updateMotorController();
  updateIMU();
  sendTelemetry();

  // No delay(): serial, motor loop and IMU scheduler remain responsive.
}
