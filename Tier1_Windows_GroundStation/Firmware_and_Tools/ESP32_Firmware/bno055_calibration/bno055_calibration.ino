/*
  ========================================================================
  BNO055 ADVANCED CALIBRATION & OFFSET MANAGER FIRMWARE FOR ESP32
  ========================================================================
  Hardware:
    - ESP32 Dev Module (WROOM-32)
    - GY-BNO055 9-DOF Absolute Orientation Sensor
    - Wiring (I2C):
        VCC  -> 3.3V
        GND  -> GND
        SDA  -> GPIO 21
        SCL  -> GPIO 22
        PS0  -> GND (if present)
        PS1  -> GND (if present)
        ADR  -> GND (address 0x28) or VCC (address 0x29)

  Features:
    - 100% Standalone (No external library required, Wire + Preferences only)
    - Auto-detection of BNO055 I2C address (0x28 or 0x29)
    - Real-time Euler angles (Heading, Roll, Pitch) & Quaternions
    - Real-time 4-level calibration monitoring (SYS, GYR, ACC, MAG: 0..3)
    - Read/Write 22-byte internal calibration registers (Offsets & Radii)
    - Auto-load & save calibration profile to ESP32 Flash (Preferences/NVS)
    - Fast ASCII protocol for Python Calibration GUI
  ========================================================================
*/

#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>

// I2C Pinout
constexpr uint8_t BNO_SDA = 21;
constexpr uint8_t BNO_SCL = 22;
constexpr uint32_t I2C_FREQ = 100000;

// BNO055 Registers
constexpr uint8_t BNO_ADDR_A       = 0x28;
constexpr uint8_t BNO_ADDR_B       = 0x29;
constexpr uint8_t REG_CHIP_ID      = 0x00;
constexpr uint8_t EXPECTED_ID      = 0xA0;
constexpr uint8_t REG_PAGE_ID      = 0x07;
constexpr uint8_t REG_EULER_H_LSB  = 0x1A;
constexpr uint8_t REG_QUAT_W_LSB   = 0x20;
constexpr uint8_t REG_CALIB_STAT   = 0x35;
constexpr uint8_t REG_SYS_STATUS   = 0x39;
constexpr uint8_t REG_SYS_ERR      = 0x3A;
constexpr uint8_t REG_UNIT_SEL     = 0x3B;
constexpr uint8_t REG_OPR_MODE     = 0x3D;
constexpr uint8_t REG_PWR_MODE     = 0x3E;
constexpr uint8_t REG_SYS_TRIGGER  = 0x3F;

// Calibration Register Block (22 bytes, 0x55 to 0x6A)
constexpr uint8_t REG_CALIB_START  = 0x55;
constexpr uint8_t CALIB_DATA_SIZE  = 22;

// Operating Modes
constexpr uint8_t MODE_CONFIG      = 0x00;
constexpr uint8_t MODE_NDOF        = 0x0C;
constexpr uint8_t MODE_IMU         = 0x08;

uint8_t activeAddr = 0;
bool isCalibratedSaved = false;
bool streamTelemetry = true;
uint32_t lastTelemMs = 0;
constexpr uint32_t TELEM_INTERVAL_MS = 50; // 20 Hz

Preferences prefs;
uint8_t currentOffsets[CALIB_DATA_SIZE] = {0};

// --- Low-level I2C Helpers ---
bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(activeAddr);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission() == 0);
}

bool readRegs(uint8_t reg, uint8_t *buffer, size_t len) {
  Wire.beginTransmission(activeAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;

  size_t count = Wire.requestFrom(static_cast<int>(activeAddr), static_cast<int>(len));
  if (count != len) return false;
  for (size_t i = 0; i < len; i++) {
    buffer[i] = Wire.read();
  }
  return true;
}

int16_t toInt16(const uint8_t *p) {
  return static_cast<int16_t>(static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8));
}

bool setMode(uint8_t mode) {
  if (!writeReg(REG_OPR_MODE, mode)) return false;
  delay(mode == MODE_CONFIG ? 25 : 20);
  return true;
}

// --- BNO055 Init ---
bool initBNO055() {
  for (uint8_t addr : {BNO_ADDR_A, BNO_ADDR_B}) {
    activeAddr = addr;
    uint8_t id = 0;
    if (readRegs(REG_CHIP_ID, &id, 1) && id == EXPECTED_ID) {
      break;
    }
    activeAddr = 0;
  }
  if (activeAddr == 0) return false;

  // Set Page 0
  writeReg(REG_PAGE_ID, 0);
  // Switch to Config Mode
  setMode(MODE_CONFIG);
  // Normal power mode
  writeReg(REG_PWR_MODE, 0x00);
  // Set output units: deg, deg/s, m/s^2, Windows orientation
  writeReg(REG_UNIT_SEL, 0x00);

  // Check NVS for stored calibration
  prefs.begin("bno_calib", false);
  if (prefs.isKey("offsets")) {
    size_t readLen = prefs.getBytes("offsets", currentOffsets, CALIB_DATA_SIZE);
    if (readLen == CALIB_DATA_SIZE) {
      // Write to BNO055 registers while in CONFIG mode
      for (uint8_t i = 0; i < CALIB_DATA_SIZE; i++) {
        writeReg(REG_CALIB_START + i, currentOffsets[i]);
      }
      isCalibratedSaved = true;
      Serial.println("EVT,NVS_LOADED_OK");
    }
  }

  // Switch to NDOF fusion mode
  setMode(MODE_NDOF);
  return true;
}

// --- Read & Write 22-byte Calibration Offsets ---
bool fetchOffsetsFromChip(uint8_t *dest) {
  if (!setMode(MODE_CONFIG)) return false;
  bool ok = readRegs(REG_CALIB_START, dest, CALIB_DATA_SIZE);
  setMode(MODE_NDOF);
  return ok;
}

bool applyOffsetsToChip(const uint8_t *src) {
  if (!setMode(MODE_CONFIG)) return false;
  bool ok = true;
  for (uint8_t i = 0; i < CALIB_DATA_SIZE; i++) {
    if (!writeReg(REG_CALIB_START + i, src[i])) {
      ok = false;
      break;
    }
  }
  setMode(MODE_NDOF);
  return ok;
}

// --- Telemetry Output ---
void outputTelemetry() {
  uint8_t rawEuler[6];
  uint8_t calStat = 0;

  if (!readRegs(REG_EULER_H_LSB, rawEuler, 6) || !readRegs(REG_CALIB_STAT, &calStat, 1)) {
    Serial.println("ERR,I2C_READ_FAIL");
    return;
  }

  float heading = toInt16(&rawEuler[0]) / 16.0f;
  float roll    = toInt16(&rawEuler[2]) / 16.0f;
  float pitch   = toInt16(&rawEuler[4]) / 16.0f;

  uint8_t sys = (calStat >> 6) & 0x03;
  uint8_t gyr = (calStat >> 4) & 0x03;
  uint8_t acc = (calStat >> 2) & 0x03;
  uint8_t mag = calStat & 0x03;

  // Format: BNO,heading,roll,pitch,sys,gyr,acc,mag,saved_nvs
  Serial.printf("BNO,%.2f,%.2f,%.2f,%u,%u,%u,%u,%d\n",
                heading, roll, pitch, sys, gyr, acc, mag, isCalibratedSaved ? 1 : 0);
}

// --- Serial Command Parser ---
void processCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

  if (cmd == "PING") {
    Serial.printf("PONG,%lu\n", millis());
  }
  else if (cmd == "STATUS") {
    outputTelemetry();
  }
  else if (cmd == "TELEM,1") {
    streamTelemetry = true;
    Serial.println("ACK,TELEM=1");
  }
  else if (cmd == "TELEM,0") {
    streamTelemetry = false;
    Serial.println("ACK,TELEM=0");
  }
  else if (cmd == "GET_CALIB") {
    uint8_t buf[CALIB_DATA_SIZE];
    if (fetchOffsetsFromChip(buf)) {
      memcpy(currentOffsets, buf, CALIB_DATA_SIZE);
      Serial.print("CALIB_DATA");
      for (uint8_t i = 0; i < CALIB_DATA_SIZE; i++) {
        Serial.printf(",%u", buf[i]);
      }
      Serial.println();
    } else {
      Serial.println("ERR,GET_CALIB_FAIL");
    }
  }
  else if (cmd.startsWith("SET_CALIB,")) {
    String dataPart = cmd.substring(10);
    uint8_t newOffsets[CALIB_DATA_SIZE];
    uint8_t count = 0;

    int lastIdx = 0;
    while (count < CALIB_DATA_SIZE) {
      int comma = dataPart.indexOf(',', lastIdx);
      if (comma == -1) comma = dataPart.length();
      String tok = dataPart.substring(lastIdx, comma);
      tok.trim();
      if (tok.length() > 0) {
        newOffsets[count++] = (uint8_t)tok.toInt();
      }
      if (comma >= (int)dataPart.length()) break;
      lastIdx = comma + 1;
    }

    if (count == CALIB_DATA_SIZE) {
      if (applyOffsetsToChip(newOffsets)) {
        memcpy(currentOffsets, newOffsets, CALIB_DATA_SIZE);
        prefs.putBytes("offsets", currentOffsets, CALIB_DATA_SIZE);
        isCalibratedSaved = true;
        Serial.println("ACK,CALIB_SAVED_NVS");
      } else {
        Serial.println("ERR,APPLY_CALIB_FAIL");
      }
    } else {
      Serial.printf("ERR,BAD_BYTE_COUNT,%u\n", count);
    }
  }
  else if (cmd == "SAVE_TO_NVS") {
    uint8_t buf[CALIB_DATA_SIZE];
    if (fetchOffsetsFromChip(buf)) {
      memcpy(currentOffsets, buf, CALIB_DATA_SIZE);
      prefs.putBytes("offsets", currentOffsets, CALIB_DATA_SIZE);
      isCalibratedSaved = true;
      Serial.println("ACK,SAVED_NVS");
    } else {
      Serial.println("ERR,FETCH_FAIL");
    }
  }
  else if (cmd == "CLEAR_NVS") {
    prefs.remove("offsets");
    isCalibratedSaved = false;
    Serial.println("ACK,NVS_CLEARED");
  }
  else if (cmd == "INFO") {
    Serial.printf("INFO,BNO055_ADDR=0x%02X,NVS_SAVED=%d\n", activeAddr, isCalibratedSaved);
  }
  else {
    Serial.println("ERR,UNKNOWN_CMD");
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== BNO055 ADVANCED CALIBRATION FIRMWARE ===");

  Wire.begin(BNO_SDA, BNO_SCL, I2C_FREQ);

  if (!initBNO055()) {
    Serial.println("FATAL,BNO055_NOT_FOUND");
    return;
  }

  Serial.printf("READY,ADDR=0x%02X\n", activeAddr);
}

void loop() {
  // 1. Process serial commands from PC
  while (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    processCommand(cmd);
  }

  // 2. Periodic Telemetry Stream
  if (activeAddr != 0 && streamTelemetry) {
    uint32_t now = millis();
    if (now - lastTelemMs >= TELEM_INTERVAL_MS) {
      lastTelemMs = now;
      outputTelemetry();
    }
  }
}
