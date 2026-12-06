/*
  ESP32 Dev Module + BNO055 test through I2C.
  See ../README_VI.md for wiring.
*/
#include <Arduino.h>
#include <Wire.h>

constexpr uint8_t SDA_PIN = 21;
constexpr uint8_t SCL_PIN = 22;
constexpr uint32_t I2C_CLOCK_HZ = 100000;

constexpr uint8_t BNO055_ADDRESS_A = 0x28;
constexpr uint8_t BNO055_ADDRESS_B = 0x29;
constexpr uint8_t CHIP_ID = 0x00;
constexpr uint8_t EXPECTED_CHIP_ID = 0xA0;
constexpr uint8_t OPR_MODE = 0x3D;
constexpr uint8_t NDOF_MODE = 0x0C;
constexpr uint8_t EULER_H_LSB = 0x1A;
constexpr uint8_t CALIB_STAT = 0x35;

uint8_t bnoAddress = 0;

bool writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(bnoAddress);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readRegisters(uint8_t reg, uint8_t *data, size_t length) {
  Wire.beginTransmission(bnoAddress);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;

  const size_t received = Wire.requestFrom(static_cast<int>(bnoAddress), static_cast<int>(length));
  if (received != length) return false;
  for (size_t i = 0; i < length; ++i) data[i] = Wire.read();
  return true;
}

bool findBno055() {
  for (uint8_t address : {BNO055_ADDRESS_A, BNO055_ADDRESS_B}) {
    bnoAddress = address;
    uint8_t id = 0;
    if (readRegisters(CHIP_ID, &id, 1) && id == EXPECTED_CHIP_ID) return true;
  }
  bnoAddress = 0;
  return false;
}

int16_t littleEndianInt16(const uint8_t *data) {
  return static_cast<int16_t>(static_cast<uint16_t>(data[0]) | (static_cast<uint16_t>(data[1]) << 8));
}

void printData() {
  uint8_t rawEuler[6];
  uint8_t calibration = 0;
  if (!readRegisters(EULER_H_LSB, rawEuler, sizeof(rawEuler)) || !readRegisters(CALIB_STAT, &calibration, 1)) {
    Serial.println("Loi doc du lieu BNO055.");
    return;
  }

  const float heading = littleEndianInt16(&rawEuler[0]) / 16.0f;
  const float roll = littleEndianInt16(&rawEuler[2]) / 16.0f;
  const float pitch = littleEndianInt16(&rawEuler[4]) / 16.0f;
  Serial.printf("Heading: %.2f deg | Roll: %.2f deg | Pitch: %.2f deg | Cal SYS/GYR/ACC/MAG: %u/%u/%u/%u\n",
                heading, roll, pitch, (calibration >> 6) & 0x03, (calibration >> 4) & 0x03,
                (calibration >> 2) & 0x03, calibration & 0x03);
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\nBNO055 I2C test");
  Wire.begin(SDA_PIN, SCL_PIN, I2C_CLOCK_HZ);

  if (!findBno055()) {
    Serial.println("Khong tim thay BNO055 tai 0x28 hoac 0x29. Kiem tra day, nguon va che do I2C.");
    return;
  }

  Serial.printf("Da tim thay BNO055 tai I2C 0x%02X\n", bnoAddress);
  if (!writeRegister(OPR_MODE, NDOF_MODE)) {
    Serial.println("Khong the dat NDOF mode.");
    bnoAddress = 0;
    return;
  }
  delay(25);
  Serial.println("NDOF da bat. Xoay cam bien de xem Heading/Roll/Pitch.");
}

void loop() {
  if (bnoAddress != 0) printData();
  delay(250);
}
