/*
  ESP32 Dev Module + BNO055 test through UART protocol at 115200 baud.
  See ../README_VI.md for wiring and required BNO055 UART mode pins.
*/
#include <Arduino.h>

constexpr int BNO_RX_PIN = 16; // ESP32 RX2 <- BNO055 TX
constexpr int BNO_TX_PIN = 17; // ESP32 TX2 -> BNO055 RX
constexpr uint32_t BNO_BAUD = 115200;

constexpr uint8_t CHIP_ID = 0x00;
constexpr uint8_t EXPECTED_CHIP_ID = 0xA0;
constexpr uint8_t OPR_MODE = 0x3D;
constexpr uint8_t NDOF_MODE = 0x0C;
constexpr uint8_t EULER_H_LSB = 0x1A;
constexpr uint8_t CALIB_STAT = 0x35;

HardwareSerial BNO055Serial(2);
bool sensorReady = false;

void clearInput() {
  while (BNO055Serial.available()) BNO055Serial.read();
}

bool waitForBytes(size_t count, uint32_t timeoutMs) {
  const uint32_t started = millis();
  while (BNO055Serial.available() < count) {
    if (millis() - started >= timeoutMs) return false;
    delay(1);
  }
  return true;
}

bool writeRegister(uint8_t reg, uint8_t value) {
  clearInput();
  const uint8_t command[] = {0xAA, 0x00, reg, 0x01, value};
  BNO055Serial.write(command, sizeof(command));
  BNO055Serial.flush();

  if (!waitForBytes(2, 250)) return false;
  const uint8_t header = BNO055Serial.read();
  const uint8_t status = BNO055Serial.read();
  return header == 0xEE && status == 0x01;
}

bool readRegisters(uint8_t reg, uint8_t *data, uint8_t length) {
  clearInput();
  const uint8_t command[] = {0xAA, 0x01, reg, length};
  BNO055Serial.write(command, sizeof(command));
  BNO055Serial.flush();

  if (!waitForBytes(2, 250)) return false;
  const uint8_t header = BNO055Serial.read();
  const uint8_t responseLength = BNO055Serial.read();
  if (header != 0xBB || responseLength != length || !waitForBytes(length, 250)) return false;
  for (uint8_t i = 0; i < length; ++i) data[i] = BNO055Serial.read();
  return true;
}

int16_t littleEndianInt16(const uint8_t *data) {
  return static_cast<int16_t>(static_cast<uint16_t>(data[0]) | (static_cast<uint16_t>(data[1]) << 8));
}

void printData() {
  uint8_t rawEuler[6];
  uint8_t calibration = 0;
  if (!readRegisters(EULER_H_LSB, rawEuler, sizeof(rawEuler)) || !readRegisters(CALIB_STAT, &calibration, 1)) {
    Serial.println("Loi doc UART. Kiem tra TX/RX cheo va che do UART.");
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
  Serial.println("\nBNO055 UART test");
  BNO055Serial.begin(BNO_BAUD, SERIAL_8N1, BNO_RX_PIN, BNO_TX_PIN);
  delay(700); // BNO055 needs time after power-up before register access.

  uint8_t id = 0;
  if (!readRegisters(CHIP_ID, &id, 1) || id != EXPECTED_CHIP_ID) {
    Serial.println("Khong nhan BNO055 qua UART. Kiem tra PS0/PS1, TX/RX cheo, GND chung va baud 115200.");
    return;
  }
  Serial.println("Da nhan BNO055 qua UART.");
  if (!writeRegister(OPR_MODE, NDOF_MODE)) {
    Serial.println("Khong the dat NDOF mode qua UART.");
    return;
  }
  delay(25);
  sensorReady = true;
  Serial.println("NDOF da bat. Xoay cam bien de xem Heading/Roll/Pitch.");
}

void loop() {
  if (sensorReady) printData();
  delay(250);
}
