#include <Arduino.h>
#include <Wire.h>

// ============================================================
// MPU6050 TEST - ESP32
// SDA -> GPIO21
// SCL -> GPIO22
// VCC -> 3.3V
// GND -> GND
// ============================================================

#define I2C_SDA 21
#define I2C_SCL 22

#define MPU_ADDR_1 0x68
#define MPU_ADDR_2 0x69

uint8_t MPU_ADDR = MPU_ADDR_1;

// ============================================================
// MPU6050 REGISTERS
// ============================================================

#define REG_SMPLRT_DIV     0x19
#define REG_CONFIG         0x1A
#define REG_GYRO_CONFIG    0x1B
#define REG_ACCEL_CONFIG   0x1C
#define REG_ACCEL_XOUT_H   0x3B
#define REG_PWR_MGMT_1     0x6B
#define REG_WHO_AM_I       0x75

// ============================================================
// SENSOR DATA
// ============================================================

int16_t rawAx, rawAy, rawAz;
int16_t rawTemp;
int16_t rawGx, rawGy, rawGz;

float ax, ay, az;
float gx, gy, gz;
float temperatureC;

float gyroOffsetX = 0;
float gyroOffsetY = 0;
float gyroOffsetZ = 0;

float roll = 0;
float pitch = 0;
float yaw = 0;

uint32_t lastMicros = 0;
uint32_t lastPrint = 0;

// ============================================================
// I2C FUNCTIONS
// ============================================================

bool writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);

  return Wire.endTransmission() == 0;
}

uint8_t readRegister(uint8_t reg) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);

  if (Wire.endTransmission(false) != 0) {
    return 0xFF;
  }

  Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)1);

  if (Wire.available()) {
    return Wire.read();
  }

  return 0xFF;
}

// ============================================================
// DETECT MPU6050
// ============================================================

bool detectMPU() {

  uint8_t addresses[] = {
    MPU_ADDR_1,
    MPU_ADDR_2
  };

  for (uint8_t i = 0; i < 2; i++) {

    Wire.beginTransmission(addresses[i]);

    if (Wire.endTransmission() == 0) {

      MPU_ADDR = addresses[i];

      Serial.print("MPU found at 0x");
      Serial.println(MPU_ADDR, HEX);

      return true;
    }
  }

  return false;
}

// ============================================================
// INIT MPU6050
// ============================================================

bool initMPU() {

  // Wake up + PLL gyro X clock
  if (!writeRegister(
        REG_PWR_MGMT_1,
        0x01
      )) {
    return false;
  }

  delay(100);

  // DLPF ~44 Hz
  writeRegister(
    REG_CONFIG,
    0x03
  );

  // Sample rate:
  // 1kHz / (1 + 9) = 100 Hz
  writeRegister(
    REG_SMPLRT_DIV,
    9
  );

  // Gyro ±250 deg/s
  writeRegister(
    REG_GYRO_CONFIG,
    0x00
  );

  // Accelerometer ±2g
  writeRegister(
    REG_ACCEL_CONFIG,
    0x00
  );

  return true;
}

// ============================================================
// READ SENSOR
// ============================================================

bool readMPU() {

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(REG_ACCEL_XOUT_H);

  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  uint8_t count =
    Wire.requestFrom(
      (uint8_t)MPU_ADDR,
      (uint8_t)14
    );

  if (count != 14) {
    return false;
  }

  rawAx =
    (Wire.read() << 8) |
    Wire.read();

  rawAy =
    (Wire.read() << 8) |
    Wire.read();

  rawAz =
    (Wire.read() << 8) |
    Wire.read();

  rawTemp =
    (Wire.read() << 8) |
    Wire.read();

  rawGx =
    (Wire.read() << 8) |
    Wire.read();

  rawGy =
    (Wire.read() << 8) |
    Wire.read();

  rawGz =
    (Wire.read() << 8) |
    Wire.read();


  // ±2g
  ax =
    rawAx / 16384.0f;

  ay =
    rawAy / 16384.0f;

  az =
    rawAz / 16384.0f;


  // ±250 deg/s
  gx =
    rawGx / 131.0f
    - gyroOffsetX;

  gy =
    rawGy / 131.0f
    - gyroOffsetY;

  gz =
    rawGz / 131.0f
    - gyroOffsetZ;


  temperatureC =
    rawTemp / 340.0f
    + 36.53f;


  return true;
}

// ============================================================
// GYRO CALIBRATION
// Để MPU6050 nằm yên khi khởi động
// ============================================================

void calibrateGyro() {

  Serial.println();
  Serial.println("==============================");
  Serial.println("GYRO CALIBRATION");
  Serial.println("KEEP MPU6050 STILL");
  Serial.println("==============================");

  const int samples = 1000;

  float sumX = 0;
  float sumY = 0;
  float sumZ = 0;

  int validSamples = 0;

  for (int i = 0; i < samples; i++) {

    if (readMPU()) {

      sumX +=
        rawGx / 131.0f;

      sumY +=
        rawGy / 131.0f;

      sumZ +=
        rawGz / 131.0f;

      validSamples++;
    }

    delay(2);
  }

  if (validSamples > 0) {

    gyroOffsetX =
      sumX / validSamples;

    gyroOffsetY =
      sumY / validSamples;

    gyroOffsetZ =
      sumZ / validSamples;
  }

  Serial.println();

  Serial.print("GX Offset: ");
  Serial.println(
    gyroOffsetX,
    4
  );

  Serial.print("GY Offset: ");
  Serial.println(
    gyroOffsetY,
    4
  );

  Serial.print("GZ Offset: ");
  Serial.println(
    gyroOffsetZ,
    4
  );

  Serial.println();
  Serial.println("CALIBRATION COMPLETE");
  Serial.println("==============================");

  delay(500);
}

// ============================================================
// INITIAL ORIENTATION
// ============================================================

void initializeOrientation() {

  if (!readMPU()) {
    return;
  }

  roll =
    atan2(
      ay,
      az
    ) *
    180.0f /
    PI;

  pitch =
    atan2(
      -ax,
      sqrt(
        ay * ay +
        az * az
      )
    ) *
    180.0f /
    PI;

  yaw = 0;

  lastMicros =
    micros();
}

// ============================================================
// ORIENTATION UPDATE
// ============================================================

void updateOrientation() {

  uint32_t now =
    micros();

  float dt =
    (now - lastMicros) /
    1000000.0f;

  lastMicros = now;


  if (
    dt <= 0 ||
    dt > 0.1f
  ) {
    dt = 0.01f;
  }


  float accelRoll =
    atan2(
      ay,
      az
    ) *
    180.0f /
    PI;


  float accelPitch =
    atan2(
      -ax,
      sqrt(
        ay * ay +
        az * az
      )
    ) *
    180.0f /
    PI;


  // Complementary filter
  roll =
    0.98f *
    (
      roll +
      gx * dt
    )
    +
    0.02f *
    accelRoll;


  pitch =
    0.98f *
    (
      pitch +
      gy * dt
    )
    +
    0.02f *
    accelPitch;


  // MPU6050 không có magnetometer
  // nên yaw sẽ drift theo thời gian
  yaw +=
    gz * dt;


  // giữ yaw trong -180 -> +180

  if (yaw > 180.0f) {
    yaw -= 360.0f;
  }

  if (yaw < -180.0f) {
    yaw += 360.0f;
  }
}

// ============================================================
// PRINT DATA
// ============================================================

void printData() {

  Serial.println();
  Serial.println("----------------------------------------");

  Serial.print("ACCEL [g]     X:");
  Serial.print(ax, 3);

  Serial.print("  Y:");
  Serial.print(ay, 3);

  Serial.print("  Z:");
  Serial.println(az, 3);


  Serial.print("GYRO [deg/s]  X:");
  Serial.print(gx, 2);

  Serial.print("  Y:");
  Serial.print(gy, 2);

  Serial.print("  Z:");
  Serial.println(gz, 2);


  Serial.print("ANGLE [deg]   Roll:");
  Serial.print(roll, 2);

  Serial.print("  Pitch:");
  Serial.print(pitch, 2);

  Serial.print("  Yaw:");
  Serial.println(yaw, 2);


  Serial.print("TEMP: ");
  Serial.print(
    temperatureC,
    1
  );

  Serial.println(" C");
}

// ============================================================
// I2C SCANNER
// ============================================================

void scanI2C() {

  Serial.println();
  Serial.println("==============================");
  Serial.println("I2C SCAN");
  Serial.println("==============================");

  int devices = 0;

  for (
    uint8_t address = 1;
    address < 127;
    address++
  ) {

    Wire.beginTransmission(
      address
    );

    uint8_t error =
      Wire.endTransmission();

    if (error == 0) {

      Serial.print("Device: 0x");

      if (address < 16) {
        Serial.print("0");
      }

      Serial.println(
        address,
        HEX
      );

      devices++;
    }
  }

  Serial.print("Devices found: ");
  Serial.println(devices);

  Serial.println("==============================");
}

// ============================================================
// SETUP
// ============================================================

void setup() {

  Serial.begin(115200);

  delay(1000);


  Serial.println();
  Serial.println("==============================");
  Serial.println("ESP32 + MPU6050 TEST");
  Serial.println("==============================");

  Serial.println("SDA -> GPIO21");
  Serial.println("SCL -> GPIO22");

  Serial.println();


  Wire.begin(
    I2C_SDA,
    I2C_SCL
  );

  Wire.setClock(
    400000
  );


  scanI2C();


  if (!detectMPU()) {

    Serial.println();
    Serial.println("ERROR: MPU6050 NOT FOUND");

    while (true) {

      Serial.println(
        "CHECK SDA / SCL / POWER"
      );

      delay(2000);
    }
  }


  uint8_t who =
    readRegister(
      REG_WHO_AM_I
    );


  Serial.print("WHO_AM_I = 0x");
  Serial.println(
    who,
    HEX
  );


  if (!initMPU()) {

    Serial.println(
      "ERROR: MPU INIT FAILED"
    );

    while (true) {
      delay(1000);
    }
  }


  Serial.println(
    "MPU6050 INITIALIZED"
  );


  calibrateGyro();

  initializeOrientation();


  Serial.println();
  Serial.println("==============================");
  Serial.println("LIVE DATA START");
  Serial.println("==============================");
}

// ============================================================
// LOOP
// ============================================================

void loop() {

  static uint32_t lastRead =
    0;


  uint32_t now =
    micros();


  // 100 Hz
  if (
    now - lastRead >=
    10000
  ) {

    lastRead = now;


    if (readMPU()) {

      updateOrientation();

    } else {

      Serial.println(
        "MPU READ ERROR"
      );
    }
  }


  // Print 10 Hz
  if (
    millis() -
    lastPrint >=
    100
  ) {

    lastPrint =
      millis();

    printData();
  }
}