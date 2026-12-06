#include <Arduino.h>
#include <Wire.h>

#define SDA_PIN 21
#define SCL_PIN 22

void setup() {
  Serial.begin(115200);
  delay(1000);

  Wire.begin(SDA_PIN, SCL_PIN, 100000);

  Serial.println();
  Serial.println("ESP32-C3 I2C Scanner");
  Serial.println("====================");
}

void loop() {
  int found = 0;

  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    uint8_t err = Wire.endTransmission();

    if (err == 0) {
      Serial.print("Found I2C device at 0x");

      if (addr < 16) {
        Serial.print("0");
      }

      Serial.println(addr, HEX);
      found++;
    }
  }

  if (found == 0) {
    Serial.println("No I2C device found.");
  } else {
    Serial.println("Scan done.");
  }

  Serial.println();
  delay(3000);
}