#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_INA219.h>

#define SDA_PIN 4
#define SCL_PIN 5

Adafruit_INA219 ina219;

void setup() {
  Serial.begin(115200);
  delay(1000);

  Wire.begin(SDA_PIN, SCL_PIN, 100000);

  Serial.println();
  Serial.println("ESP32-C3 + INA219 TEST");
  Serial.println("======================");

  if (!ina219.begin(&Wire)) {
    Serial.println("INA219 NOT FOUND");
    while (true) {
      delay(1000);
    }
  }

  Serial.println("INA219 found.");

  // Test ban đầu
  ina219.setCalibration_32V_2A();

  Serial.println("Calibration: 32V / 2A");
}

void loop() {
  float shunt_mV = ina219.getShuntVoltage_mV();
  float bus_V    = ina219.getBusVoltage_V();
  float current_mA = ina219.getCurrent_mA();
  float power_mW   = ina219.getPower_mW();

  float load_V = bus_V + (shunt_mV / 1000.0f);

  Serial.println("--------------------------------");

  Serial.print("Bus Voltage   : ");
  Serial.print(bus_V, 3);
  Serial.println(" V");

  Serial.print("Shunt Voltage : ");
  Serial.print(shunt_mV, 3);
  Serial.println(" mV");

  Serial.print("Load Voltage  : ");
  Serial.print(load_V, 3);
  Serial.println(" V");

  Serial.print("Current       : ");
  Serial.print(current_mA, 2);
  Serial.println(" mA");

  Serial.print("Power         : ");
  Serial.print(power_mW, 2);
  Serial.println(" mW");

  delay(500);
}