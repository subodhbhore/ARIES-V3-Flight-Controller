#include <Wire.h>
#include "MPU6050_res_define.h"

// ARIES V3: use I2C-1 (J1). This declaration matches the working setup
// used during the board bring-up tests in this project.
TwoWire Wire(1);

const uint8_t MPU_ADDR = 0x68;
const uint8_t REG_SMPLRT_DIV   = 0x19;
const uint8_t REG_CONFIG       = 0x1A;
const uint8_t REG_GYRO_CONFIG  = 0x1B;
const uint8_t REG_ACCEL_CONFIG = 0x1C;
const uint8_t REG_ACCEL_XOUT_H = 0x3B;
const uint8_t REG_PWR_MGMT_1   = 0x6B;
const uint8_t REG_WHO_AM_I     = 0x75;

struct MPUData {
  int16_t ax, ay, az;
  int16_t temperature;
  int16_t gx, gy, gz;
};

bool writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readRegister(uint8_t reg, uint8_t &value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)1) != 1) return false;
  value = Wire.read();
  return true;
}

bool readMPUData(MPUData &d) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(REG_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) return false;

  const uint8_t bytesRequested = 14;
  uint8_t received = Wire.requestFrom((uint8_t)MPU_ADDR, bytesRequested);
  if (received != bytesRequested) {
    while (Wire.available()) Wire.read();
    return false;
  }

  d.ax = (int16_t)((Wire.read() << 8) | Wire.read());
  d.ay = (int16_t)((Wire.read() << 8) | Wire.read());
  d.az = (int16_t)((Wire.read() << 8) | Wire.read());
  d.temperature = (int16_t)((Wire.read() << 8) | Wire.read());
  d.gx = (int16_t)((Wire.read() << 8) | Wire.read());
  d.gy = (int16_t)((Wire.read() << 8) | Wire.read());
  d.gz = (int16_t)((Wire.read() << 8) | Wire.read());
  return true;
}

bool initializeMPU6050() {
  uint8_t whoAmI = 0;
  if (!readRegister(REG_WHO_AM_I, whoAmI)) return false;

  // Wake up; DLPF=3; sample divider=7; gyro= +/-2000 deg/s;
  // accelerometer= +/-2g. Sensitivities: 16.4 LSB/(deg/s), 16384 LSB/g.
  if (!writeRegister(REG_PWR_MGMT_1, 0x00)) return false;
  delay(100);
  if (!writeRegister(REG_CONFIG, 0x03)) return false;
  if (!writeRegister(REG_SMPLRT_DIV, 0x07)) return false;
  if (!writeRegister(REG_GYRO_CONFIG, 0x18)) return false;
  if (!writeRegister(REG_ACCEL_CONFIG, 0x00)) return false;
  delay(50);

  Serial.print("MPU6050 WHO_AM_I: 0x");
  if (whoAmI < 0x10) Serial.print('0');
  Serial.println(whoAmI, HEX);
  return true;
}

float accelTemperatureC(int16_t rawTemperature) {
  return ((float)rawTemperature / 340.0f) + 36.53f;
}

// Scans the ARIES V3 I2C-1 bus. A BMP280 commonly appears at 0x76 or 0x77;
// the MPU6050 commonly appears at 0x68 (or 0x69 if AD0 is high).

void setup() {
  Serial.begin(115200);
  delay(1500);
  Wire.begin();

  Serial.println();
  Serial.println("ARIES V3 - I2C-1 SCANNER");
  Serial.println("Scanning...");

  uint8_t found = 0;
  for (uint8_t address = 1; address < 127; address++) {
    Wire.beginTransmission(address);
    uint8_t error = Wire.endTransmission();
    if (error == 0) {
      Serial.print("I2C DEVICE FOUND: 0x");
      if (address < 16) Serial.print('0');
      Serial.println(address, HEX);
      found++;
    }
  }

  if (found == 0) Serial.println("No I2C devices found.");
  Serial.println("Scan complete.");
}

void loop() {}
