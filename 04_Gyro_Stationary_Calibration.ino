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

// Estimates gyro zero-rate offsets at startup, then prints corrected rates.
// The sensor MUST remain motionless throughout the startup calibration.
// Offsets are recalculated every reset; they are not stored in flash/EEPROM.

const uint16_t GYRO_CAL_SAMPLES = 2000;
float gyroOffsetX = 0, gyroOffsetY = 0, gyroOffsetZ = 0; // raw ADC counts

bool calibrateGyroscope() {
  int64_t sumX = 0, sumY = 0, sumZ = 0;
  uint16_t samples = 0;
  Serial.println("GYRO CALIBRATION: keep sensor completely stationary...");

  while (samples < GYRO_CAL_SAMPLES) {
    MPUData d;
    if (readMPUData(d)) {
      sumX += d.gx;
      sumY += d.gy;
      sumZ += d.gz;
      samples++;
    }
    delay(2);
  }

  gyroOffsetX = (float)sumX / GYRO_CAL_SAMPLES;
  gyroOffsetY = (float)sumY / GYRO_CAL_SAMPLES;
  gyroOffsetZ = (float)sumZ / GYRO_CAL_SAMPLES;

  Serial.println("GYRO OFFSETS (raw counts):");
  Serial.print("X: "); Serial.println(gyroOffsetX, 2);
  Serial.print("Y: "); Serial.println(gyroOffsetY, 2);
  Serial.print("Z: "); Serial.println(gyroOffsetZ, 2);
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Wire.begin();
  Serial.println("ARIES V3 - MPU6050 GYRO CALIBRATION");

  if (!initializeMPU6050()) {
    Serial.println("ERROR: MPU6050 not responding.");
    while (true) delay(1000);
  }

  delay(1000);
  calibrateGyroscope();
  Serial.println("Corrected gyro rates (deg/s). Keep sensor still to observe bias/noise.");
}

void loop() {
  MPUData d;
  if (readMPUData(d)) {
    float gx = ((float)d.gx - gyroOffsetX) / 16.4f;
    float gy = ((float)d.gy - gyroOffsetY) / 16.4f;
    float gz = ((float)d.gz - gyroOffsetZ) / 16.4f;

    Serial.print("Xg: "); Serial.print(gx, 2);
    Serial.print(" | Yg: "); Serial.print(gy, 2);
    Serial.print(" | Zg: "); Serial.println(gz, 2);
  } else {
    Serial.println("ERROR: failed to read MPU6050 data.");
  }
  delay(50);
}
