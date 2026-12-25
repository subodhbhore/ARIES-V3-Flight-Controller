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

// Six-position accelerometer calibration (per-axis offset and scale).
// Put the sensor in each requested orientation and keep it still.
// This is a per-axis calibration, not a full 3x3 misalignment correction.

const uint16_t SAMPLES_PER_POSITION = 1000;
float positionMean[6][3];
const char *positionName[6] = {
  "+X UP", "-X UP", "+Y UP", "-Y UP", "+Z UP", "-Z UP"
};

void waitForEnter() {
  while (Serial.available()) Serial.read();
  while (!Serial.available()) delay(10);
  while (Serial.available()) Serial.read();
}

bool capturePosition(float &meanX, float &meanY, float &meanZ) {
  double sumX = 0, sumY = 0, sumZ = 0;
  uint16_t samples = 0;
  while (samples < SAMPLES_PER_POSITION) {
    MPUData d;
    if (readMPUData(d)) {
      sumX += (double)d.ax / 16384.0;
      sumY += (double)d.ay / 16384.0;
      sumZ += (double)d.az / 16384.0;
      samples++;
    }
    delay(2);
  }
  meanX = sumX / SAMPLES_PER_POSITION;
  meanY = sumY / SAMPLES_PER_POSITION;
  meanZ = sumZ / SAMPLES_PER_POSITION;
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Wire.begin();
  Serial.println("ARIES V3 - MPU6050 SIX-POSITION ACCEL CALIBRATION");

  if (!initializeMPU6050()) {
    Serial.println("ERROR: MPU6050 not responding.");
    while (true) delay(1000);
  }

  Serial.println("Keep the sensor still on a stable support for each position.");
  Serial.println("Press ENTER after placing the requested axis upward.");

  for (uint8_t i = 0; i < 6; i++) {
    Serial.println();
    Serial.println("--------------------------------");
    Serial.print("POSITION: "); Serial.println(positionName[i]);
    Serial.println("Place sensor, keep completely stationary, then press ENTER.");
    waitForEnter();
    delay(500); // allow handling vibration to settle

    capturePosition(positionMean[i][0], positionMean[i][1], positionMean[i][2]);
    Serial.println("Position captured (g):");
    Serial.print("X: "); Serial.println(positionMean[i][0], 5);
    Serial.print("Y: "); Serial.println(positionMean[i][1], 5);
    Serial.print("Z: "); Serial.println(positionMean[i][2], 5);
  }

  float offsetX = (positionMean[0][0] + positionMean[1][0]) / 2.0f;
  float offsetY = (positionMean[2][1] + positionMean[3][1]) / 2.0f;
  float offsetZ = (positionMean[4][2] + positionMean[5][2]) / 2.0f;

  float scaleX = 2.0f / (positionMean[0][0] - positionMean[1][0]);
  float scaleY = 2.0f / (positionMean[2][1] - positionMean[3][1]);
  float scaleZ = 2.0f / (positionMean[4][2] - positionMean[5][2]);

  Serial.println();
  Serial.println("========== ACCELEROMETER CALIBRATION RESULT ==========");
  Serial.print("X Offset: "); Serial.println(offsetX, 6);
  Serial.print("Y Offset: "); Serial.println(offsetY, 6);
  Serial.print("Z Offset: "); Serial.println(offsetZ, 6);
  Serial.print("X Scale:  "); Serial.println(scaleX, 6);
  Serial.print("Y Scale:  "); Serial.println(scaleY, 6);
  Serial.print("Z Scale:  "); Serial.println(scaleZ, 6);
  Serial.println("Copy these values into the complementary-filter sketch if appropriate.");
  Serial.println("Calibration complete.");
}

void loop() {}
