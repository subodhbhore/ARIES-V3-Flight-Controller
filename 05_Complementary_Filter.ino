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

// Roll/Pitch complementary filter for ARIES V3 + MPU6050.
// Assumed mounting: +X forward, +Y left, +Z upward.
// Gyro calibration is performed at startup. Keep sensor still during that phase.
// This is a bench estimator, not flight-ready firmware.

// User's measured six-position accelerometer calibration constants (g units).
const float accelOffsetX =  0.011116f;
const float accelOffsetY =  0.006768f;
const float accelOffsetZ = -0.007896f;
const float accelScaleX  =  1.002147f;
const float accelScaleY  =  1.001923f;
const float accelScaleZ  =  0.996244f;

const uint16_t GYRO_CAL_SAMPLES = 2000;
const float GYRO_SENSITIVITY = 16.4f; // +/-2000 deg/s
const float FILTER_ALPHA = 0.98f;

float gyroOffsetX = 0, gyroOffsetY = 0, gyroOffsetZ = 0; // raw ADC counts
float rollDeg = 0, pitchDeg = 0;
uint32_t lastUpdateUs = 0;
uint32_t lastPrintMs = 0;
bool filterInitialized = false;

float radiansToDegrees(float radians) {
  return radians * 180.0f / PI;
}

void calibrateGyroscope() {
  int64_t sumX = 0, sumY = 0, sumZ = 0;
  uint16_t samples = 0;
  Serial.println("Gyro calibration: keep MPU6050 completely still...");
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
  Serial.println("Gyro startup calibration complete.");
  Serial.print("Offset X/Y/Z: ");
  Serial.print(gyroOffsetX, 2); Serial.print(" / ");
  Serial.print(gyroOffsetY, 2); Serial.print(" / ");
  Serial.println(gyroOffsetZ, 2);
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Wire.begin();
  Serial.println("ARIES V3 - MPU6050 COMPLEMENTARY FILTER");
  Serial.println("Mounting assumption: +X forward, +Y left, +Z up.");

  if (!initializeMPU6050()) {
    Serial.println("ERROR: MPU6050 not responding.");
    while (true) delay(1000);
  }

  delay(500);
  calibrateGyroscope();

  MPUData d;
  if (readMPUData(d)) {
    float ax = ((float)d.ax / 16384.0f - accelOffsetX) * accelScaleX;
    float ay = ((float)d.ay / 16384.0f - accelOffsetY) * accelScaleY;
    float az = ((float)d.az / 16384.0f - accelOffsetZ) * accelScaleZ;
    rollDeg = radiansToDegrees(atan2f(ay, az));
    pitchDeg = radiansToDegrees(atan2f(-ax, sqrtf(ay * ay + az * az)));
    filterInitialized = true;
  }

  lastUpdateUs = micros();
  lastPrintMs = millis();
  Serial.println("Filter running. Keep motors/propellers disconnected.");
}

void loop() {
  MPUData d;
  if (!readMPUData(d)) {
    Serial.println("ERROR: failed to read MPU6050 data.");
    delay(20);
    return;
  }

  uint32_t nowUs = micros();
  float dt = (nowUs - lastUpdateUs) / 1000000.0f;
  lastUpdateUs = nowUs;

  // Convert accelerometer values to g and apply the user's calibration.
  float ax = ((float)d.ax / 16384.0f - accelOffsetX) * accelScaleX;
  float ay = ((float)d.ay / 16384.0f - accelOffsetY) * accelScaleY;
  float az = ((float)d.az / 16384.0f - accelOffsetZ) * accelScaleZ;

  // Convert gyro ADC values to deg/s and remove the startup bias.
  float gx = ((float)d.gx - gyroOffsetX) / GYRO_SENSITIVITY;
  float gy = ((float)d.gy - gyroOffsetY) / GYRO_SENSITIVITY;

  float accelRoll = radiansToDegrees(atan2f(ay, az));
  float accelPitch = radiansToDegrees(atan2f(-ax, sqrtf(ay * ay + az * az)));

  if (filterInitialized && dt > 0.0f && dt < 0.1f) {
    rollDeg  = FILTER_ALPHA * (rollDeg  + gx * dt) + (1.0f - FILTER_ALPHA) * accelRoll;
    pitchDeg = FILTER_ALPHA * (pitchDeg + gy * dt) + (1.0f - FILTER_ALPHA) * accelPitch;
  } else if (!filterInitialized) {
    rollDeg = accelRoll;
    pitchDeg = accelPitch;
    filterInitialized = true;
  }

  // Print at about 10 Hz; filtering continues on every loop iteration.
  uint32_t nowMs = millis();
  if (nowMs - lastPrintMs >= 100) {
    lastPrintMs = nowMs;
    Serial.print("Roll: "); Serial.print(rollDeg, 2);
    Serial.print(" | Pitch: "); Serial.println(pitchDeg, 2);
  }
  delay(2);
}
