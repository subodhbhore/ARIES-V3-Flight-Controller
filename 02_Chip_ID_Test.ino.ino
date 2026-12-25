
#include <Wire.h>

TwoWire Wire(1);

#define BMP280_ADDRESS 0x76
#define BMP280_ID_REGISTER 0xD0

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("ARIES V3 - BMP280 CHIP ID TEST");

  Wire.begin();

  Wire.beginTransmission(BMP280_ADDRESS);
  Wire.write(BMP280_ID_REGISTER);
  Wire.endTransmission(false);

  Wire.requestFrom(BMP280_ADDRESS, 1);

  if (Wire.available()) {
    byte chipID = Wire.read();

    Serial.print("BMP280 CHIP ID: 0x");
    Serial.println(chipID, HEX);

    if (chipID == 0x58) {
      Serial.println("BMP280 DETECTED SUCCESSFULLY");
    } else {
      Serial.println("UNEXPECTED CHIP ID");
    }
  } else {
    Serial.println("SENSOR NOT RESPONDING");
  }
}

void loop() {
}
