
#include <Wire.h>

TwoWire Wire(1);

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("ARIES V3 - BMP280 I2C SCANNER");

  Wire.begin();
  delay(100);

  for (byte address = 1; address < 127; address++) {
    Wire.beginTransmission(address);
    byte error = Wire.endTransmission();

    if (error == 0) {
      Serial.print("DEVICE FOUND: 0x");
      Serial.println(address, HEX);
    }
  }

  Serial.println("I2C SCAN COMPLETE");
}

void loop() {
}
