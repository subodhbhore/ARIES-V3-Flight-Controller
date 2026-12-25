
#include <Wire.h>
#include <Adafruit_BMP280.h>
#include <math.h>

TwoWire Wire(1);
Adafruit_BMP280 bmp(&Wire);

#define BMP280_ADDRESS 0x76

float referencePressure = 0;

float readAveragePressure(int samples) {
  float total = 0;

  for (int i = 0; i < samples; i++) {
    total += bmp.readPressure();
    delay(100);
  }

  return total / samples;
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("ARIES V3 - BMP280 RELATIVE ALTITUDE TEST");

  Wire.begin();

  if (!bmp.begin(BMP280_ADDRESS)) {
    Serial.println("BMP280 NOT FOUND!");
    while (1) {
      delay(100);
    }
  }

  bmp.setSampling(
    Adafruit_BMP280::MODE_NORMAL,
    Adafruit_BMP280::SAMPLING_X2,
    Adafruit_BMP280::SAMPLING_X16,
    Adafruit_BMP280::FILTER_X16,
    Adafruit_BMP280::STANDBY_MS_500
  );

  Serial.println("BMP280 INITIALIZED");

  Serial.println("Calibrating reference pressure...");
  referencePressure = readAveragePressure(50);

  Serial.print("Reference Pressure: ");
  Serial.print(referencePressure / 100.0);
  Serial.println(" hPa");

  Serial.println("Starting measurements...");
}

void loop() {
  float temperature = bmp.readTemperature();
  float pressure = bmp.readPressure();

  float relativeAltitude =
    44330.0 * (1.0 -
    pow(pressure / referencePressure, 0.1903));

  Serial.print("Temperature: ");
  Serial.print(temperature);
  Serial.print(" C | Pressure: ");

  Serial.print(pressure / 100.0);
  Serial.print(" hPa | Relative Altitude: ");

  Serial.print(relativeAltitude);
  Serial.println(" m");

  delay(500);
}
