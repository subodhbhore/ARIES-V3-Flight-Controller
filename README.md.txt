
# BMP280 Sensor Testing - ARIES V3

## Sensor
Bosch BMP280 Barometric Pressure Sensor

## Hardware
- VEGA ARIES V3
- BMP280 breakout module
- Breadboard and jumper wires

## Connections

| BMP280 | ARIES V3 |
|---|---|
| VCC | 3.3V |
| GND | GND |
| SDA | SDA_1 |
| SCL | SCL_1 |

## I2C Configuration
- I2C Instance: Wire(1)
- Sensor Address: 0x76
- Expected Chip ID: 0x58
- Serial Baud Rate: 115200

## Tests Completed
1. I2C detection
2. BMP280 chip ID verification
3. Temperature measurement
4. Atmospheric pressure measurement
5. Relative altitude calculation
6. Physical lift-and-return test

## Result
BMP280 successfully detected and initialized.
Temperature and pressure readings were obtained.
Relative altitude responded correctly to physical
sensor movement.

## Note
Relative altitude is calculated against the pressure
measured during startup. It is not absolute GPS altitude.
Further filtering and validation are required before
flight-controller integration.
