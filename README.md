# Electronic Spirit Level (GD32F130C6T6 + MPU-6050)

A spirit level built on a reused hoverboard board. LEDs show which side is high, a buzzer signals when level.

## Features
- Horizontal and vertical (plumb) modes
- 180° reversal calibration, saved in flash
- Complementary filter, I2C timeouts, watchdog

## Wiring
| Function | Pin |
|---|---|
| MPU-6050 SCL / SDA | PB6 / PB7 |
| LEDs right / left | PB9 / PB8 |
| LEDs front / back | PB4 / PB5 |
| ZERO button (to GND) | PA4 |
| MODE button (to GND) | PC14 |
| Buzzer (via NPN transistor) | PA0 |
| SWDIO / SWCLK | PA13 / PA14 |

## Build
Keil uVision 5 with `GigaDevice::GD32F1x0_DFP`. Enable GPIO, RCU, I2C, FMC and FWDGT, then build (F7) and download (F8) with ST-Link.

## Documentation (Arabic)
- `rapport_niveau.pdf`: design report
- `mode_emploi.pdf`: user guide
