# Garage Air Quality Monitor

Small ESP32-C3 sketch that watches particulate matter and VOCs in my garage using a PMSA003 laser dust sensor, a BME688 gas/temperature/humidity sensor, and a 128x64 SH1106 OLED. Readings are shown on the display and printed over serial for logging/debugging.

## Features
- Reads PM1.0 / PM2.5 / PM10 from a PMSA003 over UART.
- Reads temperature, humidity, and gas resistance from a BME688 on a second I2C bus.
- Computes a crude VOC index (0–500) from gas resistance using a simple linear map.
- Classifies air quality (GOOD → OK → WARN → DANGER) based on PM2.5 and VOC thresholds and blinks the OLED banner in warning states.
- Updates every 5 seconds and logs measurements at 115200 baud.

## Hardware
- MCU: ESP32-C3 dev board.
- Sensors: BME688 (Adafruit BME680 driver) and PMSA003.
- Display: 128x64 SH1106 using the U8g2 library.

### Wiring
- **OLED (default I2C bus):** SDA `GPIO20`, SCL `GPIO21`.
- **BME688 (second I2C bus):** SDA `GPIO3`, SCL `GPIO4`, address `0x76` (change to `0x77` in code if needed).
- **PMSA003 UART:** ESP32-C3 `RX1 GPIO6` ← PMSA003 TX, `TX1 GPIO7` → PMSA003 RX (TX wire optional). 9600 baud, 8N1.
- Power sensors according to their breakout (typically 5V + GND for PMSA003, 3.3V for BME688 and OLED).

## Firmware Setup
1) Arduino IDE (or Arduino CLI) with ESP32 board support installed.  
2) Libraries: `U8g2`, `Adafruit BME680` (works for BME688).  
3) Open `soil.ino`, select your ESP32-C3 board, and flash.  
4) Open Serial Monitor at 115200 baud to see raw readings.

## Tuning Notes
- VOC baseline is set with `CLEAN_AIR_GAS = 42000` and `DIRTY_AIR_GAS = 8000` inside `computeVocIndex()`. Adjust if your room’s “normal” gas resistance differs.
- Air quality thresholds live in `calculateAirQualityState()`; tweak PM2.5 and VOC cutoffs to match your comfort level or local guidance.
- If the BME688 is on address `0x77`, change the `bme.begin` call accordingly.

## What You’ll See
- OLED shows the status banner plus PM2.5, VOC index, temperature, and humidity. In WARN/DANGER the banner text blinks.
- Serial output logs each cycle: `PM2.5=..., VOC idx=..., T=..., RH=..., state=...`.
