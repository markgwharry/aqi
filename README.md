# Air Quality Monitor

A small ESP32 monitor for dust and fumes, made for a room with 3D printers in it. It uses a PMSA003 laser dust sensor, a BME688 gas/temperature/humidity sensor and a 1.3" 128x64 SH1106 OLED. An SCD43 CO2 sensor is optional: plug one in and it is picked up at startup. Readings show on the screen, over serial, and as JSON over WiFi.

It shows trends. It is not a safety instrument: most particles from FDM printing are ultrafine (under 0.1 µm), and the PMSA003 only starts to see particles at about 0.3 µm.

## Wiring

The OLED, BME688 and SCD43 share one I2C bus, because the ESP32-C3 has only one I2C controller. Their addresses differ (`0x3C`, `0x76` or `0x77`, and `0x62`), so they don't clash.

| Signal | ESP32-C3 | XIAO ESP32S3 |
|---|---|---|
| SDA (OLED, BME688, SCD43) | GPIO3 | D4 (GPIO5) |
| SCL (OLED, BME688, SCD43) | GPIO4 | D5 (GPIO6) |
| PMSA003 TX | GPIO6 | D7 (GPIO44) |
| PMSA003 RX (optional) | GPIO7 | D6 (GPIO43) |

The PMSA003 needs 5 V. Run the BME688, SCD43 and OLED from 3.3 V. There is a carrier board that replaces the wiring in `hardware/carrier-rev-a`.

**Changing over from the older wiring:** the OLED used to be on GPIO20 (SDA) and GPIO21 (SCL). Move those two wires to GPIO3 and GPIO4, alongside the BME688's.

## Flashing

1. Install [PlatformIO](https://platformio.org/).
2. Set `WIFI_SSID` and `WIFI_PASS` in `src/main.cpp`. It also runs without WiFi.
3. Flash with `pio run -e esp32c3 -t upload`, or `-e xiao_s3` for the XIAO.
4. Watch the log with `pio device monitor`.

`pio test -e native` runs the logic tests on your computer.

## Screen

- Left: PM2.5 in µg/m³.
- Right: overall status, CO2 in ppm if fitted, gas index, temperature and humidity, then PM2.5 over the last hour.
- `- - -` as the status means a sensor is missing or warming up. It says GOOD or OK only when every fitted sensor is working. WARN and DANGER blink.

The dust sensor takes 30 seconds to warm up, and the gas sensor 5 minutes.

## Gas index

0 is the cleanest air the unit has seen lately, and 500 is when gas resistance has dropped five-fold from that. It has an approximate correction for humidity. It is relative, so it can't name a gas or give a concentration.

It learns the baseline over its first 24 hours, and shows `~` before the number until then. Start it in a well-aired room with no printer running. The baseline is saved every hour, survives power cuts, and fades with a 30-day half-life.

## CO2

CO2 shows how stale the air is, so it tells you when to open a window. It says nothing about print fumes. The reading is corrected for air pressure using the BME688.

The SCD43 calibrates itself by assuming it meets fresh outdoor-like air (about 400 ppm) about once a week. In a room that is never aired, its readings will drift. An SCD40 or SCD41 should work too, with less accuracy; none has been tested on real hardware yet.

If the sensor isn't found at startup, the monitor carries on without it and shows no CO2 line, so check that line after building. If it stops answering later, the status goes to `- - -`.

## Thresholds

| | GOOD | OK | WARN | DANGER |
|---|---|---|---|---|
| PM2.5 (µg/m³) | < 12 | < 35 | < 55 | 55+ |
| Gas index | < 100 | < 200 | < 350 | 350+ |
| CO2 (ppm) | < 800 | < 1500 | < 5000 | 5000+ |

The worst of them sets the status. Change them in `src/air_quality.h`.

## JSON API

`GET http://<ip>/` (the address shows on the screen at startup). A reading that isn't available is `null`, and `air_quality` is then `UNKNOWN` unless another sensor is at WARNING or above. `co2_ppm` is `null` if there is no CO2 sensor. `voc_learned` turns true after the first 24 hours.
