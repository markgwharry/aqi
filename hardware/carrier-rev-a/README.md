# AQI carrier, rev A

A 76 x 50 mm two-layer board that replaces the wiring loom and adds a CO2 sensor.
**Draft: do not order until the measurements below are ticked off.**

| Front | Back |
|---|---|
| ![Front](docs/front.png) | ![Back](docs/back.png) |

- **Front:** 1.3" OLED (on a socket), Pimoroni BME688, Soldered SCD43.
- **Back:** XIAO ESP32-C6 or S3 on headers, dust sensor plug, spare Qwiic socket, test points.
- **Power and flashing:** the XIAO's own USB-C, at the board edge. No USB pigtail.
- **Sensor supply:** a separate 3.3 V regulator (U2), because the SCD43 needs under 30 mV of ripple.
- **Slots:** keep the XIAO's warmth away from the gas and CO2 sensors. There is no ground pour on their side.
- **Pins:** SDA D4, SCL D5, dust sensor TX to D7, RX to D6. These match the `xiao_s3` build in `platformio.ini`.

## Measure before ordering

Confirmed from makers' drawings or models: XIAO S3 (USB 1.5 mm past its edge, 1.25 mm board), Harwin
M20-782 sockets (8.5 mm) and M20-999 headers (2.54 mm), JST XH (9.8 mm with its plug in), BME688 outline,
and the SCD43's 22 x 22 mm outline, 3.2 mm holes and pin order.

**Sockets must be 8.5 mm tall** to fit the case: one 4-way for the screen, two 7-way for the XIAO. Harwin's
M20-782 range has no 7-way; LCSC C53244583 is listed at 8.5 mm.

Still to check on the real parts:

- [ ] OLED: board 35.4 x 33.5 mm; pin row centred, 1.75 mm from the top edge
- [ ] OLED pin order. Bridge **both** jumpers 1-2 for `GND VCC SCL SDA`, or **both** 2-3 for `VCC GND SCL SDA`. The wrong pair feeds the screen backwards and could kill it; mixing them leaves it unpowered; bridging all three pads of one jumper shorts the 3.3 V supply. If SCL and SDA are the other way round, the board needs a change.
- [ ] BME688, sensor side up, pins at the bottom: `3-5V SDA SCL (unused) GND`, left to right
- [ ] SCD43: distance from its pin row to the board edge (read off a picture)
- [ ] Print the board 1:1 from KiCad and lay every part on it

## Not done yet

- The firmware has no build for the C6. SCD43 support is written, but not tried on a real sensor.
- WiFi range is untested. The aerial area has no copper, but the aerial still sits mid-board behind the OLED. The external aerial is the fallback.
- `fab/draft` is for quoting and review. Copy it to `fab/v1.0` when you order, and keep that unchanged.

## Changing it

Needs KiCad 10. The board is generated, so edit the scripts: hand edits in KiCad are overwritten on the next run.

    ./check.sh     # rebuilds, then fails on any ERC or DRC finding
    ./export.sh    # factory files, STEP model, schematic PDF

`make_kicad.py` holds the circuit and module footprints; `make_pcb.py` holds placement and routing.
The XIAO footprint is copied from `kicad-lib`, minus silkscreen that ran over pads and the board edge.
