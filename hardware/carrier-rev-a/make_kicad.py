#!/usr/bin/env python3
"""Generates the AQI carrier's libraries and schematic. Edit this, not the outputs.
Usage: make_kicad.py [KICAD_SHARE]   (default /usr/share/kicad)"""
import re, sys, uuid
from pathlib import Path

HERE = Path(__file__).resolve().parent
SHARE = Path(sys.argv[1] if len(sys.argv) > 1 else "/usr/share/kicad")
NAME = "aqi-carrier-rev-a"
NS = uuid.UUID("5f0c2f0e-8f5b-4c57-9b0e-2b6f8f0a6a01")
uid = lambda s: str(uuid.uuid5(NS, s))
ROOT = uid("root")

# ---------- project symbols: (left pins, right pins), each (number, name, type) ----------
OWN = {
    "XIAO_C6_S3": ("U", "XIAO ESP32-C6 or ESP32-S3 on headers",
        [("14", "5V", "power_in"), ("13", "GND", "power_in"), ("12", "3V3", "passive"),
         ("5", "D4/SDA", "bidirectional"), ("6", "D5/SCL", "bidirectional"),
         ("7", "D6/TX", "output"), ("8", "D7/RX", "input")],
        [("1", "D0", "bidirectional"), ("2", "D1", "bidirectional"), ("3", "D2", "bidirectional"),
         ("4", "D3", "bidirectional"), ("9", "D8", "bidirectional"), ("10", "D9", "bidirectional"),
         ("11", "D10", "bidirectional")]),
    "OLED_1.3_I2C": ("DS", "1.3in SH1106 OLED, 4-pin I2C. Pins 1/2 swap between makers, see jumpers",
        [("1", "P1", "passive"), ("2", "P2", "passive"), ("3", "SCL", "input"), ("4", "SDA", "bidirectional")], []),
    "Pimoroni_BME688": ("U", "Pimoroni PIM575 BME688 breakout",
        [("1", "3-5V", "power_in"), ("2", "SDA", "bidirectional"), ("3", "SCL", "input"),
         ("4", "NC", "no_connect"), ("5", "GND", "power_in")], []),
    "Soldered_SCD43": ("U", "Soldered 333414 SCD43 CO2 breakout",
        [("1", "GND", "power_in"), ("2", "3V3", "power_in"), ("3", "SDA", "bidirectional"), ("4", "SCL", "input")], []),
    "PMSA003_Adapter": ("J", "Wires to the four pads on the PMSA003 adapter board. Names are the sensor's own",
        [("1", "VCC", "power_in"), ("2", "GND", "power_in"), ("3", "TX", "output"), ("4", "RX", "input")], []),
    "Qwiic": ("J", "Qwiic / STEMMA QT socket",
        [("1", "GND", "passive"), ("2", "3V3", "passive"), ("3", "SDA", "bidirectional"),
         ("4", "SCL", "bidirectional"), ("MP", "MP", "passive")], []),
}
FX = "(effects (font (size 1.27 1.27))%s)"

def own_symbol(name, prefix):
    ref, descr, left, right = OWN[name]
    n = max(len(left), len(right)); w = 10.16; top = (n // 2) * 2.54
    pins = {}
    body = f'(rectangle (start {-w} {top+2.54:.2f}) (end {w} {top-n*2.54:.2f}) (stroke (width 0.254) (type default)) (fill (type background)))'
    for side, plist in ((-1, left), (1, right)):
        for i, (num, pname, typ) in enumerate(plist):
            x, y = side * (w + 2.54), top - i * 2.54
            pins[num] = (x, y)
            body += (f'(pin {typ} line (at {x:.2f} {y:.2f} {0 if side<0 else 180}) (length 2.54) '
                     f'(name "{pname}" {FX%""}) (number "{num}" {FX%""}))')
    s = (f'(symbol "{prefix}{name}" (pin_names (offset 1.016)) (exclude_from_sim no) (in_bom yes) (on_board yes) '
         f'(property "Reference" "{ref}" (at 0 {top+5.08:.2f} 0) {FX%""}) (property "Value" "{name}" (at 0 {top-n*2.54-2.54:.2f} 0) {FX%""}) '
         f'(property "Footprint" "" (at 0 0 0) {FX%" (hide yes)"}) (property "Datasheet" "" (at 0 0 0) {FX%" (hide yes)"}) '
         f'(property "Description" "{descr}" (at 0 0 0) {FX%" (hide yes)"}) (symbol "{name}_1_1" {body}))')
    return s, pins

def block(text, start):
    depth, i, q = 0, start, False
    while True:
        c = text[i]
        if c == '"' and text[i-1] != "\\": q = not q
        elif not q and c == "(": depth += 1
        elif not q and c == ")":
            depth -= 1
            if depth == 0: return text[start:i+1]
        i += 1

def stock_symbol(lib, name):
    text = (SHARE / "symbols" / f"{lib}.kicad_sym").read_text()
    get = lambda n: block(text, text.index(f'(symbol "{n}"'))
    s = get(name); m = re.search(r'\(extends "([^"]+)"\)', s)
    if m:
        parent = m.group(1); s2 = get(parent).replace(f'"{parent}"', f'"{name}"').replace(f'"{parent}_', f'"{name}_')
        for m in re.finditer(r'\(property "([^"]+)"', s):   # the child's own fields win
            old = re.search(r'\(property "%s"' % re.escape(m.group(1)), s2)
            new = block(s, m.start())
            s2 = s2.replace(block(s2, old.start()), new) if old else s2
        s = s2
    pins = {}
    for m in re.finditer(r'\(pin \w+ \w+', s):
        b = block(s, m.start())
        x, y = map(float, re.search(r'\(at (\S+) (\S+)', b).groups())
        pins[re.search(r'\(number "([^"]+)"', b).group(1)] = (x, y)
    return s.replace(f'(symbol "{name}"', f'(symbol "{lib}:{name}"', 1), pins

# ---------- parts: ref, symbol, value, footprint, position, {pin: net}, extra ----------
HAND = "_HandSolder"
C = lambda ref, val, fp, x, y, net: (ref, "Device:C", val, f"Capacitor_SMD:{fp}{HAND}", x, y, {"1": net, "2": "GND"}, {})
F0805, F1206 = "C_0805_2012Metric_Pad1.18x1.45mm", "C_1206_3216Metric_Pad1.33x1.80mm"
JP = "Jumper:SolderJumper-3_P1.3mm_Open_RoundedPad1.0x1.5mm_NumberLabels"
PARTS = [
    ("U1", "aqi:XIAO_C6_S3", "XIAO ESP32-C6/S3", "aqi:XIAO-ESP32-C6-DIP", 63.5, 55.88,
        {"14": "+5V", "13": "GND", "12": None, "5": "SDA", "6": "SCL", "7": "PMS_RX", "8": "PMS_TX",
         "1": None, "2": None, "3": None, "4": None, "9": None, "10": None, "11": None}, {}),
    ("U2", "Regulator_Linear:AP2112K-3.3", "AP2112K-3.3", "Package_TO_SOT_SMD:SOT-23-5_HandSoldering", 147.32, 48.26,
        {"1": "+5V", "2": "GND", "3": "+5V", "4": None, "5": "+3V3"}, {"MPN": "AP2112K-3.3TRG1"}),
    C("C1", "10uF 10V", F0805, 121.92, 53.34, "+5V"),
    C("C2", "10uF 10V", F0805, 172.72, 53.34, "+3V3"),
    C("C3", "22uF 10V", F1206, 104.14, 53.34, "+5V"),
    C("C4", "22uF 10V", F1206, 190.50, 53.34, "+3V3"),
    C("C5", "100nF", F0805, 208.28, 53.34, "+3V3"),
    ("J1", "aqi:PMSA003_Adapter", "PMSA003", "Connector_JST:JST_XH_B4B-XH-A_1x04_P2.50mm_Vertical", 63.5, 96.52,
        {"1": "+5V", "2": "GND", "3": "PMS_TX", "4": "PMS_RX"}, {}),
    ("U3", "aqi:Pimoroni_BME688", "BME688", "aqi:Pimoroni_BME688_PIM575", 119.38, 96.52,
        {"1": "+3V3", "2": "SDA", "3": "SCL", "4": None, "5": "GND"}, {}),
    ("U4", "aqi:Soldered_SCD43", "SCD43", "aqi:Soldered_SCD43_333414", 165.10, 96.52,
        {"1": "GND", "2": "+3V3", "3": "SDA", "4": "SCL"}, {}),
    ("DS1", "aqi:OLED_1.3_I2C", "SH1106 1.3in", "aqi:OLED_1.3in_4pin", 63.5, 137.16,
        {"1": "OLED_P1", "2": "OLED_P2", "3": "SCL", "4": "SDA"}, {}),
    ("JP1", "Jumper:SolderJumper_3_Open", "OLED pin 1", JP, 119.38, 134.62, {"1": "GND", "2": "OLED_P1", "3": "+3V3"}, {}),
    ("JP2", "Jumper:SolderJumper_3_Open", "OLED pin 2", JP, 154.94, 134.62, {"1": "+3V3", "2": "OLED_P2", "3": "GND"}, {}),
    ("J2", "aqi:Qwiic", "Qwiic", "Connector_JST:JST_SH_SM04B-SRSS-TB_1x04-1MP_P1.00mm_Horizontal", 210.82, 96.52,
        {"1": "GND", "2": "+3V3", "3": "SDA", "4": "SCL", "MP": "GND"}, {}),
    ("R1", "Device:R", "4k7", "Resistor_SMD:R_0805_2012Metric_Pad1.20x1.40mm_HandSolder", 228.60, 53.34, {"1": "+3V3", "2": "SDA"}, {"dnp": 1}),
    ("R2", "Device:R", "4k7", "Resistor_SMD:R_0805_2012Metric_Pad1.20x1.40mm_HandSolder", 243.84, 53.34, {"1": "+3V3", "2": "SCL"}, {"dnp": 1}),
] + [(f"TP{i+1}", "Connector:TestPoint", n, "TestPoint:TestPoint_Pad_D1.5mm", 190.5 + 12.7*i, 137.16, {"1": n}, {})
     for i, n in enumerate(["+5V", "+3V3", "GND", "SDA", "SCL"])
] + [(f"H{i+1}", "Mechanical:MountingHole", "M3", "MountingHole:MountingHole_3.2mm_M3", 190.5 + 12.7*i, 162.56, {}, {})
     for i in range(4)]
POWER = {"+5V", "+3V3", "GND"}
NOTES = [(35, 38, "MODULE\\nIts own USB-C powers and flashes the unit."),
         (98, 38, "SENSOR SUPPLY\\nKept apart from the XIAO's 3V3, so WiFi bursts don't reach\\nthe CO2 sensor (it needs under 30 mV of ripple)."),
         (222, 38, "I2C PULL-UPS\\nLeave off: the modules have\\ntheir own."),
         (35, 80, "DUST SENSOR\\nWire to the same names\\non its adapter board."),
         (98, 80, "GAS and CO2\\nFitted directly to the board, past the thermal slots."),
         (190, 80, "EXPANSION"),
         (35, 126, "SCREEN\\nBridge BOTH jumpers 1-2 if its pins read GND VCC SCL SDA.\\nBridge BOTH jumpers 2-3 if they read VCC GND SCL SDA."),
         (185, 126, "TEST POINTS and MOUNTING")]

def make_schematic():
    libs, pinmap, out = {}, {}, []
    def need(lib_id):
        if lib_id in libs: return
        lib, name = lib_id.split(":")
        libs[lib_id], pinmap[lib_id] = own_symbol(name, "aqi:") if lib == "aqi" else stock_symbol(lib, name)
    n_pwr = [0]
    def place(ref, lib_id, value, fp, x, y, extra, hide_ref=False):
        need(lib_id); u = uid(ref); dnp = "yes" if extra.get("dnp") else "no"
        ys = [p[1] for p in pinmap[lib_id].values()] or [0]
        small = lib_id.startswith(("Device", "power", "Connector", "Mechanical", "Jumper"))
        rx, ry, vy = (x+3.81, y-1.27, y+1.27) if lib_id.startswith("Device") else (x, y-max(ys)-5.08, y-min(ys)+6.35)
        if lib_id.startswith("Jumper"): ry, vy = y-5.08, y-2.54
        if lib_id.startswith(("Connector", "Mechanical")): ry, vy = y-7.62, y-5.08
        if lib_id.startswith("power"): vy = y+5.08 if value == "GND" else y-5.08
        j = " (justify left)" if lib_id.startswith("Device") else ""
        props = [("Reference", ref, rx, ry, hide_ref), ("Value", value, rx, vy, False), ("Footprint", fp, x, y, True),
                 ("Datasheet", "", x, y, True)] + [(k, v, x, y, True) for k, v in extra.items() if k != "dnp"]
        out.append(f'(symbol (lib_id "{lib_id}") (at {x:.2f} {y:.2f} 0) (unit 1) (exclude_from_sim no) '
            f'(in_bom {"no" if ref[0]=="#" or lib_id.startswith(("Connector","Mechanical","Jumper")) else "yes"}) (on_board yes) (dnp {dnp}) (uuid "{u}") '
            + "".join(f'(property "{k}" "{v}" (at {a:.2f} {b:.2f} 0) (effects (font (size 1.27 1.27)){j}{" (hide yes)" if h else ""}))' for k, v, a, b, h in props)
            + "".join(f'(pin "{p}" (uuid "{uid(ref+"."+p)}"))' for p in pinmap[lib_id])
            + f'(instances (project "{NAME}" (path "/{ROOT}" (reference "{ref}") (unit 1)))))')
    def wire(x1, y1, x2, y2):
        out.append(f'(wire (pts (xy {x1:.2f} {y1:.2f}) (xy {x2:.2f} {y2:.2f})) (stroke (width 0) (type default)) (uuid "{uid(f"w{x1:.2f},{y1:.2f},{x2:.2f},{y2:.2f}")}"))')
    def power(net, x, y):
        n_pwr[0] += 1; place(f"#PWR{n_pwr[0]:02d}", f"power:{net}", net, "", x, y, {}, True)
    for ref, lib_id, value, fp, x, y, nets, extra in PARTS:
        place(ref, lib_id, value, fp, x, y, extra)
        for pin, net in nets.items():
            px, py = pinmap[lib_id][pin]; X, Y = x + px, y - py
            if net is None:
                if not (lib_id, pin) == ("aqi:Pimoroni_BME688", "4"):
                    out.append(f'(no_connect (at {X:.2f} {Y:.2f}) (uuid "{uid(ref+pin+"nc")}"))')
                continue
            horiz = not (lib_id.startswith("Device") or lib_id == "Connector:TestPoint" or (lib_id.startswith("Jumper") and pin == "2") or (ref == "U2" and pin == "2"))
            if horiz:
                d = -1 if px < 0 else 1
                if net in POWER:
                    k = {"+5V": 5.08, "+3V3": 7.62, "GND": 15.24}[net]
                    wire(X, Y, X + d*k, Y); power(net, X + d*k, Y)
                else:
                    wire(X, Y, X + d*2.54, Y)
                    out.append(f'(label "{net}" (at {X+d*2.54:.2f} {Y:.2f} {180 if d<0 else 0}) (effects (font (size 1.27 1.27)) (justify {"right" if d<0 else "left"} bottom)) (uuid "{uid(ref+pin+"l")}"))')
            elif net in POWER: power(net, X, Y)
            else:
                out.append(f'(label "{net}" (at {X:.2f} {Y:.2f} {0}) (effects (font (size 1.27 1.27)) (justify left bottom)) (uuid "{uid(ref+pin+"l")}"))')
    for i, (net, x) in enumerate((("+5V", 261.62), ("GND", 276.86))):
        place(f"#FLG{i+1}", "power:PWR_FLAG", "PWR_FLAG", "", x, 53.34, {}, True); wire(x, 53.34, x, 55.88); wire(x, 55.88, x-5.08, 55.88); power(net, x-5.08, 55.88)
    for x, y, t in NOTES:
        out.append(f'(text "{t}" (exclude_from_sim no) (at {x} {y} 0) (effects (font (size 1.5 1.5)) (justify left bottom)) (uuid "{uid(t)}"))')
    return (f'(kicad_sch (version 20250114) (generator "make_kicad") (generator_version "9.0") (uuid "{ROOT}") (paper "A4") '
        f'(title_block (title "AQI carrier") (rev "A") (comment 1 "Draft: check module fit before ordering")) '
        f'(lib_symbols {" ".join(libs.values())}) {chr(10).join(out)} (sheet_instances (path "/" (page "1"))) (embedded_fonts no))\n')

# ---------- project footprints for the plug-in modules ----------
def module_fp(name, descr, w, h, pads, labels, height):
    L = lambda layer, x1, y1, x2, y2, wd: f'(fp_rect (start {x1} {y1}) (end {x2} {y2}) (stroke (width {wd}) (type solid)) (fill no) (layer "{layer}") (uuid "{uid(name+layer)}"))'
    s = (f'(footprint "{name}" (version 20241229) (generator "make_kicad") (layer "F.Cu") (descr "{descr}") '
         f'(property "Reference" "REF**" (at 0 {-h/2-1.2:.2f} 0) (layer "F.SilkS") (uuid "{uid(name+"r")}") (effects (font (size 1 1) (thickness 0.15)))) '
         f'(property "Value" "{name}" (at 0 {h/2+1.2:.2f} 0) (layer "F.Fab") (uuid "{uid(name+"v")}") (effects (font (size 1 1) (thickness 0.15)))) (attr through_hole) '
         + (L("F.SilkS", -w/2, -h/2, w/2, h/2, 0.15) if height < 12 else "".join(
             f'(fp_line (start {-w/2} {y}) (end {w/2} {y}) (stroke (width 0.15) (type solid)) (layer "F.SilkS") (uuid "{uid(name+str(y))}"))' for y in (-h/2, h/2))) + L("F.Fab", -w/2, -h/2, w/2, h/2, 0.1)
         + (L("F.CrtYd", -w/2-0.25, -h/2-0.25, w/2+0.25, h/2+0.25, 0.05) if height < 12 else
            L("F.CrtYd", pads[0][0]-1.8, pads[0][1]-1.8, pads[-1][0]+1.8, pads[0][1]+1.8, 0.05)))  # raised on a socket: parts may sit below
    for i, ((x, y), lab) in enumerate(zip(pads, labels)):
        s += (f'(pad "{i+1}" thru_hole {"rect" if i==0 else "circle"} (at {x:.2f} {y:.2f}) (size 1.7 1.7) (drill 1) (layers "*.Cu" "*.Mask") (remove_unused_layers no) (uuid "{uid(name+str(i))}"))')
        ly = y + (2.1 if y < 0 else -2.1)
        s += f'(fp_text user "{lab}" (at {x:.2f} {ly:.2f} 90) (layer "F.SilkS") (uuid "{uid(name+lab+str(i))}") (effects (font (size 0.8 0.8) (thickness 0.15)) (justify {"right" if y<0 else "left"})))'
    return s + ")\n"

row = lambda n, y: [((i-(n-1)/2)*2.54, y) for i in range(n)]
FPS = {
    "Pimoroni_BME688_PIM575": ("Outline and header from Pimoroni's mechanical drawing", 19, 19, row(5, 8), ["3V3", "SDA", "SCL", "NC", "GND"], 5),
    "Soldered_SCD43_333414": ("Header position measured off Soldered's 22x22 mm pinout drawing", 22, 22, row(4, -9.5), ["GND", "3V3", "SDA", "SCL"], 11),
    "OLED_1.3in_4pin": ("Typical 1.3in module. CHECK header offset against the real one", 35.4, 33.5, row(4, -15), ["1", "2", "SCL", "SDA"], 14),
}

if __name__ == "__main__":
    (HERE / f"{NAME}.kicad_sch").write_text(make_schematic())
    (HERE / "lib/aqi.kicad_sym").write_text('(kicad_symbol_lib (version 20241209) (generator "make_kicad") (generator_version "9.0") '
        + " ".join(own_symbol(n, "")[0] for n in OWN) + ")\n")
    for n, a in FPS.items(): (HERE / f"lib/aqi.pretty/{n}.kicad_mod").write_text(module_fp(n, *a))
    for kind, tag, uri in (("sym", "sym_lib_table", "lib/aqi.kicad_sym"), ("fp", "fp_lib_table", "lib/aqi.pretty")):
        (HERE / f"{kind}-lib-table").write_text(f'({tag} (version 7) (lib (name "aqi") (type "KiCad") (uri "${{KIPRJMOD}}/{uri}") (options "") (descr "AQI carrier parts")))\n')
