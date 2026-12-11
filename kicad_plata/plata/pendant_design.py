#!/usr/bin/env python3
"""
pendant_design.py — повна схема пендента: STM32F401 + IMU + зарядка USB-C + LDO
+ charlieplex-матриця (216 LED, з charlie_gen.py).

Єдине джерело правди — таблиця PARTS нижче. З неї генеруються:
  pendant.kicad_sch   плоска схема (всі мережі — глобальні мітки)
  pendant_parts.json  ref / футпринт / номер піна -> мережа (для build_pendant_pcb.py)
  cp_pins.h           відповідність CP0..CP15 -> GPIO для прошивки

Запуск:  python3 pendant_design.py --out .
Перевірка нетлиста:  python3 verify_pendant.py
"""
import argparse
import json
import os
import re
import sys
import uuid

import charlie_gen as cg

SYM = "/usr/share/kicad/symbols/"


# ----------------------------------------------------------------------------
# робота з бібліотекою символів KiCad
# ----------------------------------------------------------------------------
def _read(lib):
    return open(SYM + lib + ".kicad_sym", encoding="utf-8").read()


def _block(txt, start):
    depth, i, ins = 0, start, False
    while True:
        c = txt[i]
        if ins:
            if c == "\\":
                i += 1
            elif c == '"':
                ins = False
        else:
            if c == '"':
                ins = True
            elif c == "(":
                depth += 1
            elif c == ")":
                depth -= 1
                if depth == 0:
                    return txt[start:i + 1]
        i += 1


def _get(lib, name):
    txt = _read(lib)
    s = txt.index('\n  (symbol "%s"' % name) + 3
    return _block(txt, s)


def flatten(lib, name):
    """Текст символа з урахуванням (extends ...)."""
    b = _get(lib, name)
    m = re.match(r'\(symbol "[^"]+" \(extends "([^"]+)"\)', b)
    if not m:
        return b
    parent = _get(lib, m.group(1))
    out = parent.replace('(symbol "%s"' % m.group(1), '(symbol "%s"' % name, 1)
    out = re.sub(r'\(symbol "%s_(\d+_\d+)"' % re.escape(m.group(1)),
                 r'(symbol "%s_\1"' % name, out)
    for k in ("Value", "Footprint", "Datasheet", "ki_keywords", "ki_description",
              "ki_fp_filters"):
        mm = re.search(r'\n    \(property "%s" "((?:[^"\\]|\\.)*)"' % k, b)
        if mm:
            out = re.sub(r'(\(property "%s" )"(?:[^"\\]|\\.)*"' % k,
                         lambda x: x.group(1) + '"' + mm.group(1) + '"', out, count=1)
    return out


def symbol_pins(sym):
    res = []
    for m in re.finditer(
            r'\(pin (\w+) (\w+)\s*\(at ([-\d.]+) ([-\d.]+) (\d+)\)\s*\(length ([\d.]+)\)'
            r'(?: hide)?\s*\(name "((?:[^"\\]|\\.)*)"[^\n]*\n\s*\(number "([^"]+)"', sym):
        res.append(dict(x=float(m.group(3)), y=float(m.group(4)), rot=int(m.group(5)),
                        length=float(m.group(6)), name=m.group(7), num=m.group(8)))
    return res


def symbol_prop(sym, k):
    m = re.search(r'\(property "%s" "((?:[^"\\]|\\.)*)"' % k, sym)
    return m.group(1) if m else None


# ----------------------------------------------------------------------------
# Таблиця компонентів
# ----------------------------------------------------------------------------
# 16 ліній матриці -> піни МК (CPn). PA11/12 = USB, PA13/14 = SWD, PA0 = WKUP.
CP_GPIO = ["PA2", "PA3", "PA4", "PA5", "PA6", "PA7", "PA8", "PA9", "PA10",
           "PB0", "PB1", "PB10", "PB12", "PB13", "PB14", "PB15"]

C0402 = "Capacitor_SMD:C_0402_1005Metric"
C0603 = "Capacitor_SMD:C_0603_1608Metric"
R0402 = "Resistor_SMD:R_0402_1005Metric"
USBC_FP = "Connector_USB:USB_C_Receptacle_HRO_TYPE-C-31-M-12"


def build_parts():
    P = []   # список dict: ref, lib, sym, fp, value, pins{num:net} | byname{name:net}, near

    def add(ref, lib, sym, fp, value, pins=None, byname=None, near=None, anchor=None):
        P.append(dict(ref=ref, lib=lib, sym=sym, fp=fp, value=value,
                      pins=pins or {}, byname=byname or {}, near=near, anchor=anchor))

    mcu = {"VBAT": "+3V3", "VDD": "+3V3", "VSS": "GND", "VSSA": "GND", "VREF+": "+3V3",
           "VCAP1": "VCAP1", "NRST": "NRST", "BOOT0": "BOOT0", "PB2": "GND",
           "PH0": "XTAL_IN", "PH1": "XTAL_OUT", "PA0": "IMU_INT1", "PA1": "VBAT_SENSE",
           "PA11": "USB_DM", "PA12": "USB_DP", "PA13": "SWDIO", "PA14": "SWCLK",
           "PB3": "SWO", "PB4": "IMU_INT2", "PB6": "I2C_SCL", "PB7": "I2C_SDA",
           "PC13": "CHG_STAT"}
    for i, g in enumerate(CP_GPIO):
        mcu[g] = "PIN_CP%d" % i
    add("U1", "MCU_ST_STM32F4", "STM32F401CCUx",
        "Package_DFN_QFN:QFN-48-1EP_7x7mm_P0.5mm_EP5.6x5.6mm", "STM32F401CCU6",
        byname=mcu, anchor=(0, 0))

    add("U2", "Sensor_Motion", "LSM6DS3", "Package_LGA:LGA-14_3x2.5mm_P0.5mm_LayoutBorder3x4y",
        "LSM6DS3TR-C",
        byname={"SDO/SA0": "GND", "CS": "+3V3", "SCL": "I2C_SCL", "SDA": "I2C_SDA",
                "INT1": "IMU_INT1", "INT2": "IMU_INT2", "VDDIO": "+3V3", "VDD": "+3V3",
                "GND": "GND"}, near="U1")
    add("U3", "Battery_Management", "MCP73831-2-OT", "Package_TO_SOT_SMD:SOT-23-5",
        "MCP73831T-2ACI/OT",
        pins={"1": "CHG_STAT", "2": "GND", "3": "VBAT", "4": "VBUS", "5": "PROG"},
        anchor=(-8, 15))
    add("U4", "Regulator_Linear", "XC6206PxxxMR", "Package_TO_SOT_SMD:SOT-23-3",
        "XC6206P332MR", pins={"1": "GND", "2": "+3V3", "3": "VBAT"}, anchor=(0, 15))
    add("U5", "Power_Protection", "USBLC6-2SC6", "Package_TO_SOT_SMD:SOT-23-6",
        "USBLC6-2SC6",
        pins={"1": "USB_DP", "6": "USB_DP", "3": "USB_DM", "4": "USB_DM",
              "2": "GND", "5": "VBUS"}, anchor=(8, 15))
    add("J1", "Connector", "USB_C_Receptacle_USB2.0_16P", USBC_FP, "USB_C",
        byname={"GND": "GND", "VBUS": "VBUS", "CC1": "USB_CC1", "CC2": "USB_CC2",
                "D+": "USB_DP", "D-": "USB_DM", "SHIELD": "GND"}, anchor=(0, 19))
    add("J2", "Connector", "TestPoint", "Connector_Wire:SolderWirePad_1x01_SMD_1x2mm",
        "BAT+", pins={"1": "VBAT"}, anchor=(-14, -10))
    add("J3", "Connector", "TestPoint", "Connector_Wire:SolderWirePad_1x01_SMD_1x2mm",
        "BAT-", pins={"1": "GND"}, anchor=(-14, -7))
    add("J4", "Connector_Generic", "Conn_02x03_Odd_Even",
        "Connector:Tag-Connect_TC2030-IDC-NL_2x03_P1.27mm_Vertical", "SWD TC2030-NL",
        pins={"1": "+3V3", "2": "SWDIO", "3": "NRST", "4": "SWCLK", "5": "GND", "6": "SWO"},
        anchor=(14, 0))
    add("TP1", "Connector", "TestPoint", "TestPoint:TestPoint_Pad_D1.0mm", "BOOT0",
        pins={"1": "BOOT0"}, near="U1")
    add("TP2", "Connector", "TestPoint", "TestPoint:TestPoint_Pad_D1.0mm", "3V3",
        pins={"1": "+3V3"}, near="TP1")
    add("Y1", "Device", "Crystal_GND24", "Crystal:Crystal_SMD_3225-4Pin_3.2x2.5mm",
        "25MHz", pins={"1": "XTAL_IN", "2": "GND", "3": "XTAL_OUT", "4": "GND"}, near="U1")

    n = {"C": 0, "R": 0}

    def cap(value, a, b, fp=C0402, near="U1"):
        n["C"] += 1
        add("C%d" % n["C"], "Device", "C", fp, value, pins={"1": a, "2": b}, near=near)

    def res(value, a, b, near="U1", fp=R0402):
        n["R"] += 1
        add("R%d" % n["R"], "Device", "R", fp, value, pins={"1": a, "2": b}, near=near)

    # USB / зарядка
    res("5.1k", "USB_CC1", "GND", near="J1")
    res("5.1k", "USB_CC2", "GND", near="J1")
    res("6.8k", "PROG", "GND", near="U3")             # Ichg ~ 1000/6.8k = 147 mA
    cap("4.7u", "VBUS", "GND", C0603, near="U3")
    cap("4.7u", "VBAT", "GND", C0603, near="U3")
    # LDO
    cap("1u", "VBAT", "GND", near="U4")
    cap("1u", "+3V3", "GND", near="U4")
    cap("4.7u", "+3V3", "GND", C0603, near="U1")
    # МК
    cap("4.7u", "VCAP1", "GND", C0603, near="U1")
    for _ in range(3):
        cap("100n", "+3V3", "GND", near="U1")
    cap("100n", "+3V3", "GND", near="U1")             # VDDA
    cap("100n", "NRST", "GND", near="U1")
    cap("10p", "XTAL_IN", "GND", near="Y1")
    cap("10p", "XTAL_OUT", "GND", near="Y1")
    res("10k", "BOOT0", "GND", near="TP1")
    # IMU
    cap("100n", "+3V3", "GND", near="U2")
    cap("100n", "+3V3", "GND", near="U2")
    res("4.7k", "I2C_SCL", "+3V3", near="U2")
    res("4.7k", "I2C_SDA", "+3V3", near="U2")
    # вимірювання батареї
    res("220k", "VBAT", "VBAT_SENSE", near="U1")
    res("220k", "VBAT_SENSE", "GND", near="U1")
    cap("100n", "VBAT_SENSE", "GND", near="U1")
    # резистори ліній матриці (0R для макс. запасу яскравості синіх LED на 3.3V)
    for i in range(16):
        res("0R", "PIN_CP%d" % i, "CP%d" % i, near="U1")
    return P


def resolve_pins(P):
    """byname -> pins {номер: мережа}; невикористані піни символу -> NC."""
    for p in P:
        sym = flatten(p["lib"], p["sym"])
        p["_sym"] = sym
        sp = symbol_pins(sym)
        p["_pins_all"] = sp
        pins = dict(p["pins"])
        for q in sp:
            if q["name"] in p["byname"]:
                pins[q["num"]] = p["byname"][q["name"]]
        allnums = {q["num"] for q in sp}
        bad = [k for k in pins if k not in allnums]
        if bad:
            raise SystemExit("%s: у символі немає пінів %s" % (p["ref"], bad))
        p["conn"] = pins
        p["nc"] = sorted(allnums - set(pins), key=lambda s: (len(s), s))


# ----------------------------------------------------------------------------
# Схема
# ----------------------------------------------------------------------------
def write_schematic(path, P, matrix_segments):
    root = str(uuid.uuid4())
    u = lambda: str(uuid.uuid4())
    out = ['(kicad_sch (version 20230121) (generator pendant_design)\n',
           '  (uuid %s)\n  (paper "A0")\n' % root]

    # lib_symbols
    done, libs = set(), []
    for p in P:
        key = (p["lib"], p["sym"])
        if key in done:
            continue
        done.add(key)
        s = p["_sym"].replace('(symbol "%s"' % p["sym"],
                              '(symbol "%s:%s"' % (p["lib"], p["sym"]), 1)
        libs.append(s)
    led_sym = cg._extract_symbol(SYM + "Device.kicad_sym", "LED").replace(
        '(symbol "LED"', '(symbol "Device:LED"', 1)
    libs.append(led_sym)
    out.append("  (lib_symbols\n" + "\n".join("    " + s.replace("\n", "\n    ") for s in libs)
               + "\n  )\n")

    def label(net, x, y, ang):
        j = "right" if ang in (180, 270) else "left"
        return ('  (global_label "%s" (shape passive) (at %.2f %.2f %d)\n'
                '    (effects (font (size 1.27 1.27)) (justify %s)) (uuid %s)\n'
                '    (property "Intersheetrefs" "${INTERSHEET_REFS}" (at %.2f %.2f 0)'
                ' (effects (font (size 1.27 1.27)) hide))\n  )\n'
                % (net, x, y, ang, j, u(), x, y))

    # --- раскладка основных компонентов потоком ---
    X0, Y0, XMAX = 25.4, 25.4, 1100.0
    x, y, rowh = X0, Y0, 0.0
    for p in P:
        sp = p["_pins_all"]
        xs = [q["x"] for q in sp]
        ys = [q["y"] for q in sp]
        w = max(xs) - min(xs)
        h = max(ys) - min(ys)
        margin = 45.0
        cw, ch = w + 2 * margin, h + 25.4
        if x + cw > XMAX:
            x, y, rowh = X0, y + rowh, 0.0
        cx = x + margin - min(xs)
        cy = y + 12.7 + max(ys)
        cx = round(cx / 1.27) * 1.27
        cy = round(cy / 1.27) * 1.27
        p["_at"] = (cx, cy)
        x += cw
        rowh = max(rowh, ch)
    main_bottom = y + rowh

    for p in P:
        cx, cy = p["_at"]
        sp = p["_pins_all"]
        top = max(q["y"] for q in sp)
        out.append(
            '  (symbol (lib_id "%s:%s") (at %.2f %.2f 0) (unit 1)\n'
            '    (in_bom yes) (on_board yes) (dnp no)\n    (uuid %s)\n'
            '    (property "Reference" "%s" (at %.2f %.2f 0) (effects (font (size 1.27 1.27))))\n'
            '    (property "Value" "%s" (at %.2f %.2f 0) (effects (font (size 1.27 1.27))))\n'
            '    (property "Footprint" "%s" (at %.2f %.2f 0) (effects (font (size 1.27 1.27)) hide))\n'
            '    (property "Datasheet" "~" (at %.2f %.2f 0) (effects (font (size 1.27 1.27)) hide))\n'
            % (p["lib"], p["sym"], cx, cy, u(), p["ref"], cx, cy - top - 3.0,
               p["value"], cx, cy - top - 5.5, p["fp"], cx, cy, cx, cy))
        for q in sp:
            out.append('    (pin "%s" (uuid %s))\n' % (q["num"], u()))
        out.append('    (instances (project "pendant" (path "/%s" (reference "%s") (unit 1))))\n  )\n'
                   % (root, p["ref"]))
        for q in sp:
            px, py = cx + q["x"], cy - q["y"]
            if q["num"] in p["conn"]:
                out.append(label(p["conn"][q["num"]], px, py, (q["rot"] + 180) % 360))
            else:
                out.append('  (no_connect (at %.2f %.2f) (uuid %s))\n' % (px, py, u()))

    # --- матрица (как в led_matrix.kicad_sch) ---
    STEP, GAP, ROWSTEP = 7.62, 5.08, 12.7
    mx0, my0 = 30.48, round((main_bottom + 30) / 1.27) * 1.27
    rows = {}
    for seg in matrix_segments:
        rows.setdefault(seg[0]["row"], []).append(seg)
    for r in sorted(rows):
        yy = my0 + r * ROWSTEP
        xx = mx0
        for seg in rows[r]:
            for j, led in enumerate(seg):
                cx = xx + j * STEP
                out.append(
                    '  (symbol (lib_id "Device:LED") (at %.2f %.2f 180) (unit 1)\n'
                    '    (in_bom yes) (on_board yes) (dnp no)\n    (uuid %s)\n'
                    '    (property "Reference" "%s" (at %.2f %.2f 0) (effects (font (size 1 1))))\n'
                    '    (property "Value" "BLUE" (at %.2f %.2f 0) (effects (font (size 1 1)) hide))\n'
                    '    (property "Footprint" "LED_SMD:LED_0603_1608Metric" (at %.2f %.2f 0) (effects (font (size 1.27 1.27)) hide))\n'
                    '    (property "Datasheet" "~" (at %.2f %.2f 0) (effects (font (size 1.27 1.27)) hide))\n'
                    '    (pin "1" (uuid %s))\n    (pin "2" (uuid %s))\n'
                    '    (instances (project "pendant" (path "/%s" (reference "%s") (unit 1))))\n  )\n'
                    % (cx, yy, u(), led["ref"], cx, yy + 3.2, cx, yy - 3.2, cx, yy, cx, yy,
                       u(), u(), root, led["ref"]))
            m = len(seg)
            for j in range(m + 1):
                net = seg[j]["anode"] if j < m else seg[m - 1]["cathode"]
                out.append(label("CP%d" % net, xx - STEP / 2 + j * STEP, yy, 90))
            xx += m * STEP + GAP
    out.append('  (sheet_instances (path "/" (page "1")))\n)\n')
    open(path, "w", encoding="utf-8").write("".join(out))


def write_cp_header(path):
    s = ["// АВТОГЕНЕРАЦІЯ pendant_design.py: лінія CPn -> GPIO\n#pragma once\n"]
    for i, g in enumerate(CP_GPIO):
        s.append("#define CP%d_PORT GPIO%s\n#define CP%d_PIN  %s\n"
                 % (i, g[1], i, g[2:]))
    s.append("\n/* USB DFU: PA11 (DM), PA12 (DP). SWD: PA13/PA14. WKUP: PA0 (INT1 від IMU).\n"
             " * I2C1: PB6 (SCL), PB7 (SDA). ADC: PA1 (дільник батареї). CHG_STAT: PC13. */\n")
    open(path, "w").write("".join(s))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=".")
    ap.add_argument("--csv", default="leds.csv")
    a = ap.parse_args()
    leds, segments, _, _ = cg.build_layout(16, 16, 2.0, "octagon", 0.25)
    cg.verify(leds, 16, segments)
    P = build_parts()
    resolve_pins(P)
    os.makedirs(a.out, exist_ok=True)
    write_schematic(os.path.join(a.out, "pendant.kicad_sch"), P, segments)
    table = [dict(ref=p["ref"], fp=p["fp"], value=p["value"], conn=p["conn"], nc=p["nc"],
                  near=p["near"], anchor=p["anchor"], lib=p["lib"], sym=p["sym"]) for p in P]
    json.dump(table, open(os.path.join(a.out, "pendant_parts.json"), "w"), indent=1)
    write_cp_header(os.path.join(a.out, "cp_pins.h"))
    cg.write_csv(os.path.join(a.out, a.csv), leds)
    print("компонентів (без LED): %d, LED: %d" % (len(P), len(leds)))
    nets = sorted({n for p in P for n in p["conn"].values()})
    print("мереж (без CP): %d" % len([n for n in nets if not n.startswith("CP")]))


if __name__ == "__main__":
    sys.exit(main())
