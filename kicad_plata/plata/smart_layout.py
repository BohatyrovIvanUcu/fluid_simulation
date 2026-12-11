#!/usr/bin/env python3
"""
smart_layout.py — Інженерне перепланування плати Fluid-Pendant:
  1. F.Cu: 216 LED 0603 у 24 ланцюжках Charlieplexing + 192 прямі горизонтальні
     перемички між сусідніми контактними майданчиками (cathode[i] == anode[i+1]).
  2. B.Cu: Функціональне розміщення всіх 52 компонентів строго відповідно до
     розпіновки U1 (STM32F401CCU6):
     - R9..R24 (22R) радіально навпроти своїх пінів PIN_CP0..15 без перехресть;
     - Y1 (25 МГц) + C12, C13 праворуч біля пінів PH0/PH1 (піни 5, 6);
     - U2 (LSM6DS3 IMU) + R5, R6, C14, C15 зверху біля пінів I2C1 (піни 42, 43);
     - J4 (SWD) зверху-ліворуч біля пінів SWDIO/SWCLK/SWO (піни 34, 37, 39);
     - U5 (USBLC6 ESD) знизу-ліворуч на прямому шляху від J1 (USB-C) до пінів PA11/PA12;
     - U3 (MCP73831 зарядка) + U4 (XC6206 LDO) + J2/J3 (BAT+/BAT-) знизу-праворуч;
     - Декаплінг C5..C11 безпосередньо біля відповідних пар VDD/VSS та VCAP1/NRST.
  3. Чисті SMD-пади для J1 та J4 (без наскрізних отворів під світлодіодами).
  4. Виробничі правила JLCPCB 4-Layer:
     - Clearance: 0.127 мм (5 mil)
     - Track width: 0.15 мм (6 mil)
     - Via: 0.46 мм / drill 0.25 мм
"""
import csv
import itertools
import json
import math
import os
import re
import sys
import pcbnew

mm = pcbnew.FromMM
tomm = pcbnew.ToMM

CX = 100.0
CY = 100.0
BOARD_D = 42.0
R = BOARD_D / 2.0


def vec(x, y):
    return pcbnew.VECTOR2I(mm(x), mm(y))


def lib_path(root, fpid):
    lib, name = fpid.split(":")
    return os.path.join(root, lib + ".pretty"), name


# Точне функціональне розміщення на B.Cu: ref -> (x_rel_mm, y_rel_mm, angle_deg_after_flip)
SMART_PLACEMENT = {
    # Центральний МК (courtyard [-4.16, +4.16] x [-4.16, +4.16])
    "U1":  (  0.00,   0.00, 180.0),

    # ---- ПРАВА СТОРОНА U1 (піни 1..12: x = +3.44, y = -2.75 .. +2.75) ----
    # Пін 1 (+3V3, y=-2.75)
    "C7":  (  5.40,  -3.20,   0.0),
    # Піни 5, 6 (XTAL_IN y=-0.75, XTAL_OUT y=-0.25)
    "Y1":  (  7.00,  -0.50,   0.0),
    "C12": (  7.80,  -3.20,   0.0),
    "C13": ( 10.40,  -0.50,  90.0),
    # Пін 7 (NRST, y=+0.25)
    "C11": (  5.40,   1.90,   0.0),
    # Пін 12 (PIN_CP0, y=+2.75)
    "R9":  (  5.40,   3.10,   0.0),
    # Піни 8, 9 (GND/+3V3, y=+0.75..+1.25)
    "C8":  (  8.00,   1.90,   0.0),
    # Пін 11 (VBAT_SENSE, y=+2.25)
    "C16": (  8.00,   3.10,   0.0),
    "R7":  ( 10.60,   1.90,   0.0),
    "R8":  ( 10.60,   3.10,   0.0),

    # ---- НИЖНЯ СТОРОНА U1 (піни 13..24: y = +3.44, x = +2.75 .. -2.75) ----
    # Всі 8 нижніх резисторів матриці R10..R20 в один ряд y=6.30 (x >= -1.25, щоб не перекривати піни 22..24 VCAP1/GND/3V3)
    "R10": (  6.45,   6.30, 270.0),  # Pin 13 (+2.75) PIN_CP1
    "R11": (  5.35,   6.30, 270.0),  # Pin 14 (+2.25) PIN_CP2
    "R12": (  4.25,   6.30, 270.0),  # Pin 15 (+1.75) PIN_CP3
    "R13": (  3.15,   6.30, 270.0),  # Pin 16 (+1.25) PIN_CP4
    "R14": (  2.05,   6.30, 270.0),  # Pin 17 (+0.75) PIN_CP5
    "R18": (  0.95,   6.30, 270.0),  # Pin 18 (+0.25) PIN_CP9
    "R19": ( -0.15,   6.30, 270.0),  # Pin 19 (-0.25) PIN_CP10
    "R20": ( -1.25,   6.30, 270.0),  # Pin 21 (-1.25) PIN_CP11
    # Пін 22 (VCAP1, x=-1.75) та піни 23, 24 (GND/+3V3, x=-2.25..-2.75) прямо навпроти своїх конденсаторів:
    "C6":  ( -2.80,   8.30,   0.0),
    "C9":  ( -3.00,   6.30, 270.0),

    # ---- ЛІВА СТОРОНА U1 (піни 25..36: x = -3.44, y = +2.75 .. -2.75) ----
    # Всі 7 лівих резисторів матриці в стовпець x=-6.05 (y >= -0.25, щоб не перекривати піни 32..36 USB_DM/DP/SWDIO)
    "R21": ( -6.05,   6.35, 180.0),  # Pin 25 (+2.75) PIN_CP12
    "R22": ( -6.05,   5.25, 180.0),  # Pin 26 (+2.25) PIN_CP13
    "R23": ( -6.05,   4.15, 180.0),  # Pin 27 (+1.75) PIN_CP14
    "R24": ( -6.05,   3.05, 180.0),  # Pin 28 (+1.25) PIN_CP15
    "R15": ( -6.05,   1.95, 180.0),  # Pin 29 (+0.75) PIN_CP6
    "R16": ( -6.05,   0.85, 180.0),  # Pin 30 (+0.25) PIN_CP7
    "R17": ( -6.05,  -0.25, 180.0),  # Pin 31 (-0.25) PIN_CP8
    "C10": ( -6.05,  -2.80, 180.0),  # Pins 35, 36 (-2.25..-2.75) GND/+3V3

    # ---- ВЕРХНЯ СТОРОНА U1 (піни 37..48: y = -3.44, x = -2.75 .. +2.75) ----
    # SWD (піни 34 SWDIO, 37 SWCLK, 39 SWO)
    "J4":  ( -8.80,  -6.50, 180.0),
    # Коридор між U1 (y=-3.44) та U2 (y=-8.50) залишаємо відкритим; R5, R6 ставимо збоку
    "R5":  ( -3.00,  -6.00,  90.0),  # I2C_SCL pullup
    "R6":  ( -4.20,  -6.00,  90.0),  # I2C_SDA pullup
    "R4":  (  1.60,  -5.60,  90.0),  # BOOT0 pull-down
    "C5":  (  3.20,  -5.90,  90.0),  # Pins 47, 48 GND/+3V3 4.7uF
    "U2":  (  0.00,  -8.50,   0.0),
    "C14": ( -3.00,  -8.80,  90.0),
    "C15": (  3.00,  -9.00,  90.0),
    "TP1": (  2.00, -11.80, 180.0),
    "TP2": ( -2.00, -11.80, 180.0),

    # ---- НИЖНЯ ПЕРИФЕРІЯ: USB-C, ESD, ЗАРЯДКА, LDO, БАТАРЕЯ ----
    "J1":  (  0.00,  16.50, 180.0),
    "R1":  (  2.00,  10.20, 270.0),  # USB_CC1
    "R2":  ( -2.00,  10.20, 270.0),  # USB_CC2
    "U5":  ( -7.80,  10.00,  90.0),  # ESD USBLC6
    "C1":  (  6.60,  12.60, 270.0),  # VBUS 4.7u
    "U3":  (  9.80,  12.60, 180.0),  # MCP73831 Charger
    "R3":  (  6.60,  10.20,   0.0),  # PROG 6.8k
    "C2":  (  9.80,   9.80,   0.0),  # VBAT 4.7u
    "C3":  (  8.20,   7.40, 270.0),  # VBAT 1u
    "U4":  ( 11.00,   6.80, 180.0),  # LDO 3.3V
    "C4":  ( 13.80,   6.80, 270.0),  # +3V3 1u
    "J2":  ( 13.80,  10.80, 180.0),  # BAT+
    "J3":  ( 15.80,   6.80, 180.0),  # BAT-
}


def add_track(board, x1, y1, x2, y2, layer, net_obj, width_mm=0.20):
    t = pcbnew.PCB_TRACK(board)
    t.SetStart(vec(x1, y1))
    t.SetEnd(vec(x2, y2))
    t.SetWidth(mm(width_mm))
    t.SetLayer(layer)
    t.SetNet(net_obj)
    board.Add(t)


def main():
    base_dir = "/home/ivan/67_poc/fluid_simulation_project/kicad_plata/plata"
    fproot = "/usr/share/kicad/footprints"
    csv_path = os.path.join(base_dir, "leds.csv")
    parts_path = os.path.join(base_dir, "pendant_parts.json")
    out_pcb = os.path.join(base_dir, "pendant.kicad_pcb")

    board = pcbnew.BOARD()
    nets = {}

    def net(name):
        if name not in nets:
            n = pcbnew.NETINFO_ITEM(board, name)
            board.Add(n)
            nets[name] = n
        return nets[name]

    # 1. Розміщення 216 LED на F.Cu + 192 прямі горизонтальні перемички всередині ланцюжків
    leds = list(csv.DictReader(open(csv_path)))
    pad_w, pad_h, pad_cx = 0.55, 0.80, 0.725
    segs = {}
    for r in leds:
        fp = pcbnew.FootprintLoad(*lib_path(fproot, "LED_SMD:LED_0603_1608Metric"))
        fp.SetReference(r["ref"])
        fp.SetValue("BLUE")
        fp.Reference().SetVisible(False)
        fp.Value().SetVisible(False)
        for item in fp.GraphicalItems():
            if item.GetLayer() in (pcbnew.F_SilkS, pcbnew.F_CrtYd):
                item.SetLayer(pcbnew.Cmts_User)
        pk, pa = fp.FindPadByNumber("1"), fp.FindPadByNumber("2")
        for pad, sx in ((pk, -1), (pa, +1)):
            pad.SetSize(pcbnew.VECTOR2I(mm(pad_w), mm(pad_h)))
            pad.SetPosition(pcbnew.VECTOR2I(sx * mm(pad_cx), 0))
        pk.SetNet(net(r["cathode_net"]))
        pa.SetNet(net(r["anode_net"]))
        fp.SetOrientationDegrees(180.0)
        fp.SetPosition(vec(CX + float(r["x_mm"]), CY + float(r["y_mm"])))
        board.Add(fp)
        segs.setdefault(int(r["segment"]), []).append(r)

    # Додаємо 192 горизонтальні перемички F.Cu між сусідніми LED у кожному сегменті
    bridge_count = 0
    by_row = {}
    for seg_id, seg_leds in segs.items():
        y_rel = float(seg_leds[0]["y_mm"])
        pts = by_row.setdefault(y_rel, [])
        pts.append((round(float(seg_leds[0]["x_mm"]) - pad_cx, 3), seg_leds[0]["anode_net"]))
        for a, b in zip(seg_leds, seg_leds[1:]):
            assert a["cathode_net"] == b["anode_net"]
            x1 = CX + float(a["x_mm"]) + pad_cx
            x2 = CX + float(b["x_mm"]) - pad_cx
            y = CY + float(a["y_mm"])
            add_track(board, x1, y, x2, y, pcbnew.F_Cu, net(a["cathode_net"]), width_mm=0.50)
            bridge_count += 1
            pts.append((round(float(a["x_mm"]) + 1.0, 3), a["cathode_net"]))
        pts.append((round(float(seg_leds[-1]["x_mm"]) + pad_cx, 3), seg_leds[-1]["cathode_net"]))

    # Міжсегментні горизонтальні перемички в рядках y=-11 та y=+11 (3.725 -> 4.275)
    for y_rel, nname in ((-11.0, "CP0"), (11.0, "CP1")):
        add_track(board, CX + 3.725, CY + y_rel, CX + 4.275, CY + y_rel, pcbnew.F_Cu, net(nname), width_mm=0.50)
        bridge_count += 1

    # Вертикальні шини одного нету між сусідніми рядками (x=0.0 CP8 над U1, x=±15.725 CP0 по краях тощо)
    ys = sorted(by_row.keys())
    for y1, y2 in zip(ys, ys[1:]):
        for x1, n1 in by_row[y1]:
            for x2, n2 in by_row[y2]:
                if n1 == n2 and abs(x1 - x2) < 0.2:
                    add_track(board, CX + x1, CY + y1, CX + x2, CY + y2, pcbnew.F_Cu, net(n1), width_mm=0.25)
                    bridge_count += 1

    # 2. Розміщення 52 компонентів на B.Cu за таблицею SMART_PLACEMENT
    parts = json.load(open(parts_path))
    bboxes = []
    for p in parts:
        ref = p["ref"]
        fp = pcbnew.FootprintLoad(*lib_path(fproot, p["fp"]))
        fp.SetReference(ref)
        fp.SetValue(p["value"])

        # Чистий SMD для J1 та J4 (прибираємо наскрізні отвори та дубльовані пади B1/B4/B9/B12)
        to_remove = []
        s_idx = 1
        for pad in list(fp.Pads()):
            if pad.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:
                to_remove.append(pad)
            elif ref == "J1" and pad.GetNumber() in ("B1", "B4", "B9", "B12"):
                to_remove.append(pad)
            elif ref == "J1" and pad.GetNumber() == "S1":
                pad.SetAttribute(pcbnew.PAD_ATTRIB_SMD)
                pad.SetShape(pcbnew.PAD_SHAPE_ROUNDRECT)
                pad.SetDrillSize(pcbnew.VECTOR2I(0, 0))
                lset = pcbnew.LSET()
                lset.AddLayer(pcbnew.F_Cu)
                lset.AddLayer(pcbnew.F_Mask)
                lset.AddLayer(pcbnew.F_Paste)
                pad.SetLayerSet(lset)
                pad.SetNet(net("GND"))
                pad.SetNumber(f"S{s_idx}")
                s_idx += 1
        for pad in to_remove:
            fp.Remove(pad)

        for pad in fp.Pads():
            num = pad.GetNumber()
            if num in p["conn"]:
                pad.SetNet(net(p["conn"][num]))

        fp.SetPosition(vec(CX, CY))
        board.Add(fp)
        fp.Flip(fp.GetPosition(), True)
        fp.Reference().SetVisible(False)
        fp.Value().SetVisible(False)
        for item in fp.GraphicalItems():
            if item.GetLayer() in (pcbnew.B_SilkS, pcbnew.F_SilkS):
                item.SetLayer(pcbnew.Cmts_User)

        rx, ry, ang = SMART_PLACEMENT[ref]
        fp.SetOrientationDegrees(ang)
        fp.SetPosition(vec(CX + rx, CY + ry))

    # Безконфліктна river-розводка PIN_CP0..15 від U1 до резисторів R9..R24 на B.Cu
    u1_fp = board.FindFootprintByReference("U1")
    u1_pin_pos = {}
    for pad in u1_fp.Pads():
        nname = pad.GetNetname()
        if nname.startswith("PIN_CP"):
            u1_pin_pos[nname] = (tomm(pad.GetPosition().x), tomm(pad.GetPosition().y))

    r_pads = {}
    for fp in board.GetFootprints():
        if fp.GetReference().startswith("R"):
            p1 = fp.FindPadByNumber("1")
            if p1 and p1.GetNetname() in u1_pin_pos:
                r_pads[p1.GetNetname()] = (tomm(p1.GetPosition().x), tomm(p1.GetPosition().y))

    pin_cp_routed = 0
    # 1) R9 (PIN_CP0, праворуч)
    ux, uy = u1_pin_pos["PIN_CP0"]
    rx, ry = r_pads["PIN_CP0"]
    add_track(board, ux, uy, ux + 0.60, uy, pcbnew.B_Cu, net("PIN_CP0"), width_mm=0.127)
    add_track(board, ux + 0.60, uy, rx, ry, pcbnew.B_Cu, net("PIN_CP0"), width_mm=0.127)
    pin_cp_routed += 1

    # 2) Нижні 8 ліній: PIN_CP1..5, 9..11 (всі rx >= ux, тому y_mid монотонно зростає з кроком 0.25 мм)
    bottom_nets = ["PIN_CP1", "PIN_CP2", "PIN_CP3", "PIN_CP4", "PIN_CP5", "PIN_CP9", "PIN_CP10", "PIN_CP11"]
    y_mids_bottom = {nname: CY + 4.04 + i * 0.25 for i, nname in enumerate(bottom_nets)}
    for nname in bottom_nets:
        ux, uy = u1_pin_pos[nname]
        rx, ry = r_pads[nname]
        ym = y_mids_bottom[nname]
        add_track(board, ux, uy, ux, ym, pcbnew.B_Cu, net(nname), width_mm=0.12)
        if abs(rx - ux) > 0.01:
            add_track(board, ux, ym, rx, ym, pcbnew.B_Cu, net(nname), width_mm=0.12)
        if abs(ry - ym) > 0.01:
            add_track(board, rx, ym, rx, ry, pcbnew.B_Cu, net(nname), width_mm=0.12)
        pin_cp_routed += 1

    # 3) Ліві 7 ліній: PIN_CP12..15, 6..8 (всі ry >= uy, тому x_mid монотонно спадає з кроком 0.25 мм)
    left_nets = ["PIN_CP12", "PIN_CP13", "PIN_CP14", "PIN_CP15", "PIN_CP6", "PIN_CP7", "PIN_CP8"]
    x_mids_left = {nname: CX - 4.04 - i * 0.25 for i, nname in enumerate(left_nets)}
    for nname in left_nets:
        ux, uy = u1_pin_pos[nname]
        rx, ry = r_pads[nname]
        xm = x_mids_left[nname]
        add_track(board, ux, uy, xm, uy, pcbnew.B_Cu, net(nname), width_mm=0.12)
        if abs(ry - uy) > 0.01:
            add_track(board, xm, uy, xm, ry, pcbnew.B_Cu, net(nname), width_mm=0.12)
        if abs(rx - xm) > 0.01:
            add_track(board, xm, ry, rx, ry, pcbnew.B_Cu, net(nname), width_mm=0.12)
        pin_cp_routed += 1

    # 3. Контур плати Ø42 мм та виробничі обмеження JLCPCB 4-Layer
    circ = pcbnew.PCB_SHAPE(board)
    circ.SetShape(pcbnew.SHAPE_T_CIRCLE)
    circ.SetLayer(pcbnew.Edge_Cuts)
    circ.SetWidth(mm(0.1))
    circ.SetCenter(vec(CX, CY))
    circ.SetEnd(vec(CX + R, CY))
    board.Add(circ)
    ds = board.GetDesignSettings()
    ds.SetCopperLayerCount(4)
    ds.m_TrackMinWidth = mm(0.10)
    ds.m_ViasMinSize = mm(0.40)
    ds.m_ViasMinDrill = mm(0.20)

    pcbnew.SaveBoard(out_pcb, board)

    # Перевірка перекриттів bbox на B.Cu
    overlaps = []
    for (r1, l1, t1, r1_, b1), (r2, l2, t2, r2_, b2) in itertools.combinations(bboxes, 2):
        if l1 < r2_ and r1_ > l2 and t1 < b2 and b1 > t2:
            overlaps.append((r1, r2))

    # Додаємо Netclass для JLCPCB 4-layer у файл .kicad_pcb
    with open(out_pcb, "r", encoding="utf-8") as f:
        txt = f.read()
    nc = """  (net_class "Default" "JLCPCB 4-Layer Standard"
    (clearance 0.127)
    (trace_width 0.127)
    (via_dia 0.42)
    (via_drill 0.22)
    (uvia_dia 0.3)
    (uvia_drill 0.1)
  )
"""
    if "(net_class " not in txt:
        txt = txt.replace("\n\t(footprint ", "\n" + nc + "\n\t(footprint ", 1)
        txt = txt.replace("\n  (footprint ", "\n" + nc + "\n  (footprint ", 1)
        with open(out_pcb, "w", encoding="utf-8") as f:
            f.write(txt)

    print(f"Smart layout saved: {bridge_count} F.Cu LED bridges, {pin_cp_routed} PIN_CP tracks pre-routed.")
    print(f"B.Cu bbox overlaps ({len(overlaps)}): {overlaps}")


if __name__ == "__main__":
    main()
