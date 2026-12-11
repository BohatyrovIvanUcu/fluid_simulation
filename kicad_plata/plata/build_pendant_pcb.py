#!/usr/bin/env python3
"""
build_pendant_pcb.py — збирає pendant.kicad_pcb:
  * Ø42 мм контур (Edge.Cuts), 4 мідних шари;
  * F.Cu: 216 LED 0603 (позиції/мережі з leds.csv, площадки end-to-end);
  * B.Cu: решта (з pendant_parts.json): МК, IMU, зарядка, LDO, USB-C, пасиви,
    SWD-пад Tag-Connect. Розміщення — автоматичне спіральне, без перекриттів;
  * мережі призначені за номерами падів, трасування НЕ робиться.

Запуск (потрібен Python з pcbnew, див. build_pcb.py):  python3 build_pendant_pcb.py
Це ПЕРШЕ наближення розміщення: його треба доточити вручну, особливо
декаплінг-конденсатори біля пінів живлення МК.
"""
import argparse
import csv
import json
import math
import os
import sys

import pcbnew

mm = pcbnew.FromMM
tomm = pcbnew.ToMM


def vec(x, y):
    return pcbnew.VECTOR2I(mm(x), mm(y))


def lib_path(root, fpid):
    lib, name = fpid.split(":")
    return os.path.join(root, lib + ".pretty"), name


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--parts", default="pendant_parts.json")
    ap.add_argument("--csv", default="leds.csv")
    ap.add_argument("--out", default="pendant.kicad_pcb")
    ap.add_argument("--fproot", default="/usr/share/kicad/footprints")
    ap.add_argument("--board-d", type=float, default=42.0)
    ap.add_argument("--cx", type=float, default=100.0)
    ap.add_argument("--cy", type=float, default=100.0)
    ap.add_argument("--pad-w", type=float, default=0.55)
    ap.add_argument("--pad-h", type=float, default=0.80)
    ap.add_argument("--pad-cx", type=float, default=0.725)
    ap.add_argument("--gap", type=float, default=0.30, help="зазор між bbox на звороті, мм")
    ap.add_argument("--penalty", type=float, default=12.0,
                    help="штраф (мм2) за каждую накрытую площадку LED при выборе места")
    ap.add_argument("--edge", type=float, default=0.8, help="відступ від краю плати, мм")
    a = ap.parse_args()

    R = a.board_d / 2
    board = pcbnew.BOARD()
    nets = {}

    def net(name):
        if name not in nets:
            n = pcbnew.NETINFO_ITEM(board, name)
            board.Add(n)
            nets[name] = n
        return nets[name]

    # ---------------- LED (лицьова сторона) ----------------
    leds = list(csv.DictReader(open(a.csv)))
    for r in leds:
        fp = pcbnew.FootprintLoad(*lib_path(a.fproot, "LED_SMD:LED_0603_1608Metric"))
        fp.SetReference(r["ref"])
        fp.SetValue("BLUE")
        fp.Reference().SetVisible(False)
        fp.Value().SetVisible(False)
        for item in fp.GraphicalItems():     # fp.Remove() у KiCad 7 ламає SWIG
            if item.GetLayer() in (pcbnew.F_SilkS, pcbnew.F_CrtYd):
                item.SetLayer(pcbnew.Cmts_User)
        pk, pa = fp.FindPadByNumber("1"), fp.FindPadByNumber("2")
        for pad, sx in ((pk, -1), (pa, +1)):
            pad.SetSize(pcbnew.VECTOR2I(mm(a.pad_w), mm(a.pad_h)))
            pad.SetPos0(pcbnew.VECTOR2I(sx * mm(a.pad_cx), 0))
            pad.SetPosition(pcbnew.VECTOR2I(sx * mm(a.pad_cx), 0))
        pk.SetNet(net(r["cathode_net"]))
        pa.SetNet(net(r["anode_net"]))
        fp.SetOrientationDegrees(180)
        fp.SetPosition(vec(a.cx + float(r["x_mm"]), a.cy + float(r["y_mm"])))
        board.Add(fp)
    led_pads = []   # (x, y) центров площадок LED (отн. центра платы) — для проверки via
    for r in leds:
        x, y = float(r["x_mm"]), float(r["y_mm"])
        led_pads += [(x - a.pad_cx, y), (x + a.pad_cx, y)]

    # ---------------- Остальные детали (оборот) ----------------
    parts = json.load(open(a.parts))
    placed = {}      # ref -> (cx, cy) центр отн. центра платы
    boxes = []       # (l, t, r, b, ref) занятые bbox, мм отн. центра
    errors = []

    def ext(fp):
        bb = fp.GetBoundingBox(False, False)
        p = fp.GetPosition()
        return (tomm(bb.GetLeft() - p.x), tomm(bb.GetTop() - p.y),
                tomm(bb.GetRight() - p.x), tomm(bb.GetBottom() - p.y))

    def fits(e, x, y, check_edge=True):
        l, t, r_, b = x + e[0], y + e[1], x + e[2], y + e[3]
        if check_edge:
            lim = (R - a.edge) ** 2
            if any(cx * cx + cy * cy > lim for cx in (l, r_) for cy in (t, b)):
                return False
        for (bl, bt, br, bb, _) in boxes:
            if l < br + a.gap and r_ > bl - a.gap and t < bb + a.gap and b > bt - a.gap:
                return False
        return True

    def cover(e, x, y, m=0.45):
        l, t, r_, b = x + e[0] - m, y + e[1] - m, x + e[2] + m, y + e[3] + m
        return sum(1 for (px, py) in led_pads if l < px < r_ and t < py < b)

    grid = [(gx * 0.5, gy * 0.5) for gx in range(-int(R * 2), int(R * 2) + 1)
            for gy in range(-int(R * 2), int(R * 2) + 1) if (gx * .5) ** 2 + (gy * .5) ** 2 <= R * R]

    # J1 первым (фиксирован у края), затем U1, дальше по списку
    order = sorted(parts, key=lambda p: (0 if p["ref"] == "J1" else 1 if p["ref"] == "U1" else 2))
    for p in order:
        fp = pcbnew.FootprintLoad(*lib_path(a.fproot, p["fp"]))
        fp.SetReference(p["ref"])
        fp.SetValue(p["value"])
        # сети: все пады с этим номером
        got = set()
        for pad in fp.Pads():
            num = pad.GetNumber()
            if num in p["conn"]:
                pad.SetNet(net(p["conn"][num]))
                got.add(num)
        for pin in p["conn"]:
            if pin not in got:
                errors.append("%s: нет пада %s в %s" % (p["ref"], pin, p["fp"]))
        fp.SetPosition(vec(a.cx, a.cy))
        board.Add(fp)                             # Flip() требует, чтобы fp был на плате
        fp.Flip(fp.GetPosition(), True)           # на оборотную сторону (дзеркало по X, орієнтація стає 180)
        fp.Reference().SetVisible(False)
        fp.Value().SetVisible(False)

        if p["ref"] == "J1":
            fp.SetOrientationDegrees(180)             # 180 = чисте дзеркало по X для зворотного боку
            e = ext(fp)
            x, y = 0.0, R + 0.0 - e[3]            # лицевая грань у края платы
            ok = True
        else:
            tgt = p["anchor"] if p["anchor"] else placed.get(p["near"], (0, 0))
            ok, best = False, None
            for rot in ((0, 90) if p["ref"][0] in "CR" or p["ref"].startswith("TP") else (0,)):
                fp.SetOrientationDegrees(180 + rot)
                e = ext(fp)
                weight = 0.0 if p["ref"] == "U1" else a.penalty
                cand = sorted(grid, key=lambda g: (g[0] - tgt[0]) ** 2 + (g[1] - tgt[1]) ** 2)
                for (gx, gy) in cand:
                    d = (gx - tgt[0]) ** 2 + (gy - tgt[1]) ** 2
                    if best is not None and d > best[0]:
                        break                       # дальше только дороже
                    if fits(e, gx, gy):
                        cost = d + weight * cover(e, gx, gy)
                        if best is None or cost < best[0]:
                            best = (cost, gx, gy, rot)
            if best:
                _, x, y, rot = best
                fp.SetOrientationDegrees(180 + rot)
                e = ext(fp)
                ok = True
        if not ok:
            errors.append("%s: не нашлось места на плате" % p["ref"])
            x, y = 0.0, 0.0
            e = ext(fp)
        fp.SetPosition(vec(a.cx + x, a.cy + y))
        placed[p["ref"]] = (x, y)
        boxes.append((x + e[0], y + e[1], x + e[2], y + e[3], p["ref"]))

    # ---------------- Контур ----------------
    circ = pcbnew.PCB_SHAPE(board)
    circ.SetShape(pcbnew.SHAPE_T_CIRCLE)
    circ.SetLayer(pcbnew.Edge_Cuts)
    circ.SetWidth(mm(0.1))
    circ.SetCenter(vec(a.cx, a.cy))
    circ.SetEnd(vec(a.cx + R, a.cy))
    board.Add(circ)
    board.GetDesignSettings().SetCopperLayerCount(4)
    pcbnew.SaveBoard(a.out, board)

    # ---------------- Отчёт ----------------
    covered = 0
    for (px, py) in led_pads:
        for (bl, bt, br, bb, ref) in boxes:
            m = 0.45     # анулус via + зазор
            if bl - m < px < br + m and bt - m < py < bb + m:
                covered += 1
                break
    per = {}
    for (px, py) in led_pads:
        for (bl, bt, br, bb, ref) in boxes:
            m = 0.45
            if bl - m < px < br + m and bt - m < py < bb + m:
                per[ref] = per.get(ref, 0) + 1
                break
    area = sum((b[2] - b[0]) * (b[3] - b[1]) for b in boxes)
    print("сохранено %s: LED %d, деталей на обороте %d, сетей %d" %
          (a.out, len(leds), len(parts), len(nets)))
    print("площадь bbox на обороте: %.0f мм2 (плата %.0f мм2)" % (area, math.pi * R * R))
    print("площадок LED под деталями оборота (там via надо выносить): %d из %d" %
          (covered, len(led_pads)))
    print("  накрытие по деталям:", ", ".join("%s=%d" % kv for kv in
          sorted(per.items(), key=lambda kv: -kv[1])[:10]))
    for ref in ("J1", "U1", "U2", "U3", "U4", "U5", "Y1", "J4"):
        if ref in placed:
            print("  %s: (%.1f, %.1f)" % (ref, *placed[ref]))
    if errors:
        print("ОШИБКИ:")
        for e in errors:
            print("  ", e)
        return 1


if __name__ == "__main__":
    sys.exit(main())
