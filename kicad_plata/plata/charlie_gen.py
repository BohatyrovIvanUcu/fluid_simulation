#!/usr/bin/env python3
"""
charlie_gen.py — генератор диагональной (end-to-end) charlieplex-матрицы для пендента.

Идея топологии
--------------
N линий => N*(N-1) светодиодов (a, k): анод на линии a, катод на линии k.
Светодиоды с одной и той же разностью d = (k - a) mod N лежат на одной
"диагонали" классической матрицы. Если выстроить их в цепочку

        LED(a, a+d) -> LED(a+d, a+2d) -> LED(a+2d, a+3d) -> ...

то катод каждого светодиода касается анода следующего: это одна и та же сеть.
Контактные площадки соседних LED можно слить (end-to-end), а на сеть "стык"
нужно ставить ОДИН via на два вывода — то есть via вдвое меньше, чем в
обычной матрице, и паяльный мостик между соседями внутри цепочки безвреден.

Цепочки при gcd(d, N) = g > 1 распадаются на g циклов длиной N/g.
Строки диска (ряды пикселей) собираются из кусков таких цепочек (жадная
упаковка). LUT "пиксель -> (анод, катод)" произвольна, поэтому
распиновка МК в прошивке может быть любой.

Выход: leds.csv, charlie_map.h, led_matrix.kicad_sch, preview.svg
(платa .kicad_pcb собирает build_pcb.py из leds.csv).

Только стандартная библиотека Python 3.
"""
import argparse
import csv
import math
import os
import sys
import uuid


# ----------------------------------------------------------------------------
# Топология
# ----------------------------------------------------------------------------
def build_paths(n):
    """Все цепочки: список путей; путь = список (anode, cathode), где
    cathode[i] == anode[i+1]. Каждая пара (a, k), a != k, встречается ровно раз."""
    paths = []
    for d in range(1, n):
        seen = set()
        for a0 in range(n):
            if a0 in seen:
                continue
            cyc, a = [], a0
            while a not in seen:
                seen.add(a)
                cyc.append(a)
                a = (a + d) % n
            paths.append([(x, (x + d) % n) for x in cyc])
    return paths


def disc_rows(shape, cols):
    """Ширины рядов (сверху вниз) для решётки cols x cols."""
    widths = []
    for r in range(cols):
        dy = r - (cols - 1) / 2
        w = 0
        for c in range(cols):
            dx = c - (cols - 1) / 2
            if shape == "octagon":
                ok = abs(dx) + abs(dy) <= (cols - 1) - cols // 4
            elif shape == "circle":
                ok = dx * dx + dy * dy <= (cols / 2) ** 2
            else:
                raise ValueError(shape)
            w += ok
        widths.append(w)
    return widths


def pack_rows(widths, paths):
    """Жадно собираем каждый ряд из кусков цепочек.
    Возвращает {row: [segment, ...]}, segment = список (a, k)."""
    free = [list(p) for p in paths]
    result = {}
    for r in sorted(range(len(widths)), key=lambda i: -widths[i]):
        need, segs = widths[r], []
        while need > 0:
            free = [p for p in free if p]
            if not free:
                raise RuntimeError("не хватает светодиодов для рядов")
            fit = [p for p in free if len(p) >= need]
            if fit:
                p = min(fit, key=len)
                seg = p[:need]
                del p[:need]
            else:
                p = max(free, key=len)
                seg = p[:]
                p.clear()
            segs.append(seg)
            need -= len(seg)
        # самые длинные куски — в начало ряда (стыки разных сетей ближе к краям)
        segs.sort(key=lambda s: -len(s))
        result[r] = segs
    unused = sum(len(p) for p in free)
    return result, unused


def build_layout(n, cols, pitch, shape, gap):
    widths = disc_rows(shape, cols)
    rows, unused = pack_rows(widths, build_paths(n))
    leds, segments = [], []
    idx = 0
    h = len(widths)
    for r in range(h):
        segs = rows[r]
        w = widths[r]
        # зазор нужен только там, где сети на стыке РАЗНЫЕ
        gaps = [gap if segs[i][-1][1] != segs[i + 1][0][0] else 0.0
                for i in range(len(segs) - 1)]
        total = (w - 1) * pitch + sum(gaps)
        x = -total / 2
        y = (r - (h - 1) / 2) * pitch
        col0 = (cols - w) // 2
        j = 0
        for si, seg in enumerate(segs):
            seg_leds = []
            for (a, k) in seg:
                idx += 1
                led = dict(idx=idx, ref="D%d" % idx, row=r, col=col0 + j,
                           x=round(x, 4), y=round(y, 4), anode=a, cathode=k,
                           seg=len(segments))
                leds.append(led)
                seg_leds.append(led)
                x += pitch
                j += 1
            if si < len(gaps):
                x += gaps[si]
            segments.append(seg_leds)
    return leds, segments, widths, unused


# ----------------------------------------------------------------------------
# Проверки
# ----------------------------------------------------------------------------
def verify(leds, n, segments):
    pairs = [(l["anode"], l["cathode"]) for l in leds]
    assert len(set(pairs)) == len(pairs), "повтор пары (a,k)"
    assert all(a != k for a, k in pairs), "a == k"
    assert all(0 <= a < n and 0 <= k < n for a, k in pairs)
    pix = [(l["row"], l["col"]) for l in leds]
    assert len(set(pix)) == len(pix), "два LED в одном пикселе"
    for s in segments:
        for p, q in zip(s, s[1:]):
            assert p["cathode"] == q["anode"], "цепочка разорвана"


# ----------------------------------------------------------------------------
# Выходные файлы
# ----------------------------------------------------------------------------
def write_csv(path, leds):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["idx", "ref", "x_mm", "y_mm", "row", "col",
                    "anode_net", "cathode_net", "segment"])
        for l in leds:
            w.writerow([l["idx"], l["ref"], l["x"], l["y"], l["row"], l["col"],
                        "CP%d" % l["anode"], "CP%d" % l["cathode"], l["seg"]])


def write_header(path, leds, n, cols, rows):
    nl = len(leds)
    pix = [[0xFFFF] * cols for _ in range(rows)]
    for i, l in enumerate(leds):
        pix[l["row"]][l["col"]] = i
    out = []
    out.append("// АВТОГЕНЕРАЦИЯ charlie_gen.py — не править руками\n")
    out.append("#pragma once\n#include <stdint.h>\n\n")
    out.append("#define CP_N      %d   // линий charlieplex (CP0..CP%d)\n" % (n, n - 1))
    out.append("#define CP_W      %d   // ширина сетки пикселей\n" % cols)
    out.append("#define CP_H      %d   // высота сетки пикселей\n" % rows)
    out.append("#define CP_LEDS   %d   // реально установленных LED\n" % nl)
    out.append("#define CP_NONE   0xFFFFu\n\n")

    def arr(name, vals, typ="uint8_t"):
        s = "static const %s %s[CP_LEDS] = {" % (typ, name)
        s += ",".join(str(v) for v in vals) + "};\n"
        return s

    out.append("// сеть анода / катода для LED номер i (индексы линий 0..CP_N-1)\n")
    out.append(arr("cp_led_anode", [l["anode"] for l in leds]))
    out.append(arr("cp_led_cathode", [l["cathode"] for l in leds]))
    out.append("// координаты пикселя LED номер i\n")
    out.append(arr("cp_led_px", [l["col"] for l in leds]))
    out.append(arr("cp_led_py", [l["row"] for l in leds]))
    out.append("\n// пиксель [y][x] -> номер LED или CP_NONE\n")
    out.append("static const uint16_t cp_pixel_led[CP_H][CP_W] = {\n")
    for r in range(rows):
        out.append("  {" + ",".join("%d" % v if v != 0xFFFF else "CP_NONE"
                                    for v in pix[r]) + "},\n")
    out.append("};\n\n")
    out.append(
        "/* Распиновка МК — отдельно, в прошивке (любая линия на любой GPIO):\n"
        " *   static const struct { GPIO_TypeDef *port; uint8_t pin; } cp_pin[CP_N] = {\n"
        " *       {GPIOA,1},{GPIOA,2}, ... };\n"
        " * Зажечь LED i: все линии в Hi-Z (MODER=00), кроме двух:\n"
        " *   cp_led_anode[i]   -> выход, ODR=1\n"
        " *   cp_led_cathode[i] -> выход, ODR=0\n"
        " */\n")
    with open(path, "w") as f:
        f.write("".join(out))


def _extract_symbol(libfile, name):
    txt = open(libfile, encoding="utf-8").read()
    start = txt.index('(symbol "%s"' % name)
    depth, i, in_str = 0, start, False
    while True:
        ch = txt[i]
        if in_str:
            if ch == "\\":
                i += 1
            elif ch == '"':
                in_str = False
        else:
            if ch == '"':
                in_str = True
            elif ch == "(":
                depth += 1
            elif ch == ")":
                depth -= 1
                if depth == 0:
                    return txt[start:i + 1]
        i += 1


def write_schematic(path, segments, n, symlib, footprint, value):
    sym = _extract_symbol(symlib, "LED")
    sym = sym.replace('(symbol "LED"', '(symbol "Device:LED"', 1)
    root = str(uuid.uuid4())
    u = lambda: str(uuid.uuid4())
    out = []
    out.append('(kicad_sch (version 20230121) (generator charlie_gen)\n')
    out.append('  (uuid %s)\n  (paper "A3")\n' % root)
    out.append("  (lib_symbols\n    %s\n  )\n" % sym.replace("\n", "\n    "))

    STEP, GAP, ROWSTEP = 7.62, 5.08, 12.7
    X0, Y0 = 30.48, 38.1
    # ряды схемы = ряды диска
    rows = {}
    for seg in segments:
        rows.setdefault(seg[0]["row"], []).append(seg)
    for r in sorted(rows):
        y = Y0 + r * ROWSTEP
        x = X0
        for seg in rows[r]:
            for j, led in enumerate(seg):
                cx = x + j * STEP
                out.append(
                    '  (symbol (lib_id "Device:LED") (at %.2f %.2f 180) (unit 1)\n'
                    '    (in_bom yes) (on_board yes) (dnp no)\n    (uuid %s)\n'
                    '    (property "Reference" "%s" (at %.2f %.2f 0) (effects (font (size 1 1))))\n'
                    '    (property "Value" "%s" (at %.2f %.2f 0) (effects (font (size 1 1)) hide))\n'
                    '    (property "Footprint" "%s" (at %.2f %.2f 0) (effects (font (size 1.27 1.27)) hide))\n'
                    '    (property "Datasheet" "~" (at %.2f %.2f 0) (effects (font (size 1.27 1.27)) hide))\n'
                    '    (pin "1" (uuid %s))\n    (pin "2" (uuid %s))\n'
                    '    (instances (project "led_matrix" (path "/%s" (reference "%s") (unit 1))))\n  )\n'
                    % (cx, y, u(), led["ref"], cx, y + 3.2, value, cx, y - 3.2,
                       footprint, cx, y, cx, y, u(), u(), root, led["ref"]))
            # метки сетей на стыках (пины касаются друг друга => сеть общая)
            m = len(seg)
            for j in range(m + 1):
                net = seg[j]["anode"] if j < m else seg[m - 1]["cathode"]
                jx = x - STEP / 2 + j * STEP
                out.append(
                    '  (global_label "CP%d" (shape passive) (at %.2f %.2f 90)\n'
                    '    (effects (font (size 1.0 1.0)) (justify left)) (uuid %s)\n'
                    '    (property "Intersheetrefs" "${INTERSHEET_REFS}" (at %.2f %.2f 0)'
                    ' (effects (font (size 1.27 1.27)) hide))\n  )\n'
                    % (net, jx, y, u(), jx, y))
            x += m * STEP + GAP
    out.append('  (sheet_instances (path "/" (page "1")))\n)\n')
    with open(path, "w", encoding="utf-8") as f:
        f.write("".join(out))


def write_svg(path, leds, board_d, led_len=1.6, led_w=0.8):
    scale = 12.0
    pad = 3
    size = (board_d + 2 * pad) * scale
    c = size / 2
    palette = ["#1f77b4", "#d62728", "#2ca02c", "#9467bd", "#ff7f0e",
               "#17becf", "#8c564b", "#e377c2"]
    out = ['<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" '
           'viewBox="0 0 %d %d" style="background:#10151f">\n' % (size, size, size, size)]
    out.append('<circle cx="%.1f" cy="%.1f" r="%.1f" fill="#1b2433" stroke="#58a6ff" '
               'stroke-width="2"/>\n' % (c, c, board_d / 2 * scale))
    for l in leds:
        x = c + l["x"] * scale
        y = c + l["y"] * scale
        col = palette[l["seg"] % len(palette)]
        out.append('<rect x="%.1f" y="%.1f" width="%.1f" height="%.1f" fill="%s" '
                   'opacity="0.9"/>\n'
                   % (x - led_len / 2 * scale, y - led_w / 2 * scale,
                      led_len * scale, led_w * scale, col))
        # катод — справа (маркер)
        out.append('<rect x="%.1f" y="%.1f" width="%.1f" height="%.1f" fill="#ffffff"/>\n'
                   % (x + led_len / 2 * scale - 3, y - led_w / 2 * scale,
                      3, led_w * scale))
    out.append("</svg>\n")
    open(path, "w").write("".join(out))


# ----------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--n", type=int, default=16, help="число линий charlieplex")
    ap.add_argument("--cols", type=int, default=16, help="ширина/высота сетки пикселей")
    ap.add_argument("--pitch", type=float, default=2.0, help="шаг пикселей, мм")
    ap.add_argument("--shape", choices=["octagon", "circle"], default="octagon")
    ap.add_argument("--gap", type=float, default=0.25,
                    help="доп. зазор (мм) на стыке кусков с РАЗНЫМИ сетями")
    ap.add_argument("--board-d", type=float, default=42.0, help="диаметр платы, мм")
    ap.add_argument("--symlib", default="/usr/share/kicad/symbols/Device.kicad_sym")
    ap.add_argument("--footprint", default="LED_SMD:LED_0603_1608Metric")
    ap.add_argument("--value", default="BLUE")
    ap.add_argument("--out", default=".")
    a = ap.parse_args()

    os.makedirs(a.out, exist_ok=True)
    leds, segments, widths, unused = build_layout(a.n, a.cols, a.pitch, a.shape, a.gap)
    verify(leds, a.n, segments)

    write_csv(os.path.join(a.out, "leds.csv"), leds)
    write_header(os.path.join(a.out, "charlie_map.h"), leds, a.n, a.cols, a.cols)
    write_schematic(os.path.join(a.out, "led_matrix.kicad_sch"), segments, a.n,
                    a.symlib, a.footprint, a.value)
    write_svg(os.path.join(a.out, "preview.svg"), leds, a.board_d)

    rmax = max(math.hypot(l["x"], l["y"]) for l in leds) + 0.9
    joints = sum(len(s) + 1 for s in segments)
    print("N=%d линий, возможных LED = %d" % (a.n, a.n * (a.n - 1)))
    print("ширины рядов:", widths)
    print("установлено LED: %d, неиспользовано пар: %d" % (len(leds), unused))
    print("кусков-цепочек: %d, стыков-сетей (≈ via, по одному на стык): %d, "
          "то есть ≈ %.2f via на LED" % (len(segments), joints, joints / len(leds)))
    print("макс. радиус до края площадок: %.2f мм (плата Ø%.0f => R=%.1f)"
          % (rmax, a.board_d, a.board_d / 2))


if __name__ == "__main__":
    sys.exit(main())
