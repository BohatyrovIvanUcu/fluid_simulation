#!/usr/bin/env python3
"""
Prototype 1 enclosure: a closed "barrel" for the previous team's LED matrix p15x16 (Ø66.6 mm, 216 LEDs)
with the prototype electronics wired behind it: Nucleo-L432KC on wires, MPU-6050 module (GY-521) at the
centre of the matrix back, 603040 Li-Po wedged between them. Measured stack: 38-39 mm from the LED tips
to the highest point. No charging, no ports: the barrel is fully closed.

Outputs (print-ready orientation, mm):
    stl/body.stl           barrel, print FACE DOWN, black PETG
    stl/cover.stl          back cover with clamp sleeve + snap tabs, print OUTER FACE DOWN
    stl/insert_window.stl  window insert (ring + 0.6 mm disc): translucent OR clear PETG, disc down
    stl/insert_open.stl    spacer ring only (no window), black PETG
    stl/fit_test_front.stl / _back.stl / _cover.stl   optional fit tests (front 8 mm; back rim + cover snap)
    preview/*.png, preview/assembly_preview.stl

Run:   python3 build_enclosure_p15x16.py                    build + checks + previews
       python3 build_enclosure_p15x16.py --set STACK_H=39 --no-render

Frame: looking at the LEDs, x right, y up (crown/bail on top), z towards the viewer,
z = 0 = LED-side surface of the matrix PCB. Everything else is at z < 0.
"""
import math
import os
import re
import sys
import argparse

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OURS = os.path.normpath(os.path.join(HERE, "..", "..", "prototype2_pendant", "enclosure"))
sys.path.insert(0, OURS)
from build_enclosure import (Manifold, CrossSection, JoinType, circle, rect, ext, chamfer_ext,  # noqa: E402
                             revolve, wedge, to_trimesh, text_2d)
import build_enclosure as be  # noqa: E402

MATRIX_PCB = os.path.join(HERE, "..", "matrix_p15x16", "p15x16.kicad_pcb")
PETG = 1.27  # g/cm³

P = dict(
    R_BOARD=33.278,      # matrix outline radius (KiCad Edge.Cuts)
    PCB_T=1.6,
    LED_H=1.1,           # LED height (0805)
    STUB_H=1.5,          # solder / wire ends on the LED side at the header pads
    STACK_H=38.0,        # LED tips -> highest point of the stack behind the matrix (37-38: it sits 2-3 mm below the rim of a 40 mm test ring, photo 14)
    STACK_SLACK=1.0,     # stack top -> cover inside, so LED tips -> cover inside = 39 mm (agreed with the team)
    # prototype layout behind the matrix (measured on the prototype)
    NUCLEO_X=7.0,        # Nucleo sits off-centre across its width (end-view photos: ~7 mm), battery on the other side
    BAT=(6.2, 30.5, 42.0),  # 603040 + swelling/PCM allowance: thickness, tilted side, side along the Nucleo
    BAT_TILT=62.0,       # battery leans on the wires next to the Nucleo, this many degrees from the matrix plane
    BAT_GAP=0.5,         # battery -> Nucleo edge, battery top -> stack top
    # window / bezel (same choices as our pendant)
    LED_GAP=1.7, WIN_T=0.6, LIP_T=0.8, LIP_CHAMFER=0.4, INS_CLR=0.20,
    OPEN_MARGIN=0.4,     # bezel opening radius = outermost LED pad + this
    RING_IN_MARGIN=0.6,  # insert ring inner radius = outermost header pad + this (covers the matrix sitting off-centre)
    # walls & fits
    MATRIX_D_MEAS=(66.6, 66.8),   # matrix Ø measured with calipers (KiCad says 66.56)
    CLR=0.40,            # matrix -> bore radial (vs KiCad): bore Ø67.36 still clears a Ø66.8 matrix after FDM/PETG loss
    WALL=2.0, COVER_T=1.2, SNAP_CLR=0.15,
    SLEEVE_R_IN=32.4,    # cover sleeve inner radius (header pads end at r 31.72, wires go inwards)
    SLEEVE_GAP=0.15,     # sleeve end -> matrix back: the sleeve clamps the matrix rim against the insert
    TAB_W=8.0,           # snap tab width (4 tabs at 45/135/225/315°)
    TAB_H=10.0,          # snap tab length from the cover plate
    SLIT=1.2,            # slit between tabs and sleeve segments
    BEAD=0.35,           # snap bead height. 0.25 = softer, 0.45 = tighter
    BEAD_FROM_TOP=1.8,   # bead centre below the free end of the tab
    KEY_W=2.4, KEY_D=0.5, KEY_H=8.0, KEY_CLR=0.15,   # cover key rib at 12 o'clock (engraving stays upright)
    PRY_W=5.0, PRY_D=1.0,                           # pry notch in the back rim at 6 o'clock
    # outside
    CHAMFER_FRONT=0.6, CHAMFER_BACK=0.6,   # back: small, so the key slot leaves >= 0.9 mm of rim
    FLUTES=72, FLUTE_R=0.8, FLUTE_DEPTH=0.5, FLUTE_LEN=6.0,   # fluted bezel band on the front of the side
    Z_PIVOT=-17.6,       # estimated centre of mass: groove + chain hole sit here (checks print the estimate)
    GROOVE_DEPTH=0.8, GROOVE_ANGLE=100.0,           # decorative V-groove (flanks 40° from vertical)
    CROWN_HW=4.5,        # crown half width (x) and top radius
    CROWN_HOLE_D=3.5,    # chain hole Ø, along x (teardrop)
    CROWN_HOLE_UP=1.5,   # hole centre above the barrel surface
    CROWN_E0=7.5,        # crown half length along z at its base (45° flanks)
    CROWN_FILLET=1.5,
    ENGRAVE=("FLUID", "SIMULATION", "UCU · 2026"),
    ENGRAVE_CAP=(8.0, 4.2, 4.2),                    # cap height of each line
    ENGRAVE_GAP=2.6, ENGRAVE_D=0.4, ENGRAVE_TRACK=0.9,
)

# estimated electronics masses (g) and centre heights for the centre-of-mass estimate
MASSES = {"matrix + LEDs": (12.5, "matrix"), "MPU-6050 module": (2.5, "mpu"), "603040 battery": (17.0, "battery"),
          "Nucleo-L432KC": (7.0, "nucleo"), "wires": (4.0, None)}


# ----------------------------------------------------------------------------------------------
# KiCad
# ----------------------------------------------------------------------------------------------
def read_board(path):
    """Footprints in the pendant frame (centre of the board outline = origin, y up)."""
    s = open(path).read()
    c = re.search(r'\(gr_circle\s*\(center ([-\d.]+) ([-\d.]+)\)', s)
    cx, cy = float(c.group(1)), float(c.group(2))
    out = []
    for fp in re.split(r"\n\t\(footprint ", s)[1:]:
        ref = re.search(r'\(property "Reference" "([^"]+)"', fp).group(1)
        at = re.search(r"\n\t\t\(at ([-\d.]+) ([-\d.]+) ?([-\d.]*)\)", fp)
        x, y, r = float(at.group(1)), float(at.group(2)), float(at.group(3) or 0)
        t = math.radians(r)

        def g(a, b):
            return (x + a * math.cos(t) + b * math.sin(t) - cx, -(y - a * math.sin(t) + b * math.cos(t) - cy))
        pads = [(g(float(px), float(py)), max(float(sx), float(sy))) for px, py, sx, sy in
                re.findall(r'\(pad "[^"]*" \w+ \w+\s*\(at ([-\d.]+) ([-\d.]+)[^)]*\)\s*\(size ([-\d.]+) ([-\d.]+)\)', fp)]
        out.append(dict(ref=ref, at=g(0, 0), pads=pads))
    return out


def board_data():
    mat = read_board(MATRIX_PCB)
    led_r = max(math.hypot(px + dx, py + dy) for f in mat if f["ref"].startswith("D")
                for (px, py), sz in f["pads"] for dx in (-sz / 2, sz / 2) for dy in (-sz / 2, sz / 2))
    hdr_r = max(math.hypot(*p) + sz / 2 for f in mat if f["ref"].startswith("J") for p, sz in f["pads"])
    return mat, led_r, hdr_r


# ----------------------------------------------------------------------------------------------
# helpers
# ----------------------------------------------------------------------------------------------
def poly(pts):
    """Polygon, orientation-independent."""
    a = sum(x0 * y1 - x1 * y0 for (x0, y0), (x1, y1) in zip(pts, pts[1:] + pts[:1]))
    return CrossSection([pts if a > 0 else pts[::-1]])


def teardrop(r, length, axis, up):
    """Horizontal hole of radius r along `axis` ('x' or 'y'), centred on the origin, with a 45° point
    towards z*up (= the print-up direction), so it prints without supports."""
    k = r / math.sqrt(2)
    cs = circle(r) + poly([(-k, up * k), (0.0, up * r * math.sqrt(2)), (k, up * k)])
    m = cs.extrude(length).translate((0, 0, -length / 2))
    M = [[0, 0, 1, 0], [1, 0, 0, 0], [0, 1, 0, 0]] if axis == "x" else [[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0]]
    return m.transform(M)


def ring_wedges(angles, w_deg, r=60.0):
    out = CrossSection()
    for a in angles:
        out += wedge(a, w_deg, r)
    return out


def vol(m):
    return 0.0 if m is None or m.is_empty() else m.volume()


# ----------------------------------------------------------------------------------------------
# geometry
# ----------------------------------------------------------------------------------------------
def derived(p, bd):
    mat, led_r, hdr_r = bd
    d = dict(p)
    d["R_OPEN"] = led_r + p["OPEN_MARGIN"]
    d["R_RING_IN"] = hdr_r + p["RING_IN_MARGIN"]
    d["Z_WIN_IN"] = p["LED_H"] + p["LED_GAP"]
    d["Z_LIP_IN"] = d["Z_WIN_IN"] + p["WIN_T"]
    d["Z_FRONT"] = d["Z_LIP_IN"] + p["LIP_T"]
    d["Z_MAT_BOT"] = -p["PCB_T"]
    d["Z_STACK_TOP"] = p["LED_H"] - p["STACK_H"]
    d["Z_COVER_IN"] = d["Z_STACK_TOP"] - p["STACK_SLACK"]
    d["Z_BACK"] = d["Z_COVER_IN"] - p["COVER_T"]
    d["R_BORE"] = p["R_BOARD"] + p["CLR"]
    d["R_OUT"] = d["R_BORE"] + p["WALL"]
    d["R_COVER"] = d["R_BORE"] - p["SNAP_CLR"]
    d["Z_SNAP"] = d["Z_COVER_IN"] + p["TAB_H"] - p["BEAD_FROM_TOP"]
    d["Z_SLEEVE_TOP"] = d["Z_MAT_BOT"] - p["SLEEVE_GAP"]
    d["THICKNESS"] = d["Z_FRONT"] - d["Z_BACK"]
    d["CROWN_Y"] = d["R_OUT"] + p["CROWN_HOLE_UP"]
    d["CROWN_TOP"] = d["CROWN_Y"] + p["CROWN_HW"]
    r_mid = 0.5 * (d["R_COVER"] + p["SLEEVE_R_IN"])
    d["TAB_DEG"] = math.degrees(p["TAB_W"] / r_mid)
    d["SLIT_DEG"] = math.degrees(p["SLIT"] / r_mid)
    d["POST_DEG"] = 90.0 - d["TAB_DEG"] - 2 * d["SLIT_DEG"]
    d["R_GROOVE"] = d["R_OUT"] - p["GROOVE_DEPTH"]
    return d


def crown(d):
    """Pocket-watch style crown at 12 o'clock around the centre of mass: rounded lug (front view) with
    45° flanks (side view), so it prints face down without supports."""
    hw, yc, zc, e0 = d["CROWN_HW"], d["CROWN_Y"], d["Z_PIVOT"], d["CROWN_E0"]
    ro, f = d["R_OUT"], d["CROWN_FILLET"]
    lug = rect(-hw, ro - 1.0, hw, yc) + circle(hw).translate((0, yc))
    fillets = (lug + circle(ro)).offset(f, JoinType.Round).offset(-f, JoinType.Round) - circle(ro)
    m = ext(lug + fillets, zc - e0 - 3, zc + e0 + 3)
    y0, y1 = d["R_OUT"] - 3.0, d["CROWN_TOP"] + 0.5
    side = poly([(y0, zc - e0 - 3), (y1, zc - e0 + (y1 - d["R_OUT"])),
                 (y1, zc + e0 - (y1 - d["R_OUT"])), (y0, zc + e0 + 3)])
    prism = side.extrude(40).translate((0, 0, -20)).transform([[0, 0, 1, 0], [1, 0, 0, 0], [0, 1, 0, 0]])
    return m ^ prism


def flutes(d):
    return be.flutes(d["R_OUT"], d["Z_FRONT"], d["FLUTES"], d["FLUTE_R"], d["FLUTE_DEPTH"], d["FLUTE_LEN"])


def build_shell(d):
    zb, zf, ro, rb = d["Z_BACK"], d["Z_FRONT"], d["R_OUT"], d["R_BORE"]
    shell = chamfer_ext(circle(ro), zb, zf, d["CHAMFER_BACK"], d["CHAMFER_FRONT"])
    shell -= flutes(d)
    shell += crown(d)
    # decorative V-groove around the centre of mass; it stops just past the crown fillets (cutting through the
    # fillet where it fades into the barrel leaves pinched, non-manifold edges in the STL)
    zp, g, hw = d["Z_PIVOT"], d["GROOVE_DEPTH"], d["CROWN_HW"] + d["CROWN_FILLET"] + 0.3
    t = math.tan(math.radians(d["GROOVE_ANGLE"] / 2))
    groove = revolve([(ro - g, zp), (ro + 2, zp - (g + 2) * t), (ro + 2, zp + (g + 2) * t)])
    shell -= groove - ext(rect(-hw, 0, hw, ro + 20), zp - 5, zp + 5)
    # bore: insert, then the matrix + stack drop in from the back; the insert stops against the bezel
    shell -= ext(circle(rb), zb - 1, d["Z_LIP_IN"])
    r0, c = d["R_OPEN"], d["LIP_CHAMFER"]
    shell -= ext(circle(r0), d["Z_LIP_IN"] - 1, zf + 1)
    shell -= revolve([(0.0, zf - c), (r0, zf - c), (r0 + c + 1, zf + 1), (0.0, zf + 1)])
    # snap groove (45° flanks) + entry chamfer on the back rim
    zc, gb = d["Z_SNAP"], d["BEAD"] + 0.05
    shell -= revolve([(rb - 0.3, zc - (gb + 0.3)), (rb + gb, zc), (rb - 0.3, zc + (gb + 0.3))])
    shell -= revolve([(0.0, zb - 1), (rb + 0.4, zb - 1), (rb + 0.4, zb), (rb, zb + 0.4), (0.0, zb + 0.4)])
    # key slot at 12 o'clock (cover goes in one way only), pry notch at 6 o'clock
    kw = d["KEY_W"] / 2 + d["KEY_CLR"]
    shell -= ext(rect(-kw, rb - 0.5, kw, d["R_COVER"] + d["KEY_D"] + d["KEY_CLR"]), zb - 1,
                 d["Z_COVER_IN"] + d["KEY_H"] + 0.3)
    shell -= ext(rect(-d["PRY_W"] / 2, -(ro + 2), d["PRY_W"] / 2, -(rb - 1.0)), zb - 1, zb + d["PRY_D"])
    # chain hole through the crown (teardrop points to the back = up in print)
    shell -= teardrop(d["CROWN_HOLE_D"] / 2, 4 * d["CROWN_HW"], "x", -1).translate((0, d["CROWN_Y"], d["Z_PIVOT"]))
    return shell


def build_inserts(d):
    outer = circle(d["R_BORE"] - d["INS_CLR"])
    ring2d = outer - circle(d["R_RING_IN"])
    open_ring = ext(ring2d, 0.0, d["Z_LIP_IN"])
    window = ext(ring2d, 0.0, d["Z_WIN_IN"]) + ext(outer, d["Z_WIN_IN"] - 0.01, d["Z_LIP_IN"])
    return open_ring, window


def build_cover(d, engrave=True):
    zb, zi, rc = d["Z_BACK"], d["Z_COVER_IN"], d["R_COVER"]
    cover = chamfer_ext(circle(rc), zb, zi, 0.4, 0.0)
    ann = circle(rc) - circle(d["SLEEVE_R_IN"])
    tabs = (45, 135, 225, 315)
    # sleeve: 4 long segments clamp the matrix rim (outside the header pads) against the insert
    cover += ext(ann ^ ring_wedges((0, 90, 180, 270), d["POST_DEG"]), zi - 0.01, d["Z_SLEEVE_TOP"])
    # 4 short snap tabs between them, free at the top so they flex
    cover += ext(ann ^ ring_wedges(tabs, d["TAB_DEG"]), zi - 0.01, zi + d["TAB_H"])
    zc, b = d["Z_SNAP"], d["BEAD"]
    bead = revolve([(rc - 0.3, zc - (b + 0.3)), (rc + b, zc), (rc - 0.3, zc + (b + 0.3))])
    cover += bead ^ ext(ring_wedges(tabs, d["TAB_DEG"] - 3), zc - 2, zc + 2)
    # key rib at 12 o'clock
    cover += ext(rect(-d["KEY_W"] / 2, rc - 0.6, d["KEY_W"] / 2, rc + d["KEY_D"]), zb, zi + d["KEY_H"])
    if engrave and d["ENGRAVE"]:
        txt = text_2d(d["ENGRAVE"], d["ENGRAVE_CAP"], d["ENGRAVE_GAP"], True, d["ENGRAVE_TRACK"])  # reads right from behind
        cover -= ext(txt, zb - 1, zb + d["ENGRAVE_D"])
    return cover


def battery_section(d, tilt, anchor, at_lower=False):
    """End view of the tilted battery, looking along the Nucleo: corners [A, B, C, D] in (x, h), h = height above
    the matrix back. A-B is the lower face lying on the wires, B its upper end next to the Nucleo, C-D the top face.
    `anchor` is B (or A when at_lower)."""
    t, w = d["BAT"][0], d["BAT"][1]
    c, s = math.cos(math.radians(tilt)), math.sin(math.radians(tilt))
    if at_lower:
        A = anchor
        B = (A[0] + w * c, A[1] + w * s)
    else:
        B = anchor
        A = (B[0] - w * c, B[1] - w * s)
    n = (-s * t, c * t)
    return [A, B, (B[0] + n[0], B[1] + n[1]), (A[0] + n[0], A[1] + n[1])]


def battery_planned(d):
    """Battery leaning against the Nucleo's long side, top just below the Nucleo top."""
    h_top = d["Z_MAT_BOT"] - d["Z_STACK_TOP"]
    tilt = d["BAT_TILT"]
    xb = d["NUCLEO_X"] - 9.25 - d["BAT_GAP"]
    hb = h_top - d["BAT_GAP"] - d["BAT"][0] * math.cos(math.radians(tilt))
    return battery_section(d, tilt, (xb, hb))


def battery_solid(d, sec):
    pts = [(x, d["Z_MAT_BOT"] - h) for x, h in sec]
    L = d["BAT"][2]
    return poly(pts).extrude(L).translate((0, 0, -L / 2)).transform([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0]])


def build_stack(d, bd):
    """Stand-ins: matrix, LEDs, header joints, MPU module, battery (wedged diagonally), Nucleo."""
    mat, led_r, hdr_r = bd
    S = {"matrix": ext(circle(d["R_BOARD"]), d["Z_MAT_BOT"], 0.0)}
    leds = stubs = joints = None
    for f in mat:
        if f["ref"].startswith("D"):
            xs = [p[0] for p, s in f["pads"]]
            ys = [p[1] for p, s in f["pads"]]
            m = ext(rect(min(xs) - 0.7, min(ys) - 0.7, max(xs) + 0.7, max(ys) + 0.7) ^ circle(d["R_OPEN"] - 0.05),
                    0.0, d["LED_H"])
            leds = m if leds is None else leds + m
        elif f["ref"].startswith("J"):
            x, y = f["at"]
            m = ext(circle(1.0).translate((x, y)), 0.0, d["STUB_H"])
            stubs = m if stubs is None else stubs + m
            j = ext(circle(1.0).translate((x, y)), d["Z_MAT_BOT"] - 4.0, d["Z_MAT_BOT"])
            joints = j if joints is None else joints + j
    S["leds"], S["led_side_stubs"], S["wire_joints"] = leds, stubs, joints
    z = d["Z_MAT_BOT"]
    S["mpu"] = ext(rect(-10.6, -8.2, 10.6, 8.2), z - 4.0, z)
    S["battery"] = battery_solid(d, battery_planned(d))
    # Nucleo-L432KC (50.3 x 18.5) along y: header plastic + PCB on top, pin tails + wire joints along both long edges
    nx, zt = d["NUCLEO_X"], d["Z_STACK_TOP"]
    S["nucleo"] = ext(rect(nx - 9.25, -25.15, nx + 9.25, 25.15), zt, zt + 4.6) + \
        ext(rect(nx - 9.25, -19.5, nx - 6.7, 19.5) + rect(nx + 6.7, -19.5, nx + 9.25, 19.5), zt + 4.5, zt + 8.0)
    return S


# ----------------------------------------------------------------------------------------------
# checks
# ----------------------------------------------------------------------------------------------
def flip(m, z_front):
    return m.rotate((180, 0, 0)).translate((0, 0, z_front))


def overhang(m, cham):
    tm = to_trimesh(m)
    zmin = tm.bounds[0][2]
    cz, nz = tm.triangles_center[:, 2] - zmin, tm.face_normals[:, 2]
    down = (nz < -0.72) & (cz > 0.05)
    return tm.area_faces[down & (cz > cham + 0.02)].sum(), tm.area_faces[down & (cz <= cham + 0.02)].sum()


def run_checks(d, shell, cover, ins_open, ins_win, S, params, bd):
    ok = True

    def check(name, v, tol=1e-3, unit="mm³"):
        nonlocal ok
        good = v <= tol
        ok &= good
        print(f"  [{'OK ' if good else 'BAD'}] {name:62s} {v:8.3f} {unit}")

    print("Interference (should all be 0):")
    for k, m in S.items():
        for n, part in [("body", shell), ("cover", cover), ("window insert", ins_win), ("open insert", ins_open)]:
            check(f"{n} ∩ {k}", vol(part ^ m))
    d0 = derived(dict(params, BEAD=0.0), bd)
    check("body ∩ cover (without snap bead)", vol(build_shell(d0) ^ build_cover(d0, engrave=False)))
    check("body ∩ cover (assembled)", vol(shell ^ cover))
    for n, ins in [("window insert", ins_win), ("open insert", ins_open)]:
        check(f"body ∩ {n}", vol(shell ^ ins))
        check(f"cover ∩ {n}", vol(cover ^ ins))
    print("Assembly paths:")
    check("matrix insertion sweep ∩ body", vol(shell ^ ext(circle(d["R_BOARD"]), d["Z_BACK"] - 5, 0.0)))
    check("insert insertion sweep ∩ body",
          vol(shell ^ ext(circle(d["R_BORE"] - d["INS_CLR"]), d["Z_BACK"] - 5, d["Z_LIP_IN"])))
    inner = ext(circle(d["SLEEVE_R_IN"]), d["Z_COVER_IN"], d["Z_MAT_BOT"])
    for k in ("mpu", "battery", "nucleo", "wire_joints"):
        check(f"{k} outside the free space inside the sleeve", vol(S[k] - inner))
    mat, led_r, hdr_r = bd
    print("Battery (leaning on the wires next to the Nucleo, see preview/battery_fit.png):")
    bt, bw, bl = d["BAT"]
    sec = battery_planned(d)
    r_max = max(math.hypot(x, y) for x, _ in sec for y in (-bl / 2, bl / 2))
    gap_n = d["NUCLEO_X"] - 9.25 - max(x for x, _ in sec)
    h_lo = min(h for _, h in sec)
    print(f"  {bt:.1f} x {bw:.1f} x {bl:.1f} at {d['BAT_TILT']:.0f}°: lower edge {h_lo:.1f} mm above the matrix, "
          f"{d['R_BOARD'] - abs(min(x for x, _ in sec)):.1f} mm in from the board edge")
    check("battery vs Nucleo (needs a gap)", max(0.0, 0.3 - gap_n), unit="mm")
    check("battery corners vs cover sleeve (want >= 1 mm room)", max(0.0, 1.0 - (d["SLEEVE_R_IN"] - r_max)), unit="mm")
    print(f"  room: {d['SLEEVE_R_IN'] - r_max:.1f} mm to the sleeve, {gap_n:.1f} mm to the Nucleo")
    check("battery ∩ nucleo", vol(S["battery"] ^ S["nucleo"]))
    check("battery ∩ mpu", vol(S["battery"] ^ S["mpu"]))
    check("LED pads outside the bezel opening", max(0.0, led_r - d["R_OPEN"]), unit="mm")
    check("header pads under the insert ring / sleeve", max(0.0, hdr_r - min(d["R_RING_IN"], d["SLEEVE_R_IN"])), unit="mm")
    # real matrix (calipers) vs the bore: it must slide in even when the printed bore comes out ~0.4 mm small
    # (FDM hole undersize + PETG shrink), and when it sits fully off-centre the pads must stay clear of the
    # insert ring / sleeve while both still rest on the PCB rim
    dmin, dmax = d["MATRIX_D_MEAS"]
    room = 2 * d["R_BORE"] - 0.4 - dmax
    check(f"bore Ø{2*d['R_BORE']:.2f} - 0.4 FDM loss vs measured matrix Ø{dmax} (want >= 0.1)", max(0.0, 0.1 - room), unit="mm")
    play = d["R_BORE"] - dmin / 2
    for name, r_in, extra in [("insert ring", d["R_RING_IN"], d["INS_CLR"]), ("sleeve", d["SLEEVE_R_IN"], d["SNAP_CLR"])]:
        sh = play + extra
        check(f"matrix off-centre {sh:.2f}: header pads clear of the {name}", max(0.0, hdr_r + sh - r_in), unit="mm")
        check(f"matrix off-centre {sh:.2f}: {name} still rests on the rim (want >= 0.3)",
              max(0.0, 0.3 - (dmin / 2 - sh - r_in)), unit="mm")
    check(f"matrix off-centre {play:.2f}: LED pads inside the bezel opening", max(0.0, led_r + play - d["R_OPEN"]), unit="mm")
    print(f"  matrix Ø{dmin}-{dmax}: {room:.2f} mm spare on Ø after FDM loss, up to {play:.2f} mm radial play")

    print("Geometry:")
    print(f"  outermost LED pad r {led_r:.2f} -> bezel opening Ø{2*d['R_OPEN']:.1f}; header pads to r {hdr_r:.2f}")
    print(f"  insert ring r {d['R_RING_IN']:.2f}..{d['R_BORE']-d['INS_CLR']:.2f}, "
          f"sleeve r {d['SLEEVE_R_IN']:.2f}..{d['R_COVER']:.2f} (both on the pad-free PCB rim)")
    print(f"  barrel Ø{2*d['R_OUT']:.1f} x {d['THICKNESS']:.2f} mm (front {d['Z_FRONT']:.2f} / back {d['Z_BACK']:.2f}); "
          f"inside: Ø{2*d['SLEEVE_R_IN']:.1f} x {d['Z_MAT_BOT']-d['Z_COVER_IN']:.1f} mm behind the matrix")
    print(f"  crown top {d['CROWN_TOP']:.1f} -> overall {2*d['R_OUT']:.1f} x {d['R_OUT']+d['CROWN_TOP']:.1f} mm")
    total_m, total_mz = 0.0, 0.0
    for n, m in [("body", shell), ("cover", cover), ("window insert", ins_win), ("open insert", ins_open)]:
        tm = to_trimesh(m)
        grams = tm.volume / 1000 * PETG
        print(f"  {n}: watertight={tm.is_watertight} volume={tm.volume/1000:.2f} cm³ ≈ {grams:.1f} g PETG")
        if n in ("body", "cover", "window insert"):
            total_m += grams
            total_mz += grams * tm.center_mass[2]
    total_mx = 0.0
    for n, (mass, key) in MASSES.items():
        c = to_trimesh(S[key]).center_mass if key else (0.0, 0.0, 0.5 * (d["Z_MAT_BOT"] + d["Z_STACK_TOP"]))
        total_m += mass
        total_mz += mass * c[2]
        total_mx += mass * c[0]
    cg = total_mz / total_m
    zp = d["Z_PIVOT"]
    print(f"  estimated mass {total_m:.0f} g, centre of mass z ≈ {cg:.1f} (chain hole at {zp:.1f}), "
          f"{abs(total_mx / total_m):.1f} mm off-axis towards the {'battery' if total_mx < 0 else 'Nucleo'}")

    print("Printability (print orientation, no supports):")
    zf = d["Z_FRONT"]
    for n, m, cham in [("body (face down)", flip(shell, zf), max(d["CHAMFER_FRONT"], d["LIP_CHAMFER"])),
                       ("cover (outer face down)", cover, max(0.4, d["ENGRAVE_D"])),
                       ("window insert (disc down)", flip(ins_win, d["Z_LIP_IN"]), 0.0),
                       ("open insert", flip(ins_open, d["Z_LIP_IN"]), 0.0)]:
        real, first = overhang(m, cham)
        check(f"{n}: real overhang area", real, tol=0.5, unit="mm²")
        if first > 0.5:
            print(f"        ({first:.0f} mm² of short bridges in the first {cham:.1f} mm: chamfer / engraving roofs)")
    print("RESULT:", "ALL CHECKS PASSED" if ok else "PROBLEMS FOUND")
    return ok


# ----------------------------------------------------------------------------------------------
# previews
# ----------------------------------------------------------------------------------------------
def render(d, shell, cover, ins_win, ins_open, S, outdir):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import verify_enclosure as ve
    zp = d["Z_PIVOT"]
    K, B, W, C, Gr, L, U = "#2b2b2b", "#1f2a38", "#eef0f2", "#bcd6e6", "#2e7d32", "#8fb3ff", "#9e9e9e"
    half = ext(rect(0, -80, 80, 80), -80, 80)
    elec = [(S["matrix"], Gr), (S["leds"], L), (S["mpu"], "#7b1fa2"), (S["battery"], "#c62828"),
            (S["nucleo"], "#f5f5f5"), (S["wire_joints"], "#ff9800")]
    zb = d["Z_BACK"]
    paint = ext(text_2d(d["ENGRAVE"], d["ENGRAVE_CAP"], d["ENGRAVE_GAP"], True, d["ENGRAVE_TRACK"]), zb + d["ENGRAVE_D"] - 0.05,
                zb + d["ENGRAVE_D"]) if d["ENGRAVE"] else Manifold()
    kw = dict(span=96.0, center=(0, 3.0, zp))
    views = [
        ("Front: translucent window", [(shell, K), (ins_win, W)], (0, 0, -1), (0, 1, 0)),
        ("Front: open ring (LEDs visible)", [(shell, K), (ins_open, K), (S["matrix"], Gr), (S["leds"], L),
                                             (S["led_side_stubs"], U)], (0, 0, -1), (0, 1, 0)),
        ("3/4: fluted bezel, groove, crown", [(shell, K), (ins_win, C), (cover, B)], (-0.75, -0.45, -0.55), (0, 1, 0)),
        ("Back: engraved cover (letters lightened for the preview)", [(shell, K), (cover, B), (paint, "#cfd8dc")],
         (0, 0, 1), (0, 1, 0)),
        ("Side", [(shell, K), (cover, B), (ins_win, C)], (-1, 0, 0), (0, 1, 0)),
        ("Cutaway: insert, matrix, MPU, battery, Nucleo, sleeve",
         [(shell - half, K), (ins_win - half, C), (cover - half, "#4a6fa5")] + [(m - half, c) for m, c in elec],
         (-1, -0.3, -0.25), (0, 1, 0)),
    ]
    fig, axes = plt.subplots(2, 3, figsize=(15, 10))
    for ax, (title, objs, view, up) in zip(axes.flat, views):
        ax.imshow(ve.raycast(objs, view, up, res=460, **kw))
        ax.set_title(title, fontsize=10)
        ax.axis("off")
    plt.tight_layout()
    fig.savefig(os.path.join(outdir, "enclosure_3d.png"), dpi=100)
    plt.close(fig)

    meshes = {"body": (shell, "#9e9e9e"), "insert": (ins_win, "#bcd6e6"), "cover": (cover, "#4a6fa5"),
              "matrix": (S["matrix"], Gr), "leds": (S["leds"], L), "mpu": (S["mpu"], "#7b1fa2"),
              "battery": (S["battery"], "#c62828"), "nucleo": (S["nucleo"], "#bdbdbd"),
              "wire joints": (S["wire_joints"], "#ff9800")}
    fig, axes = plt.subplots(1, 2, figsize=(15, 7.5))
    for ax, (normal, title, hor) in zip(axes, [((1, 0, 0), "Section x = 0 (crown on the right)", 1),
                                               ((np.cos(np.pi / 4), np.sin(np.pi / 4), 0),
                                                "Section at 45° (through a snap tab)", None)]):
        for name, (m, col) in meshes.items():
            sec = to_trimesh(m).section(plane_origin=(0, 0, 0), plane_normal=normal)
            if sec is None:
                continue
            for e in sec.entities:
                pts = sec.vertices[e.points]
                h = pts[:, 1] if hor else (pts[:, 1] - pts[:, 0]) / math.sqrt(2)
                ax.fill(h, pts[:, 2], color=col, alpha=0.6 if name == "body" else 0.85, lw=0.3, ec="k")
        ax.set_aspect("equal")
        ax.grid(alpha=0.3)
        ax.set_title(title)
        ax.set_ylabel("z [mm]")
    axes[0].legend(handles=[plt.Rectangle((0, 0), 1, 1, color=c) for _, c in meshes.values()], labels=list(meshes),
                   loc="lower left", fontsize=7, ncol=3)
    plt.tight_layout()
    fig.savefig(os.path.join(outdir, "sections.png"), dpi=100)
    plt.close(fig)
    plot_battery_fit(d, plt, os.path.join(outdir, "battery_fit.png"))
    print("previews -> preview/enclosure_3d.png, sections.png, battery_fit.png")


def plot_battery_fit(d, plt, path):
    """End view + top view: the first battery sketch vs. the planned position."""
    from matplotlib.patches import Polygon, Rectangle, Circle
    bt, bw, bl = d["BAT"]
    rs, rb = d["SLEEVE_R_IN"], d["R_BOARD"]
    h_cov = d["Z_MAT_BOT"] - d["Z_COVER_IN"]
    h_top = d["Z_MAT_BOT"] - d["Z_STACK_TOP"]
    nx = d["NUCLEO_X"]
    sketch = battery_section(d, 35.0, (-31.0, 11.0), at_lower=True)   # as in the first layout sketch
    plan = battery_planned(d)
    xe = math.sqrt(rs ** 2 - (bl / 2) ** 2)
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(15, 7.2))
    # end view
    a1.add_patch(Rectangle((-rb, -d["PCB_T"]), 2 * rb, d["PCB_T"], color="#2e7d32"))
    a1.add_patch(Rectangle((-10.6, 0), 21.2, 4.0, color="#7b1fa2", alpha=0.8))
    a1.add_patch(Rectangle((nx - 9.25, h_top - 4.6), 18.5, 4.6, color="#9e9e9e"))
    for x0 in (nx - 9.25, nx + 6.7):
        a1.add_patch(Rectangle((x0, h_top - 8.0), 2.55, 3.5, color="#bdbdbd"))
    a1.add_patch(Polygon(sketch, closed=True, fc="#e53935", alpha=0.35, ec="#b71c1c", lw=1.5, ls="--"))
    a1.add_patch(Polygon(plan, closed=True, fc="#43a047", alpha=0.6, ec="#1b5e20", lw=1.5))
    for x in (-rs, rs):
        a1.plot([x, x], [0, h_cov], color="k", lw=2)
    for x in (-xe, xe):
        a1.plot([x, x], [0, h_cov], color="#b71c1c", lw=1.2, ls=":")
    a1.plot([-rs, rs], [h_cov, h_cov], color="k", lw=2)
    a1.text(-rs + 0.5, h_cov - 1.5, "кришка", fontsize=9)
    a1.text(xe - 10.5, 20.0, f"стінка там, де торці\nакума (±{bl/2:.0f} мм вглиб)", color="#b71c1c", fontsize=8)
    a1.text(nx - 8, h_top - 3, "Nucleo", fontsize=9)
    a1.text(-6, 1.0, "MPU", color="w", fontsize=8)
    a1.text(sketch[0][0] - 1, sketch[0][1] - 3.5, "як на першому ескізі (~35°)", color="#b71c1c", fontsize=9)
    a1.text(plan[0][0] + 6, plan[0][1] + 4, f"так влазить ({d['BAT_TILT']:.0f}°),\nдроти під ним", color="#1b5e20", fontsize=9)
    a1.set_xlim(-40, 40)
    a1.set_ylim(-4, h_cov + 3)
    a1.set_aspect("equal")
    a1.grid(alpha=0.3)
    a1.set_title("Вид з торця Nucleo, висота над матрицею, мм")
    # top view
    for r, c, ls in ((d["R_OUT"], "k", "-"), (rb, "#2e7d32", "--"), (rs, "#555", "-")):
        a2.add_patch(Circle((0, 0), r, fill=False, ec=c, ls=ls, lw=1.5))
    a2.add_patch(Rectangle((nx - 9.25, -25.15), 18.5, 50.3, color="#9e9e9e", alpha=0.8))
    a2.add_patch(Rectangle((-10.6, -8.2), 21.2, 16.4, color="#7b1fa2", alpha=0.5))
    for sec, fc, ec, ls in ((sketch, "#e53935", "#b71c1c", "--"), (plan, "#43a047", "#1b5e20", "-")):
        x0, x1 = min(x for x, _ in sec), max(x for x, _ in sec)
        a2.add_patch(Rectangle((x0, -bl / 2), x1 - x0, bl, fc=fc, alpha=0.35, ec=ec, ls=ls, lw=1.5))
    a2.text(nx - 5, 27, "Nucleo", fontsize=9)
    a2.text(-rs + 1, -rs - 4, f"всередині Ø{2*rs:.1f} (рукав кришки)", fontsize=9, color="#555")
    a2.set_xlim(-42, 42)
    a2.set_ylim(-42, 42)
    a2.set_aspect("equal")
    a2.grid(alpha=0.3)
    a2.set_title(f"Вид згори: 603040 з запасом ({bt}×{bw}×{bl}), червоний вилазить за стінку")
    plt.tight_layout()
    fig.savefig(path, dpi=100)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--set", action="append", metavar="KEY=VALUE")
    ap.add_argument("--no-render", action="store_true")
    args = ap.parse_args()
    params = dict(P)
    for it in args.set or []:
        k, v = it.split("=", 1)
        if k not in params:
            raise SystemExit(f"unknown parameter {k}")
        params[k] = eval(v) if isinstance(params[k], tuple) else float(v)
    bd = board_data()
    d = derived(params, bd)
    shell, cover = build_shell(d), build_cover(d)
    ins_open, ins_win = build_inserts(d)
    S = build_stack(d, bd)
    stl, prev = os.path.join(HERE, "stl"), os.path.join(HERE, "preview")
    os.makedirs(stl, exist_ok=True)
    os.makedirs(prev, exist_ok=True)
    zf = d["Z_FRONT"]
    test = shell ^ ext(circle(60), zf - 8.0, zf + 1)
    # cut above the snap groove + tab tips, but below the crown (cutting where the crown fades into the barrel
    # leaves pinched edges)
    zcut = max(d["Z_COVER_IN"] + d["TAB_H"] + 0.8,
               min(d["Z_COVER_IN"] + d["TAB_H"] + 3.0, d["Z_PIVOT"] - d["CROWN_E0"] - 1.0))
    test_back = shell ^ ext(circle(60), d["Z_BACK"] - 1, zcut)
    test_cover = cover ^ ext(circle(60), d["Z_BACK"] - 1, d["Z_COVER_IN"] + d["TAB_H"] + 0.5)
    files = {
        "stl/body.stl": flip(shell, zf),
        "stl/cover.stl": cover.translate((0, 0, -d["Z_BACK"])),
        "stl/insert_window.stl": flip(ins_win, d["Z_LIP_IN"]),
        "stl/insert_open.stl": flip(ins_open, d["Z_LIP_IN"]),
        "stl/fit_test_front.stl": flip(test, zf),
        "stl/fit_test_back.stl": flip(test_back, zcut),
        "stl/fit_test_cover.stl": test_cover.translate((0, 0, -d["Z_BACK"])),
        "preview/assembly_preview.stl": shell + ins_win + cover + S["matrix"] + S["mpu"] + S["battery"] + S["nucleo"],
    }
    for name, m in files.items():
        tm = be.export_stl(m, os.path.join(HERE, name))
        bb = tm.bounds
        print(f"{name:38s} {bb[1][0]-bb[0][0]:6.2f} x {bb[1][1]-bb[0][1]:6.2f} x {bb[1][2]-bb[0][2]:6.2f} mm  "
              f"vol {tm.volume/1000:6.2f} cm³  watertight={tm.is_watertight}")
    ok = run_checks(d, shell, cover, ins_open, ins_win, S, params, bd)
    if not args.no_render:
        render(d, shell, cover, ins_win, ins_open, S, prev)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
