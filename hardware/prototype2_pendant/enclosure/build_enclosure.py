#!/usr/bin/env python3
"""
Parametric FDM enclosure for the fluid-simulation pendant (PCB rev v2, Ø42 mm + USB-C tab).

Outputs (print-ready orientation, mm):
    stl/pendant_body.stl         front shell with a black bezel round the LED opening — print FACE DOWN, black PETG
    stl/pendant_cover.stl        back cover (snap-in, holds the battery) — print OUTER FACE DOWN, black PETG
    stl/insert_window.stl        window insert: spacer ring + 0.6 mm disc — translucent OR clear PETG, disc down
    stl/insert_open.stl          spacer ring only (no window, LEDs visible) — black PETG
    stl/fit_test_ring.stl        short slice of the body (rim + snap groove + USB slot) to test the fit first
    preview/assembly_preview.stl body + window insert + cover + dummy PCB/battery (viewing only, do not print)

The window is a separate insert: it goes into the body from the back, the PCB goes in behind it and
clamps it against the bezel. One body takes any of the inserts, so the look can be swapped in a minute.

Requires: pip install manifold3d numpy trimesh
Run:      python3 build_enclosure.py                      (writes into ./stl, battery 402030)
          python3 build_enclosure.py --set BAT_T=5.0      (502030 battery -> 1 mm thicker pendant)

Coordinate frame (assembled, looking at the LED face):
    x → right, y → up (bail on top, USB-C at the bottom), z → towards the viewer.
    z = 0 is the TOP copper surface of the PCB (LED side). Battery and all other parts are at z < 0.
"""
import math
import os
import argparse

import numpy as np
import trimesh
from manifold3d import Manifold, CrossSection, JoinType, FillRule

SEG = 256  # circle resolution

# ----------------------------------------------------------------------------------------------
# PARAMETERS — everything is in mm. Values marked [PCB] come from pendant.kicad_pcb, do not change.
# ----------------------------------------------------------------------------------------------
P = dict(
    # PCB [PCB]
    R_BOARD=21.0,        # board circle radius
    TAB_HW=5.70,         # half width of the USB tab
    TAB_Y=-23.0,         # tab edge (pendant frame)
    TAB_R=0.80,          # tab corner radius
    PCB_T=1.6,
    # USB-C receptacle HRO TYPE-C-31-M-12, mounted on the BOTTOM side [PCB]
    USB_HW=4.47,         # half width of metal shell
    USB_Y_IN=-17.05,     # inner end of the body
    USB_Y_FACE=-24.35,   # front face of the receptacle (protrudes 1.35 mm past the board edge!)
    USB_H=3.30,          # body height below the PCB (datasheet ~3.26)
    USB_LEG_POCKET=(-6.6, -23.4, 6.6, -15.8),  # top-side pocket for THT shell legs / pegs (x0,y0,x1,y1); legs need
                                               # ±5.3, cut through the whole tab width so no 0.5 mm slivers remain
    USB_LEG_H=1.3,       # how far the legs + solder may stick out on the LED side
    # LEDs (top side)
    LED_H=0.8,           # 0603 LED height
    LED_MAX_R=17.5,      # outermost LED body radius [PCB: courtyard 17.2]
    # stack-up / design choices
    LED_GAP=1.7,         # air gap LED top -> window (bigger = softer, blurrier "liquid")
    WIN_T=0.6,           # window disc: 3 layers @0.2. Thin on purpose: charlieplex lights 1 LED at a time (~1% duty)
    LIP_T=0.8,           # black bezel in front of the window insert (4 layers @0.2)
    LIP_CHAMFER=0.4,     # 45° chamfer on the front edge of the opening
    INS_CLR=0.20,        # insert -> bore radial clearance
    BOT_H=1.45,          # tallest part on the bottom side under the battery (SOT-23-6 max)
    BAT_GAP=0.6,         # kapton + foam between parts and battery
    BAT_T=4.0,           # battery thickness (402030 = 4.0 — the one we bought; 502030 = 5.0)
    BAT_SWELL=0.2,       # allowance for Li-Po tolerance/swelling
    BACK_PAD=0.35,       # foam tape under the battery (compressible)
    COVER_T=1.2,         # back cover plate thickness
    # walls & fits
    CLR=0.30,            # PCB -> bore radial clearance. Worst case eats ~0.5 mm of the 0.6 on Ø: PCB outline
                         # ±0.2 (PCBWay routing), FDM holes ~0.1-0.2 undersize, PETG shrink ~0.3 % (0.13 on Ø42)
    WALL=1.6,            # side wall (4 perimeters @0.4)
    LEDGE_R_IN=18.4,     # radius of the LED opening = inner radius of the insert ring (must be > LED_MAX_R)
    SNAP_CLR=0.15,       # cover plug -> bore radial clearance
    BEAD=0.35,           # snap bead height (radial). 0.25 = softer, 0.45 = tighter
    SKIRT_T=1.0,         # cover skirt wall
    SKIRT_H=2.8,         # cover skirt height (bead sits near its free top edge so the skirt can flex)
    BEAD_ANGLES=(45, 135, 225, 315),  # snap bead arcs (interrupted bead -> skirt bends instead of hoop-compressing)
    BEAD_W_DEG=24,       # angular width of each bead arc
    POST_ANGLES=(0, 90, 180),  # board hold-down posts on the cover (deg, 0 = +x, 90 = bail); 270 = USB tongue
    POST_W_DEG=10,       # post angular width
    POST_GAP=0.25,       # gap post top -> PCB bottom (posts only stop rattling, foam does the clamping)
    USB_CLR=0.35,        # clearance around the receptacle in the opening (> CLR: the board may sit off-centre)
    USB_RECESS=0.5,      # receptacle face sits this much inside the outer surface
    # battery 502030 placement (from the clearance study: centred, rotated, PCM end towards BAT± pads)
    BAT_SIZE=(30.0, 20.0),
    BAT_CENTER=(-1.0, -1.0),
    BAT_ANGLE=-15.0,
    BAT_RIB_CLR=0.5, BAT_RIB_T=1.0, BAT_RIB_H=1.2, BAT_RIB_LEG=4.0,
    # outside
    CHIN_HW=7.4,         # half width of the bump around USB-C
    BAIL_HW=4.5,         # bail lug half width (and top radius)
    BAIL_Y=25.1,         # bail hole centre (y)
    BAIL_HOLE_D=3.5,     # chain/cord hole Ø (horizontal → printed as teardrop); chain, cord ≤3 mm or a jump ring
    BAIL_HOLE_Z=-3.2,    # hole height ~ centre of mass, so the pendant hangs face-forward
    FILLET=1.2,          # outline fillet where chin/bail meet the circle
    CHAMFER_FRONT=1.0,   # front edge chamfer (soft edge in the hand; also kills elephant foot)
    CHAMFER_BACK=0.6,
    PRY_W=4.0, PRY_D=0.9,  # pry notch in the back rim (at 0° = right side)
    # styling (same family as the prototype 1 barrel)
    FLUTES=60,           # flute positions round the full circle; those under the bail and the USB chin are skipped
    FLUTE_R=0.6, FLUTE_DEPTH=0.4, FLUTE_LEN=4.0,   # fluted band on the front of the side (wall 1.6 -> 1.2 under a flute)
    ENGRAVE=("FLUID", "SIMULATION", "UCU · 2026"), # engraved on the back cover, reads right with the bail up
    ENGRAVE_CAP=(5.5, 3.3, 3.3),                   # cap height per line (3.3 -> ~0.6 mm strokes, fine for a 0.4 nozzle)
    ENGRAVE_GAP=1.8, ENGRAVE_D=0.4,
    ENGRAVE_TRACK=0.85,  # plastic left between letters (mm): >= 2 lines, so the slicer keeps the letters apart
)


def derived(p):
    d = dict(p)
    d["Z_WIN_IN"] = p["LED_H"] + p["LED_GAP"]       # inner face of the window disc
    d["Z_LIP_IN"] = d["Z_WIN_IN"] + p["WIN_T"]       # insert front face = bezel inner face
    d["Z_FRONT"] = d["Z_LIP_IN"] + p["LIP_T"]
    d["Z_PCB_BOT"] = -p["PCB_T"]
    d["Z_BAT_TOP"] = d["Z_PCB_BOT"] - p["BOT_H"] - p["BAT_GAP"]
    d["Z_BAT_BOT"] = d["Z_BAT_TOP"] - (p["BAT_T"] + p["BAT_SWELL"])
    d["Z_COVER_IN"] = d["Z_BAT_BOT"] - p["BACK_PAD"]
    d["Z_BACK"] = d["Z_COVER_IN"] - p["COVER_T"]
    d["R_BORE"] = p["R_BOARD"] + p["CLR"]
    d["R_OUT"] = d["R_BORE"] + p["WALL"]
    d["R_COVER"] = d["R_BORE"] - p["SNAP_CLR"]
    d["Y_OUT_USB"] = p["USB_Y_FACE"] - p["USB_RECESS"]
    d["Z_USB_TOP"] = d["Z_PCB_BOT"] + 0.15                     # opening top edge
    d["Z_USB_BOT"] = d["Z_PCB_BOT"] - p["USB_H"] - p["USB_CLR"]  # opening bottom edge = tongue top
    d["USB_SLOT_HW"] = p["USB_HW"] + p["USB_CLR"]
    d["Z_SNAP"] = d["Z_COVER_IN"] + p["SKIRT_H"] - 0.75       # snap bead/groove centre (near skirt top)
    d["THICKNESS"] = d["Z_FRONT"] - d["Z_BACK"]
    return d


# ----------------------------------------------------------------------------------------------
# 2D / 3D helpers
# ----------------------------------------------------------------------------------------------
def circle(r):
    return CrossSection.circle(r, SEG)


def rect(x0, y0, x1, y1):
    return CrossSection.square((x1 - x0, y1 - y0)).translate((x0, y0))


def rrect(x0, y0, x1, y1, r):
    return rect(x0 + r, y0 + r, x1 - r, y1 - r).offset(r, JoinType.Round, circular_segments=64)


def poly(pts):
    return CrossSection([pts])


def ext(cs, z0, z1):
    return cs.extrude(z1 - z0).translate((0, 0, z0))


def chamfer_ext(cs, z0, z1, c0, c1, steps=6):
    """Extrude with 45° chamfers at the bottom (c0) and top (c1), built from thin stepped slabs
    (each step 0.1 mm — far below one printed layer)."""
    m = ext(cs, z0 + c0, z1 - c1)
    for i in range(steps):
        if c0 > 0:
            a, b = z0 + c0 * i / steps, z0 + c0 * (i + 1) / steps
            m += ext(cs.offset(-(c0 - c0 * (i + 0.5) / steps), JoinType.Round), a, b)
        if c1 > 0:
            a, b = z1 - c1 * (i + 1) / steps, z1 - c1 * i / steps
            m += ext(cs.offset(-(c1 - c1 * (i + 0.5) / steps), JoinType.Round), a, b)
    return m


def revolve(pts_rz):
    """Revolve a closed (r, z) polygon around the z axis."""
    return Manifold.revolve(poly(pts_rz), SEG)


def wedge(a_deg, w_deg, r=40.0):
    a0, a1 = math.radians(a_deg - w_deg / 2), math.radians(a_deg + w_deg / 2)
    n = 8
    pts = [(0.0, 0.0)] + [(r * math.cos(a0 + (a1 - a0) * i / n), r * math.sin(a0 + (a1 - a0) * i / n)) for i in range(n + 1)]
    return poly(pts)


def rot_rect(cx, cy, w, h, ang):
    t = math.radians(ang)
    c, s = math.cos(t), math.sin(t)
    pts = [(cx + u * c - v * s, cy + u * s + v * c) for u, v in ((-w / 2, -h / 2), (w / 2, -h / 2), (w / 2, h / 2), (-w / 2, h / 2))]
    return poly(pts)


def board_2d(d):
    return circle(d["R_BOARD"]) + rrect(-d["TAB_HW"], d["TAB_Y"], d["TAB_HW"], 0.0, d["TAB_R"])


def bore_2d(d):
    return board_2d(d).offset(d["CLR"], JoinType.Round, circular_segments=SEG)


def slot_2d(d):
    hw = d["USB_SLOT_HW"]
    return rect(-hw, d["Y_OUT_USB"] - 3.0, hw, -14.0)


def outer_2d(d):
    o = circle(d["R_OUT"])
    o += rrect(-d["CHIN_HW"], d["Y_OUT_USB"], d["CHIN_HW"], -14.0, 2.0)
    hw = d["BAIL_HW"]
    o += rect(-hw, 15.0, hw, d["BAIL_Y"]) + circle(hw).translate((0, d["BAIL_Y"]))
    f = d["FILLET"]
    return o.offset(f, JoinType.Round).offset(-f, JoinType.Round)  # closing = fillet concave corners


def teardrop_x(d, length=30.0):
    """Horizontal hole along x, teardrop pointing to -z (= 'up' when the shell is printed face down)."""
    r = d["BAIL_HOLE_D"] / 2
    k = r / math.sqrt(2)
    cs = circle(r) + poly([(-k, -k), (0.0, -r * math.sqrt(2)), (k, -k)])  # (a=y, b=z)
    m = cs.extrude(length)
    M = [[0, 0, 1, -length / 2], [1, 0, 0, 0], [0, 1, 0, 0]]   # (a,b,c) -> (x=c, y=a, z=b)
    return m.transform(M).translate((0, d["BAIL_Y"], d["BAIL_HOLE_Z"]))


def text_2d(lines, caps, gap, mirror_x=False, track=0.85):
    """Engraving text as a CrossSection centred on the origin (DejaVu Sans Bold, Cyrillic works too).
    Letters are set one by one with `track` mm between their outlines, so no hair-thin plastic is left
    between engraved letters."""
    from matplotlib.textpath import TextPath
    from matplotlib.font_manager import FontProperties
    fp = FontProperties(family="DejaVu Sans", weight="bold")
    cap_em = TextPath((0, 0), "H", size=1.0, prop=fp).get_extents().y1
    y, contours = (sum(caps) + gap * (len(lines) - 1)) / 2, []
    for s, cap in zip(lines, caps):
        y -= cap
        size = cap / cap_em
        line, x = [], 0.0
        for ch in s:
            if ch == " ":
                x += 0.35 * size
                continue
            tp = TextPath((0, 0), ch, size=size, prop=fp)
            e = tp.get_extents()
            for q in tp.to_polygons():
                if len(q) >= 3:
                    line.append(np.asarray(q, float) + (x - e.x0, y))
            x += (e.x1 - e.x0) + track
        width = x - track
        for q in line:
            q[:, 0] -= width / 2
            if mirror_x:
                q[:, 0] *= -1
            contours.append(q)
        y -= gap
    return CrossSection(contours, FillRule.EvenOdd)


def flutes(r_out, z_front, n, r, depth, length, skip=()):
    """Vertical flutes on the front band of a round side, each ending in a cone (roof < 45° when printed
    face down). skip = [(angle_deg, half_width_deg)] sectors left smooth."""
    rc, z0 = r_out + r - depth, z_front - length
    one = Manifold.cylinder(z_front + 1 - z0, r, r, 24).translate((0, 0, z0))
    one += Manifold.cylinder(1.15 * r, 0.0, r, 24).translate((0, 0, z0 - 1.15 * r))
    out = None
    for i in range(int(n)):
        a = 360.0 * (i + 0.5) / n
        if any(abs((a - c + 180) % 360 - 180) < hw for c, hw in skip):
            continue
        m = one.translate((rc, 0, 0)).rotate((0, 0, a))
        out = m if out is None else out + m
    return out


# ----------------------------------------------------------------------------------------------
# parts
# ----------------------------------------------------------------------------------------------
def build_shell(d):
    zb, zf = d["Z_BACK"], d["Z_FRONT"]
    shell = chamfer_ext(outer_2d(d), zb, zf, d["CHAMFER_BACK"], d["CHAMFER_FRONT"])
    # fluted front band, smooth where the bail and the USB chin leave the circle
    m = d["FILLET"] + d["FLUTE_R"] + 0.5
    skip = [(90.0, math.degrees(math.asin((d["BAIL_HW"] + m) / d["R_OUT"]))),
            (270.0, math.degrees(math.asin((d["CHIN_HW"] + m) / d["R_OUT"])))]
    shell -= flutes(d["R_OUT"], zf, d["FLUTES"], d["FLUTE_R"], d["FLUTE_DEPTH"], d["FLUTE_LEN"], skip)

    # bore: insert, then the board drop in from the back; the insert stops against the bezel
    shell -= ext(bore_2d(d), zb - 1, d["Z_LIP_IN"])
    # LED opening in the bezel, with a 45° chamfer on its front edge
    r0, c = d["LEDGE_R_IN"], d["LIP_CHAMFER"]
    shell -= ext(circle(r0), d["Z_LIP_IN"] - 1, zf + 1)
    shell -= revolve([(0.0, zf - c), (r0, zf - c), (r0 + c + 1, zf + 1), (0.0, zf + 1)])
    # USB-C opening: a slot open towards the back so the board (with the protruding receptacle) can be
    # inserted; the cover's tongue closes it from below.
    shell -= ext(slot_2d(d), zb - 1, d["Z_USB_TOP"])
    # 45° lead-in on the outer top edge of the opening (helps the plug find the socket). Only the top
    # edge: widening the sides would leave ledges hanging over the tongue in print orientation.
    hw = d["USB_SLOT_HW"]
    for i in range(4):
        e = 0.5 * (1 - i / 4)
        shell -= ext(rect(-hw, d["Y_OUT_USB"] - 3, hw, d["Y_OUT_USB"] + 0.125 * (4 - i)),
                     d["Z_USB_TOP"] - 0.01, d["Z_USB_TOP"] + e)
    # snap groove (45° flanks, so the cover can be pried off again)
    zc, g, rb = d["Z_SNAP"], d["BEAD"] + 0.05, d["R_BORE"]
    shell -= revolve([(rb - 0.3, zc - (g + 0.3)), (rb + g, zc), (rb - 0.3, zc + (g + 0.3))])
    # entry chamfer on the back rim
    shell -= revolve([(0.0, zb - 1), (rb + 0.4, zb - 1), (rb + 0.4, zb), (rb, zb + 0.4), (0.0, zb + 0.4)])
    # pry notch at 0° (right side)
    shell -= ext(rect(rb - 1.0, -d["PRY_W"] / 2, d["R_OUT"] + 2, d["PRY_W"] / 2), zb - 1, zb + d["PRY_D"])
    # bail hole
    shell -= teardrop_x(d)
    return shell


def build_cover(d):
    zb, zi = d["Z_BACK"], d["Z_COVER_IN"]
    rc = d["R_COVER"]
    clr = d["SNAP_CLR"]
    plate2d = (bore_2d(d) + (slot_2d(d) ^ rect(-20, d["Y_OUT_USB"], 20, 0))).offset(-clr, JoinType.Round)
    cover = chamfer_ext(plate2d, zb, zi, 0.4, 0.0)

    # tongue: fills the USB slot under the receptacle and backs it up when a plug is inserted
    hw = d["USB_SLOT_HW"] - clr
    tongue2d = rect(-hw, d["Y_OUT_USB"] + clr, hw, -16.5)
    cover += ext(tongue2d, zi - 0.01, d["Z_USB_BOT"])

    # skirt + snap bead
    cover += ext(circle(rc) - circle(rc - d["SKIRT_T"]), zi - 0.01, zi + d["SKIRT_H"])
    zc, b = d["Z_SNAP"], d["BEAD"]
    bead = revolve([(rc - 0.3, zc - (b + 0.3)), (rc + b, zc), (rc - 0.3, zc + (b + 0.3))])
    arcs = CrossSection()
    for a in d["BEAD_ANGLES"]:
        arcs += wedge(a, d["BEAD_W_DEG"])
    cover += bead ^ ext(arcs, zc - 2, zc + 2)

    # hold-down posts (continue the skirt up to just below the PCB)
    ring = circle(rc - 0.05) - circle(rc - d["SKIRT_T"])
    for a in d["POST_ANGLES"]:
        cover += ext(ring ^ wedge(a, d["POST_W_DEG"]), zi, d["Z_PCB_BOT"] - d["POST_GAP"])

    # battery locating corners
    bw, bh = d["BAT_SIZE"]
    cx, cy = d["BAT_CENTER"]
    ang = d["BAT_ANGLE"]
    c = d["BAT_RIB_CLR"]
    inner = rot_rect(cx, cy, bw + 2 * c, bh + 2 * c, ang)
    outer = rot_rect(cx, cy, bw + 2 * c + 2 * d["BAT_RIB_T"], bh + 2 * c + 2 * d["BAT_RIB_T"], ang)
    L = d["BAT_RIB_LEG"]
    t = math.radians(ang)
    corners = CrossSection()
    for su in (-1, 1):
        for sv in (-1, 1):
            u, v = su * (bw / 2 + c), sv * (bh / 2 + c)
            px, py = cx + u * math.cos(t) - v * math.sin(t), cy + u * math.sin(t) + v * math.cos(t)
            corners += rot_rect(px, py, 2 * L, 2 * L, ang)
    ribs = (outer - inner) ^ corners ^ circle(rc - 0.05)
    cover += ext(ribs, zi - 0.01, zi + d["BAT_RIB_H"])
    if d["ENGRAVE"]:   # mirrored in x so it reads right when looking at the back
        cover -= ext(text_2d(d["ENGRAVE"], d["ENGRAVE_CAP"], d["ENGRAVE_GAP"], True, d["ENGRAVE_TRACK"]),
                     zb - 1, zb + d["ENGRAVE_D"])
    return cover


def build_inserts(d):
    """Spacer ring between the PCB and the bezel (keyed by the USB tab, so it only fits one way),
    with or without the 0.6 mm window disc. The ring sits on the PCB rim outside the LEDs."""
    outer = bore_2d(d).offset(-d["INS_CLR"], JoinType.Round, circular_segments=SEG)
    ring2d = outer - circle(d["LEDGE_R_IN"])
    x0, y0, x1, y1 = d["USB_LEG_POCKET"]
    legs = ext(rect(x0, y0, x1, y1), -1.0, d["USB_LEG_H"])   # USB-C legs/pegs poking out on the LED side
    open_ring = ext(ring2d, 0.0, d["Z_LIP_IN"]) - legs
    window = ext(ring2d, 0.0, d["Z_WIN_IN"]) + ext(outer, d["Z_WIN_IN"] - 0.01, d["Z_LIP_IN"]) - legs
    return open_ring, window


def build_dummies(d):
    """Simple stand-ins for viewing and interference checks."""
    pcb = ext(board_2d(d), d["Z_PCB_BOT"], 0.0)
    usb = ext(rect(-d["USB_HW"], d["USB_Y_FACE"], d["USB_HW"], d["USB_Y_IN"]), d["Z_PCB_BOT"] - d["USB_H"], d["Z_PCB_BOT"])
    bw, bh = d["BAT_SIZE"]
    bat = ext(rot_rect(*d["BAT_CENTER"], bw, bh, d["BAT_ANGLE"]), d["Z_BAT_BOT"], d["Z_BAT_TOP"])
    return pcb, usb, bat


# ----------------------------------------------------------------------------------------------
# export
# ----------------------------------------------------------------------------------------------
def to_trimesh(m):
    mesh = m.to_mesh()
    # process=False: manifold's output is already watertight; trimesh vertex merging would break it
    return trimesh.Trimesh(np.asarray(mesh.vert_properties)[:, :3], np.asarray(mesh.tri_verts), process=False)


def export_stl(m, path):
    """Write a print-ready STL. Booleans leave zero-length edges (needle triangles) that are harmless in memory but
    make slicers report 'auto-repaired errors': merge coincident vertices, drop the collapsed triangles, and make
    sure the result is still one closed, consistently wound solid."""
    tm = to_trimesh(m)
    tm.merge_vertices()
    f = tm.faces
    tm.update_faces((f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2]))
    tm.remove_unreferenced_vertices()
    if not (tm.is_watertight and tm.is_winding_consistent and tm.volume > 0):
        raise SystemExit(f"export: {path} is not a clean closed solid")
    tm.export(path)
    return tm


def flip_face_down(m, d, z_front=None):
    """Rotate 180° about x so the front face (at z_front, default the pendant front) lands on the bed."""
    return m.rotate((180, 0, 0)).translate((0, 0, d["Z_FRONT"] if z_front is None else z_front))


def parse_overrides(items):
    """--set KEY=VALUE overrides, e.g. --set BAT_T=4.0 --set CLR=0.25"""
    p = dict(P)
    for it in items or []:
        k, v = it.split("=", 1)
        if k not in p:
            raise SystemExit(f"unknown parameter {k}")
        p[k] = type(p[k])(eval(v)) if not isinstance(p[k], (int, float)) else float(v)
    return p


def build_all(p=P):
    d = derived(p)
    shell = build_shell(d)
    cover = build_cover(d)
    ring = shell ^ ext(circle(40) + rect(-40, -40, 40, 40), d["Z_BACK"] - 1, 0.6)
    ins_open, ins_window = build_inserts(d)
    return d, shell, cover, ring, ins_open, ins_window


def main():
    ap = argparse.ArgumentParser()
    here = os.path.dirname(os.path.abspath(__file__))
    ap.add_argument("--out", default=os.path.join(here, "stl"))
    ap.add_argument("--set", action="append", metavar="KEY=VALUE",
                    help="override a parameter, e.g. --set BAT_T=5.0 (502030 battery) --set CLR=0.25")
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    d, shell, cover, ring, ins_open, ins_window = build_all(parse_overrides(args.set))
    files = {
        "pendant_body.stl": flip_face_down(shell, d),
        "pendant_cover.stl": cover.translate((0, 0, -d["Z_BACK"])),
        "insert_window.stl": flip_face_down(ins_window, d, d["Z_LIP_IN"]),
        "insert_open.stl": flip_face_down(ins_open, d, d["Z_LIP_IN"]),
        "fit_test_ring.stl": ring.rotate((180, 0, 0)).translate((0, 0, 0.6)),
    }
    pcb, usb, bat = build_dummies(d)
    files["../preview/assembly_preview.stl"] = shell + ins_window + cover + pcb + usb + bat
    os.makedirs(os.path.join(args.out, "..", "preview"), exist_ok=True)
    for name, m in files.items():
        tm = export_stl(m, os.path.normpath(os.path.join(args.out, name)))
        bb = tm.bounds
        print(f"{name:28s} {bb[1][0]-bb[0][0]:6.2f} x {bb[1][1]-bb[0][1]:6.2f} x {bb[1][2]-bb[0][2]:6.2f} mm  "
              f"vol {tm.volume/1000:6.2f} cm³  watertight={tm.is_watertight}")
    print(f"pendant: Ø{2*d['R_OUT']:.1f} mm, total thickness {d['THICKNESS']:.2f} mm "
          f"(front {d['Z_FRONT']:.2f} / back {d['Z_BACK']:.2f})")


if __name__ == "__main__":
    main()
