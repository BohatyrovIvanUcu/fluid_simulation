#!/usr/bin/env python3
"""
Checks the enclosure against the real PCB (reads ../kicad/pendant.kicad_pcb) and renders previews.

    python3 verify_enclosure.py          -> prints checks, writes preview/*.png

Every component is modelled as its KiCad courtyard box with a conservative height, so a
"0.000 mm³" result means there is margin, not just a touch.
"""
import math
import os
import re
import sys

import numpy as np
import trimesh
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import build_enclosure as be  # noqa: E402
from build_enclosure import ext, rect, circle, CrossSection  # noqa: E402

PCB_FILE = os.path.join(HERE, "..", "kicad", "pendant.kicad_pcb")

# conservative max heights (mm) by footprint
HEIGHT = {
    "C_0402_1005Metric": 0.6, "R_0402_1005Metric": 0.45, "C_0603_1608Metric": 0.95,
    "Crystal_SMD_3225-4Pin_3.2x2.5mm": 0.9, "LGA-14_3x2.5mm_P0.5mm_LayoutBorder3x4y": 0.9,
    "QFN-48-1EP_7x7mm_P0.5mm_EP5.6x5.6mm": 0.65, "SOT-23-3": 1.25, "SOT-23-5": 1.45, "SOT-23-6": 1.45,
    "SolderWirePad_1x01_SMD_1x2mm": 0.9,  # solder blob + wire
    "Tag-Connect_TC2030-IDC-NL_2x03_P1.27mm_Vertical": 0.05, "TestPoint_Pad_D1.0mm": 0.1,
    "LED_0603_1608Metric": 0.8,
}


def parts_from_pcb(path):
    s = open(path).read()
    out = []
    for fp in re.split(r"\n\t\(footprint ", s)[1:]:
        ref = re.search(r'\(property "Reference" "([^"]+)"', fp).group(1)
        lib = fp.split('"')[1].split(":")[-1]
        layer = re.search(r'^\s*\(layer "([^"]+)"\)', fp, re.M).group(1)
        at = re.search(r"\n\t\t\(at ([-\d.]+) ([-\d.]+) ?([-\d.]*)\)", fp)
        x, y, r = float(at.group(1)), float(at.group(2)), float(at.group(3) or 0)
        pts = []
        for m in re.finditer(r'\(fp_(line|rect|poly|circle|arc)(.*?)\n\t\t\)', fp, re.S):
            b = m.group(2)
            if 'CrtYd"' not in b:
                continue
            if m.group(1) == "circle":
                c = re.search(r'\(center ([-\d.]+) ([-\d.]+)\)', b)
                e = re.search(r'\(end ([-\d.]+) ([-\d.]+)\)', b)
                cx, cy = float(c.group(1)), float(c.group(2))
                rr = math.hypot(float(e.group(1)) - cx, float(e.group(2)) - cy)
                pts += [(cx + rr, cy + rr), (cx - rr, cy - rr)]
            else:
                pts += [(float(a), float(c)) for a, c in re.findall(r'\((?:start|end|xy|mid) ([-\d.]+) ([-\d.]+)\)', b)]
        if not pts:  # LEDs have no courtyard in this library version -> pads + body
            pts = [(-0.8 - 0.4, -0.45), (0.8 + 0.4, 0.45)]
        t = math.radians(r)
        A = [(x + a * math.cos(t) + b * math.sin(t) - 100, -(y - a * math.sin(t) + b * math.cos(t) - 100)) for a, b in pts]
        xs, ys = [p[0] for p in A], [p[1] for p in A]
        out.append(dict(ref=ref, lib=lib, top=layer.startswith("F"), box=(min(xs), min(ys), max(xs), max(ys))))
    return out


def solids(d, parts):
    comps = None
    for p in parts:
        if p["lib"].startswith("USB_C"):
            continue
        x0, y0, x1, y1 = p["box"]
        h = HEIGHT[p["lib"]]
        z0, z1 = (0.0, h) if p["top"] else (d["Z_PCB_BOT"] - h, d["Z_PCB_BOT"])
        m = ext(rect(x0, y0, x1, y1), z0, z1)
        comps = m if comps is None else comps + m
    # USB-C THT shell legs + plastic pegs poking out on the LED side
    legs = None
    for (lx, ly, h) in [(-4.32, -17.57, 1.2), (4.32, -17.57, 1.2), (-4.32, -21.75, 1.2), (4.32, -21.75, 1.2),
                        (-2.89, -18.1, 0.8), (2.89, -18.1, 0.8)]:
        m = ext(circle(0.6).translate((lx, ly)), 0.0, h)
        legs = m if legs is None else legs + m
    pcb, usb, bat = be.build_dummies(d)
    return dict(components=comps, usb_legs=legs, pcb=pcb, usb=usb, battery=bat)


def vol(m):
    return 0.0 if m.is_empty() else m.volume()


def main():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--set", action="append", metavar="KEY=VALUE", help="same overrides as build_enclosure.py")
    ap.add_argument("--no-render", action="store_true")
    args = ap.parse_args()
    params = be.parse_overrides(args.set)
    d, shell, cover, ring, ins_open, ins_win = be.build_all(params)
    parts = parts_from_pcb(PCB_FILE)
    S = solids(d, parts)
    ok = True

    def check(name, v, tol=1e-3, unit="mm³"):
        nonlocal ok
        good = v <= tol
        ok &= good
        print(f"  [{'OK ' if good else 'BAD'}] {name:55s} {v:8.3f} {unit}")

    print("Interference (should all be 0):")
    for k, m in S.items():
        check(f"body ∩ {k}", vol(shell ^ m))
        check(f"cover ∩ {k}", vol(cover ^ m))
        check(f"window insert ∩ {k}", vol(ins_win ^ m))
        check(f"open insert ∩ {k}", vol(ins_open ^ m))
    p0 = dict(params, BEAD=0.0)
    d0, shell0, cover0, *_ = be.build_all(p0)
    check("body ∩ cover (without snap bead)", vol(shell0 ^ cover0))
    check("body ∩ cover (assembled, bead seated in groove)", vol(shell ^ cover))
    for n, ins in [("window insert", ins_win), ("open insert", ins_open)]:
        check(f"body ∩ {n}", vol(shell ^ ins))
        check(f"cover ∩ {n}", vol(cover ^ ins))
    print(f"  [info] snap engagement while pushing in: bead Ø{2*(d['R_COVER']+d['BEAD']):.2f} vs bore "
          f"Ø{2*d['R_BORE']:.2f} -> {d['R_COVER']+d['BEAD']-d['R_BORE']:.2f} mm radial interference")

    print("Assembly paths:")
    # board + receptacle inserted from the back along +z
    sweep = ext(be.board_2d(d), d["Z_BACK"] - 5, 0.0) + \
        ext(rect(-d["USB_HW"], d["USB_Y_FACE"], d["USB_HW"], d["USB_Y_IN"]), d["Z_BACK"] - 5, d["Z_PCB_BOT"])
    check("board+USB insertion sweep ∩ body", vol(shell ^ sweep))
    ins_sweep = ext(be.bore_2d(d).offset(-d["INS_CLR"], be.JoinType.Round), d["Z_BACK"] - 5, d["Z_LIP_IN"])
    check("insert insertion sweep ∩ body", vol(shell ^ ins_sweep))
    # USB-C plug: metal shell 8.4 x 2.6 and a fat overmold 12.4 x 6.5 in front of the opening
    zc = d["Z_PCB_BOT"] - d["USB_H"] / 2
    plug = ext(rect(-4.2, -40, 4.2, d["USB_Y_FACE"]), zc - 1.3, zc + 1.3)
    over = ext(rect(-6.2, -45, 6.2, d["Y_OUT_USB"] - 0.01), zc - 3.25, zc + 3.25)
    check("USB-C plug metal ∩ (shell+cover)", vol((shell + cover) ^ plug))
    check("USB-C plug overmold ∩ (shell+cover)", vol((shell + cover) ^ over))

    print("Clearances:")
    gaps = {
        "LED tops -> window": d["Z_WIN_IN"] - 0.8,
        "LED tops below front (open insert)": d["Z_FRONT"] - 0.8,
        "bezel thickness": d["LIP_T"],
        "bottom parts -> battery": (d["Z_PCB_BOT"] - 1.45) - d["Z_BAT_TOP"],
        "posts -> PCB": d["POST_GAP"],
        "window thickness": d["WIN_T"],
        "side wall": d["WALL"],
        "wall at snap groove": d["WALL"] - d["BEAD"] - 0.05,
    }
    for k, v in gaps.items():
        print(f"  {k:30s} {v:5.2f} mm")
    led_r = max(max(math.hypot(px, py) for px in (p["box"][0], p["box"][2]) for py in (p["box"][1], p["box"][3]))
                for p in parts if p["top"])
    print(f"  LED max radius {led_r:.2f} mm  vs opening / insert inner radius {d['LEDGE_R_IN']:.2f} mm")
    check("LEDs outside the opening (mm past the edge)", max(0.0, led_r - d["LEDGE_R_IN"]), unit="mm")
    print(f"  pendant Ø{2*d['R_OUT']:.1f} mm, thickness {d['THICKNESS']:.2f} mm, USB face recessed {d['USB_RECESS']} mm")
    for n, m in [("body", shell), ("cover", cover), ("window insert", ins_win), ("open insert", ins_open)]:
        tm = be.to_trimesh(m)
        print(f"  {n}: watertight={tm.is_watertight} genus={m.genus()} volume={tm.volume/1000:.2f} cm³ "
              f"≈ {tm.volume/1000*1.27:.1f} g PETG @100%")
    print("Printability (print orientation, no supports):")
    for n, m, cham in [("body (face down)", be.flip_face_down(shell, d), max(d["CHAMFER_FRONT"], d["LIP_CHAMFER"])),
                       ("cover (outer face down)", cover.translate((0, 0, -d["Z_BACK"])), 0.4),
                       ("window insert (disc down)", be.flip_face_down(ins_win, d, d["Z_LIP_IN"]), 0.0),
                       ("open insert", be.flip_face_down(ins_open, d, d["Z_LIP_IN"]), 0.0)]:
        tm = be.to_trimesh(m)
        cz = tm.triangles_center[:, 2]
        nz = tm.face_normals[:, 2]
        down = (nz < -0.72) & (cz > 0.05)            # facing down steeper than ~46°, not on the bed
        in_chamfer = cz <= cham + 0.02               # 0.08 mm stair steps of the bed chamfer = a 45° chamfer
        check(f"{n}: real overhang area", tm.area_faces[down & ~in_chamfer].sum(), tol=0.5, unit="mm²")
        print(f"  [info] {n}: bed-chamfer micro-steps {tm.area_faces[down & in_chamfer].sum():.1f} mm² (prints as 45° chamfer)")
    print("RESULT:", "ALL CHECKS PASSED" if ok else "PROBLEMS FOUND")

    if not args.no_render:
        render(d, shell, cover, ins_win, ins_open, S)
    return 0 if ok else 1


# ----------------------------------------------------------------------------------------------
# previews
# ----------------------------------------------------------------------------------------------
def raycast(objs, view, up, res=420, span=62.0, center=(0, 1.5, -3.5)):
    """Orthographic render by dense surface sampling + z-buffer (fast, dependency-free).
    objs = [(manifold, colour)]; view = direction the camera looks."""
    v = np.asarray(view, float); v /= np.linalg.norm(v)
    u = np.cross(v, up); u /= np.linalg.norm(u)
    w = np.cross(u, v)
    light = -v + 0.6 * w - 0.4 * u; light /= np.linalg.norm(light)
    c = np.asarray(center, float)
    px_mm = span / res
    P, D, C = [], [], []
    for m, col in objs:
        if m.is_empty():
            continue
        tm = be.to_trimesh(m)
        n = int(tm.area * 2.5 / px_mm ** 2)
        pts, fi = trimesh.sample.sample_surface(tm, n, seed=1)
        nrm = tm.face_normals[fi]
        shade = 0.35 + 0.65 * np.abs(nrm @ light) * (np.sign(-(nrm @ v)) * 0.25 + 0.75)
        P.append(pts); D.append(shade)
        C.append(np.repeat(np.array(matplotlib.colors.to_rgb(col))[None, :], len(pts), 0))
    P, D, C = np.vstack(P), np.concatenate(D), np.vstack(C)
    q = P - c
    ix = np.floor((q @ u) / px_mm + res / 2).astype(int)
    iy = np.floor(res / 2 - (q @ w) / px_mm).astype(int)
    depth = q @ v
    ok = (ix >= 0) & (ix < res) & (iy >= 0) & (iy < res)
    ix, iy, depth, D, C = ix[ok], iy[ok], depth[ok], D[ok], C[ok]
    pix = iy * res + ix
    order = np.lexsort((depth, pix))
    pix_s = pix[order]
    first = order[np.r_[True, pix_s[1:] != pix_s[:-1]]]
    img = np.ones((res * res, 3))
    img[pix[first]] = np.clip(C[first] * D[first][:, None], 0, 1)
    return img.reshape(res, res, 3)


def render(d, shell, cover, ins_win, ins_open, S):
    os.makedirs(os.path.join(HERE, "preview"), exist_ok=True)
    half = ext(rect(-40, -40, 0, 40), -30, 30)  # keep x < 0 -> cutaway at x = 0
    W, B, G, R, U = "#eef0f2", "#1f2a38", "#2e7d32", "#c62828", "#757575"
    K = "#333333"   # black PETG
    C = "#bcd6e6"   # clear PETG (rendered opaque, tinted)
    L = "#8fb3ff"   # LEDs
    leds = S["components"] ^ ext(circle(d["LEDGE_R_IN"]), 0.0, 2.0)
    zb = d["Z_BACK"]
    paint = ext(be.text_2d(d["ENGRAVE"], d["ENGRAVE_CAP"], d["ENGRAVE_GAP"], True, d["ENGRAVE_TRACK"]),
                zb + d["ENGRAVE_D"] - 0.05, zb + d["ENGRAVE_D"]) if d["ENGRAVE"] else be.Manifold()
    views = [
        ("Front — translucent window insert", [(shell, K), (ins_win, W)], (0, 0, -1), (0, 1, 0)),
        ("3/4 — fluted bezel, clear window insert", [(shell, K), (ins_win, C), (cover, B)],
         (-0.7, -0.45, -0.55), (0, 1, 0)),
        ("Front — open insert (no window, LEDs visible)", [(shell, K), (ins_open, K), (S["pcb"], G), (leds, L)],
         (0, 0, -1), (0, 1, 0)),
        ("Back — engraved cover (letters lightened), pry notch", [(shell, K), (cover, B), (paint, "#cfd8dc")],
         (0, 0, 1), (0, 1, 0)),
        ("Cutaway — window insert, PCB, USB-C, battery, cover",
         [(shell ^ half, K), (ins_win ^ half, W), (cover ^ half, B), (S["pcb"] ^ half, G),
          (S["usb"] ^ half, U), (S["battery"] ^ half, R)], (-1, -0.25, -0.35), (0, 0, 1)),
        ("Inserts from the back: window (left), open ring (right)",
         [(ins_win.translate((-23, 0, 0)), W), (ins_open.translate((23, 0, 0)), K)], (-0.3, 0.5, 1), (0, 0, 1)),
    ]
    fig, axes = plt.subplots(2, 3, figsize=(15, 10))
    for ax, (title, objs, view, up) in zip(axes.flat, views):
        kw = dict(span=100.0, center=(0, 0, -2)) if title.startswith("Inserts") else \
            dict(span=66.0, center=(0, 1.5, -3.5)) if title.startswith("3/4") else {}
        ax.imshow(raycast(objs, view, up, **kw)); ax.set_title(title, fontsize=10); ax.axis("off")
    plt.tight_layout()
    fig.savefig(os.path.join(HERE, "preview", "enclosure_3d.png"), dpi=100)
    plt.close(fig)

    # 2D cross-sections
    meshes = {"shell": (shell, "#bdbdbd"), "insert": (ins_win, "#e0f0ff"), "cover": (cover, "#4a6fa5"),
              "pcb": (S["pcb"], "#2e7d32"),
              "usb": (S["usb"], "#616161"), "battery": (S["battery"], "#c62828"),
              "parts": (S["components"], "#ff9800"), "usb_legs": (S["usb_legs"], "#000000")}
    fig, axes = plt.subplots(1, 2, figsize=(15, 6.5))
    for ax, (normal, origin, title, idx) in zip(axes, [
            ((1, 0, 0), (0, 0, 0), "Section x = 0 (through USB-C and bail)", (1, 2)),
            ((0, 1, 0), (0, 0, 0), "Section y = 0 (through the centre)", (0, 2))]):
        for name, (m, col) in meshes.items():
            tm = be.to_trimesh(m)
            sec = tm.section(plane_origin=origin, plane_normal=normal)
            if sec is None:
                continue
            for e in sec.entities:
                pts = sec.vertices[e.points]
                ax.fill(pts[:, idx[0]], pts[:, idx[1]], color=col, alpha=0.85 if name != "shell" else 0.6, lw=0.3,
                        ec="k")
        ax.set_aspect("equal"); ax.grid(alpha=0.3); ax.set_title(title)
        ax.set_xlabel("y [mm]" if idx[0] == 1 else "x [mm]"); ax.set_ylabel("z [mm]")
    axes[0].legend(handles=[plt.Rectangle((0, 0), 1, 1, color=c) for _, c in meshes.values()], labels=list(meshes),
                   loc="lower left", fontsize=8)
    plt.tight_layout()
    fig.savefig(os.path.join(HERE, "preview", "sections.png"), dpi=120)
    plt.close(fig)
    print("previews -> preview/enclosure_3d.png, preview/sections.png")


if __name__ == "__main__":
    sys.exit(main())
