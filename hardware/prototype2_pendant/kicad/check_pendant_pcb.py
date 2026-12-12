#!/usr/bin/env python3
"""Перевірка pendant.kicad_pcb проти pendant_parts.json + leds.csv (потрібен pcbnew):
 мережі всіх падів, сторона монтажу, перекриття bbox на звороті, вихід за контур Ø42."""
import csv, itertools, json, sys
import pcbnew
pcb = sys.argv[1] if len(sys.argv) > 1 else "pendant.kicad_pcb"
CX = CY = 100.0; R = 21.0
mm = pcbnew.ToMM
b = pcbnew.LoadBoard(pcb)
parts = {p["ref"]: p for p in json.load(open("pendant_parts.json"))}
leds = {r["ref"]: r for r in csv.DictReader(open("leds.csv"))}
bad = 0; back = []
for fp in b.GetFootprints():
    ref = fp.GetReference()
    if ref in leds:
        r = leds[ref]
        k, a = fp.FindPadByNumber("1"), fp.FindPadByNumber("2")
        if k.GetNetname() != r["cathode_net"] or a.GetNetname() != r["anode_net"] or fp.IsFlipped():
            bad += 1; print("LED ошибка", ref)
        continue
    p = parts[ref]
    if not fp.IsFlipped(): bad += 1; print("не на обороте:", ref)
    for pad in fp.Pads():
        want = p["conn"].get(pad.GetNumber())
        got = pad.GetNetname()
        if want is None and pad.GetNumber() in p["nc"] and got:
            bad += 1; print("NC-пад с сетью", ref, pad.GetNumber(), got)
        if want is not None and got != want:
            bad += 1; print("сеть не совпала", ref, pad.GetNumber(), got, "!=", want)
    bb = fp.GetBoundingBox(False, False)
    back.append((ref, mm(bb.GetLeft())-CX, mm(bb.GetTop())-CY, mm(bb.GetRight())-CX, mm(bb.GetBottom())-CY))
missing = set(parts) - {r for r,*_ in back}
if missing: bad += 1; print("нет на плате:", missing)
over = [(a[0], b_[0]) for a, b_ in itertools.combinations(back, 2)
        if a[1] < b_[3] and a[3] > b_[1] and a[2] < b_[4] and a[4] > b_[2]]
out = []
for ref, l, t, r_, bt in back:
    far = max((x*x+y*y)**.5 for x in (l, r_) for y in (t, bt))
    if far > R: out.append((ref, round(far - R, 2)))
print("деталей на обороте: %d, на лице LED: %d" % (len(back), len(leds)))
print("ошибок сети/стороны: %d | перекрытий bbox: %d %s" % (bad, len(over), over[:4]))
print("выступают за Ø%.0f: %s" % (2*R, out if out else "нет"))
sys.exit(1 if bad or over else 0)
