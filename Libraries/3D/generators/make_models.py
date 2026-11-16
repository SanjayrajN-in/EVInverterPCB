"""Coloured STEP models for KiCad, built in each footprint's own frame
(model x = fp x, model y = -fp y, z = up from PCB top). offset/rotate = 0 in the footprint.

IGCM15F60GA: Infineon CIPOS Mini datasheet V3.1 fig.12 -- body 36x21x3.1, body bottom 5.1
above the board (lead shoulder seats on PCB), 0.6x0.5 tip 2.0 long, 1.0 wide shoulder.
MKP1848S: Vishay doc 26010 -- nominal w/h/l, 0.5 mm stand-off pips, lead dia per table.
usage: python make_models.py <out_dir>"""
import sys
import cadquery as cq

out = sys.argv[1]
BLACK = cq.Color(0.08, 0.08, 0.08)
GREY = cq.Color(0.30, 0.31, 0.33)
TIN = cq.Color(0.80, 0.80, 0.82)
METAL = cq.Color(0.55, 0.56, 0.58)
WHITE = cq.Color(0.92, 0.92, 0.92)


def boxc(x, y, z, cx, cy, z0):
    """box size x,y,z centred at (cx,cy) starting at height z0"""
    return cq.Workplane("XY").box(x, y, z, centered=(True, True, False)).translate((cx, cy, z0))


# ------------------------------------------------------------------ IGCM15F60GA
def ipm():
    zb, th = 5.1, 3.1
    body = boxc(36.0, 21.0, th, 0, 0, zb)
    notch = cq.Workplane("XY").circle(1.6).extrude(th).translate((0, -2.2, zb))
    body = body.cut(notch.translate((18.0, 0, 0))).cut(notch.translate((-18.0, 0, 0)))
    body = body.edges("|Z").fillet(0.4)
    window = (cq.Workplane("XY").rect(23.0, 6.0).extrude(0.05)
              .edges("|Z").fillet(1.5).translate((0, -2.2, zb + th)))
    pads = {1: (15.1, 15.8), 2: (13.1, 12.8), 3: (10.1, 15.8), 4: (8.5, 12.8), 5: (5.1, 15.8),
            6: (3.5, 12.8), 7: (-0.3, 15.8), 8: (-1.9, 12.8), 9: (-3.5, 15.8), 10: (-5.1, 12.8),
            11: (-6.7, 15.8), 12: (-8.3, 12.8), 13: (-9.9, 15.8), 14: (-11.5, 12.8),
            15: (-13.1, 15.8), 16: (-15.1, 12.8)}
    for i, x in enumerate((-16.555, -11.825, -7.095, -2.365, 2.365, 7.095, 11.825, 16.555)):
        pads[17 + i] = (x, -12.8)
    leads = None
    zl = zb + th / 2 - 0.25                       # leads leave mid-thickness, 0.5 thick
    for n, (x, yfp) in pads.items():
        y = -yfp
        s = 1 if y > 0 else -1
        run = abs(y) - 10.5 + 0.25
        horiz = boxc(1.0, run, 0.5, x, s * (10.5 + run / 2 - 0.25 + 0.0), zl)
        vert = boxc(1.0, 0.5, zl + 0.5, x, y, 0.0)
        tip = boxc(0.6, 0.5, 2.0, x, y, -2.0)
        part = horiz.union(vert).union(tip)
        leads = part if leads is None else leads.union(part)
    pin1 = cq.Workplane("XY").circle(0.5).extrude(0.05).translate((15.0, -8.0, zb + th))
    a = cq.Assembly(name="IGCM15F60GA")
    a.add(body, name="body", color=BLACK)
    a.add(window, name="window", color=METAL)
    a.add(leads, name="leads", color=TIN)
    a.add(pin1, name="pin1", color=WHITE)
    return a


# ------------------------------------------------------------------ MKP1848S
def film(name, l, w, h, p1, p2, npins, dt):
    cx, cy = p1 / 2, -(p2 / 2 if npins == 4 else 0.0)
    so = 0.5
    body = boxc(l, w, h, cx, cy, so).edges("|Z").fillet(1.0).faces(">Z").edges().fillet(0.8)
    pips = None
    for sx in (-1, 1):
        for sy in (-1, 1):
            pip = (cq.Workplane("XY").circle(1.0).extrude(so + 0.1)
                   .translate((cx + sx * (l / 2 - 3), cy + sy * (w / 2 - 3), 0)))
            pips = pip if pips is None else pips.union(pip)
    pts = [(0, 0), (p1, 0)] + ([(0, -p2), (p1, -p2)] if npins == 4 else [])
    leads = None
    for x, y in pts:
        ld = cq.Workplane("XY").circle(dt / 2).extrude(4.4 + so + 0.5).translate((x, y, -4.4))
        leads = ld if leads is None else leads.union(ld)
    label = (cq.Workplane("XY").rect(l * 0.6, w * 0.25).extrude(0.05)
             .translate((cx, cy, so + h)))
    a = cq.Assembly(name=name)
    a.add(body.union(pips), name="body", color=GREY)
    a.add(label, name="marking", color=cq.Color(0.45, 0.46, 0.48))
    a.add(leads, name="leads", color=TIN)
    return a


models = {
    "IGCM15F60GA": ipm(),
    "C_Film_MKP1848S63050JP4F": film("MKP1848S63050JP4F", 42.0, 39.0, 24.0, 37.5, 10.2, 4, 1.0),
    "C_Film_MKP1848S63050JY5B": film("MKP1848S63050JY5B", 57.5, 45.0, 15.0, 52.5, 20.3, 4, 1.2),
    "C_Film_MKP1848S63050JY2B": film("MKP1848S63050JY2B", 57.5, 45.0, 15.0, 52.5, 20.3, 2, 1.2),
}
for fn, a in models.items():
    a.save(f"{out}/{fn}.step")
    print("wrote", fn)
