#!/usr/bin/env python3
"""Stage 27: a three-floor office building with interior glass ("tower3").

Footprint x 0..18, y 0..14 m. Floor-to-floor 3.2 m (finished floors at z = 0, 3.2, 6.4; roof slab 9.6).
A 4 x 4 m atrium (x 7..11, y 5..9) runs through all three floors under a glass skylight: it is the
drone's way up. A stair core (x 14.5..18, y 0..4.25) is decoration plus a narrow second shaft.

Glass (partitions, atrium balustrades, windows, entrance, skylight) has collision and a transparent
visual tagged with visibility flag 0x2. Robot cameras get <visibility_mask> 0xFFFFFFFD so they do not
see it (like real glass); the Gazebo GUI and video cameras do.

  python3 make_tower3.py TEXDIR OUT.sdf [--cutaway K] [--photos DIR]
    --cutaway K : drop everything above finished floor K (0..2) and the roof, for plan renders
    --photos DIR: add fixed cameras that save PNGs to DIR (for building previews)
"""
import argparse, json, math
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument('texdir'); ap.add_argument('out')
ap.add_argument('--cutaway', type=int, default=None)
ap.add_argument('--photos', default=None)
ap.add_argument('--name', default='tower3')
ap.add_argument('--no_people', action='store_true')
ap.add_argument('--lite', action='store_true')
ap.add_argument('--rate', type=float, default=0.5)
ap.add_argument('--res', default='1600 1000')
ap.add_argument('--views', default='')
A = ap.parse_args()
T = A.texdir.rstrip('/')
R = np.random.default_rng(27)

FH, SLAB, CLEAR = 3.2, 0.2, 3.0            # floor-to-floor, slab thickness, clear height
X0, X1, Y0, Y1 = 0.0, 18.0, 0.0, 14.0
EXT = 0.25                                  # exterior wall thickness
ATR = (7.0, 11.0, 5.0, 9.0)                 # atrium void
LANE1 = (14.55, 16.2, 0.25, 4.25)           # stair flight 0 -> 1
LANE2 = (16.3, 17.75, 0.25, 4.25)           # stair flight 1 -> 2
TOP = 2 if A.cutaway is None else A.cutaway
GLASS_FLAG = 2


def mat(tex=None, col=(1, 1, 1), rough=0.8, metal=0.0, emis=None, spec=0.15):
    c = ' '.join(f'{v:.3f}' for v in col)
    m = f'<material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse><specular>{spec} {spec} {spec} 1</specular>'
    if emis:
        m += f'<emissive>{emis} {emis} {emis} 1</emissive>'
    if tex:
        m += (f'<pbr><metal><albedo_map>{T}/{tex}.png</albedo_map><roughness>{rough}</roughness>'
              f'<metalness>{metal}</metalness></metal></pbr>')
    else:
        m += f'<pbr><metal><roughness>{rough}</roughness><metalness>{metal}</metalness></metal></pbr>'
    return m + '</material>'


M = dict(
    wall=mat('wall_paint'), sage=mat('wall_sage'), brick=mat('brick', rough=0.95), conc=mat('concrete', rough=0.9),
    wood=mat('wood_floor', rough=0.55), carpet=mat('carpet', rough=1.0), marble=mat('marble', rough=0.25, spec=0.5),
    veneer=mat('veneer', rough=0.5), teal=mat('fabric_teal', rough=1.0), mustard=mat('fabric_mustard', rough=1.0),
    fgrey=mat('fabric_grey', rough=1.0), grass=mat('grass', rough=1.0), paving=mat('paving', rough=0.9),
    pad=mat('target_pad', rough=0.6), signtex=mat('sign', rough=0.5, emis=0.15), membrane=mat(col=(0.32, 0.33, 0.35), rough=0.95),
    white=mat(col=(0.93, 0.93, 0.92), rough=0.6), black=mat(col=(0.06, 0.06, 0.07), rough=0.4, spec=0.4),
    steel=mat(col=(0.62, 0.64, 0.67), rough=0.3, metal=0.9, spec=0.6), alu=mat(col=(0.75, 0.76, 0.78), rough=0.35, metal=0.8),
    screen=mat(col=(0.05, 0.08, 0.12), rough=0.15, spec=0.8, emis=0.08), pot=mat(col=(0.85, 0.83, 0.78), rough=0.7),
    leaf=mat(col=(0.16, 0.42, 0.18), rough=0.9), leaf2=mat(col=(0.22, 0.5, 0.2), rough=0.9),
    trunk=mat(col=(0.36, 0.25, 0.16), rough=1.0), lightpanel=mat(col=(1, 1, 0.97), emis=1.0, rough=1.0),
    sign=mat(col=(0.1, 0.45, 0.25), emis=0.6),
    ceil=mat('ceiling_tile', rough=1.0), wb=mat('whiteboard', rough=0.3, spec=0.5), tv=mat('tv', rough=0.2, emis=0.35, spec=0.6),
    asphalt=mat('asphalt', rough=1.0), road=mat('road', rough=1.0), rug_a=mat('rug_a', rough=1.0), rug_b=mat('rug_b', rough=1.0),
    clock=mat('clock', rough=0.5), exit=mat('exit', rough=0.5, emis=0.7), facade=mat('facade', rough=0.9),
    red=mat(col=(0.75, 0.06, 0.05), rough=0.35, spec=0.6), soil=mat(col=(0.22, 0.15, 0.1), rough=1.0),
    hedge=mat(col=(0.13, 0.33, 0.12), rough=1.0), leaf3=mat(col=(0.3, 0.55, 0.22), rough=0.9),
    car_red=mat(col=(0.62, 0.06, 0.08), rough=0.25, metal=0.6, spec=0.8), car_blue=mat(col=(0.1, 0.22, 0.5), rough=0.25, metal=0.6, spec=0.8),
    car_white=mat(col=(0.9, 0.9, 0.9), rough=0.25, metal=0.5, spec=0.8), car_grey=mat(col=(0.35, 0.37, 0.4), rough=0.25, metal=0.6, spec=0.8),
    tyre=mat(col=(0.05, 0.05, 0.05), rough=0.9), lamp=mat(col=(1, 0.95, 0.8), emis=1.0), botwhite=mat(col=(0.92, 0.93, 0.95), rough=0.3, spec=0.6),
)
GLASS_M = ('<material><ambient>0.50 0.70 0.74 1</ambient><diffuse>0.50 0.70 0.74 1</diffuse>'
           '<specular>0.9 0.9 0.9 1</specular><pbr><metal><roughness>0.05</roughness><metalness>0.2</metalness>'
           '</metal></pbr></material>')

parts = {}                                  # model name -> list of xml
_n = [0]


def add(model, xml):
    parts.setdefault(model, []).append(xml)


def box(model, cx, cy, cz, sx, sy, sz, m, col=True, yaw=0.0):
    _n[0] += 1; k = _n[0]
    pose = f'<pose>{cx:.3f} {cy:.3f} {cz:.3f} 0 0 {yaw:.4f}</pose>'
    g = f'<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>'
    x = f'<visual name="v{k}">{pose}{g}{M[m]}</visual>'
    if col:
        x += f'<collision name="c{k}">{pose}{g}</collision>'
    add(model, x)


def cyl(model, cx, cy, cz, r, h, m, col=True, roll=0.0, pitch=0.0):
    _n[0] += 1; k = _n[0]
    pose = f'<pose>{cx:.3f} {cy:.3f} {cz:.3f} {roll:.4f} {pitch:.4f} 0</pose>'
    g = f'<geometry><cylinder><radius>{r:.3f}</radius><length>{h:.3f}</length></cylinder></geometry>'
    x = f'<visual name="v{k}">{pose}{g}{M[m]}</visual>'
    if col:
        x += f'<collision name="c{k}">{pose}{g}</collision>'
    add(model, x)


def sphere(model, cx, cy, cz, r, m, col=True):
    _n[0] += 1; k = _n[0]
    pose = f'<pose>{cx:.3f} {cy:.3f} {cz:.3f} 0 0 0</pose>'
    g = f'<geometry><sphere><radius>{r:.3f}</radius></sphere></geometry>'
    x = f'<visual name="v{k}">{pose}{g}{M[m]}</visual>'
    if col:
        x += f'<collision name="c{k}">{pose}{g}</collision>'
    add(model, x)


def glass(cx, cy, cz, sx, sy, sz, frame=True):
    """Glass: collision + transparent visual hidden from robot cameras; thin floor/head channels."""
    _n[0] += 1; k = _n[0]
    pose = f'<pose>{cx:.3f} {cy:.3f} {cz:.3f} 0 0 0</pose>'
    g = f'<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>'
    add('glass', f'<visual name="gv{k}">{pose}{g}<transparency>0.62</transparency>'
                 f'<visibility_flags>{GLASS_FLAG}</visibility_flags>{GLASS_M}<cast_shadows>false</cast_shadows></visual>'
                 f'<collision name="gc{k}">{pose}{g}</collision>')
    z0, z1 = cz - sz / 2, cz + sz / 2
    if frame:                               # 3 cm aluminium shoe at the floor (below any flight level)
        box('frames', cx, cy, z0 + 0.02, max(sx, 0.06), max(sy, 0.06), 0.04, 'alu', col=False)
    # head track and slim mullions: seen by the GUI/video, hidden from robot cameras like the glass itself
    L, along_x = (sx, True) if sx >= sy else (sy, False)
    if sz > 0.3:
        hidden_box(cx, cy, z1 - 0.02, max(sx, 0.05), max(sy, 0.05), 0.04)
        n = max(1, int(round(L / 1.25)))
        for i in range(n + 1):
            o = -L / 2 + i * L / n
            hidden_box(cx + (o if along_x else 0), cy + (0 if along_x else o), cz, 0.035, 0.035, sz)


def hidden_box(cx, cy, cz, sx, sy, sz):
    _n[0] += 1
    add('glass', f'<visual name="hf{_n[0]}"><pose>{cx:.3f} {cy:.3f} {cz:.3f} 0 0 0</pose>'
                 f'<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>'
                 f'<visibility_flags>{GLASS_FLAG}</visibility_flags>{M["alu"]}</visual>')


def span(a, b):
    return (a + b) / 2, b - a


def wall_x(model, x, ya, yb, z0, h, m, t=0.15, gaps=()):
    """Wall along y at x, from ya to yb, with door gaps [(y0, y1, head)]: lintel above each door."""
    cuts = sorted(gaps); y = ya
    for g0, g1, head in cuts + [(yb, yb, None)]:
        if g0 > y + 1e-3:
            c, l = span(y, g0); box(model, x, c, z0 + h / 2, t, l, h, m)
        if head is not None:
            c, l = span(g0, g1); box(model, x, c, z0 + head + (h - head) / 2, t, l, h - head, m)
        y = max(y, g1)


def wall_y(model, y, xa, xb, z0, h, m, t=0.15, gaps=()):
    cuts = sorted(gaps); x = xa
    for g0, g1, head in cuts + [(xb, xb, None)]:
        if g0 > x + 1e-3:
            c, l = span(x, g0); box(model, c, y, z0 + h / 2, l, t, h, m)
        if head is not None:
            c, l = span(g0, g1); box(model, c, y, z0 + head + (h - head) / 2, l, t, h - head, m)
        x = max(x, g1)


def rects_minus(outer, holes):
    """Split rectangle minus axis-aligned holes into boxes (x-strips)."""
    xa, xb, ya, yb = outer
    xs = sorted({xa, xb} | {v for h in holes for v in (h[0], h[1]) if xa < v < xb})
    out = []
    for x0, x1 in zip(xs, xs[1:]):
        xm = (x0 + x1) / 2
        cut = sorted((h[2], h[3]) for h in holes if h[0] <= xm <= h[1])
        y = ya
        for c0, c1 in cut + [(yb, yb)]:
            if c0 > y + 1e-3:
                out.append((x0, x1, y, min(c0, yb)))
            y = max(y, c1)
    return out


def floor_finish(k, zone, m, holes):
    """Finished floor as 2 m tiles (so the texture is not stretched), skipping holes."""
    z = k * FH + 0.006
    for (x0, x1, y0, y1) in rects_minus(zone, holes):
        xs = np.arange(x0, x1 - 1e-6, 2.0); ys = np.arange(y0, y1 - 1e-6, 2.0)
        for xa in xs:
            for ya in ys:
                xb, yb = min(xa + 2, x1), min(ya + 2, y1)
                box(f'f{k}', (xa + xb) / 2, (ya + yb) / 2, z, xb - xa, yb - ya, 0.012, m, col=False)


# ---------------------------------------------------------------- outside
add('site', '')
for i in range(-3, 4):
    for j in range(-3, 4):
        box('site', 9 + i * 12, 7 + j * 12, -0.05, 12, 12, 0.1, 'grass', col=(abs(i) <= 1 and abs(j) <= 1))
box('site', 9, -3.0, 0.004, 22, 6, 0.01, 'paving', col=False)          # forecourt
for (tx, ty, s) in [(-4, -4, 1.0), (-5, 6, 1.2), (-4, 16, 0.9), (23, -3, 1.1), (24, 8, 1.3), (22, 18, 1.0),
                    (6, 19, 1.2), (14, 20, 0.9), (2, -8, 1.0), (16, -8, 1.2)]:
    cyl('site', tx, ty, 1.5 * s, 0.18 * s, 3.0 * s, 'trunk')
    sphere('site', tx, ty, 3.6 * s, 1.5 * s, 'leaf', col=False)
    sphere('site', tx + 0.6 * s, ty - 0.4 * s, 4.3 * s, 1.0 * s, 'leaf2', col=False)
box('site', 3.0, -1.1, 3.0, 6.6, 2.2, 0.12, 'steel')                     # entrance canopy and sign
for x in (0.4, 5.6):
    cyl('site', x, -2.0, 1.5, 0.06, 3.0, 'steel')
box('site', 3.0, -0.02, 3.45, 4.2, 0.06, 0.7, 'signtex', col=False)
for x in (4.0, 14.0):                                                     # bollard lights at the entrance
    cyl('site', x, -1.0, 0.5, 0.08, 1.0, 'steel')

# ---------------------------------------------------------------- structure
for k in range(TOP + 1):
    z0 = k * FH
    # slab under this floor (k >= 1), with atrium and the stair flight that arrives here
    if k >= 1:
        holes = [ATR, LANE1 if k == 1 else LANE2]
        for (x0, x1, y0, y1) in rects_minus((X0, X1, Y0, Y1), holes):
            box('structure', (x0 + x1) / 2, (y0 + y1) / 2, z0 - SLAB / 2, x1 - x0, y1 - y0, SLAB, 'conc')
    else:
        box('structure', 9, 7, -0.1, 18, 14, 0.2, 'conc')
    # columns
    for cx in (0.6, 6.4, 11.6, 17.4):
        for cy in (0.6, 7.0, 13.4):
            if X0 < cx < X1 and not (ATR[0] - 0.4 < cx < ATR[1] + 0.4 and ATR[2] - 0.4 < cy < ATR[3] + 0.4):
                if not (cx > 14 and cy < 4.5):
                    box('structure', cx, cy, z0 + CLEAR / 2, 0.4, 0.4, CLEAR, 'conc')
    # exterior walls with windows: sill 0.9, head 2.5; piers between 1.6 m windows
    for side in ('S', 'N', 'W', 'E'):
        L = 18.0 if side in 'SN' else 14.0
        n_win = 6 if side in 'SN' else 4
        pitch = L / n_win
        for w in range(n_win):
            a = w * pitch; c = a + pitch / 2
            entrance = (side == 'S' and k == 0 and w == 0)
            autodoor = (side == 'S' and k == 0 and w == 1)
            win0, win1 = (c - 1.6, c + 1.6) if autodoor else (c - 0.85, c + 0.85)
            segs = [(a, win0), (win1, a + pitch)]
            if side == 'S' and k == 0:                  # keep the 3.2 m automatic entrance (x 2.9..6.1) clear
                segs = [(s0, min(s1, 2.9)) if s0 < 2.9 else (max(s0, 6.1), s1) for s0, s1 in segs]
            segs = [(s0, s1) for s0, s1 in segs if s1 - s0 > 0.02]
            for s0, s1 in segs:
                sc, sl = span(s0, s1)
                if side in 'SN':
                    yy = Y0 + EXT / 2 if side == 'S' else Y1 - EXT / 2
                    box('structure', sc, yy, z0 + CLEAR / 2 + 0.1, sl, EXT, CLEAR + 0.2, 'brick' if side == 'N' else 'wall')
                else:
                    xx = X0 + EXT / 2 if side == 'W' else X1 - EXT / 2
                    box('structure', xx, sc, z0 + CLEAR / 2 + 0.1, EXT, sl, CLEAR + 0.2, 'wall')
            wc, wl = span(win0, win1)
            if entrance:                      # full-height glass entrance (doors closed)
                lo, hi = 0.0, 2.5
            else:
                lo, hi = 0.9, 2.5
            for zz0, zz1 in ((0.0, lo), (hi, CLEAR + 0.2)):
                if zz1 - zz0 > 0.01:
                    if side in 'SN':
                        yy = Y0 + EXT / 2 if side == 'S' else Y1 - EXT / 2
                        box('structure', wc, yy, z0 + (zz0 + zz1) / 2, wl, EXT, zz1 - zz0, 'wall')
                    else:
                        xx = X0 + EXT / 2 if side == 'W' else X1 - EXT / 2
                        box('structure', xx, wc, z0 + (zz0 + zz1) / 2, EXT, wl, zz1 - zz0, 'wall')
            if autodoor:
                lo, hi = 0.0, 2.5
                box('structure', wc, Y0 + EXT / 2, z0 + 2.75, wl, EXT, 0.5, 'alu')
                continue
            if side in 'SN':
                yy = Y0 + EXT / 2 if side == 'S' else Y1 - EXT / 2
                glass(wc, yy, z0 + (lo + hi) / 2, wl, 0.03, hi - lo, frame=False)
                box('frames', wc, yy, z0 + lo + 0.02, wl, EXT + 0.04, 0.04, 'alu', col=False)
            else:
                xx = X0 + EXT / 2 if side == 'W' else X1 - EXT / 2
                glass(xx, wc, z0 + (lo + hi) / 2, 0.03, wl, hi - lo, frame=False)
                box('frames', xx, wc, z0 + lo + 0.02, EXT + 0.04, wl, 0.04, 'alu', col=False)
    # atrium balustrade (upper floors): 1.1 m glass with a steel handrail; open on the stair-facing side? no, closed
    if k >= 1:
        ax0, ax1, ay0, ay1 = ATR
        for (cx, cy, sx, sy) in ((span(ax0, ax1)[0], ay0, 4.0, 0.03), (span(ax0, ax1)[0], ay1, 4.0, 0.03),
                                 (ax0, span(ay0, ay1)[0], 0.03, 4.0), (ax1, span(ay0, ay1)[0], 0.03, 4.0)):
            glass(cx, cy, z0 + 0.55, sx, sy, 1.1)
            box('frames', cx, cy, z0 + 1.12, max(sx, 0.06), max(sy, 0.06), 0.05, 'steel', col=False)
    # ceiling light panels (not on the open top of a cutaway)
    if A.cutaway is not None and k == TOP:
        continue
    for lx in (3.0, 9.0, 15.0):
        for ly in (2.5, 11.5):
            box(f'f{k}', lx, ly, z0 + CLEAR - 0.02, 1.2, 0.6, 0.03, 'lightpanel', col=False)
    box(f'f{k}', 3.0, 7.0, z0 + CLEAR - 0.02, 1.2, 0.6, 0.03, 'lightpanel', col=False)
    box(f'f{k}', 15.0, 7.0, z0 + CLEAR - 0.02, 1.2, 0.6, 0.03, 'lightpanel', col=False)

# roof and skylight
if A.cutaway is None:
    for (x0, x1, y0, y1) in rects_minus((X0, X1, Y0, Y1), [ATR]):
        box('structure', (x0 + x1) / 2, (y0 + y1) / 2, 3 * FH - SLAB / 2, x1 - x0, y1 - y0, SLAB, 'conc')
    box('structure', 9, 7, 3 * FH + 0.5, 18.3, 14.3, 0.04, 'conc', col=False)     # roof membrane edge
    for (cx, cy, sx, sy) in ((9, -0.05, 18.4, 0.1), (9, 14.05, 18.4, 0.1), (-0.05, 7, 0.1, 14.2), (18.05, 7, 0.1, 14.2)):
        box('structure', cx, cy, 3 * FH + 0.25, sx, sy, 0.7, 'conc')                 # parapet
    for (x0, x1, y0, y1) in rects_minus((0.1, 17.9, 0.1, 13.9), [(6.8, 11.2, 4.8, 9.2)]):
        box('structure', (x0 + x1) / 2, (y0 + y1) / 2, 3 * FH + 0.01, x1 - x0, y1 - y0, 0.02, 'membrane', col=False)
    for (ux, uy) in ((3.0, 3.0), (3.0, 11.0), (14.5, 11.5)):                  # rooftop plant
        box('structure', ux, uy, 3 * FH + 0.6, 2.0, 1.4, 1.2, 'alu'); cyl('structure', ux, uy, 3 * FH + 1.25, 0.45, 0.1, 'black')
    box('structure', 15.0, 2.0, 3 * FH + 1.3, 3.2, 3.6, 2.6, 'conc')        # stair overrun
    glass(9, 7, 3 * FH - 0.1, 4.0, 4.0, 0.04, frame=False)
    for d in (-1, 0, 1):
        box('frames', 9 + d * 1.33, 7, 3 * FH - 0.05, 0.05, 4.0, 0.06, 'alu', col=False)
        box('frames', 9, 7 + d * 1.33, 3 * FH - 0.05, 4.0, 0.05, 0.06, 'alu', col=False)

# stairs: two straight flights in the stair core, steel stringers, concrete steps
STEPS = 16
for k, lane in ((0, LANE1), (1, LANE2)):
    if k + 1 > TOP:
        break
    x0, x1, y0, y1 = lane; z0 = k * FH; rise = FH / STEPS; run = (y1 - y0 - 0.2) / STEPS
    for s in range(STEPS):
        h = (s + 1) * rise
        box('stairs', (x0 + x1) / 2, y0 + 0.1 + (s + 0.5) * run, z0 + h - 0.08, x1 - x0, run, 0.16, 'conc')
        box('stairs', (x0 + x1) / 2, y0 + 0.1 + (s + 0.5) * run, z0 + h - 0.1 - 0.4 * rise, x1 - x0 - 0.1, run * 1.02, 0.06, 'steel', col=False)
    for xx in (x0 + 0.03, x1 - 0.03):
        L = math.hypot(y1 - y0, FH); ang = math.atan2(FH, y1 - y0 - 0.2)
        _n[0] += 1
        add('stairs', f'<visual name="rail{_n[0]}"><pose>{xx:.3f} {(y0 + y1) / 2:.3f} {z0 + FH / 2 + 0.9:.3f} {ang:.4f} 0 0</pose>'
                      f'<geometry><box><size>0.04 {L:.3f} 0.05</size></box></geometry>{M["steel"]}</visual>')
# stair core walls (x = 14.4) with a doorway near the bottom of each flight
for k in range(TOP + 1):
    z0 = k * FH
    wall_x('walls', 14.42, 0.25, 4.3, z0, CLEAR, 'conc', t=0.2, gaps=[(0.5, 1.6, 2.2)] if k < 2 else [(2.9, 4.0, 2.2)])
    wall_y('walls', 4.35, 14.42, 17.75, z0, CLEAR, 'conc', t=0.2, gaps=[(14.6, 16.2, 2.2)] if k == 1 else ([(16.3, 17.7, 2.2)] if k == 2 else []))
    box('signs', 14.3, 1.05, z0 + 2.45, 0.02, 0.4, 0.15, 'sign', col=False)


# ---------------------------------------------------------------- furniture helpers
def desk(model, cx, cy, z0, yaw=0.0, w=1.6, d=0.8, divider=True):
    c, s_ = math.cos(yaw), math.sin(yaw)
    def P(dx, dy): return cx + c * dx - s_ * dy, cy + s_ * dx + c * dy
    box(model, cx, cy, z0 + 0.74, w, d, 0.04, 'veneer', yaw=yaw)
    for dx in (-w / 2 + 0.05, w / 2 - 0.05):
        x, y = P(dx, 0); box(model, x, y, z0 + 0.36, 0.05, d - 0.1, 0.72, 'steel', yaw=yaw)
    x, y = P(0, d / 2 - 0.2); box(model, x, y, z0 + 1.03, 0.62, 0.03, 0.38, 'screen', yaw=yaw)
    x, y = P(0, d / 2 - 0.12); box(model, x, y, z0 + 0.82, 0.06, 0.06, 0.14, 'black', yaw=yaw)
    x, y = P(0, d / 2 - 0.15); box(model, x, y, z0 + 0.765, 0.25, 0.18, 0.01, 'black', yaw=yaw, col=False)
    x, y = P(0, -0.12); box(model, x, y, z0 + 0.77, 0.44, 0.14, 0.02, 'black', yaw=yaw, col=False)       # keyboard
    x, y = P(0.32, -0.12); box(model, x, y, z0 + 0.77, 0.06, 0.1, 0.02, 'black', yaw=yaw, col=False)     # mouse
    x, y = P(-0.55, 0.05); cyl(model, x, y, z0 + 0.81, 0.04, 0.1, ['white', 'red', 'mustard'][int(R.integers(0, 3))], col=False)
    if divider:
        x, y = P(0, d / 2 + 0.02); box(model, x, y, z0 + 0.95, w, 0.04, 0.42, 'fgrey', yaw=yaw)
    x, y = P(0.1, -d / 2 - 0.4); chair(model, x, y, z0, yaw)


def chair(model, cx, cy, z0, yaw=0.0, fab='fgrey'):
    c, s_ = math.cos(yaw), math.sin(yaw)
    for i in range(5):                                         # five-star base
        a = yaw + i * 2 * math.pi / 5
        box(model, cx + 0.14 * math.cos(a), cy + 0.14 * math.sin(a), z0 + 0.06, 0.3, 0.04, 0.03, 'black', yaw=a, col=False)
        sphere(model, cx + 0.28 * math.cos(a), cy + 0.28 * math.sin(a), z0 + 0.03, 0.03, 'black', col=False)
    cyl(model, cx, cy, z0 + 0.27, 0.025, 0.4, 'steel')
    box(model, cx, cy, z0 + 0.48, 0.5, 0.48, 0.08, fab, yaw=yaw)
    box(model, cx + s_ * 0.24, cy - c * 0.24, z0 + 0.82, 0.46, 0.06, 0.56, fab, yaw=yaw)
    for d in (-1, 1):                                          # armrests
        box(model, cx + c * d * 0.27, cy + s_ * d * 0.27, z0 + 0.66, 0.05, 0.32, 0.04, 'black', yaw=yaw, col=False)
        box(model, cx + c * d * 0.27, cy + s_ * d * 0.27, z0 + 0.57, 0.03, 0.03, 0.18, 'black', yaw=yaw, col=False)


def sofa(model, cx, cy, z0, yaw=0.0, w=2.0, fab='teal'):
    c, s = math.cos(yaw), math.sin(yaw)
    box(model, cx, cy, z0 + 0.22, w, 0.85, 0.44, fab, yaw=yaw)
    box(model, cx + s * 0.35, cy - c * 0.35, z0 + 0.6, w, 0.18, 0.5, fab, yaw=yaw)
    for d in (-1, 1):
        box(model, cx + c * d * (w / 2 - 0.08), cy + s * d * (w / 2 - 0.08), z0 + 0.5, 0.16, 0.85, 0.3, fab, yaw=yaw)


def plant(model, cx, cy, z0, s=1.0):
    cyl(model, cx, cy, z0 + 0.25 * s, 0.22 * s, 0.5 * s, 'pot')
    cyl(model, cx, cy, z0 + 0.49 * s, 0.2 * s, 0.02, 'soil', col=False)
    cyl(model, cx, cy, z0 + 0.75 * s, 0.03 * s, 0.6 * s, 'trunk', col=False)
    add(model, f'<collision name="pc{_n[0]}"><pose>{cx:.3f} {cy:.3f} {z0 + 1.0 * s:.3f} 0 0 0</pose><geometry><cylinder><radius>{0.3 * s:.3f}</radius><length>{0.9 * s:.3f}</length></cylinder></geometry></collision>')
    for i in range(7):
        a = i * 2.4 + float(R.uniform(0, 0.5)); r = float(R.uniform(0.12, 0.25)) * s
        h = z0 + float(R.uniform(0.75, 1.45)) * s
        sphere(model, cx + math.cos(a) * 0.18 * s, cy + math.sin(a) * 0.18 * s, h, r, ['leaf', 'leaf2', 'leaf3'][i % 3], col=False)


def table(model, cx, cy, z0, r=0.5, n_chairs=4, fab='mustard'):
    cyl(model, cx, cy, z0 + 0.74, r, 0.04, 'white')
    cyl(model, cx, cy, z0 + 0.37, 0.04, 0.72, 'steel')
    for i in range(n_chairs):
        a = 2 * math.pi * i / n_chairs
        chair(model, cx + math.cos(a) * (r + 0.4), cy + math.sin(a) * (r + 0.4), z0, a + math.pi / 2, fab)


def shelf(model, cx, cy, z0, yaw=0.0, w=1.8, h=2.0):
    c, s = math.cos(yaw), math.sin(yaw)
    box(model, cx, cy, z0 + h / 2, w, 0.4, h, 'veneer', yaw=yaw)
    for lv in range(4):
        for b in range(9):
            dx = -w / 2 + 0.12 + b * (w - 0.24) / 8
            col = ['teal', 'mustard', 'fgrey', 'black', 'white'][int(R.integers(0, 5))]
            box(model, cx + c * dx - s * 0.21, cy + s * dx + c * 0.21, z0 + 0.25 + lv * 0.48, 0.12, 0.02, 0.32, col, col=False, yaw=yaw)


def art(model, x, y, z, yaw, k):
    _n[0] += 1
    m = mat(f'art{k % 8}', rough=0.6)
    add(model, f'<visual name="art{_n[0]}"><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.4f}</pose>'
               f'<geometry><box><size>1.2 0.02 0.86</size></box></geometry>{m}</visual>')


# ---------------------------------------------------------------- ground floor: lobby, meeting room, cafe
if TOP >= 0:
    z0 = 0.0
    floor_finish(0, (0.25, 14.4, 0.25, 9.0), 'marble', [])
    floor_finish(0, (0.25, 6.0, 9.0, 13.75), 'carpet', [])
    floor_finish(0, (6.0, 17.75, 9.0, 13.75), 'wood', [])
    floor_finish(0, (14.4, 17.75, 4.35, 9.0), 'wood', [])
    # meeting room NW: glass front (y = 9.5) with a door gap, solid east wall
    glass(span(0.25, 4.6)[0], 9.5, 1.5, 4.35, 0.03, 3.0)
    glass(span(5.6, 6.0)[0], 9.5, 1.5, 0.4, 0.03, 3.0)
    box('walls', span(4.6, 5.6)[0], 9.5, 2.75, 1.0, 0.05, 0.5, 'alu')
    wall_x('walls', 6.05, 9.5, 13.75, z0, CLEAR, 'sage')
    box('furn0', 3.0, 11.8, 0.74, 3.2, 1.2, 0.05, 'veneer'); box('furn0', 3.0, 11.8, 0.36, 0.3, 0.6, 0.72, 'steel')
    for i in range(3):
        for sgn in (-1, 1):
            chair('furn0', 2.0 + i, 11.8 + sgn * 0.95, 0.0, 0 if sgn < 0 else math.pi)
    box('furn0', 0.3, 11.8, 1.5, 0.03, 2.0, 1.1, 'screen', col=False)
    # reception
    box('furn0', 3.5, 6.2, 0.55, 2.6, 0.7, 1.1, 'veneer'); box('furn0', 3.5, 6.2, 1.12, 2.8, 0.8, 0.04, 'marble')
    box('furn0', 3.5, 8.85, 1.7, 3.0, 0.04, 1.2, 'brick', col=False)
    sofa('furn0', 1.6, 2.2, 0.0, math.pi / 2, fab='teal'); sofa('furn0', 0.75, 5.8, 0.0, -math.pi / 2, fab='teal')
    box('furn0', 3.2, 2.4, 0.22, 1.0, 0.6, 0.44, 'veneer')
    for (px, py) in ((0.8, 0.8), (6.45, 4.7), (6.4, 9.0), (11.6, 4.4), (13.8, 8.4)):
        plant('furn0', px, py, 0.0, 1.2)
    # interior glass screen between lobby and east office (a hidden obstacle on the ground floor)
    glass(12.0, span(0.25, 4.0)[0], 1.5, 0.03, 3.75, 3.0)
    for i in range(2):
        desk('furn0', 13.2, 5.8 + i * 1.6, 0.0, math.pi / 2, w=1.4)
    # cafe NE: solid wall y = 9.2 with a wide opening
    wall_y('walls', 9.2, 11.6, 17.75, z0, CLEAR, 'wall', gaps=[(12.6, 14.8, 2.4)])
    for (tx, ty) in ((13.4, 11.2), (15.6, 12.4), (16.6, 10.6)):
        table('furn0', tx, ty, 0.0, n_chairs=3)
    box('furn0', 17.4, 12.0, 0.5, 0.6, 3.0, 1.0, 'veneer'); box('furn0', 17.4, 12.0, 1.02, 0.7, 3.1, 0.04, 'marble')
    art('walls', 6.13, 11.6, 1.6, math.pi / 2, 0)
    art('walls', 9.0, 9.28, 1.6, 0.0, 1)
    art('walls', 16.6, 9.11, 1.6, 0.0, 2)

# ---------------------------------------------------------------- first floor: open-plan office
if TOP >= 1:
    z0 = FH
    floor_finish(1, (0.25, 17.75, 0.25, 13.75), 'carpet', [ATR, (14.4, 18, 0.25, 4.35)])
    for row in range(3):
        for col in range(2):
            desk('furn1', 1.6 + col * 1.7, 1.5 + row * 2.2, z0, 0.0)
            desk('furn1', 1.6 + col * 1.7, 2.3 + row * 2.2, z0, math.pi)
    # glass meeting rooms along the north wall
    glass(span(0.25, 4.0)[0], 10.5 + 0.0, z0 + 1.5, 3.75, 0.03, 3.0)
    glass(span(5.0, 9.0)[0], 10.5, z0 + 1.5, 4.0, 0.03, 3.0)
    glass(span(10.0, 11.6)[0], 10.5, z0 + 1.5, 1.6, 0.03, 3.0)
    glass(5.5, span(10.5, 13.75)[0], z0 + 1.5, 0.03, 3.25, 3.0)
    for gx in (span(4.0, 5.0)[0], span(9.0, 10.0)[0]):
        box('walls', gx, 10.5, z0 + 2.75, 1.0, 0.05, 0.5, 'alu')
    wall_x('walls', 11.6, 10.5, 13.75, z0, CLEAR, 'sage')
    for (tx, ty) in ((2.7, 12.2), (8.3, 12.2)):
        box('furn1', tx, ty, z0 + 0.74, 2.4, 1.0, 0.05, 'white'); box('furn1', tx, ty, z0 + 0.36, 0.3, 0.5, 0.72, 'steel')
        for d in (-0.7, 0.0, 0.7):
            chair('furn1', tx + d, ty - 0.85, z0, 0.0, 'teal'); chair('furn1', tx + d, ty + 0.85, z0, math.pi, 'teal')
    # glass partition east of the atrium (on the way to the east wing)
    glass(12.6, span(4.6, 9.6)[0], z0 + 1.5, 0.03, 5.0, 3.0)
    # kitchen NE (solid walls) and breakout
    wall_y('walls', 10.5, 11.6, 17.75, z0, CLEAR, 'wall', gaps=[(13.0, 14.6, 2.3)])
    box('furn1', 17.4, 12.1, z0 + 0.45, 0.6, 3.2, 0.9, 'white'); box('furn1', 17.4, 12.1, z0 + 0.92, 0.65, 3.3, 0.04, 'marble')
    box('furn1', 17.5, 13.3, z0 + 1.0, 0.5, 0.6, 2.0, 'steel')
    table('furn1', 14.5, 12.2, z0, n_chairs=4, fab='mustard')
    sofa('furn1', 15.6, 6.8, z0, -math.pi / 2, fab='mustard'); sofa('furn1', 16.9, 5.2, z0, math.pi, w=1.6, fab='mustard')
    for (px, py) in ((6.6, 4.6), (6.7, 9.9), (13.4, 4.8), (0.8, 9.6)):
        plant('furn1', px, py, z0, 1.1)
    art('walls', 11.52, 12.1, z0 + 1.6, math.pi / 2, 3)
    art('walls', 17.0, 4.47, z0 + 1.6, 0.0, 4)

# ---------------------------------------------------------------- top floor: library, lounge, target room
if TOP >= 2:
    z0 = 2 * FH
    floor_finish(2, (0.25, 17.75, 0.25, 13.75), 'wood', [ATR, (14.4, 18, 0.25, 4.35)])
    # library west: shelves and reading tables
    for i in range(3):
        shelf('furn2', 0.5, 2.0 + i * 2.6, z0, math.pi / 2)
    for (tx, ty) in ((3.0, 3.0), (3.0, 6.5)):
        box('furn2', tx, ty, z0 + 0.74, 2.0, 0.9, 0.05, 'veneer'); box('furn2', tx, ty, z0 + 0.36, 0.2, 0.6, 0.72, 'steel')
        for d in (-0.5, 0.5):
            chair('furn2', tx + d, ty - 0.75, z0, 0.0); chair('furn2', tx + d, ty + 0.75, z0, math.pi)
    # lounge north-west behind a glass wall
    glass(span(0.25, 5.5)[0], 9.6, z0 + 1.5, 5.25, 0.03, 3.0)
    glass(span(6.5, 7.0)[0], 9.6, z0 + 1.5, 0.5, 0.03, 3.0)
    box('walls', 6.0, 9.6, z0 + 2.75, 1.0, 0.05, 0.5, 'alu')
    sofa('furn2', 2.2, 12.6, z0, math.pi, w=2.4, fab='teal'); sofa('furn2', 4.6, 11.2, z0, -math.pi / 2, fab='fgrey')
    box('furn2', 2.3, 11.2, z0 + 0.22, 1.2, 0.7, 0.44, 'veneer')
    # glass screen north-east of the atrium (on the drone's way to the target)
    glass(span(12.0, 15.0)[0], 8.3, z0 + 1.5, 3.0, 0.03, 3.0)
    # TARGET ROOM (north-east): glass front with an open doorway, solid west wall, landing pad
    wall_x('walls', 12.8, 9.4, 13.75, z0, CLEAR, 'brick', t=0.2)
    glass(span(12.9, 14.6)[0], 9.4, z0 + 1.5, 1.7, 0.03, 3.0)
    box('walls', span(14.6, 17.75)[0], 9.4, z0 + 2.75, 3.15, 0.05, 0.5, 'alu')
    _n[0] += 1
    add('target', f'<visual name="pad"><pose>15.5 11.8 {z0 + 0.015:.3f} 0 0 0</pose><geometry><box><size>1.6 1.6 0.01</size></box></geometry>{M["pad"]}</visual>')
    box('target', 15.5, 13.55, z0 + 2.4, 2.0, 0.04, 0.3, 'sign', col=False)
    plant('furn2', 13.3, 13.3, z0, 1.3); plant('furn2', 17.3, 13.3, z0, 1.3)
    shelf('furn2', 17.55, 11.0, z0, math.pi / 2, w=1.6, h=1.2)
    for (px, py) in ((6.6, 4.6), (12.45, 9.1)):
        plant('furn2', px, py, z0, 1.2)
    art('walls', 12.68, 11.6, z0 + 1.6, -math.pi / 2, 5)
    art('walls', 9.0, 13.73, z0 + 1.6, 0.0, 6)
    art('walls', 14.3, 1.4, z0 + 1.6, math.pi / 2, 7)


# ---------------------------------------------------------------- suspended ceilings (2 m tiles, 0.6 m grid)
for k in range(TOP + 1):
    if A.cutaway is not None and k == TOP:
        continue
    zc = k * FH + CLEAR - 0.004
    for (x0, x1, y0, y1) in rects_minus((0.25, 17.75, 0.25, 13.75), [ATR, (14.4, 18, 0.25, 4.45)]):
        for xa in np.arange(x0, x1 - 1e-6, 2.0):
            for ya in np.arange(y0, y1 - 1e-6, 2.0):
                xb, yb = min(xa + 2, x1), min(ya + 2, y1)
                box(f'ceil{k}', (xa + xb) / 2, (ya + yb) / 2, zc, xb - xa, yb - ya, 0.008, 'ceil', col=False)


# ---------------------------------------------------------------- hinged doors (open), frames
def door_frame_y(model, y, xa, xb, z0, swing):
    """Door in a wall along x (wall at y), opening xa..xb; leaf hinged at xa, swung 90 deg towards +y (swing=1) or -y."""
    w = xb - xa
    box(model, xa - 0.03, y, z0 + 1.05, 0.06, 0.2, 2.1, 'veneer'); box(model, xb + 0.03, y, z0 + 1.05, 0.06, 0.2, 2.1, 'veneer')
    box(model, (xa + xb) / 2, y, z0 + 2.13, w + 0.12, 0.2, 0.06, 'veneer', col=False)
    box(model, xa + 0.04, y + swing * (w / 2 + 0.1), z0 + 1.03, 0.045, w - 0.05, 2.04, 'veneer')
    box(model, xa + 0.09, y + swing * (w - 0.15), z0 + 1.0, 0.05, 0.12, 0.03, 'steel', col=False)


def door_frame_x(model, x, ya, yb, z0, swing):
    w = yb - ya
    box(model, x, ya - 0.03, z0 + 1.05, 0.2, 0.06, 2.1, 'veneer'); box(model, x, yb + 0.03, z0 + 1.05, 0.2, 0.06, 2.1, 'veneer')
    box(model, x, (ya + yb) / 2, z0 + 2.13, 0.2, w + 0.12, 0.06, 'veneer', col=False)
    box(model, x + swing * (w / 2 + 0.1), ya + 0.04, z0 + 1.03, w - 0.05, 0.045, 2.04, 'veneer')


for k in range(TOP + 1):
    z0 = k * FH
    if k < 2:
        door_frame_x('doors', 14.42, 0.5, 1.6, z0, -1)
    else:
        door_frame_x('doors', 14.42, 2.9, 4.0, z0, -1)
    if k == 1:
        door_frame_y('doors', 4.35, 14.6, 16.2, z0, 1)
    if k == 2:
        door_frame_y('doors', 4.35, 16.3, 17.7, z0, 1)
    box('signs', 14.3, 1.05 if k < 2 else 3.45, z0 + 2.4, 0.03, 0.42, 0.17, 'exit', col=False)
    cyl('details', 14.25, 2.2 if k < 2 else 2.4, z0 + 0.45, 0.08, 0.55, 'red')                      # extinguisher
    cyl('details', 14.25, 2.2 if k < 2 else 2.4, z0 + 0.78, 0.025, 0.12, 'black', col=False)
if TOP >= 1:
    door_frame_y('doors', 10.5, 13.0, 14.6, FH, 1)                                                # kitchen


# ---------------------------------------------------------------- office details
def wall_item(model, x, y, z, yaw, w, h, m):
    _n[0] += 1
    add(model, f'<visual name="wi{_n[0]}"><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.4f}</pose>'
               f'<geometry><box><size>{w:.3f} 0.03 {h:.3f}</size></box></geometry>{M[m]}</visual>')


def clock(model, x, y, z, yaw):
    _n[0] += 1
    add(model, f'<visual name="ck{_n[0]}"><pose>{x:.3f} {y:.3f} {z:.3f} {math.pi / 2:.4f} 0 {yaw:.4f}</pose>'
               f'<geometry><cylinder><radius>0.17</radius><length>0.04</length></cylinder></geometry>{M["clock"]}</visual>')


def bin_(model, x, y, z0):
    cyl(model, x, y, z0 + 0.2, 0.15, 0.4, 'steel')


if TOP >= 0:
    wall_item('details', 5.96, 11.8, 1.5, math.pi / 2, 1.8, 1.0, 'wb')                     # meeting room whiteboard
    wall_item('details', 0.4, 11.8, 1.5, math.pi / 2, 1.6, 0.9, 'tv')
    clock('details', 9.0, 9.17, 2.3, 0.0)
    cyl('details', 0.6, 9.0, 0.9, 0.025, 1.8, 'black'); sphere('details', 0.6, 9.0, 1.8, 0.08, 'black', col=False)
    for (bx, by) in ((12.6, 5.3), (5.0, 7.6)):
        bin_('details', bx, by, 0.0)
    box('details', 16.2, 10.0, 0.5, 0.4, 0.4, 1.0, 'white'); cyl('details', 16.2, 10.0, 1.15, 0.13, 0.3, 'leaf3', col=False)   # water cooler
    _n[0] += 1
    add('details', f'<visual name="rug{_n[0]}"><pose>3.1 1.9 0.014 0 0 0</pose><geometry><box><size>3.4 2.4 0.01</size></box></geometry>{M["rug_a"]}</visual>')
if TOP >= 1:
    z0 = FH
    wall_item('details', 11.5, 12.1, z0 + 1.5, -math.pi / 2, 1.8, 1.0, 'wb')
    wall_item('details', 0.4, 12.2, z0 + 1.5, math.pi / 2, 1.6, 0.9, 'tv')
    box('details', 13.6, 3.6, z0 + 0.5, 0.7, 0.6, 1.0, 'white'); box('details', 13.6, 3.6, z0 + 1.02, 0.6, 0.5, 0.05, 'black')   # printer
    box('details', 17.4, 10.9, z0 + 1.08, 0.3, 0.35, 0.36, 'black')                                                       # coffee machine
    clock('details', 4.0, 13.7, z0 + 2.3, 0.0)
    for (bx, by) in ((4.6, 1.0), (4.6, 7.2), (12.2, 0.8)):
        bin_('details', bx, by, z0)
    _n[0] += 1
    add('details', f'<visual name="rug{_n[0]}"><pose>16.2 6.0 {z0 + 0.014:.3f} 0 0 0</pose><geometry><box><size>2.6 2.2 0.01</size></box></geometry>{M["rug_b"]}</visual>')
if TOP >= 2:
    z0 = 2 * FH
    clock('details', 9.0, 13.7, z0 + 2.3, 0.0)
    wall_item('details', 17.7, 12.2, z0 + 1.6, -math.pi / 2, 1.2, 0.7, 'tv')
    _n[0] += 1
    add('details', f'<visual name="rug{_n[0]}"><pose>2.8 11.8 {z0 + 0.014:.3f} 0 0 0</pose><geometry><box><size>3.6 2.6 0.01</size></box></geometry>{M["rug_a"]}</visual>')

# ---------------------------------------------------------------- street, parking, cars, neighbours, hedges
for i in range(-5, 8):
    box('street', i * 6.0 + 3, -11.0, 0.006, 6.0, 6.0, 0.01, 'road', col=False)
box('street', 9, -7.4, 0.05, 78, 1.2, 0.1, 'paving')
for (cx, cy, sx, sy) in ((24.0, 7.0, 10.0, 16.0),):
    box('street', cx, cy, 0.006, sx, sy, 0.01, 'asphalt', col=False)
for b in range(5):
    box('street', 19.5, 1.5 + b * 2.8, 0.013, 0.1, 0.1, 0.005, 'white', col=False)
    box('street', 22.0, 1.5 + b * 2.8 - 1.4, 0.013, 5.0, 0.08, 0.005, 'white', col=False)


def car(cx, cy, yaw, m):
    c, s_ = math.cos(yaw), math.sin(yaw)
    box('cars', cx, cy, 0.55, 4.3, 1.8, 0.6, m, yaw=yaw)
    box('cars', cx - c * 0.3, cy - s_ * 0.3, 1.1, 2.2, 1.6, 0.55, m, yaw=yaw)
    box('cars', cx - c * 0.3, cy - s_ * 0.3, 1.1, 2.15, 1.62, 0.45, 'screen', yaw=yaw, col=False)
    for dx in (-1.35, 1.35):
        for dy in (-0.82, 0.82):
            cyl('cars', cx + c * dx - s_ * dy, cy + s_ * dx + c * dy, 0.34, 0.34, 0.24, 'tyre', roll=math.pi / 2)


for (cx, cy, m) in ((22.5, 2.9, 'car_red'), (22.5, 5.7, 'car_white'), (22.5, 11.3, 'car_blue'), (27.0, 8.5, 'car_grey')):
    car(cx, cy, 0.0 if cx < 25 else math.pi, m)
car(-6.0, -10.0, 0.0, 'car_grey'); car(14.0, -12.0, math.pi, 'car_white')
for x in (-8.0, 4.0, 16.0, 28.0):
    cyl('street', x, -7.6, 2.5, 0.06, 5.0, 'steel'); box('street', x, -7.0, 5.0, 0.3, 1.2, 0.1, 'steel', col=False)
    box('street', x, -6.6, 4.94, 0.22, 0.4, 0.03, 'lamp', col=False)
for (cx, cy, sx, sy) in ((-1.2, 7.0, 0.8, 14.0), (9.0, 15.2, 18.0, 0.8)):
    box('street', cx, cy, 0.5, sx, sy, 1.0, 'hedge')
for (cx, cy, sx, sy, h) in ((-26.0, 8.0, 14.0, 22.0, 12.0), (44.0, -1.0, 14.0, 16.0, 9.0), (10.0, 34.0, 30.0, 12.0, 15.0)):
    box('street', cx, cy, h / 2, sx, sy, h, 'facade')
    box('street', cx, cy, h + 0.15, sx + 0.3, sy + 0.3, 0.3, 'conc', col=False)

# ---------------------------------------------------------------- people (animated actors) and their collision bodies
ACT = 'https://fuel.gazebosim.org/1.0/mingfei/models/actor/1/files/meshes'   # Gazebo downloads and caches it
DYN = {'world': A.name, 'walkers': {}, 'bots': {}, 'sliders': {}}
actors = ''


def walker(name, k, pts, speed=1.0, turn=0.8):
    """Walk the closed loop pts (on floor k) at speed, turning on the spot at corners. Writes waypoints for the driver."""
    z = k * FH + 1.0; t = 0.0; wps = []
    loop = pts + [pts[0]]
    yaw0 = math.atan2(loop[1][1] - loop[0][1], loop[1][0] - loop[0][0])
    wps.append((t, loop[0][0], loop[0][1], yaw0))
    for a, b in zip(loop, loop[1:]):
        yaw = math.atan2(b[1] - a[1], b[0] - a[0])
        if abs(yaw - wps[-1][3]) > 1e-3:
            t += turn; wps.append((t, a[0], a[1], yaw))
        t += math.hypot(b[0] - a[0], b[1] - a[1]) / speed; wps.append((t, b[0], b[1], yaw))
    t += turn; wps.append((t, loop[0][0], loop[0][1], yaw0))
    xml = ''.join(f'<waypoint><time>{tt:.2f}</time><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yw:.4f}</pose></waypoint>' for tt, x, y, yw in wps)
    global actors
    actors += (f'<actor name="{name}"><skin><filename>{ACT}/walk.dae</filename><scale>1.0</scale></skin>'
               f'<animation name="walk"><filename>{ACT}/walk.dae</filename><interpolate_x>true</interpolate_x></animation>'
               f'<script><loop>true</loop><delay_start>0</delay_start><auto_start>true</auto_start>'
               f'<trajectory id="0" type="walk">{xml}</trajectory></script></actor>\n')
    DYN['walkers'][name] = {'floor_z': k * FH, 'wps': [list(w) for w in wps]}
    add(f'pc_{name}', f'<collision name="c"><pose>0 0 0.9 0 0 0</pose><geometry><cylinder><radius>0.25</radius><length>1.8</length></cylinder></geometry></collision>')
    DYN['walkers'][name]['proxy'] = f'pc_{name}'


def still(name, k, x, y, yaw, anim='stand', dz=1.0):
    global actors
    z = k * FH + dz
    DYN.setdefault('still', []).append([name, x, y, k * FH, 1.3 if anim == 'sitting' else 1.8])   # S28
    actors += (f'<actor name="{name}"><skin><filename>{ACT}/{anim}.dae</filename><scale>1.0</scale></skin>'
               f'<animation name="{anim}"><filename>{ACT}/{anim}.dae</filename><interpolate_x>true</interpolate_x></animation>'
               f'<script><loop>true</loop><delay_start>0</delay_start><auto_start>true</auto_start><trajectory id="0" type="{anim}">'
               f'<waypoint><time>0</time><pose>{x} {y} {z} 0 0 {yaw}</pose></waypoint>'
               f'<waypoint><time>8</time><pose>{x} {y} {z} 0 0 {yaw}</pose></waypoint></trajectory></script></actor>\n')
    add('people_static', f'<collision name="c_{name}"><pose>{x} {y} {k * FH + 0.9} 0 0 0</pose><geometry><cylinder><radius>0.25</radius><length>1.8</length></cylinder></geometry></collision>')


if not A.no_people:
    if TOP >= 0:
        walker('walker_lobby', 0, [(1.7, 4.2), (5.6, 4.2), (5.6, 8.3), (1.7, 8.3)], speed=0.9)
        walker('walker_atrium', 0, [(6.8, 3.0), (11.2, 3.0)], speed=1.0)
        still('receptionist', 0, 3.5, 6.95, -1.5708, 'stand')
        still('talker_a', 0, 14.0, 12.9, 0.3, 'talk_a'); still('talker_b', 0, 14.8, 13.15, -2.8, 'talk_b')
    if TOP >= 1:
        walker('walker_f1_aisle', 1, [(5.6, 1.0), (5.6, 9.8)], speed=1.0)
        walker('walker_f1_east', 1, [(11.8, 3.0), (11.8, 10.0)], speed=0.8)
        still('worker_f1', 1, 3.4, 0.75, 1.5708, 'sitting', dz=0.62)
    if TOP >= 2:
        walker('walker_f2_target', 2, [(14.6, 8.85), (17.3, 8.85)], speed=0.7)
        walker('walker_f2_atrium', 2, [(11.6, 4.0), (11.6, 9.0)], speed=0.9)
        walker('walker_f2_library', 2, [(1.3, 1.0), (1.3, 8.5)], speed=0.8)
        still('reader_f2', 2, 2.5, 2.25, 1.5708, 'sitting', dz=0.62)


# ---------------------------------------------------------------- moving obstacles: delivery robots and sliding glass doors
def bot(name, k, path, speed=0.5):
    add(name, f'<collision name="c"><pose>0 0 0.5 0 0 0</pose><geometry><box><size>0.6 0.5 1.0</size></box></geometry></collision>')
    for (x, y, z, sx, sy, sz, m) in ((0, 0, 0.2, 0.62, 0.52, 0.22, 'black'), (0, 0, 0.62, 0.56, 0.48, 0.64, 'botwhite'),
                                     (0.285, 0, 0.75, 0.01, 0.34, 0.22, 'tv'), (0, 0, 0.97, 0.5, 0.44, 0.06, 'mustard')):
        _n[0] += 1
        add(name, f'<visual name="v{_n[0]}"><pose>{x} {y} {z} 0 0 0</pose><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>{M[m]}</visual>')
    _n[0] += 1
    add(name, f'<visual name="v{_n[0]}"><pose>0.15 0 1.06 0 0 0</pose><geometry><cylinder><radius>0.06</radius><length>0.08</length></cylinder></geometry>{M["black"]}</visual>')
    for dx in (-0.2, 0.2):
        for dy in (-0.27, 0.27):
            _n[0] += 1
            add(name, f'<visual name="v{_n[0]}"><pose>{dx} {dy} 0.1 1.5708 0 0</pose><geometry><cylinder><radius>0.1</radius><length>0.05</length></cylinder></geometry>{M["tyre"]}</visual>')
    DYN['bots'][name] = {'floor_z': k * FH, 'path': path, 'speed': speed}


def slider(name, k, cx, cy, sx, sy, open_dx, open_dy, period=20.0, phase=0.0, handle=True):
    z = k * FH + 1.25
    add(name, f'<visual name="g"><pose>0 0 0 0 0 0</pose><geometry><box><size>{sx} {sy} 2.5</size></box></geometry><transparency>0.62</transparency>'
              f'<visibility_flags>{GLASS_FLAG}</visibility_flags>{GLASS_M}<cast_shadows>false</cast_shadows></visual>'
              f'<collision name="c"><geometry><box><size>{sx} {sy} 2.5</size></box></geometry></collision>')
    for o in (-0.5, 0.5):
        ex = o * sx if sx > sy else 0; ey = o * sy if sy > sx else 0
        add(name, f'<visual name="e{o}"><pose>{ex} {ey} 0 0 0 0</pose><geometry><box><size>0.04 0.04 2.5</size></box></geometry>'
                  f'<visibility_flags>{GLASS_FLAG}</visibility_flags>{M["alu"]}</visual>')
    if handle:
        add(name, f'<visual name="h"><pose>{0.35 * sx if sx > sy else 0} {0.35 * sy if sy > sx else 0} 0 0 0 0</pose><geometry><box><size>0.03 0.03 0.4</size></box></geometry>{M["steel"]}</visual>')
    DYN['sliders'][name] = {'closed': [cx, cy, z], 'open': [open_dx, open_dy, 0.0], 'period': period, 'phase': phase}


if not A.no_people:
    if TOP >= 0:
        bot('bot_ground', 0, [(7.6, 1.4), (11.4, 1.4)], 0.45)
        slider('slide_meet0', 0, 5.1, 9.53, 1.0, 0.03, 0.95, 0.0, 18.0, 0.0)
        slider('slide_entrance_l', 0, 3.7, 0.125, 1.6, 0.03, -1.6, 0.0, 14.0, 3.0, handle=False)
        slider('slide_entrance_r', 0, 5.3, 0.125, 1.6, 0.03, 1.6, 0.0, 14.0, 3.0, handle=False)
    if TOP >= 1:
        bot('bot_f1', 1, [(7.0, 1.45), (13.4, 1.45)], 0.5)
        slider('slide_meet1a', 1, 4.5, 10.53, 1.0, 0.03, -0.95, 0.0, 20.0, 5.0)
        slider('slide_meet1b', 1, 9.5, 10.53, 1.0, 0.03, -0.95, 0.0, 22.0, 11.0)
    if TOP >= 2:
        bot('bot_f2', 2, [(5.0, 1.45), (13.4, 1.45)], 0.5)
        slider('slide_lounge2', 2, 6.0, 9.63, 1.0, 0.03, 0.95, 0.0, 16.0, 7.0)

# ---------------------------------------------------------------- lights
lights = f'<light type="directional" name="sun"><cast_shadows>{"false" if A.lite else "true"}</cast_shadows><pose>0 0 30 0 0 0</pose>' \
         '<diffuse>0.95 0.92 0.85 1</diffuse><specular>0.3 0.3 0.3 1</specular><direction>-0.45 0.35 -0.82</direction></light>\n'
for k in range(TOP + 1):
    for (lx, ly) in (((9.0, 7.0),) if A.lite else ((3.5, 3.5), (3.5, 11.0), (14.5, 7.0), (9.0, 11.8))):
        lights += (f'<light type="point" name="L{k}_{lx}_{ly}"><pose>{lx} {ly} {k * FH + 2.7} 0 0 0</pose>'
                   '<diffuse>0.55 0.53 0.5 1</diffuse><specular>0.1 0.1 0.1 1</specular>'
                   '<attenuation><range>12</range><constant>0.6</constant><linear>0.08</linear><quadratic>0.01</quadratic></attenuation>'
                   '<cast_shadows>false</cast_shadows></light>\n')

# ---------------------------------------------------------------- photo cameras (previews only)
photos = ''
if A.photos:
    views = {
        'ext_sw': (-11, -10, 13, 0, 0.42, 0.72), 'ext_ne': (30, 25, 15, 0, 0.42, -2.45),
        'lobby': (1.0, 1.0, 1.7, 0, 0.05, 0.75), 'atrium_up': (9.0, 6.0, 1.2, 0, -1.05, 1.57),
        'f1_office': (13.6, 1.2, FH + 1.9, 0, 0.18, 2.55), 'f2_target': (11.8, 4.6, 2 * FH + 1.9, 0, 0.2, 0.95),
        'plan': (9, 7, 26, 0, 1.5707, 1.5707), 'cut_iso': (-8, -9, 19, 0, 0.62, 0.72),
    }
    if A.views:
        views = {k: v for k, v in views.items() if k in A.views.split(',')}
    W_, H_ = A.res.split()
    for nm, (x, y, z, r, p, yw) in views.items():
        photos += (f'<model name="cam_{nm}"><static>true</static><pose>{x} {y} {z} {r} {p} {yw}</pose><link name="l">'
                   f'<sensor name="s_{nm}" type="camera"><update_rate>{A.rate}</update_rate><always_on>1</always_on><camera>'
                   f'<horizontal_fov>{1.5 if nm not in ("ext_sw", "ext_ne", "cut_iso") else 1.0}</horizontal_fov>'
                   f'<image><width>{W_}</width><height>{H_}</height></image><clip><near>0.1</near><far>200</far></clip>'
                   f'<save enabled="true"><path>{A.photos}/{nm}</path></save></camera></sensor></link></model>\n')

# ---------------------------------------------------------------- write
models = ''
for name, xs in parts.items():
    body = ''.join(xs)
    if not body:
        continue
    pose = ''
    if name in DYN['sliders']:
        pose = '<pose>' + ' '.join(f'{v:.3f}' for v in DYN['sliders'][name]['closed']) + ' 0 0 0</pose>'
    elif name in DYN['bots']:
        b = DYN['bots'][name]; pose = f"<pose>{b['path'][0][0]} {b['path'][0][1]} {b['floor_z']:.3f} 0 0 0</pose>"
    elif name in {w['proxy'] for w in DYN['walkers'].values()}:
        w = [v for v in DYN['walkers'].values() if v['proxy'] == name][0]; pose = f"<pose>{w['wps'][0][1]} {w['wps'][0][2]} {w['floor_z']:.3f} 0 0 0</pose>"
    models += f'<model name="{name}"><static>true</static>{pose}<link name="link">{body}</link></model>\n'

sdf = f'''<?xml version="1.0" ?>
<!--
  tower3: three-floor office building with interior glass (Stage 27). Generated by make_tower3.py.
  Footprint x 0..18, y 0..14 m; finished floors at z 0, 3.2, 6.4; roof 9.6. Atrium x 7..11, y 5..9 under a
  glass skylight. Glass visuals carry visibility flag 0x2 (robot cameras mask it out). Target pad (15.5, 11.8, 6.4).
-->
<sdf version="1.9">
  <world name="{A.name}">
    <physics name="1ms" type="ignored"><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-air-pressure-system" name="gz::sim::systems::AirPressure"/>
    <plugin filename="gz-sim-air-speed-system" name="gz::sim::systems::AirSpeed"/>
    <plugin filename="gz-sim-magnetometer-system" name="gz::sim::systems::Magnetometer"/>
    <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
    <scene><ambient>0.42 0.42 0.44 1</ambient><background>0.62 0.76 0.92 1</background><grid>false</grid>
      {'' if A.lite else '<sky></sky>'}<shadows>{'false' if A.lite else 'true'}</shadows></scene>
    <gravity>0 0 -9.8</gravity><magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>
    <atmosphere type="adiabatic"/>
    <spherical_coordinates><surface_model>EARTH_WGS84</surface_model><world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>47.397971057728974</latitude_deg><longitude_deg>8.546163739800146</longitude_deg><elevation>0</elevation>
      <heading_deg>0</heading_deg></spherical_coordinates>
{lights}{models}{actors}{photos}  </world>
</sdf>
'''
open(A.out, 'w').write(sdf)
json.dump(DYN, open(A.out.replace('.sdf', '_dyn.json'), 'w'), indent=1)
nv = sdf.count('<visual'); nc = sdf.count('<collision')
print(f'wrote {A.out}: {nv} visuals, {nc} collisions, {len(sdf) // 1024} KB')
