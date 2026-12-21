#!/usr/bin/env python3
"""Stage-1 test worlds: unseen and thin obstacles in the glass_test room.
  python3 make_worlds.py OUT_DIR"""
import os, re, sys
OUT = sys.argv[1]
TPL = open(os.path.join(OUT, 'glass_test.sdf')).read()
head = TPL[:TPL.index('    <!-- THE GLASS')]
head = head[head.index('<sdf'):]

def ghost(name, x, y, sx, sy, mark=True):
    """collision-only box (invisible to depth cameras) + thin red floor marker"""
    m = (f'<visual name="v_{name}_mark"><pose>{x} {y} 0.002 0 0 0</pose><geometry><box><size>{max(sx,0.06)} {max(sy,0.06)} 0.004</size></box></geometry>'
         f'<material><ambient>1 0 0 1</ambient><diffuse>1 0 0 1</diffuse></material></visual>') if mark else ''
    return (f'<collision name="c_{name}"><pose>{x} {y} 1.4 0 0 0</pose><geometry><box><size>{sx} {sy} 2.8</size></box></geometry></collision>{m}')

def solid(name, x, y, sx, sy, h=2.8, col='0.55 0.55 0.6'):
    return (f'<collision name="c_{name}"><pose>{x} {y} {h/2} 0 0 0</pose><geometry><box><size>{sx} {sy} {h}</size></box></geometry></collision>'
            f'<visual name="v_{name}"><pose>{x} {y} {h/2} 0 0 0</pose><geometry><box><size>{sx} {sy} {h}</size></box></geometry>'
            f'<material><ambient>{col} 1</ambient><diffuse>{col} 1</diffuse></material></visual>')

def post(name, x, y, r, h=2.8, visual=True):
    v = (f'<visual name="v_{name}"><pose>{x} {y} {h/2} 0 0 0</pose><geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry>'
         f'<material><ambient>0.3 0.3 0.3 1</ambient><diffuse>0.3 0.3 0.3 1</diffuse></material></visual>') if visual else ''
    return f'<collision name="c_{name}"><pose>{x} {y} {h/2} 0 0 0</pose><geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry></collision>{v}'

def model(name, body):
    return f'    <model name="{name}">\n      <static>true</static>\n      <link name="link">\n        {body}\n      </link>\n    </model>\n'

def span(a, b):            # centre and length of an interval
    return (a + b) / 2, b - a

W = {}
# 1. glass door in a solid wall: door y 0..1.4 is glass, open door y 4.6..6.0
cy1, l1 = span(-2.8, 0.0); cy2, l2 = span(1.4, 4.6); cy3, l3 = span(6.0, 6.8)
W['glass_door'] = ('Solid wall at x = 4 with a glass door (y 0..1.4, invisible) and an open door (y 4.6..6.0). Goal (8, 0.7).',
    model('wall', solid('w1', 4, cy1, 0.2, l1) + solid('w2', 4, cy2, 0.2, l2) + solid('w3', 4, cy3, 0.2, l3)) +
    model('glass_pane', ghost('door', 4, 0.7, 0.05, 1.4)))
# 2. two panes in series, gaps at opposite ends
a, la = span(-2.8, 4.2); b, lb = span(-0.2, 6.8)
W['two_panes'] = ('Two glass panes: x = 3 (gap y 4.2..6.8) and x = 6 (gap y -2.8..-0.2). Goal (8.5, 2).',
    model('glass_pane', ghost('pane_a', 3, a, 0.05, la) + ghost('pane_b', 6, b, 0.05, lb)))
# 3. railing: 5 cm posts every 0.12 m (visible but thin), gap y 4.5..6.8
ys = [round(-2.75 + 0.12 * i, 3) for i in range(int((4.5 + 2.75) / 0.12) + 1)]
W['railing'] = (f'Railing of {len(ys)} posts (r 2.5 cm, 12 cm apart, visible but thin) at x = 4, gap y 4.5..6.8. Goal (8, 0).',
    model('railing', ''.join(post(f'p{i}', 4, y, 0.025) for i, y in enumerate(ys))))
# 4. netting: collision-only panel + sparse thin visual strands (partial returns)
c, l = span(-2.8, 4.5)
strands = ''.join(post(f's{i}', 4, round(-2.8 + 0.25 * i, 3), 0.004) for i in range(int((4.5 + 2.8) / 0.25) + 1))
horiz = ''.join(f'<visual name="h{k}"><pose>4 {c} {z} 0 0 0</pose><geometry><box><size>0.008 {l} 0.008</size></box></geometry>'
                f'<material><ambient>0.2 0.2 0.2 1</ambient><diffuse>0.2 0.2 0.2 1</diffuse></material></visual>'
                for k, z in enumerate([0.3 + 0.25 * j for j in range(10)]))
W['netting'] = ('Netting at x = 4 (y -2.8..4.5): collision-only panel with sparse 8 mm strands every 25 cm, so depth returns are partial. Gap y 4.5..6.8. Goal (8, 0).',
    model('netting', ghost('net', 4, c, 0.05, l) + strands + horiz))
# 5. L-shaped glass corner: pane x = 4 (y -2.8..2.5) + pane y = 2.5 (x 4..8)
c1, l1 = span(-2.8, 2.5); c2, l2 = span(4.0, 8.0)
W['glass_corner'] = ('L-shaped glass: x = 4 (y -2.8..2.5) and y = 2.5 (x 4..8). Way in: round the east end (x > 8). Goal (7, 0).',
    model('glass_pane', ghost('pane_x', 4, c1, 0.05, l1) + ghost('pane_y', c2, 2.5, l2, 0.05)))
# 6. control: visible clutter only
boxes = [('b1', 2.0, 0.5, 0.8, 0.8), ('b2', 4.5, -1.2, 1.0, 1.2), ('b3', 4.0, 2.6, 0.8, 1.6), ('b4', 6.3, 0.8, 0.6, 0.6),
         ('b5', 7.0, -1.8, 1.2, 0.6), ('b6', 6.0, 4.6, 1.4, 0.8)]
pil = [('pl1', 3.2, -0.6), ('pl2', 5.5, 2.0), ('pl3', 7.5, 3.4)]
W['clutter_room'] = ('Control: visible boxes and pillars only, nothing hidden. Any detected impact here is a false alarm. Goal (8, 2).',
    model('clutter', ''.join(solid(n, x, y, sx, sy, col='0.45 0.5 0.6') for n, x, y, sx, sy in boxes) +
          ''.join(post(n, x, y, 0.15) for n, x, y in pil)))

# 7. hidden railing: same posts, collision only (thin obstacle the cameras cannot see)
W['railing_hidden'] = (f'Railing of {len(ys)} collision-only posts (r 2.5 cm, 12 cm apart, invisible) at x = 4, gap y 4.5..6.8. Goal (8, 0).',
    model('railing', ''.join(post(f'p{i}', 4, y, 0.025, visual=False) for i, y in enumerate(ys)) +
          f'<visual name="v_rail_mark"><pose>4 {span(-2.8, 4.5)[0]} 0.002 0 0 0</pose><geometry><box><size>0.06 {span(-2.8, 4.5)[1]} 0.004</size></box></geometry>'
          '<material><ambient>1 0 0 1</ambient><diffuse>1 0 0 1</diffuse></material></visual>'))
# 8. sparse netting: collision-only panel, visible strands only every 1.5 m (gaps look passable to the planner)
sp = ''.join(post(f's{i}', 4, round(-2.8 + 1.5 * i, 3), 0.004) for i in range(int((4.5 + 2.8) / 1.5) + 1))
W['netting_sparse'] = ('Netting at x = 4 (y -2.8..4.5): collision-only panel, visible 8 mm strands only every 1.5 m, so the map shows gaps that are not there. Gap y 4.5..6.8. Goal (8, 0).',
    model('netting', ghost('net', 4, c, 0.05, l) + sp))

for name, (desc, body) in W.items():
    h = head.replace('<world name="glass_test">', f'<world name="{name}">')
    txt = f'<?xml version="1.0" ?>\n<!--\n  {name}: {desc}\n  Same room as glass_test (inner x -2.8..10.8, y -2.8..6.8, 2.8 m). Drone spawns at the origin.\n  Collision-only boxes are invisible to the depth cameras (like glass); red floor stripes mark them in renders.\n-->\n' + h + body + '  </world>\n</sdf>\n'
    open(os.path.join(OUT, name + '.sdf'), 'w').write(txt)
    print('wrote', name)
