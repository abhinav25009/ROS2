#!/usr/bin/env python3
"""Self-tests for the Stage 29-30 additions (no simulator needed):
  crossing.py (S29e)      lane fit and a safe window on a pacing walker
  depth_people.py (S30d)  a walking person is confirmed, a wall and a standing pillar are not
  portfolio (S30a)        a doubtful contact expires; a second contact confirms it
  portfolio (S30b)        a walking lane blocks a capsule on the person's layers only
  portfolio (S30c)        two contacts at different heights mark a surface full height
  planner_3d (S30c)       the voxel planner flies under a hanging pane the three layers cannot pass
Run from planners/:  python3 ahppa/selftest_s30.py"""
import math
import os
import subprocess
import sys
from types import SimpleNamespace as NS

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))
os.environ.setdefault('AHPPA_V3', '1')
import numpy as np  # noqa: E402

FAILS = []


def check(name, ok):
    print(f"  {'PASS' if ok else 'FAIL'}  {name}")
    if not ok:
        FAILS.append(name)


# ---- S29e crossing
import crossing as CX  # noqa: E402
smp, s, d = [], 0.0, 1
for k in range(200):
    t = k * 0.2
    s += d * 0.7 * 0.2
    if s > 2.2 or s < -2.2:
        d = -d
    smp.append((t, 10.0 + s, 5.0))
m = CX.lane_model(smp)
check('crossing: lane fitted, speed within 0.15 m/s', m is not None and abs(m['v'] - 0.7) < 0.15)

# ---- S30d depth person detector
import depth_people as DP  # noqa: E402
rng = np.random.default_rng(0)


def person(x, y, h=1.75, n=300):
    z = rng.uniform(0.05, h, n)
    a = rng.uniform(0, 2 * math.pi, n)
    return np.c_[x + 0.22 * np.cos(a), y + 0.22 * np.sin(a), z]


trk, out = DP.MovingTracker(), []
for k in range(30):
    t = k * 0.2
    wx = rng.uniform(0, 6, 1500)
    P = np.vstack([person(1 + 0.7 * t, 1.5), person(4.0, 0.5), np.c_[wx, np.full_like(wx, 3.0), rng.uniform(0, 2.8, 1500)]])
    out = trk.step(t, DP.blobs(P, 0.0))
check('depth people: walker confirmed, pillar and wall ignored',
      len(out) == 1 and abs(out[0][3] - 1.5) < 0.2 and out[0][1] == 'person')

# ---- portfolio (S30a, S30b, S30c)
import portfolio as PF  # noqa: E402
T = [0.0]
PF.CLOCK = lambda: T[0]
PF.MEMORY.clear()
PF.report_stuck(1, 0, 1, 0, 'fast', doubt=True)
T[0] = 25
PF.memory_segments()
check('doubt: unconfirmed doubtful contact expires', len(PF.MEMORY) == 0)
PF.report_stuck(1, 0, 1, 0, 'fast', doubt=True)
T[0] = 30
PF.report_stuck(1.3, 0.2, 1, 0, 'fast', doubt=True)
T[0] = 90
PF.memory_segments()
check('doubt: confirmed contacts stay', len(PF.MEMORY) == 2 and not any(q['doubt'] for q in PF.MEMORY))

PF.MEMORY.clear()
PF.LAST_Z = 0.9
PF.report_stuck(2, 2, 1, 0, 'impact')
PF.LAST_Z = 2.0
PF.report_stuck(2, 2.5, 1, 0, 'impact')
PF._slab_full_mark()
check('slab: contacts at two heights mark the surface full height', all(q.get('full') for q in PF.MEMORY))
PF.MEMORY.clear()

cls = [v for v in vars(PF).values() if isinstance(v, type) and hasattr(v, '_apply_lanes')][0]
o = NS(resolution=0.1, height=100, width=100, origin_x=0.0, origin_y=0.0, safety_margin_m=0.3)
o.layer_grids = [np.zeros((100, 100), np.uint8) for _ in PF.Z_LAYERS]
o._grids = np.zeros((len(PF.Z_LAYERS), 100, 100), bool)
PF.LANES[:] = [dict(x0=2, y0=5, x1=8, y1=5, r=0.6, z0=0.0, h=1.8, until=T[0] + 100, name='w')]
cls._apply_lanes(o, 1, 1, 9, 9)
low = [i for i, z in enumerate(PF.Z_LAYERS) if z <= 2.3]
high = [i for i, z in enumerate(PF.Z_LAYERS) if z > 2.4]
check('lanes: capsule blocked on the walker\'s layers only',
      all(o.layer_grids[i][50, 50] for i in low) and not any(o.layer_grids[i].any() for i in high))
PF.LANES.clear()

# ---- S30c voxel planner (separate process: Z_LAYERS is fixed at import)
code = r'''
import os, sys, numpy as np
from types import SimpleNamespace as NS
sys.path.insert(0, sys.argv[1])
import planners.planner_3d as P
class Oct:
    is_ready = True
    def __init__(s, p): s.voxel_centers = p; s.num_voxels = len(p)
    def is_column_clear(s, *a, **k): return True
pts = [(5.0, y, z) for y in np.arange(0, 6, 0.1) for z in np.arange(1.25, 2.8, 0.1)]
pts += [(x, w, z) for x in np.arange(0, 10, 0.1) for w in (-0.05, 6.05) for z in np.arange(0.1, 2.8, 0.1)]
pts += [(x, y, 2.85) for x in np.arange(0, 10, 0.1) for y in np.arange(0, 6, 0.1)]
info = NS(resolution=0.1, width=100, height=62, origin=NS(position=NS(x=0.0, y=-0.1)))
pl = P.MultiLayerPlanner(NS(info=info, data=[0] * 6200), Oct(np.array(pts)), safety_margin=0.3)
path = pl.plan(1, 3, 9, 3, P.DEFAULT_LAYER, P.DEFAULT_LAYER)
print('RESULT', 'none' if not path else min(p[2] for p in path))
'''
root = os.path.dirname(os.path.dirname(HERE))
env = dict(os.environ)
env.pop('AHPPA_ZLAYERS', None)
r_vox = subprocess.run([sys.executable, '-c', code, root], capture_output=True, text=True, env=dict(env, AHPPA_VOXEL='1'))
r_lay = subprocess.run([sys.executable, '-c', code, root], capture_output=True, text=True, env=dict(env, AHPPA_VOXEL='0'))
rv = [ln for ln in r_vox.stdout.splitlines() if ln.startswith('RESULT')]
rl = [ln for ln in r_lay.stdout.splitlines() if ln.startswith('RESULT')]
check('voxel planner: passes under a hanging pane (min height < 1.2 m)',
      bool(rv) and rv[0].split()[1] != 'none' and float(rv[0].split()[1]) < 1.2)
check('three fixed layers: no path under the same pane', bool(rl) and rl[0].split()[1] == 'none')

print(f"\n{'ALL PASS' if not FAILS else 'FAILED: ' + ', '.join(FAILS)}")
sys.exit(1 if FAILS else 0)
