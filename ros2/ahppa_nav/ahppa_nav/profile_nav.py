#!/usr/bin/env python3
"""profile_nav: time the AHPPA navigator's compute workloads, without ROS or a simulator.

  ros2 run ahppa_nav profile_nav [--reps N] [--json OUT]      (or: python3 -m ahppa_nav.profile_nav)

Run it on the target computer (Jetson, NUC, laptop) to see whether the navigator keeps its
20 Hz control loop and how long a replan takes there. The map is a synthetic room the size of
the glass worlds (12 x 10 m, 0.1 m voxels, walls + ceiling + a pane + clutter), so the numbers
are comparable across machines; the rates are the ones the navigator runs at in flight.

Workloads (per call):
  tick.safety      safety layer: clearance to map (3D band) + barriers, lead cap  every 50 ms tick
  tick.contact     Stage 2 learned contact detector, one 50 Hz sample + predict every 50 ms tick
  tick.mapdist     nearest mapped obstacle around the drone (2D grid BFS)         every 50 ms tick
  map.rebuild      3D voxel query rebuilt from the octomap cloud                  every 2 s
  plan.build       planner construction from a new projected map (layers, EDT)  every replan
  plan.v31         v3.1 plan across the room, 3 remembered barriers               every replan
"""
import argparse
import contextlib
import io
import json
import math
import os
import platform
import statistics
import sys
import time
from types import SimpleNamespace

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, 'planners', 'ahppa'))
os.environ.setdefault('AHPPA_PORTFOLIO', '1')
os.environ.setdefault('AHPPA_V3', '1')
os.environ.setdefault('AHPPA_LOG_DIR', os.path.join('/tmp', 'ahppa_profile_logs'))

import portfolio as P                                    # noqa: E402
from contact_model import ContactModel                   # noqa: E402
from safety import SafetyGuard                           # noqa: E402
from core.octomap_3d_query import OctoMap3DQuery         # noqa: E402

RES, W, H, X0, Y0 = 0.1, 120, 100, -2.0, -5.0


def room():
    """Voxel centres of a 12 x 10 x 2.8 m room: walls, ceiling, a 7 m pane at x=4 with a gap,
    and four clutter boxes. Returns (points Nx3, 2D occupancy list for the projected map)."""
    pts, occ = [], np.zeros((H, W), np.int8)
    xs, ys, zs = np.arange(X0, X0 + W * RES, RES), np.arange(Y0, Y0 + H * RES, RES), np.arange(0, 2.8, RES)

    def wall(x0, y0, x1, y1):
        n = int(max(abs(x1 - x0), abs(y1 - y0)) / RES) + 1
        for t in np.linspace(0, 1, n):
            x, y = x0 + t * (x1 - x0), y0 + t * (y1 - y0)
            pts.extend([x, y, z] for z in zs)
            r, c = int((y - Y0) / RES), int((x - X0) / RES)
            if 0 <= r < H and 0 <= c < W:
                occ[r, c] = 100
    xe, ye = X0 + (W - 1) * RES, Y0 + (H - 1) * RES
    for a in ((X0, Y0, xe, Y0), (xe, Y0, xe, ye), (xe, ye, X0, ye), (X0, ye, X0, Y0)):
        wall(*a)
    wall(4.0, -3.5, 4.0, 2.8)                                   # the pane (mapped here)
    for cx, cy in ((1.5, 2.5), (6.5, -2.0), (7.0, 3.0), (2.0, -3.0)):
        for dx in np.arange(-0.4, 0.41, RES):
            wall(cx + dx, cy - 0.4, cx + dx, cy + 0.4)
    pts += [[x, y, 2.85] for x in xs for y in ys]               # ceiling
    return np.asarray(pts, np.float32), occ


def grid_msg(occ):
    return SimpleNamespace(info=SimpleNamespace(resolution=RES, width=W, height=H,
                           origin=SimpleNamespace(position=SimpleNamespace(x=X0, y=Y0))),
                           data=occ.reshape(-1).tolist())


def timeit(fn, reps):
    fn()                                                       # warm-up
    out = []
    for _ in range(reps):
        t0 = time.perf_counter()
        fn()
        out.append((time.perf_counter() - t0) * 1e3)
    return out


def bfs_dist(occ, x, y, max_r=15):
    r0, c0 = int((y - Y0) / RES), int((x - X0) / RES)
    raw = occ > 50
    for rad in range(max_r):
        for dr in range(-rad, rad + 1):
            for dc in range(-rad, rad + 1):
                if abs(dr) != rad and abs(dc) != rad:
                    continue
                r, c = r0 + dr, c0 + dc
                if 0 <= r < H and 0 <= c < W and raw[r, c]:
                    return rad * RES
    return max_r * RES


def run():
    ap = argparse.ArgumentParser()
    ap.add_argument('--reps', type=int, default=30)
    ap.add_argument('--json', default=None)
    a, _ = ap.parse_known_args()
    pts, occ = room()
    msg = grid_msg(occ)
    octo = OctoMap3DQuery(resolution=RES)

    def rebuild():
        octo.voxel_centers = pts
        octo.occupied_set = set(octo._world_to_key(*q) for q in pts)
    rebuild()
    P.set_clock(lambda: 100.0)
    P.clear_memory()
    for y in (-0.5, 0.0, 0.5):                                 # three touches on the pane
        P.report_stuck(3.5, y, 1.0, 0.0, source='fast')

    def build():
        with contextlib.redirect_stdout(io.StringIO()):
            return P.PortfolioPlanner(msg, octo, safety_margin=0.55)
    pl = build()

    def plan():
        with contextlib.redirect_stdout(io.StringIO()):
            return pl.plan(0.0, 0.0, 8.0, 0.0, start_layer=1, goal_layer=1)

    cm = ContactModel(os.path.join(HERE, 'planners', 'ahppa', 's2_model.npz'), cage=True)
    t = [0.0]
    rng = np.random.default_rng(0)
    for _ in range(120):                                       # fill the 50 Hz history
        t[0] += 0.02
        cm.push(t[0], rng.normal(0, 1, 3), rng.normal(0, .2, 3), 0.01, 0.02, rng.normal(0, .1, 3), (1.0, 0.0))

    def contact():
        t[0] += 0.05
        cm.push(t[0], rng.normal(0, 1, 3), rng.normal(0, .2, 3), 0.01, 0.02, rng.normal(0, .1, 3), (1.0, 0.0))
        return cm.probability()

    g = SafetyGuard(body_r=0.44)
    segs = P.memory_segments()

    def safety():                                              # as in the navigator: 3D band at flight height
        band = pts[np.abs(pts[:, 2] - 1.8) <= 0.25]
        d = float(np.sqrt(((band[:, :2] - (3.0, 0.2)) ** 2).sum(1)).min())
        c = g.clearance(3.0, 0.2, d, segs)
        return g.filter((3.0, 0.2, 1.8), (1.2, 0.1), 100.0, 3.0, c)

    W_ = {
        'tick.safety': (safety, 50.0),
        'tick.contact': (contact, 50.0),
        'tick.mapdist': (lambda: bfs_dist(occ, 3.0, 0.2), 50.0),
        'map.rebuild': (rebuild, 2000.0),
        'plan.build': (build, None),
        'plan.v31': (plan, None),
    }
    path = plan()
    res = {'machine': platform.machine(), 'python': platform.python_version(),
           'processor': platform.processor() or platform.machine(), 'cpus': os.cpu_count(),
           'voxels': int(len(pts)), 'plan_waypoints': len(path or []), 'workloads': {}}
    print(f"profile_nav  {res['machine']}  {res['cpus']} cpus  python {res['python']}  "
          f"{len(pts)} voxels, plan {len(path or [])} waypoints\n")
    print(f"{'workload':14s} {'median ms':>9s} {'p95 ms':>8s} {'max ms':>8s}  {'budget':>8s}")
    for k, (fn, budget) in W_.items():
        reps = a.reps if not k.startswith('plan') else max(5, a.reps // 3)
        ms = timeit(fn, reps)
        q = sorted(ms)
        r = dict(median=statistics.median(ms), p95=q[min(len(q) - 1, int(math.ceil(0.95 * len(q))) - 1)],
                 max=q[-1], reps=reps, period_ms=budget)
        res['workloads'][k] = r
        print(f"{k:14s} {r['median']:9.2f} {r['p95']:8.2f} {r['max']:8.2f}  "
              f"{('%6.0f ms' % budget) if budget else '  replan'}")
    tick = sum(res['workloads'][k]['p95'] for k in res['workloads'] if k.startswith('tick.'))
    res['tick_p95_sum_ms'] = tick
    print(f"\ncontrol tick (p95 sum of tick.*): {tick:.1f} ms of the 50 ms budget "
          f"({100 * tick / 50:.0f} %)")
    print(f"replan (median build + plan): {res['workloads']['plan.build']['median'] + res['workloads']['plan.v31']['median']:.0f} ms")
    if a.json:
        json.dump(res, open(a.json, 'w'), indent=1)
    return res


def main():
    run()
    return 0


if __name__ == '__main__':
    main()
