"""AHPPA-S30d: a person detector on the drone's own depth cameras (replaces the simulated detector of Stage 28).

The flying model carries five depth cameras and no colour camera, so people are found in the fused depth cloud:

  1. keep points on the drone's storey between 0.25 m and 2.1 m above its floor, within RANGE;
  2. bin them on a 0.2 m grid and group occupied cells into connected blobs;
  3. keep blobs with a person's or robot's footprint (at most 0.9 m across) that stand on the floor
     (lowest point within 0.6 m of it) and are 1.3-2.1 m tall (person) or 0.6-1.3 m (robot);
  4. track blobs frame to frame (nearest neighbour within 0.8 m) and report a track only once it has MOVED
     at least 0.6 m from where it was first seen: pillars, bins and furniture have the same shape but never move.

Pure numpy, no ROS: the navigator calls step() with world-frame points (its own estimate frame) and writes the
result in the people layer's file format, so the Stage 28 tracker, keep-out, yield and crossing logic are unchanged.
"""
import math

import numpy as np

RANGE = 7.0
CELL = 0.2
MAX_FOOT = 0.9
MOVE_CONFIRM = 0.6
ASSOC = 0.8
KEEP_S = 1.5


def blobs(P, floor_z):
    """P: (N, 3) world points. Returns [(x, y, z0, h, r, kind)] for person/robot-shaped blobs."""
    if P is None or len(P) == 0:
        return []
    rel = P[:, 2] - floor_z
    P = P[(rel > 0.25) & (rel < 2.1)]
    if len(P) < 5:
        return []
    k = np.floor(P[:, :2] / CELL).astype(np.int64)
    cells = {}
    for i, key in enumerate(map(tuple, k.tolist())):
        cells.setdefault(key, []).append(i)
    seen, out = set(), []
    for c0 in cells:
        if c0 in seen:
            continue
        comp, stack = [], [c0]
        seen.add(c0)
        while stack:
            c = stack.pop()
            comp.append(c)
            for a in (-1, 0, 1):
                for b in (-1, 0, 1):
                    n = (c[0] + a, c[1] + b)
                    if n in cells and n not in seen:
                        seen.add(n)
                        stack.append(n)
        xs = [c[0] for c in comp]
        ys = [c[1] for c in comp]
        ext = max(max(xs) - min(xs) + 1, max(ys) - min(ys) + 1) * CELL
        if ext > MAX_FOOT or len(comp) > 30:
            continue
        idx = [i for c in comp for i in cells[c]]
        Q = P[idx]
        if len(Q) < 8:
            continue
        lo, hi = float(Q[:, 2].min()) - floor_z, float(Q[:, 2].max()) - floor_z
        if lo > 0.6:
            continue                                    # not standing on the floor (hanging, a shelf)
        h = hi + 0.1
        kind = 'person' if 1.3 <= h <= 2.2 else 'robot' if 0.6 <= h < 1.3 else None
        if kind is None:
            continue
        cx, cy = float(Q[:, 0].mean()), float(Q[:, 1].mean())
        r = max(0.2, min(0.45, ext / 2))
        out.append((cx, cy, floor_z, h, r, kind))
    return out


class MovingTracker:
    """Associates blobs over time; reports only tracks that have moved MOVE_CONFIRM from where first seen."""

    def __init__(self):
        self.tracks = {}
        self.n = 0
        self.n_frames = 0

    def step(self, now, dets):
        self.n_frames += 1
        free = dict(self.tracks)
        for d in sorted(dets, key=lambda d: d[0]):
            best, bd = None, ASSOC
            for name, t in free.items():
                dd = math.hypot(t['x'] - d[0], t['y'] - d[1])
                if dd < bd:
                    best, bd = name, dd
            if best is None:
                self.n += 1
                best = f"det{self.n}"
                self.tracks[best] = dict(x0=d[0], y0=d[1], moved=False)
            else:
                free.pop(best)
            t = self.tracks[best]
            t.update(x=d[0], y=d[1], z0=d[2], h=d[3], r=d[4], kind=d[5], t=now)
            if math.hypot(d[0] - t['x0'], d[1] - t['y0']) >= MOVE_CONFIRM:
                t['moved'] = True
        for name in [n for n, t in self.tracks.items() if now - t['t'] > KEEP_S]:
            del self.tracks[name]
        return [(n, t['kind'], t['x'], t['y'], t['z0'], t['r'], t['h'])
                for n, t in self.tracks.items() if t['moved'] and now - t['t'] <= 0.5]


def floor_of(z, floors):
    """The floor of the storey the drone (altitude z) is on."""
    c = [f for f in floors if f <= z - 0.3]
    return max(c) if c else min(floors)
