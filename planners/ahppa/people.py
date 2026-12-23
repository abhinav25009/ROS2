"""AHPPA-S28: people-aware layer.

A simulated detector for moving objects (people and delivery robots), standing in for a
person detector on the RGB camera plus depth: it sees objects on the drone's own storey
(floors and ceilings occlude) within RANGE metres, with position noise and missed frames,
and tracks each one with a velocity estimate. Ground truth comes from the world driver's
state file (dyn_driver.py writes it), exactly as the glass detector of Stage 15 is fed
from the world's glass panes.

The tracks are used in three ways (see patch_s28.py):
  1. keep-out: each track blocks a disk (its radius + safety margin + PEOPLE_EXTRA_M) at
     its predicted positions over the next PRED_S seconds, on the layers from its feet
     to PEOPLE_CLEAR_Z above its head;
  2. phantom clearing: occupied voxels along a track's recent path (not current
     position) are removed before inflation, so a walking person does not leave a wall;
  3. stuck veto: a stop next to a tracked object is not stored as a contact-memory wall.
"""
import json
import math
import os
import random
import time

FILE = os.environ.get('AHPPA_PEOPLE_FILE', '/tmp/ahppa_dyn.json')
RANGE = float(os.environ.get('AHPPA_PEOPLE_RANGE', '8.0'))
P_DET = float(os.environ.get('AHPPA_PEOPLE_PDET', '0.9'))
NOISE = float(os.environ.get('AHPPA_PEOPLE_NOISE', '0.08'))
STOREY = float(os.environ.get('AHPPA_PEOPLE_STOREY', '3.2'))
RELATIVE = os.environ.get('AHPPA_PEOPLE_RELATIVE', '1') == '1'   # AHPPA-S28r
def same_storey(z, floor_z):
    """The drone (altitude z) is on the storey whose floor is at floor_z (slab 0.2 m below the next floor)."""
    return floor_z - 0.2 <= z < floor_z + STOREY - 0.2


KEEP_S = 1.0          # a track lives this long without a detection
HIST_S = 60.0         # phantom voxels persist up to 60 s (Stage 21P)


class Tracker:
    def __init__(self, seed=0):
        self.rng = random.Random(int(seed) + 271)
        self.tracks = {}
        self.hist = []            # (t, x, y, z0, h)
        self._wall = 0.0
        self._last_hist = {}
        self.n_det = 0

    def update(self, now, x, y, z):
        """now: sim time; (x, y, z): drone position. Returns the active tracks."""
        w = time.monotonic()
        if w - self._wall >= 0.1:
            self._wall = w
            try:
                with open(FILE) as f:
                    d = json.load(f)
            except (OSError, ValueError):
                d = None
            if d:
                # AHPPA-S28r: a real detector measures people relative to the drone, so a person lands in the
                # drone's own (drifting) frame: shift ground truth by (estimate - truth) of the drone.
                tru = d.get('drone') if RELATIVE else None
                ex, ey = (x - tru[0], y - tru[1]) if tru else (0.0, 0.0)
                for name, kind, ox, oy, oz, r, h in d.get('objs', []):
                    ox, oy = ox + ex, oy + ey
                    if not same_storey(z, oz):
                        continue                      # another storey: occluded
                    if math.hypot(ox - x, oy - y) > RANGE:
                        continue
                    if self.rng.random() > P_DET:
                        continue                      # missed this frame
                    mx = ox + self.rng.gauss(0.0, NOISE)
                    my = oy + self.rng.gauss(0.0, NOISE)
                    tr = self.tracks.get(name)
                    vx = vy = 0.0
                    if tr is not None and now - tr['t'] > 0.05:
                        dt = now - tr['t']
                        ivx, ivy = (mx - tr['x']) / dt, (my - tr['y']) / dt
                        s = math.hypot(ivx, ivy)
                        if s > 2.5:                   # noise or a jump: clamp
                            ivx, ivy = ivx * 2.5 / s, ivy * 2.5 / s
                        vx = 0.5 * tr['vx'] + 0.5 * ivx
                        vy = 0.5 * tr['vy'] + 0.5 * ivy
                    elif tr is not None:
                        vx, vy = tr['vx'], tr['vy']
                    self.tracks[name] = dict(name=name, kind=kind, x=mx, y=my, z0=oz, r=r, h=h,
                                             vx=vx, vy=vy, t=now)
                    lh = self._last_hist.get(name)
                    if lh is None or math.hypot(ox - lh[0], oy - lh[1]) > 0.15:
                        self._last_hist[name] = (ox, oy)
                        self.hist.append((now, mx, my, oz, h, name))          # AHPPA-S29e: + name
                    self.n_det += 1
        self.tracks = {k: v for k, v in self.tracks.items() if now - v['t'] <= KEEP_S}
        if self.hist and now - self.hist[0][0] > HIST_S:
            self.hist = [p for p in self.hist if now - p[0] <= HIST_S]
        return list(self.tracks.values())

    def near(self, x, y, z, radius):
        """Tracks on this storey within radius (horizontal) of (x, y)."""
        out = []
        for t in self.tracks.values():
            if same_storey(z, t['z0']) and math.hypot(t['x'] - x, t['y'] - y) < radius:
                out.append(t)
        return out
