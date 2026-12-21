"""AHPPA Stage 3 realism models (numpy only).  Every model is OFF unless its env var is set.

  AHPPA_GLASS_SENSOR=1   depth returns from 'hidden' surfaces as a real depth camera gives them:
                         specular returns near normal incidence, sparse returns from thin posts,
                         reflections (ghost points mirrored behind panes), dropout holes, and
                         range-dependent depth noise.
  AHPPA_POSE_DRIFT=s     localisation drift of amplitude s metres (smooth, ~20-60 s periods) plus
                         2 cm jitter. A deterministic function of sim time and AHPPA_SEED, so the
                         TF broadcaster (map building) and the navigator see the SAME drift, as a
                         VIO/SLAM estimate would be shared by both.
  AHPPA_SEED=n           seed for every random model (one value per flight).
"""
import math
import os
import numpy as np


def _env_f(k, d=0.0):
    try:
        return float(os.environ.get(k, d))
    except ValueError:
        return d


SEED = int(_env_f('AHPPA_SEED', 0))


# ----------------------------------------------------------------- pose drift
class PoseDrift:
    def __init__(self, amp=None, seed=SEED):
        self.amp = _env_f('AHPPA_POSE_DRIFT', 0.0) if amp is None else amp
        r = np.random.default_rng(seed + 7)
        self.w = 2 * math.pi / r.uniform(20, 60, (2, 3))      # 3 sinusoids per axis
        self.ph = r.uniform(0, 2 * math.pi, (2, 3))
        self.a = r.uniform(0.5, 1.0, (2, 3)); self.a /= self.a.sum(1, keepdims=True)
        self.jit = np.random.default_rng(seed + 11)

    @property
    def on(self):
        return self.amp > 0

    def offset(self, t, jitter=False):
        """(dx, dy) in metres at sim time t."""
        if not self.on:
            return 0.0, 0.0
        d = self.amp * (self.a * np.sin(self.w * t + self.ph)).sum(1)
        if jitter:
            d = d + self.jit.normal(0, 0.02, 2)
        return float(d[0]), float(d[1])


# --------------------------------------------------------------- glass sensor
class GlassSensor:
    """Applied to the fused cloud in base_link, given the base_link pose in the world (ENU)."""
    SPEC_DEG = 20.0        # glass returns only within this angle of normal incidence
    SPEC_P = 0.5           # ... and then only this share of the pixels
    POST_P = 0.25          # share of pixels returned by thin posts (r < 5 cm)
    REFL_P = 0.15          # share of real points behind the drone reflected by a pane
    HOLE_DEG = 8.0         # dropout patch size
    HOLE_P = 0.08          # share of patches dropped (re-drawn every second)
    NOISE_K = 0.003        # depth noise sigma = NOISE_K * d^2 (m)
    RANGE = 5.0
    STEP = 0.05            # sampling of synthetic surface points

    def __init__(self, shapes, seed=SEED):
        """shapes: [(kind, dims, pose6, hidden)] from s2_dataset.world_shapes."""
        self.rng = np.random.default_rng(seed + 23)
        self.panes, self.posts = [], []
        for kind, dims, p, hidden in shapes:
            if not hidden:
                continue
            x, y, z, _, _, yaw = p
            if kind == 'box':
                sx, sy, sz = dims
                if sx > 13 and sy > 9:
                    continue
                # thin dimension = the pane normal
                if sx <= sy:
                    n = np.array([math.cos(yaw), math.sin(yaw)]); L, T = sy, sx
                else:
                    n = np.array([-math.sin(yaw), math.cos(yaw)]); L, T = sx, sy
                self.panes.append(dict(c=np.array([x, y]), n=n, d=np.array([-n[1], n[0]]), L=L, T=T,
                                       z0=z - sz / 2, z1=z + sz / 2))
            elif kind in ('cyl', 'cylinder'):
                r, h = dims
                self.posts.append((x, y, r, z - h / 2, z + h / 2))
        self._hole_t, self._holes = -1e9, None

    # base_link <-> world
    @staticmethod
    def _to_world(P, R, t):
        return P @ R.T + t

    @staticmethod
    def _to_body(P, R, t):
        return (P - t) @ R

    def _pane_points(self, o):
        out = []
        for g in self.panes:
            # visible face: the one facing the drone
            s = np.sign((o[:2] - g['c']) @ g['n']) or 1.0
            face = g['c'] + s * g['n'] * g['T'] / 2
            dist = abs((o[:2] - face) @ g['n'])
            if dist > self.RANGE:
                continue
            u = np.arange(-g['L'] / 2, g['L'] / 2, self.STEP)
            v = np.arange(max(g['z0'], o[2] - 2.5), min(g['z1'], o[2] + 2.5), self.STEP)
            if not len(u) or not len(v):
                continue
            U, V = np.meshgrid(u, v)
            xy = face + U.reshape(-1, 1) * g['d']
            P = np.column_stack([xy, V.reshape(-1)])
            ray = P - o
            rng_ = np.linalg.norm(ray, axis=1)
            cosi = np.abs(ray[:, :2] @ g['n']) / np.maximum(rng_, 1e-6)
            keep = (rng_ < self.RANGE) & (cosi > math.cos(math.radians(self.SPEC_DEG)))
            keep &= self.rng.random(len(P)) < self.SPEC_P
            out.append(P[keep])
        return out

    def _post_points(self, o):
        out = []
        for x, y, r, z0, z1 in self.posts:
            c = np.array([x, y]); d = np.hypot(*(c - o[:2]))
            if d > self.RANGE or d < 1e-3:
                continue
            front = c + (o[:2] - c) / d * r
            v = np.arange(max(z0, o[2] - 2.5), min(z1, o[2] + 2.5), self.STEP)
            P = np.column_stack([np.repeat(front[None], len(v), 0), v])
            out.append(P[self.rng.random(len(P)) < self.POST_P])
        return out

    def _reflections(self, Pw, o):
        out = []
        for g in self.panes:
            s0 = (o[:2] - g['c']) @ g['n']
            sp = (Pw[:, :2] - g['c']) @ g['n']
            same = np.sign(sp) == np.sign(s0)
            if not same.any():
                continue
            Q = Pw[same].copy()
            Q[:, :2] -= 2 * np.outer((Q[:, :2] - g['c']) @ g['n'], g['n'])      # mirror across the pane
            # the line of sight to the ghost must pass through the pane
            sq = (Q[:, :2] - g['c']) @ g['n']
            f = s0 / np.where(np.abs(s0 - sq) > 1e-6, s0 - sq, 1e-6)
            hit = o + f[:, None] * (Q - o)
            along = (hit[:, :2] - g['c']) @ g['d']
            ok = (f > 0) & (f < 1) & (np.abs(along) < g['L'] / 2) & (hit[:, 2] > g['z0']) & (hit[:, 2] < g['z1'])
            ok &= np.linalg.norm(Q - o, axis=1) < self.RANGE
            ok &= self.rng.random(len(Q)) < self.REFL_P
            out.append(Q[ok])
        return out

    def _holes_mask(self, P, t):
        if t - self._hole_t > 1.0:
            self._hole_t = t
            nb = int(360 / self.HOLE_DEG)
            self._holes = self.rng.random((nb, nb)) < self.HOLE_P
        nb = self._holes.shape[0]
        az = np.degrees(np.arctan2(P[:, 1], P[:, 0])) % 360
        el = np.degrees(np.arctan2(P[:, 2], np.hypot(P[:, 0], P[:, 1]))) + 90
        return ~self._holes[(az / self.HOLE_DEG).astype(int) % nb, (el / self.HOLE_DEG).astype(int) % nb]

    def apply(self, P, R, t, now):
        """P: Nx3 points in base_link; R, t: base_link -> world. Returns the modified cloud."""
        o = np.asarray(t, float)
        P = P[self._holes_mask(P, now)]
        d = np.linalg.norm(P, axis=1, keepdims=True)
        P = P * (1 + self.rng.normal(0, 1, d.shape) * self.NOISE_K * d)     # radial sigma = K d^2
        Pw = self._to_world(P, R, o)
        extra = self._pane_points(o) + self._post_points(o) + self._reflections(Pw, o)
        extra = [e for e in extra if len(e)]
        if not extra:
            return P.astype(np.float32)
        E = self._to_body(np.concatenate(extra), R, o)
        return np.concatenate([P, E]).astype(np.float32)
