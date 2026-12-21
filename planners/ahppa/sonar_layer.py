"""AHPPA Stage 8: ultrasonic range layer (pure numpy, no ROS).

Depth cameras miss clear glass; ultrasound reflects off it. Ultrasonic rangers give only a
range inside a ~25 deg cone, so each echo is written as an ARC of possible obstacle cells
(log-odds hit) and the cone up to the echo as free (log-odds miss). Echoes from different
positions intersect, so the arcs shrink to the real surface.

This layer is separate from the OctoMap on purpose: camera rays pass through glass and would
clear sonar hits every frame. Only sonar's own readings update it (as in a Nav2 range layer).
A missing echo carries no information (smooth glass at a steep angle reflects the pulse away),
so it never clears anything.

Second use, the SLOWDOWN cue: a sonar echo in the direction of travel with no camera voxel
near the echo point means "something the camera does not see" - suspected glass. The setpoint
lead is then capped, so if the drone does touch, it touches slowly.
"""
import math
import os

import numpy as np


def _env(k, d):
    try:
        return float(os.environ.get(k, d))
    except ValueError:
        return float(d)


SENSOR_YAWS_DEG = [float(v) for v in os.environ.get('AHPPA_SONAR_YAWS', '0,45,90,135,180,225,270,315').split(',')]
HALF_CONE = math.radians(_env('AHPPA_SONAR_CONE_DEG', 25.0) / 2)
R_MIN, R_MAX = 0.25, _env('AHPPA_SONAR_RANGE', 4.0)
MOUNT_R = 0.30                       # sensors sit on the frame, 0.30 m from the centre


class SonarLayer:
    HIT, MISS, LO, HI, OCC = 0.85, -0.4, -2.0, 3.5, 0.6

    def __init__(self, res=0.1, x0=-12.0, y0=-14.0, w=34.0, h=28.0):
        self.res, self.x0, self.y0 = res, x0, y0
        self.nx, self.ny = int(w / res), int(h / res)
        self.L = np.zeros((self.ny, self.nx), np.float32)
        self.version = 0             # bumps when the occupied set changes
        self._occ = None

    def _cells(self, xs, ys):
        c = np.floor((xs - self.x0) / self.res).astype(np.int64)
        r = np.floor((ys - self.y0) / self.res).astype(np.int64)
        ok = (r >= 0) & (r < self.ny) & (c >= 0) & (c < self.nx)
        return r[ok], c[ok]

    def update(self, pos, yaw, ranges):
        """pos (x, y) map frame, yaw (rad, ENU), ranges: one per sensor (nan = no echo)."""
        before = self.L > self.OCC
        for a_deg, r in zip(SENSOR_YAWS_DEG, ranges):
            if r is None or not np.isfinite(r) or r < R_MIN or r > R_MAX:
                continue
            a = yaw + math.radians(a_deg)
            ox, oy = pos[0] + MOUNT_R * math.cos(a), pos[1] + MOUNT_R * math.sin(a)
            n_ang = max(3, int(math.ceil(2 * HALF_CONE * r / (self.res / 2))) + 1)
            angs = a + np.linspace(-HALF_CONE, HALF_CONE, n_ang)
            # free: the cone up to 0.15 m before the echo (unique cells, one update each)
            free = []
            for d in np.arange(R_MIN, r - 0.15, self.res / 2):
                free.append(np.stack([ox + d * np.cos(angs), oy + d * np.sin(angs)], 1))
            if free:
                F = np.concatenate(free)
                fr, fc = self._cells(F[:, 0], F[:, 1])
                u = np.unique(fr * self.nx + fc)
                self.L.flat[u] = np.maximum(self.LO, self.L.flat[u] + self.MISS)
            hr, hc = self._cells(ox + r * np.cos(angs), oy + r * np.sin(angs))
            u = np.unique(hr * self.nx + hc)
            self.L.flat[u] = np.minimum(self.HI, self.L.flat[u] + self.HIT)
        after = self.L > self.OCC
        if (after != before).any():
            self.version += 1
            self._occ = None

    def occupied_points(self):
        """(N, 2) centres of occupied cells, map frame."""
        if self._occ is None:
            r, c = np.nonzero(self.L > self.OCC)
            self._occ = np.stack([self.x0 + (c + 0.5) * self.res, self.y0 + (r + 0.5) * self.res], 1)
        return self._occ

    def near_path(self, pts_xy, radius):
        """True if any occupied cell lies within `radius` of any of the (M, 2) path points."""
        occ = self.occupied_points()
        if not len(occ) or not len(pts_xy):
            return False
        P = np.asarray(pts_xy, float)[:, :2]
        d2 = ((occ[None, :, :] - P[:, None, :]) ** 2).sum(-1)
        return bool((d2 < radius * radius).any())


def slowdown_cap(pos, yaw, ranges, motion, voxels, lead_min=0.35, lead_max=1.5, d_near=0.5, d_far=1.5,
                 corroborate_r=0.35, fov_deg=50.0, z=None, z_band=0.3):
    """Largest allowed setpoint lead (m), or None if no suspected glass ahead.
    Suspected glass = a sonar echo within d_far, within fov_deg of the direction of motion,
    with no camera voxel (at flight height) within corroborate_r of the echo point."""
    mx, my = motion
    n = math.hypot(mx, my)
    if n < 1e-6:
        return None
    mx, my = mx / n, my / n
    V = None
    if voxels is not None and len(voxels):
        V = voxels if z is None else voxels[np.abs(voxels[:, 2] - z) <= z_band]
    cap = None
    cos_fov = math.cos(math.radians(fov_deg))
    for a_deg, r in zip(SENSOR_YAWS_DEG, ranges):
        if r is None or not np.isfinite(r) or r > d_far:
            continue
        a = yaw + math.radians(a_deg)
        if math.cos(a) * mx + math.sin(a) * my < cos_fov:
            continue
        ex = pos[0] + (MOUNT_R + r) * math.cos(a)
        ey = pos[1] + (MOUNT_R + r) * math.sin(a)
        if V is not None and len(V) and ((V[:, 0] - ex) ** 2 + (V[:, 1] - ey) ** 2).min() < corroborate_r ** 2:
            continue                                     # the camera sees it too: a visible wall
        f = max(0.0, min(1.0, (r - d_near) / (d_far - d_near)))
        c = lead_min + f * (lead_max - lead_min)
        cap = c if cap is None else min(cap, c)
    return cap
