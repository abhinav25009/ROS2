#!/usr/bin/env python3
"""
=============================================================================
 3D OctoMap Query Interface
 File: core/octomap_3d_query.py
=============================================================================

 Provides fast 3D occupancy queries on the live OctoMap by subscribing to
 /octomap_point_cloud_centers (PointCloud2 of all occupied voxel centers)
 and building a voxel hash set for O(1) spatial lookups.

 Uses a discretized hash approach (no scipy/sklearn dependency).

 Usage (imported by navigators):
   from core.octomap_3d_query import OctoMap3DQuery
   query = OctoMap3DQuery()
   # Feed it PointCloud2 data from the navigator's subscription:
   query.update_from_pointcloud2(pc2_msg)
   # Then query:
   query.is_occupied(x, y, z)
   query.is_column_clear(x, y, z_min, z_max)
   query.safe_altitude(x, y, desired_z)

=============================================================================
"""

import math
import numpy as np


class OctoMap3DQuery:
    """
    Fast 3D occupancy queries using a voxel hash set built from OctoMap's
    occupied voxel centers PointCloud2.

    Uses discretized voxel keys (grid indices) stored in a Python set
    for O(1) occupancy lookups. No external dependencies beyond numpy.
    """

    def __init__(self, resolution=0.10):
        """
        Args:
            resolution: OctoMap voxel resolution in metres (must match
                        the server's config — default 0.10m).
        """
        self.resolution = resolution
        self.voxel_centers = None     # Nx3 numpy array of (x, y, z)
        self.occupied_set = set()     # Set of (ix, iy, iz) voxel keys
        self._last_stamp = None       # Avoid rebuilding on duplicate msgs
        self.REBUILD_INTERVAL = 2.0   # Min seconds (msg stamp) between rebuilds
        self._last_rebuild_time = None
        # Occupancy memory for THIN obstacles (added 2026-11-17). OctoMap
        # clears a voxel when rays pass through it; a 5 cm railing post fills
        # half a 0.10 m voxel, so rays through the gaps erase it. In flight
        # the atrium posts were mapped (a plan climbed over them) and 21 s
        # later gone (a plan went through them, and the drone crashed). A
        # voxel seen occupied in >= MEMORY_MIN_HITS rebuilds stays occupied
        # until MEMORY_TTL seconds after it was last seen. Moved obstacles
        # therefore linger for up to MEMORY_TTL - conservative, never unsafe.
        # MEMORY_TTL = 0 disables it.
        self.MEMORY_TTL = 60.0
        self.MEMORY_MIN_HITS = 2
        self._mem_codes = np.empty(0, np.int64)
        self._mem_hits = np.empty(0, np.int32)
        self._mem_last = np.empty(0, np.float64)
        self.remembered_only = 0      # voxels kept only by memory (last rebuild)
        import os as _os                                            # AHPPA-S29a
        self.FORGET = _os.environ.get('AHPPA_FORGET', '1') == '1'
        self.FORGET_W = float(_os.environ.get('AHPPA_FORGET_W', '0.3'))
        self.FORGET_H = float(_os.environ.get('AHPPA_FORGET_H', '0.4'))
        self.FORGET_ADJ = float(_os.environ.get('AHPPA_FORGET_ADJ', '0.25'))
        self.FORGET_TINY_HITS = int(_os.environ.get('AHPPA_FORGET_TINY_HITS', '4'))   # AHPPA-S29a3
        self.forgotten_total, self.forget_events, self._forgot_blobs = 0, 0, 0

    # ── Data Ingestion ────────────────────────────────────────────────────

    def _world_to_key(self, x, y, z):
        """Convert world coordinates to discrete voxel key."""
        ix = int(math.floor(x / self.resolution))
        iy = int(math.floor(y / self.resolution))
        iz = int(math.floor(z / self.resolution))
        return (ix, iy, iz)

    def update_from_pointcloud2(self, pc2_msg):
        """
        Parse a sensor_msgs/PointCloud2 message from
        /octomap_point_cloud_centers and rebuild the voxel hash set.

        This should be called from the navigator's subscription callback.
        Fully vectorized (numpy) — safe to call from the same executor as
        the 20Hz control loop. Rebuilds are throttled to REBUILD_INTERVAL
        seconds (based on message stamps) since the map changes slowly.
        """
        # Avoid rebuilding if same timestamp
        stamp = (pc2_msg.header.stamp.sec, pc2_msg.header.stamp.nanosec)
        if stamp == self._last_stamp:
            return
        self._last_stamp = stamp

        # Throttle: the navigator only queries every ~2s, so skip
        # intermediate messages instead of rebuilding on every one.
        t = stamp[0] + stamp[1] * 1e-9
        if (self._last_rebuild_time is not None
                and self.occupied_set
                and abs(t - self._last_rebuild_time) < self.REBUILD_INTERVAL):
            return
        self._last_rebuild_time = t

        # Parse the PointCloud2 binary data
        points = self._parse_pc2(pc2_msg)

        if points is None or len(points) == 0:
            self.voxel_centers = None
            self.occupied_set = set()
            return

        keys = np.floor(points / self.resolution).astype(np.int64)
        keys = self._apply_memory(keys, t)
        self.voxel_centers = ((keys.astype(np.float64) + 0.5) * self.resolution).astype(np.float32)
        self.occupied_set = set(map(tuple, keys.tolist()))

    # ── Occupancy memory ──────────────────────────────────────────────────

    _OFF = 1 << 20

    @classmethod
    def _encode(cls, keys):
        k = keys + cls._OFF
        return (k[:, 0] << 42) | (k[:, 1] << 21) | k[:, 2]

    @classmethod
    def _decode(cls, codes):
        m = (1 << 21) - 1
        return np.stack([(codes >> 42) & m, (codes >> 21) & m, codes & m], 1) - cls._OFF

    def _apply_memory(self, keys, t):
        """Merge this rebuild's voxel keys with remembered ones; returns keys."""
        if self.MEMORY_TTL <= 0:
            return keys
        cur = np.unique(self._encode(keys))
        if len(self._mem_last) and t < self._mem_last.max() - 1.0:
            self._mem_codes = np.empty(0, np.int64)       # clock went back: reset
            self._mem_hits = np.empty(0, np.int32)
            self._mem_last = np.empty(0, np.float64)
        allc = np.union1d(self._mem_codes, cur)
        hits = np.zeros(len(allc), np.int32)
        last = np.full(len(allc), -np.inf)
        i = np.searchsorted(allc, self._mem_codes)
        hits[i], last[i] = self._mem_hits, self._mem_last
        j = np.searchsorted(allc, cur)
        hits[j] += 1
        last[j] = t
        alive = (t - last) <= self.MEMORY_TTL
        self._mem_codes, self._mem_hits, self._mem_last = allc[alive], hits[alive], last[alive]
        keep = self._mem_codes[(self._mem_hits >= self.MEMORY_MIN_HITS)]
        if self.FORGET:                                             # AHPPA-S29a
            _rem = np.setdiff1d(keep, cur, assume_unique=True)
            _ix = np.searchsorted(self._mem_codes, _rem)                    # AHPPA-S29a3: hits per key
            _hk = dict(zip(map(tuple, self._decode(_rem).tolist()), self._mem_hits[_ix].tolist()))
            gone = self._solid_gone(_rem, cur, _hk)
            if len(gone):
                m = ~np.isin(self._mem_codes, gone)
                self._mem_codes, self._mem_hits, self._mem_last = self._mem_codes[m], self._mem_hits[m], self._mem_last[m]
                keep = self._mem_codes[(self._mem_hits >= self.MEMORY_MIN_HITS)]
                self.forgotten_total += len(gone)
                self.forget_events += 1
                print(f"  🧹 [S29a] forgot {len(gone)} voxels of {self._forgot_blobs} solid blob(s) the map no longer sees"
                      f" (total {self.forgotten_total})", flush=True)
        merged = np.union1d(cur, keep)
        self.remembered_only = int(len(merged) - len(cur))
        self._last_cur = cur                     # AHPPA-S13
        return self._decode(merged)

    _N26 = [(a, b, c) for a in (-1, 0, 1) for b in (-1, 0, 1) for c in (-1, 0, 1) if (a, b, c) != (0, 0, 0)]

    def _solid_gone(self, rem, cur, hits=None):
        """AHPPA-S29a: codes of remembered-only voxels in wide, tall blobs detached from the live map."""
        self._forgot_blobs = 0
        if len(rem) == 0 or len(rem) > 60000:
            return np.empty(0, np.int64)
        keys = [tuple(k) for k in self._decode(rem).tolist()]
        left = set(keys)
        live = set(tuple(k) for k in self._decode(cur).tolist()) if len(cur) else set()
        res = self.resolution
        out = []
        N = self._N26
        while left:
            seed = left.pop()
            comp, stack = [seed], [seed]
            while stack:
                x, y, z = stack.pop()
                for a, b, c in N:
                    q = (x + a, y + b, z + c)
                    if q in left:
                        left.remove(q)
                        comp.append(q)
                        stack.append(q)
            if len(comp) < 6:                                    # AHPPA-S29a3: small fragments
                A = np.array(comp)
                if ((A[:, 2].max() - A[:, 2].min() + 1) * res < 0.3 and hits is not None
                        and max(hits.get(k, 99) for k in comp) <= self.FORGET_TINY_HITS):
                    out.append(A)
                    self._forgot_blobs += 1
                continue
            A = np.array(comp)
            ext = (A.max(0) - A.min(0) + 1) * res
            if max(ext[0], ext[1]) < self.FORGET_W or ext[2] < self.FORGET_H:
                continue                                     # thin: post, bar, sill -> keep
            det = []                                             # AHPPA-S29a2: per voxel
            for x, y, z in comp:
                if not any((x + a, y + b, z + c) in live for a, b, c in N):
                    det.append((x, y, z))
            if len(det) < 6:
                continue                                     # all of it lies on something still mapped
            out.append(np.array(det))
            self._forgot_blobs += 1
        if not out:
            return np.empty(0, np.int64)
        return np.unique(self._encode(np.concatenate(out).astype(np.int64)))

    def memory_only_mask(self):
        """AHPPA-S13: True for voxel_centers rows kept only by memory."""
        if self.voxel_centers is None or getattr(self, '_last_cur', None) is None:
            return None
        keys = np.floor(self.voxel_centers / self.resolution + 1e-6).astype(np.int64)
        return ~np.isin(self._encode(keys), self._last_cur)

    def drop_memory(self):
        """AHPPA-S13: forget remembered voxels; keep only the last rebuild's own. Returns how many went."""
        m = self.memory_only_mask()
        self._mem_codes = np.empty(0, np.int64)
        self._mem_hits = np.empty(0, np.int32)
        self._mem_last = np.empty(0, np.float64)
        if m is None or not m.any():
            return 0
        n = int(m.sum())
        self.voxel_centers = self.voxel_centers[~m]
        keys = np.floor(self.voxel_centers / self.resolution + 1e-6).astype(np.int64)
        self.occupied_set = set(map(tuple, keys.tolist()))
        self.remembered_only = 0
        return n

    def _parse_pc2(self, msg):
        """
        Extract (x, y, z) points from a PointCloud2 message.
        Handles both structured (with named fields) and simple XYZ layouts.
        Vectorized: reshapes the raw buffer and views the float32 columns.
        """
        # Find field offsets for x, y, z
        offsets = {}
        for field in msg.fields:
            if field.name in ('x', 'y', 'z'):
                offsets[field.name] = field.offset

        if len(offsets) < 3:
            # Fallback: assume tightly packed float32 XYZ
            offsets = {'x': 0, 'y': 4, 'z': 8}

        point_step = msg.point_step
        data = np.frombuffer(bytes(msg.data), dtype=np.uint8)
        n_points = len(data) // point_step

        if n_points == 0:
            return None

        # Reshape to (n_points, point_step) and view each 4-byte column
        # as float32 — no per-point Python loop.
        rows = data[:n_points * point_step].reshape(n_points, point_step)
        points = np.empty((n_points, 3), dtype=np.float32)
        for j, name in enumerate(('x', 'y', 'z')):
            off = offsets[name]
            points[:, j] = rows[:, off:off + 4].copy().view(np.float32)[:, 0]

        # Filter out NaN/Inf
        valid = np.isfinite(points).all(axis=1)
        return points[valid]

    @property
    def is_ready(self):
        """True if we have valid 3D data to query."""
        return len(self.occupied_set) > 0

    @property
    def num_voxels(self):
        """Number of occupied voxels in the current map."""
        return len(self.occupied_set)

    # ── Point Queries (O(1) via hash set) ─────────────────────────────────

    def is_occupied(self, x, y, z, check_neighbors=True):
        """
        Check if the voxel at world coordinates (x, y, z) is occupied.

        Args:
            x, y, z: World coordinates (metres).
            check_neighbors: If True, also check the 6 face-adjacent
                             voxels to handle boundary cases.

        Returns:
            True if an occupied voxel is at or adjacent to (x, y, z).
        """
        if not self.is_ready:
            return False

        key = self._world_to_key(x, y, z)

        if key in self.occupied_set:
            return True

        if check_neighbors:
            ix, iy, iz = key
            for dx, dy, dz in [(1,0,0),(-1,0,0),(0,1,0),(0,-1,0),(0,0,1),(0,0,-1)]:
                if (ix+dx, iy+dy, iz+dz) in self.occupied_set:
                    return True

        return False

    def nearest_obstacle_distance(self, x, y, z):
        """
        Return the approximate distance (metres) from (x, y, z) to the
        nearest occupied voxel. Uses brute-force numpy (fast for <50K voxels).

        Returns float('inf') if no data.
        """
        if not self.is_ready or self.voxel_centers is None:
            return float('inf')

        diff = self.voxel_centers - np.array([x, y, z], dtype=np.float32)
        dists = np.sqrt(np.sum(diff**2, axis=1))
        return float(dists.min())

    def obstacles_in_radius(self, x, y, z, radius):
        """
        Return all occupied voxel centers within `radius` metres
        of (x, y, z).

        Returns:
            Nx3 numpy array of occupied voxel centers, or empty array.
        """
        if not self.is_ready or self.voxel_centers is None:
            return np.empty((0, 3))

        diff = self.voxel_centers - np.array([x, y, z], dtype=np.float32)
        dists_sq = np.sum(diff**2, axis=1)
        mask = dists_sq <= radius**2
        return self.voxel_centers[mask]

    # ── Column Queries (for altitude planning) ────────────────────────────

    def is_column_clear(self, x, y, z_min, z_max, xy_radius=0.3):
        """
        Check if the vertical column at (x, y) is free of obstacles
        between z_min and z_max.

        Args:
            x, y: Horizontal world coordinates.
            z_min, z_max: Altitude range to check (metres).
            xy_radius: Horizontal search radius around (x, y) to account
                       for drone width (default 0.3m ≈ drone radius).

        Returns:
            True if the column is completely clear.
        """
        if not self.is_ready:
            return True  # No data → assume clear

        res = self.resolution
        # Convert to voxel index ranges
        ix_center = int(math.floor(x / res))
        iy_center = int(math.floor(y / res))
        iz_min = int(math.floor(z_min / res))
        iz_max = int(math.ceil(z_max / res))
        r_cells = int(math.ceil(xy_radius / res))

        # Check all voxels in the column volume
        for ix in range(ix_center - r_cells, ix_center + r_cells + 1):
            for iy in range(iy_center - r_cells, iy_center + r_cells + 1):
                # Check XY distance
                dx = (ix - ix_center) * res
                dy = (iy - iy_center) * res
                if dx*dx + dy*dy > xy_radius * xy_radius:
                    continue
                for iz in range(iz_min, iz_max + 1):
                    if (ix, iy, iz) in self.occupied_set:
                        return False

        return True

    def safe_altitude(self, x, y, desired_z, clearance=0.3,
                      z_min=0.8, z_max=2.5, z_step=0.2):
        """
        Find the safest altitude at (x, y) near desired_z.

        Checks altitudes starting from desired_z, then alternating
        down and up, returning the first altitude where the column
        is clear (with drone clearance above and below).

        Args:
            x, y: Horizontal position.
            desired_z: Preferred altitude (metres).
            clearance: Vertical clearance above and below drone (metres).
            z_min: Minimum allowed altitude.
            z_max: Maximum allowed altitude (below ceiling).
            z_step: Step size for searching alternatives.

        Returns:
            Best safe altitude (float), or desired_z if no data / all clear.
        """
        if not self.is_ready:
            return desired_z

        # Check desired altitude first
        if self.is_column_clear(x, y, desired_z - clearance,
                                desired_z + clearance):
            return desired_z

        # Search alternating down/up from desired altitude
        # Try below first — descending is cheaper for battery
        max_steps = int((z_max - z_min) / z_step) + 1
        for offset_steps in range(1, max_steps):
            for sign in [-1, +1]:
                candidate = desired_z + sign * offset_steps * z_step

                if candidate < z_min or candidate > z_max:
                    continue

                if self.is_column_clear(x, y, candidate - clearance,
                                        candidate + clearance):
                    return candidate

        # No safe altitude found — return desired and let avoidance handle it
        return desired_z

    # ── Height Profile (for visualization/debugging) ──────────────────────

    def height_profile(self, x, y, xy_radius=0.3):
        """
        Get all obstacle heights at position (x, y).

        Returns:
            Sorted list of z-values where obstacles exist near (x, y).
        """
        if not self.is_ready or self.voxel_centers is None:
            return []

        dx = self.voxel_centers[:, 0] - x
        dy = self.voxel_centers[:, 1] - y
        xy_dist_sq = dx**2 + dy**2

        in_xy = xy_dist_sq <= xy_radius**2
        heights = self.voxel_centers[in_xy, 2]

        return sorted(heights.tolist())

    # ── Debug Info ────────────────────────────────────────────────────────

    def debug_summary(self):
        """Print a summary of the current 3D map state."""
        if not self.is_ready:
            print("  OctoMap3DQuery: No data loaded.")
            return

        pts = self.voxel_centers
        print(f"  OctoMap3DQuery: {len(self.occupied_set)} occupied voxels")
        print(f"    X range: [{pts[:, 0].min():.2f}, {pts[:, 0].max():.2f}]")
        print(f"    Y range: [{pts[:, 1].min():.2f}, {pts[:, 1].max():.2f}]")
        print(f"    Z range: [{pts[:, 2].min():.2f}, {pts[:, 2].max():.2f}]")

        # Count voxels at different height bands
        low = np.sum(pts[:, 2] < 1.0)
        mid = np.sum((pts[:, 2] >= 1.0) & (pts[:, 2] < 2.0))
        high = np.sum(pts[:, 2] >= 2.0)
        print(f"    Ground (<1m): {low} | Mid (1-2m): {mid} | Ceiling (>2m): {high}")
