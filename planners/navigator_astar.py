#!/usr/bin/env python3
"""
=============================================================================
 AUTONOMOUS A* NAVIGATOR v3 — Sensor-Based Mapping (Real-World Ready)
 File: autonomous_navigator.py
=============================================================================

 This navigator does NOT know the room layout in advance.
 Instead, it uses the depth camera + OctoMap to discover obstacles,
 then plans collision-free paths on the SENSOR-DERIVED map.

 Pipeline:
   1. Drone takes off to 1.8m
   2. EXPLORATION PHASE: Drone flies to multiple scan positions and
      rotates 360° at each, allowing OctoMap to build a complete 3D map
      from depth camera data.
   3. READY PHASE: Map is built. User clicks "2D Goal Pose" in RViz.
   4. A* runs on OctoMap's /projected_map (real sensor data).
   5. Drone flies the obstacle-free path.

 Coordinate System:
   Gazebo ENU:  X = East (+right), Y = North (+forward)
   PX4 NED:     X = North,         Y = East
   Conversion:  PX4_X += Gazebo_delta_Y,  PX4_Y += Gazebo_delta_X

 Why this matters for real-world:
   In real-world deployment, you won't have an SDF file.
   This approach uses only sensor data — swap Gazebo for a real depth
   camera and localization system, and the same code works.

=============================================================================
"""

import math
import time
import heapq
import numpy as np
import sys
import os

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped, PointStamped
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from tf2_msgs.msg import TFMessage
from px4_msgs.msg import (
    OffboardControlMode, TrajectorySetpoint,
    VehicleCommand, VehicleOdometry
)

# Add project root to path for imports
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from core.octomap_3d_query import OctoMap3DQuery
from planners.planner_3d import (MultiLayerPlanner, Z_LAYERS,
                                 DEFAULT_LAYER, layer_for_z, DRONE_CLEARANCE)
# [portfolio] override placed AFTER the import it shadows: an unconditional
# `from planners.planner_3d import MultiLayerPlanner` after this would rebind
# the name straight back to the stock class, and the log would still claim the
# portfolio was active. Import the MODULE, not the package: ahppa/__init__.py
# does `from .ahppa import AHPPA` and ahppa.py imports `dispatcher` bare.
import os as _os
import sys as _sys
if _os.environ.get('AHPPA_PORTFOLIO', '0') not in ('0', '', 'false'):
    _sys.path.insert(0, _os.path.join(
        _os.path.dirname(_os.path.abspath(__file__)), 'ahppa'))
    from portfolio import PortfolioPlanner as MultiLayerPlanner
    import portfolio as _ahppa
    print('  [portfolio] AHPPA planner portfolio ACTIVE')
else:
    _ahppa = None
# Stage 2: learned contact detector / localiser (numpy-only model in ahppa/s2_model.npz)
S2_DETECT = _os.environ.get('AHPPA_S2_DETECT', 'rule').strip().lower()
S2_LOCALISE = _os.environ.get('AHPPA_S2_LOCALISE', '0') not in ('0', '', 'false')
if S2_DETECT == 'learned' or S2_LOCALISE:
    _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), 'ahppa'))
    from contact_model import ContactModel as _ContactModel
    print(f'  [s2] learned contact model: detect={S2_DETECT} localise={S2_LOCALISE}')


# AHPPA-S3 robustness knobs (all default off)
_sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))), 'core'))
from realism import PoseDrift as _PoseDrift
S3_DRIFT = _PoseDrift()
S3_DELAY_S = float(_os.environ.get('AHPPA_CMD_DELAY_MS', '0')) / 1000.0
S3_LOOKAHEAD = float(_os.environ.get('AHPPA_LOOKAHEAD', '0.3'))
# AHPPA-S4 safety layer (default off)
S4_SAFETY = _os.environ.get('AHPPA_SAFETY', '0') not in ('0', '', 'false')
# AHPPA-S8: ultrasonic layer and suspected-glass slowdown
S8_SONAR = _os.environ.get('AHPPA_SONAR', '0') not in ('0', '', 'false')
S8_SLOW = _os.environ.get('AHPPA_SONAR_SLOW', '0') not in ('0', '', 'false')
if S8_SONAR or S8_SLOW:
    _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), 'ahppa'))
    from sonar_layer import SonarLayer as _SonarLayer, slowdown_cap as _slowdown_cap
S4_SAFETY_MODE = 'lite' if _os.environ.get('AHPPA_SAFETY', '0') == 'lite' else 'full'  # AHPPA-S7A
if S4_SAFETY:
    _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), 'ahppa'))
    from safety import SafetyGuard as _SafetyGuard
    print(f'  [safety] Stage 4 safety layer ACTIVE ({S4_SAFETY_MODE})')


def densify_path(path, spacing=0.1):
    """Insert points every `spacing` m along each segment (2D or 3D tuples).

    The follower in _navigate_step / _explore_step takes the closest waypoint
    as progress and then the first waypoint >= LOOKAHEAD_DIST away. On a
    SPARSE path (Lazy Theta* returns 2-7 points) the closest waypoint stays
    the start until the drone is half way, so as soon as it drifts 0.3 m out
    the start itself becomes the target and pulls it back: it oscillates in
    place forever. Seen in flight 2026-11-17 on the first OPEN plan. Dense
    A* paths hid this. Densifying here keeps the any-angle geometry and gives
    the follower and the obstacle checker the spacing they assume."""
    if not path or len(path) < 2:
        return path
    out = [tuple(path[0])]
    for a, b in zip(path, path[1:]):
        d = math.dist(a[:2], b[:2])
        if len(a) == 3:
            d = max(d, abs(b[2] - a[2]))
        n = max(1, int(math.ceil(d / spacing)))
        for k in range(1, n + 1):
            t = k / n
            out.append(tuple(a[i] + t * (b[i] - a[i]) for i in range(len(a))))
    return out


# ─────────────────────────────────────────────────────────────────────────────
#  FRONTIER-BASED EXPLORATION
# ─────────────────────────────────────────────────────────────────────────────
# Instead of hardcoded waypoints, the drone autonomously discovers where to
# fly next by analyzing the OctoMap for boundaries between explored (free)
# and unexplored (unknown) space.
#
# Algorithm:
#   1. Initial 360° scan at spawn to seed the map
#   2. Extract frontier cells from /projected_map (free cells adjacent to unknown)
#   3. Cluster frontiers into groups (connected components)
#   4. Score each cluster: bigger + closer = better
#   5. Plan A* path to the best frontier centroid
#   6. Fly there, do 360° scan
#   7. Repeat until no frontiers remain → room is fully mapped
#
# ─────────────────────────────────────────────────────────────────────────────


class FrontierExtractor:
    """
    Extracts, clusters, and scores frontier cells from an OccupancyGrid.

    A frontier cell is a FREE cell (value == 0) that has at least one
    UNKNOWN neighbor (value == -1). These are the edges of explored space.
    """

    MIN_CLUSTER_SIZE = 3       # Catch small doorway frontiers (was 5)
    MIN_DISTANCE = 0.5          # Don't ignore close frontiers (was 1.5)
    MIN_OBSTACLE_CLEARANCE = 3  # Allow frontiers in corners (~0.3m)
    SCORE_SIZE_WEIGHT = 1.5     # Heavily prioritize large frontiers
    SCORE_DIST_WEIGHT = 0.2     # Very light distance penalty (encourages crossing the room)

    @staticmethod
    def _obstacle_distance_at(r, c, obstacle_grid, max_check=8):
        """
        Compute the minimum distance (in cells) from (r, c) to the nearest
        obstacle cell, searching up to max_check cells away.
        Returns max_check if no obstacle found within range.
        """
        h, w = obstacle_grid.shape
        for radius in range(1, max_check + 1):
            for dr in range(-radius, radius + 1):
                for dc in range(-radius, radius + 1):
                    if abs(dr) != radius and abs(dc) != radius:
                        continue  # Only check the outer ring
                    nr, nc = r + dr, c + dc
                    if 0 <= nr < h and 0 <= nc < w and obstacle_grid[nr, nc] == 1:
                        return radius
        return max_check

    @staticmethod
    def extract(occupancy_grid_msg, drone_x, drone_y, unreachable=None):
        """
        Extract, cluster, and rank frontiers from the OccupancyGrid.

        Args:
            occupancy_grid_msg: nav_msgs/OccupancyGrid from OctoMap
            drone_x, drone_y: Current drone position (Gazebo ENU)
            unreachable: List of (x,y) tuples of known unreachable frontiers

        Returns:
            List of (centroid_x, centroid_y, score, size) tuples,
            sorted by score descending. Empty list if no frontiers.
        """
        if unreachable is None:
            unreachable = []

        info = occupancy_grid_msg.info
        w, h = info.width, info.height
        res = info.resolution
        ox = info.origin.position.x
        oy = info.origin.position.y

        # Parse the raw occupancy data into a 2D grid
        raw = np.array(occupancy_grid_msg.data, dtype=np.int8).reshape((h, w))

        # Build obstacle grid for clearance checks
        obstacle_grid = np.where(raw > 50, 1, 0).astype(np.uint8)

        # ── Step 1: Find all frontier cells ──
        # Free cells: value == 0
        # Unknown cells: value == -1
        free = (raw == 0)
        unknown = (raw == -1)

        # A frontier cell is free AND has at least one unknown 4-neighbor
        # Pad unknown with True border because anything outside the grid bounding box is also unknown!
        padded = np.pad(unknown, 1, constant_values=True)
        has_unknown_neighbor = (
            padded[:-2, 1:-1] |   # up
            padded[2:, 1:-1]  |   # down
            padded[1:-1, :-2] |   # left
            padded[1:-1, 2:]      # right
        )
        frontier_mask = free & has_unknown_neighbor

        frontier_cells = np.argwhere(frontier_mask)  # Nx2 array of (row, col)
        if len(frontier_cells) == 0:
            return []

        # ── Step 2: Cluster frontier cells (connected components via BFS) ──
        clusters = []
        visited = np.zeros((h, w), dtype=bool)

        for r, c in frontier_cells:
            if visited[r, c]:
                continue

            # BFS flood fill
            cluster = []
            queue = [(r, c)]
            visited[r, c] = True

            while queue:
                cr, cc = queue.pop(0)
                cluster.append((cr, cc))

                for dr, dc in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
                    nr, nc = cr + dr, cc + dc
                    if (0 <= nr < h and 0 <= nc < w
                            and not visited[nr, nc]
                            and frontier_mask[nr, nc]):
                        visited[nr, nc] = True
                        queue.append((nr, nc))

            if len(cluster) >= FrontierExtractor.MIN_CLUSTER_SIZE:
                clusters.append(cluster)

        if not clusters:
            return []

        # ── Step 3: Score each cluster ──
        results = []
        for cluster in clusters:
            # Centroid in world coordinates
            rows = [c[0] for c in cluster]
            cols = [c[1] for c in cluster]
            center_r = sum(rows) / len(rows)
            center_c = sum(cols) / len(cols)

            # Safety-aware target selection: find the frontier cell that is
            # both close to the centroid AND far from obstacles.
            # Score each cell: closeness_to_centroid * obstacle_clearance
            best_score = -1.0
            best_r, best_c = cluster[0]
            for r, c in cluster:
                centroid_dist = math.sqrt((r - center_r)**2 + (c - center_c)**2)
                obs_dist = FrontierExtractor._obstacle_distance_at(r, c, obstacle_grid)
                # Prefer cells close to centroid but far from obstacles
                cell_score = obs_dist / (1.0 + centroid_dist * 0.3)
                if cell_score > best_score:
                    best_score = cell_score
                    best_r, best_c = r, c

            # Check obstacle clearance — skip targets too close to walls
            obs_clearance = FrontierExtractor._obstacle_distance_at(
                best_r, best_c, obstacle_grid,
                max_check=FrontierExtractor.MIN_OBSTACLE_CLEARANCE + 1)
            if obs_clearance < FrontierExtractor.MIN_OBSTACLE_CLEARANCE:
                # Try to find ANY cell in the cluster with sufficient clearance
                found_safe = False
                for r, c in cluster:
                    d = FrontierExtractor._obstacle_distance_at(
                        r, c, obstacle_grid,
                        max_check=FrontierExtractor.MIN_OBSTACLE_CLEARANCE + 1)
                    if d >= FrontierExtractor.MIN_OBSTACLE_CLEARANCE:
                        best_r, best_c = r, c
                        found_safe = True
                        break
                if not found_safe:
                    continue  # Skip this entire cluster — too close to walls

            cx = ox + (best_c + 0.5) * res
            cy = oy + (best_r + 0.5) * res

            # Distance from drone
            dist = math.hypot(cx - drone_x, cy - drone_y)
            if dist < FrontierExtractor.MIN_DISTANCE:
                continue

            # Check if this frontier is close to a known unreachable one
            is_unreachable = False
            for ux, uy in unreachable:
                if math.hypot(cx - ux, cy - uy) < 1.0:
                    is_unreachable = True
                    break
            if is_unreachable:
                continue

            # Score: prefer big frontiers, penalize far ones
            size = len(cluster)
            score = (size ** FrontierExtractor.SCORE_SIZE_WEIGHT
                     / (dist ** FrontierExtractor.SCORE_DIST_WEIGHT))

            results.append((cx, cy, score, size))

        # Sort by score descending (best frontier first)
        results.sort(key=lambda x: -x[2])
        return results


# ─────────────────────────────────────────────────────────────────────────────
#  A* PLANNER — Plans on OctoMap's /projected_map (sensor-derived)
# ─────────────────────────────────────────────────────────────────────────────
class SensorMapPlanner:
    """
    A* path planner that operates on an OccupancyGrid from OctoMap.
    This is the REAL sensor data, not a hardcoded map.
    """

    def __init__(self, occupancy_grid_msg, safety_margin=0.7, unknown_penalty=3.0):
        info = occupancy_grid_msg.info
        self.unknown_penalty = unknown_penalty
        self.resolution = info.resolution
        self.origin_x = info.origin.position.x
        self.origin_y = info.origin.position.y
        self.width = info.width
        self.height = info.height

        # Convert 1D occupancy data → 2D numpy grid
        # OccupancyGrid values: 0=free, 100=occupied, -1=unknown
        raw = np.array(occupancy_grid_msg.data).reshape((self.height, self.width))

        # Only cells with probability > 50 are treated as obstacles.
        # Unknown (-1) and free (0) cells are passable — the drone can
        # explore through unknown space.
        self.raw = raw
        self.grid = np.where(raw > 50, 1, 0).astype(np.uint8)

        # Inflate obstacles for safety
        self._inflate(safety_margin)

    def _inflate(self, margin_m):
        """Grow obstacle cells by margin_m meters in all directions."""
        cells = int(math.ceil(margin_m / self.resolution))
        if cells <= 0:
            return

        inflated = np.copy(self.grid)
        obstacles = np.argwhere(self.grid == 1)

        for r, c in obstacles:
            r_lo = max(0, r - cells)
            r_hi = min(self.height, r + cells + 1)
            c_lo = max(0, c - cells)
            c_hi = min(self.width, c + cells + 1)
            inflated[r_lo:r_hi, c_lo:c_hi] = 1

        self.grid = inflated

    def world_to_grid(self, x, y):
        c = int((x - self.origin_x) / self.resolution)
        r = int((y - self.origin_y) / self.resolution)
        return r, c

    def grid_to_world(self, r, c):
        x = self.origin_x + (c + 0.5) * self.resolution
        y = self.origin_y + (r + 0.5) * self.resolution
        return x, y

    def is_free(self, r, c):
        return (0 <= r < self.height and
                0 <= c < self.width and
                self.grid[r, c] == 0)

    def plan(self, sx, sy, gx, gy):
        """A* from (sx, sy) to (gx, gy) in world coordinates."""
        start = self.world_to_grid(sx, sy)
        goal = self.world_to_grid(gx, gy)

        # Clamp to grid bounds
        goal = (
            max(0, min(self.height - 1, goal[0])),
            max(0, min(self.width - 1, goal[1]))
        )
        start = (
            max(0, min(self.height - 1, start[0])),
            max(0, min(self.width - 1, start[1]))
        )

        # If start or goal lands in an obstacle, nudge to nearest free cell
        if not self.is_free(*start):
            print(f"  ⚠️  Start ({sx:.2f},{sy:.2f}) is in obstacle — finding nearest free cell")
            start = self._nearest_free(start)
            if start is None:
                print("  ❌  Cannot find free start cell!")
                return None

        if not self.is_free(*goal):
            print(f"  ⚠️  Goal ({gx:.2f},{gy:.2f}) is in obstacle — finding nearest free cell")
            goal = self._nearest_free(goal)
            if goal is None:
                print("  ❌  Cannot find free goal cell!")
                return None

        # Pre-compute wall-proximity cost map: cells close to obstacles
        # cost more to traverse, pushing paths toward corridor centers.
        wall_cost_map = self._compute_wall_proximity_cost()

        # A* with 8-connectivity
        open_set = []
        heapq.heappush(open_set, (0.0, start))
        came_from = {start: None}
        g = {start: 0.0}
        dirs = [(0, 1), (1, 0), (0, -1), (-1, 0),
                (1, 1), (1, -1), (-1, 1), (-1, -1)]

        while open_set:
            _, cur = heapq.heappop(open_set)
            if cur == goal:
                break
            for dr, dc in dirs:
                nxt = (cur[0] + dr, cur[1] + dc)
                if not self.is_free(*nxt):
                    continue

                # Penalty for unknown space (low during exploration, high during user navigation)
                unknown_penalty = self.unknown_penalty if self.raw[nxt[0], nxt[1]] == -1 else 0.0

                # Wall-proximity penalty: cells near obstacles cost more,
                # naturally centering paths in corridors.
                wall_penalty = wall_cost_map[nxt[0], nxt[1]]

                step = (1.414 if dr and dc else 1.0) + unknown_penalty + wall_penalty
                ng = g[cur] + step
                if nxt not in g or ng < g[nxt]:
                    g[nxt] = ng
                    f = ng + math.hypot(goal[0] - nxt[0], goal[1] - nxt[1])
                    heapq.heappush(open_set, (f, nxt))
                    came_from[nxt] = cur

        if goal not in came_from:
            print("  ❌  No path found!")
            return None

        path, cur = [], goal
        while cur is not None:
            path.append(self.grid_to_world(*cur))
            cur = came_from[cur]
        path.reverse()
        return path

    def _nearest_free(self, cell):
        """BFS outward to find the nearest free cell."""
        visited = {cell}
        queue = [cell]
        while queue:
            next_queue = []
            for r, c in queue:
                for dr in range(-1, 2):
                    for dc in range(-1, 2):
                        nb = (r + dr, c + dc)
                        if nb not in visited:
                            if self.is_free(*nb):
                                return nb
                            visited.add(nb)
                            next_queue.append(nb)
            queue = next_queue
        return None

    def _simplify(self, path):
        """Remove collinear intermediate waypoints."""
        if len(path) < 3:
            return path
        result = [path[0]]
        for i in range(1, len(path) - 1):
            dx1 = path[i][0] - path[i - 1][0]
            dy1 = path[i][1] - path[i - 1][1]
            dx2 = path[i + 1][0] - path[i][0]
            dy2 = path[i + 1][1] - path[i][1]
            if abs(dx1 * dy2 - dx2 * dy1) > 1e-4:
                result.append(path[i])
        result.append(path[-1])
        return result

    def _line_of_sight(self, r0, c0, r1, c1):
        """
        Bresenham line-of-sight check between (r0,c0) and (r1,c1).
        Returns True if all cells on the line are free.
        """
        dr = abs(r1 - r0)
        dc = abs(c1 - c0)
        sr = 1 if r1 > r0 else -1
        sc = 1 if c1 > c0 else -1

        r, c = r0, c0

        if dc > dr:
            err = dc // 2
            while c != c1:
                if not self.is_free(r, c):
                    return False
                err -= dr
                if err < 0:
                    r += sr
                    err += dc
                c += sc
        else:
            err = dr // 2
            while r != r1:
                if not self.is_free(r, c):
                    return False
                err -= dc
                if err < 0:
                    c += sc
                    err += dr
                r += sr

        return self.is_free(r1, c1)

    def plan_theta_star(self, sx, sy, gx, gy):
        """
        Theta* path planning — any-angle A* with line-of-sight shortcuts.
        Produces smoother paths than A* by allowing straight-line connections
        between non-adjacent cells when there's clear line-of-sight.

        The sparse Theta* path is then interpolated to produce dense waypoints
        needed for collision checking during flight.
        """
        start = self.world_to_grid(sx, sy)
        goal = self.world_to_grid(gx, gy)

        # Clamp to grid bounds
        goal = (
            max(0, min(self.height - 1, goal[0])),
            max(0, min(self.width - 1, goal[1]))
        )
        start = (
            max(0, min(self.height - 1, start[0])),
            max(0, min(self.width - 1, start[1]))
        )

        if not self.is_free(*start):
            print(f"  \u26a0\ufe0f  Start ({sx:.2f},{sy:.2f}) is in obstacle \u2014 finding nearest free cell")
            start = self._nearest_free(start)
            if start is None:
                print("  \u274c  Cannot find free start cell!")
                return None

        if not self.is_free(*goal):
            print(f"  \u26a0\ufe0f  Goal ({gx:.2f},{gy:.2f}) is in obstacle \u2014 finding nearest free cell")
            goal = self._nearest_free(goal)
            if goal is None:
                print("  \u274c  Cannot find free goal cell!")
                return None

        wall_cost_map = self._compute_wall_proximity_cost()

        open_set = []
        heapq.heappush(open_set, (0.0, start))
        came_from = {start: None}
        g = {start: 0.0}
        dirs = [(0, 1), (1, 0), (0, -1), (-1, 0),
                (1, 1), (1, -1), (-1, 1), (-1, -1)]

        while open_set:
            _, cur = heapq.heappop(open_set)
            if cur == goal:
                break
            for dr, dc in dirs:
                nxt = (cur[0] + dr, cur[1] + dc)
                if not self.is_free(*nxt):
                    continue

                unknown_penalty = 3.0 if self.raw[nxt[0], nxt[1]] == -1 else 0.0
                wall_penalty = wall_cost_map[nxt[0], nxt[1]]

                # Theta* shortcut: check if grandparent has line-of-sight
                parent = came_from.get(cur)
                if (parent is not None
                        and self._line_of_sight(parent[0], parent[1],
                                                nxt[0], nxt[1])):
                    # Direct connection from grandparent to neighbor
                    new_g = g[parent] + math.hypot(
                        nxt[0] - parent[0], nxt[1] - parent[1]
                    ) + unknown_penalty + wall_penalty
                    use_parent = parent
                else:
                    # Standard A* connection through cur
                    step = (1.414 if dr and dc else 1.0) + unknown_penalty + wall_penalty
                    new_g = g[cur] + step
                    use_parent = cur

                if nxt not in g or new_g < g[nxt]:
                    g[nxt] = new_g
                    f = new_g + math.hypot(goal[0] - nxt[0], goal[1] - nxt[1])
                    heapq.heappush(open_set, (f, nxt))
                    came_from[nxt] = use_parent

        if goal not in came_from:
            print("  \u274c  No Theta* path found!")
            return None

        # Reconstruct sparse path
        sparse_path, cur = [], goal
        while cur is not None:
            sparse_path.append(self.grid_to_world(*cur))
            cur = came_from[cur]
        sparse_path.reverse()

        # Interpolate for dense collision checking
        return self._interpolate_path(sparse_path, spacing=0.1)

    def _interpolate_path(self, path, spacing=0.1):
        """
        Interpolate a sparse path to add intermediate points at `spacing` metre
        intervals. This gives the dynamic obstacle checker enough granularity
        while preserving Theta*'s smooth straight-line segments.
        """
        if len(path) < 2:
            return path

        dense = [path[0]]
        for i in range(1, len(path)):
            x0, y0 = path[i - 1]
            x1, y1 = path[i]
            seg_len = math.hypot(x1 - x0, y1 - y0)
            if seg_len < 1e-6:
                continue
            n_steps = max(1, int(seg_len / spacing))
            for s in range(1, n_steps + 1):
                t = s / n_steps
                dense.append((x0 + t * (x1 - x0), y0 + t * (y1 - y0)))

        return dense

    def _compute_wall_proximity_cost(self):
        """
        Build a cost map where cells near obstacles have extra traversal cost.
        This makes A* naturally prefer corridor centers over wall-grazing paths.

        Cells at distance d from nearest obstacle get penalty:
          d=1: 4.0, d=2: 2.0, d=3: 0.5, d>=4: 0.0
        """
        cost_map = np.zeros((self.height, self.width), dtype=np.float32)
        obstacles = np.argwhere(self.grid == 1)

        if len(obstacles) == 0:
            return cost_map

        # Distance penalties: index = distance in cells, value = cost
        penalties = {1: 4.0, 2: 2.0, 3: 0.5}
        max_dist = 3

        for r, c in obstacles:
            for d in range(1, max_dist + 1):
                r_lo = max(0, r - d)
                r_hi = min(self.height, r + d + 1)
                c_lo = max(0, c - d)
                c_hi = min(self.width, c + d + 1)
                # Apply penalty to the ring at distance d
                # (np.maximum ensures we keep the highest penalty if overlapping)
                cost_map[r_lo:r_hi, c_lo:c_hi] = np.maximum(
                    cost_map[r_lo:r_hi, c_lo:c_hi], penalties[d])

        # Zero out costs on obstacle cells themselves (they're impassable anyway)
        cost_map[self.grid == 1] = 0.0
        return cost_map

    def nearest_obstacle_world_dist(self, wx, wy):
        """
        Return the approximate distance (in metres) from world position
        (wx, wy) to the nearest REAL obstacle cell (raw grid, NOT inflated).
        Used for reactive safety checks — must measure from actual walls,
        not from inflated zones which would cause false positives.
        """
        r, c = self.world_to_grid(wx, wy)
        if not (0 <= r < self.height and 0 <= c < self.width):
            return 0.0  # Out of bounds = unsafe

        # Build raw obstacle mask (not inflated)
        raw_obstacles = (self.raw > 50)

        # BFS outward to find nearest real obstacle
        for radius in range(0, 15):
            for dr in range(-radius, radius + 1):
                for dc in range(-radius, radius + 1):
                    if abs(dr) != radius and abs(dc) != radius:
                        continue
                    nr, nc = r + dr, c + dc
                    if (0 <= nr < self.height and 0 <= nc < self.width
                            and raw_obstacles[nr, nc]):
                        return radius * self.resolution
        return 15.0 * self.resolution  # Far from obstacles


# ─────────────────────────────────────────────────────────────────────────────
#  AUTONOMOUS NAVIGATOR NODE
# ─────────────────────────────────────────────────────────────────────────────
class AutonomousNavigator(Node):
    """
    State Machine:
      INIT       → waiting for PX4 + Gazebo data
      TAKEOFF    → arming and ascending to flight altitude
      EXPLORING  → flying scan waypoints + rotating at each
      READY      → map built, hovering, waiting for user goal
      NAVIGATING → following A* path to goal
    """

    def __init__(self):
        super().__init__('autonomous_navigator')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            depth=5
        )

        # World name selects the Gazebo pose topic. launch_sim.sh bridges
        # house_3room, launch_sim_360.sh bridges house_2floor:
        #   --ros-args -p world:=house_3room
        self.declare_parameter('world', 'house_2floor')
        world = str(self.get_parameter('world').value)
        self._dv_init()                                          # AHPPA-S15
        self._viz_world = world

        # ── Subscribers ──
        # AHPPA-S6: pose source. Gazebo ground truth by default; /ahppa/pose (PX4 EKF2,
        # see core/px4_pose_bridge.py) on hardware and in hardware rehearsals.
        self.declare_parameter('pose_topic', '')
        pose_topic = str(self.get_parameter('pose_topic').value) or f'/world/{world}/dynamic_pose/info'
        print(f'  [pose] position source: {pose_topic}')
        self.gz_sub = self.create_subscription(
            TFMessage, pose_topic,
            self.gz_pose_cb, qos)
        self.odom_sub = self.create_subscription(
            VehicleOdometry, '/fmu/out/vehicle_odometry',
            self.odom_cb, qos)
        self.goal_sub = self.create_subscription(
            PoseStamped, '/goal_pose',
            self.goal_cb, 10)
        # RViz "Publish Point" raycasts against rendered geometry, so the
        # click carries a real z — unlike "2D Goal Pose", which is always z=0.
        self.click_sub = self.create_subscription(
            PointStamped, '/clicked_point',
            self.clicked_cb, 10)
        self.map_sub = self.create_subscription(
            OccupancyGrid, '/projected_map',
            self.map_cb, 10)
        self.pc2_sub = self.create_subscription(
            PointCloud2, '/octomap_point_cloud_centers',
            self.pc2_cb, 10)

        # ── Publishers ──
        self.path_pub = self.create_publisher(Path, '/plan', 10)
        # Latched state topic so late-joining nodes (e.g. semantic pipeline)
        # immediately learn the current phase
        state_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            depth=1)
        self.nav_state_pub = self.create_publisher(String, '/nav_state', state_qos)
        self.offboard_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', qos)
        self.setpoint_pub = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos)
        self.command_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', qos)

        # ── State ──
        self.gz_pos = None       # Gazebo ENU [x, y, z]
        self.px4_pos = None      # PX4 NED  [x, y, z]
        self.occupancy_grid = None  # Latest OccupancyGrid from OctoMap
        self.planner_cache = None   # Latest SensorMapPlanner instance for quick collision checks
        self.octomap_3d = OctoMap3DQuery(resolution=0.10)  # 3D voxel query

        self._set_state('INIT')  # Also broadcasts on latched /nav_state
        self.waypoints = []      # Current path waypoints: [(x,y,z), ...]
        self.wp_idx = 0
        self.goal_xy = None      # Store goal for replanning
        self.goal_layer = None   # ...and its layer, so a replan stays on the right floor
        self.current_alt = 1.8   # Current target altitude (smoothed)

        # Frontier exploration state
        self.scan_yaw = 0.0           # Current rotation angle during 360° scan
        self.scan_rotating = False
        self.frontier_target = None   # Current frontier goal (x, y) or None
        self.frontier_path = []       # A* path to current frontier
        self.frontier_wp_idx = 0      # Index into frontier_path
        self.frontier_scans = 0       # Total 360° scans completed
        # Frontier exploration is now OPT-IN. Default: take off, hover, and
        # wait for a clicked goal. Enable with:
        #   --ros-args -p explore:=true
        self.declare_parameter('explore', False)
        self.EXPLORE_ON_START = bool(self.get_parameter('explore').value)
        self.frontier_phase = 'INITIAL_SCAN'  # INITIAL_SCAN → FINDING → FLYING → SCANNING → RETREATING
        self.last_frontier_time = 0.0 # Throttle frontier extraction (expensive)
        self.FRONTIER_INTERVAL = 3.0  # Re-extract frontiers every N seconds
        self.no_frontier_count = 0    # Consecutive times no frontier found
        self.NO_FRONTIER_LIMIT = 3    # Declare done after N consecutive misses
        self.unreachable_frontiers = [] # List of (x,y) that A* failed to reach

        # Reactive safety / stuck detection state
        self.retreat_target = None          # (px4_x, px4_y) to retreat to
        self.retreat_start_time = 0.0       # When retreat started
        self.RETREAT_DURATION = 2.0         # Seconds to hold retreat position
        self.last_position_time = self._now()  # For stuck detection (sim time)
        self.last_position_xy = None        # Last recorded position (Gazebo ENU)
        self.STUCK_TIME_LIMIT = 40.0
        self.STUCK_MOVE_THRESHOLD = 0.15
        self.replan_timestamps = []         # Timestamps of recent replans
        self.MAX_REPLANS_WINDOW = 3         # Max replans within REPLAN_WINDOW_SEC
        self.REPLAN_WINDOW_SEC = 10.0       # Window for counting replans

        # Parameters
        self.ALTITUDE = 1.8          # Flight altitude (metres)
        # Altitude to hover at in READY. Starts at ALTITUDE and follows the
        # last goal reached, so after flying upstairs the drone stays there
        # instead of sinking back to 1.8 m (fixed 2026-11-17).
        self.hold_alt = self.ALTITUDE
        # Crash response (2026-11-17 flight: flipped against the atrium railing
        # at 380 s and tumbled with motors on for 45 s while this node kept
        # sending setpoints and replanning). Tilt above CRASH_TILT_DEG for
        # CRASH_HOLD_S of sim time -> force-disarm and stop commanding.
        self.tilt_deg = 0.0
        self.CRASH_TILT_DEG = 60.0
        self.CRASH_HOLD_S = 0.25
        self._tilt_since = None
        self.WP_REACH_DIST = 0.25    # Slightly more forgiving (was 0.15)
        self.SCAN_WP_REACH = 0.5     # Distance to consider scan position reached
        self.YAW_STEP = 0.03         # Slower rotation = better scan quality (was 0.04)
        self.SAFETY_MARGIN = float(os.environ.get('AHPPA_SAFETY_MARGIN', '0.40'))  # Obstacle inflation for A* (was 0.20)
        # Stage 1 (2026-12-05): the 0.44 m cage is wider than the bare x500, so
        # with the 0.40 m margin a caged drone scraped mapped walls. Caged
        # flights set AHPPA_SAFETY_MARGIN=0.55 and AHPPA_BODY_R=0.44.
        # Doorway clearance: 2.5m - 2*(0.075 wall + 0.40 inflate) = 1.55m gap

        # Stability: velocity clamping + yaw smoothing
        self.MAX_NAV_DELTA = 1.5     # Max target distance from drone (metres)
        self.current_yaw = 0.0       # Smoothed yaw angle (radians)
        self._people_init()                                       # AHPPA-S28
        self.YAW_SMOOTH = 0.15       # Yaw interpolation factor (0=no turn, 1=snap)
        self.ALT_SMOOTH = 0.10       # Altitude interpolation factor
        self.MAX_ALT_DELTA = 0.5     # Max altitude change per tick (metres)

        # Obstacle avoidance: check path every N ticks
        self.AVOIDANCE_CHECK_INTERVAL = 40  # Check every 40 ticks (2 seconds at 20Hz)
        self.avoidance_tick = 0

        # ── AHPPA: dwell + deadlock timing on SIM time, same as the rest ──
        if _ahppa is not None:
            _ahppa.set_clock(self._now)
            print(f"  [portfolio] clock: "
                  f"{'sim' if self._uses_sim_time() else 'WALL (use_sim_time is false)'}")

        # ── AHPPA v3: fast "commanded forward, not moving" trigger ──
        self._stuck_hist = []         # (t, x, y, z) since the current path was set
        self._stuck_wps = None        # the waypoint list the history belongs to
        self._tilt_hist = []          # (t, tilt_deg, x, y, z), last IMPACT_HIST_S
        self._recover = None          # dict(target ENU, until) while backing off
        # ── Stage 2: learned contact model ──
        self._s2, self._last_sp_ned, self._s2_last, self._s2_hist = None, None, -1e9, []
        if S2_DETECT == 'learned' or S2_LOCALISE:
            self._s2 = _ContactModel(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'ahppa',
                                                  's2_model.npz'), cage=self.BODY_R > 0.42)
            print(f'  [s2] model loaded: threshold {self._s2.thr:.2f}, cage={self.BODY_R > 0.42}')

        # ── AHPPA-S4 safety layer ──
        self._safe = _SafetyGuard(body_r=self.BODY_R, mode=S4_SAFETY_MODE) if S4_SAFETY else None
        # AHPPA-S8
        self.yaw_enu = 0.0
        self._sonar = _SonarLayer() if S8_SONAR else None
        self._sonar_r, self._sonar_v, self._s8_slow_ticks, self._s8_replans, self._s8_tprint = None, -1, 0, 0, -1e9
        if S8_SONAR or S8_SLOW:
            from std_msgs.msg import Float32MultiArray as _F32A
            self.create_subscription(_F32A, '/sonar/ranges', self._sonar_cb, 10)
            print(f'  [sonar] layer {"ON" if S8_SONAR else "off"}, suspected-glass slowdown {"ON" if S8_SLOW else "off"}')
        # AHPPA-S7A: on hardware (pose from PX4) the estimate can keep streaming while EKF2 has
        # stopped fusing vision (dead reckoning). Treat that like stale odometry: hold, then land.
        self._ev_ok = True
        if S4_SAFETY and pose_topic != f'/world/{world}/dynamic_pose/info':
            from px4_msgs.msg import EstimatorStatusFlags as _ESF
            self.create_subscription(_ESF, '/fmu/out/estimator_status_flags', self._esf_cb, qos)
            print('  [safety] watching EKF2 vision fusion (estimator_status_flags.cs_ev_pos)')
        self._safe_why, self._safe_mem, self._t_odom, self._safe_landing = None, 0, None, False
        self._bat, self._bat_rtl, self._bat_log = [], False, -1e9                    # AHPPA-S29f
        self._fresh, self._anc_t = None, -1e9                                       # AHPPA-S29m
        self._lc = None                                                             # AHPPA-S30f
        if self.LOOP:
            from std_msgs.msg import Float32MultiArray as _F32A
            self._lc = dict(cells={}, t_upd=-1e9, t_match=-1e9, hold=-1e9, n=0, pts=None,
                            pub=self.create_publisher(_F32A, '/ahppa/loop_correction', 10), F=_F32A)
            self.create_subscription(PointCloud2, os.environ.get('AHPPA_LOOP_TOPIC', '/fused_points'),
                                     self._s30f_cb, qos)
            print('  🔁 [S30f] loop closure: matching the live scan to places seen before', flush=True)
        if self.ANCHOR:
            self.create_subscription(PointCloud2, os.environ.get('AHPPA_ANCHOR_TOPIC', '/fused_points'),
                                     self._s29m_cb, qos)
            print('  ⚓ [S29m] anchoring contact walls to the live depth cloud')
        if self.BAT_RTL:
            from px4_msgs.msg import BatteryStatus as _BS
            self.create_subscription(_BS, os.environ.get('AHPPA_BAT_TOPIC', '/fmu/out/battery_status_v1'), self._s29f_bat_cb, qos)   # AHPPA-S29f2: PX4 versions the topic name
            print(f'  🔋 [S29f] low-battery return ON (reserve {self.BAT_RESERVE:.0%})')
        self._safe_tprint = -1e9

        # ── Control timer: 20 Hz ──
        self.create_timer(0.05, self.control_loop)
        self._s28q_start()                                    # AHPPA-S28q: setpoint keep-alive

        # ── Demo overlay (AHPPA_VIZ=1): drone, trail, unseen obstacles and the
        #    contact memory as RViz markers. Display only: nothing here feeds
        #    back into planning or control. ──
        self._viz_kind, self._viz_trail = None, []
        if os.environ.get('AHPPA_VIZ', '0') == '1':
            self.viz_pub = self.create_publisher(MarkerArray, '/ahppa/viz', 10)
            self.create_timer(0.2, self._viz_tick)

        print("\n╔══════════════════════════════════════════════════════════╗")
        print("║   🧠 AUTONOMOUS NAVIGATOR v6 — SAFE FRONTIER EXPLORER  ║")
        print("╠══════════════════════════════════════════════════════════╣")
        print("║  Phase 1: Takeoff → 1.8m                               ║")
        print("║  Phase 2: Frontier-based exploration (autonomous)       ║")
        print("║           Reactive safety + stuck detection + retreat   ║")
        print("║           Stops when no frontiers remain (room mapped)  ║")
        print("║  Phase 3: Click '2D Goal Pose' in RViz                  ║")
        print("║  Phase 4: A* plans obstacle-free path → flies!          ║")
        print("╚══════════════════════════════════════════════════════════╝\n")

    # ── Callbacks ─────────────────────────────────────────────────────────────

    def gz_pose_cb(self, msg):
        """Get drone's ground-truth position from Gazebo."""
        for tf in msg.transforms:
            if 'x500' in tf.child_frame_id.lower():
                t = tf.transform.translation
                self.gz_pos = np.array([t.x, t.y, t.z])
                if S3_DRIFT.on:  # AHPPA-S3
                    dx, dy = S3_DRIFT.offset(self.get_clock().now().nanoseconds / 1e9, jitter=True)
                    self.gz_pos = self.gz_pos + np.array([dx, dy, 0.0])
                return
        if msg.transforms:
            t = msg.transforms[0].transform.translation
            self.gz_pos = np.array([t.x, t.y, t.z])

    def _sonar_cb(self, msg):  # AHPPA-S8
        self._sonar_r = np.array(msg.data, dtype=float)
        if self._sonar is not None and self.gz_pos is not None and self.gz_pos[2] > 0.5:
            self._sonar.update((float(self.gz_pos[0]), float(self.gz_pos[1])), self.yaw_enu, self._sonar_r)
            if _ahppa is not None:
                _ahppa.SONAR_PTS = self._sonar.occupied_points()

    def odom_cb(self, msg):
        self.px4_pos = np.array([msg.position[0], msg.position[1], msg.position[2]])
        if getattr(self, '_safe', None) is not None and getattr(self, '_ev_ok', True):  # AHPPA-S4/S7A
            self._t_odom = self._now()
        w, x, y, z = (float(v) for v in msg.q)
        if not math.isnan(w):
            # AHPPA-S8: heading in the map (ENU) frame, from PX4's NED/FRD attitude
            self.yaw_enu = math.pi / 2 - math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
            # angle between the body z axis and the world vertical
            c = max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y)))
            self.tilt_deg = math.degrees(math.acos(c))
            # AHPPA-S12: thrust = -body z; NED (n, e) -> ENU (e, n)
            self._thrust_xy = (-2.0 * (y * z - w * x), -2.0 * (x * z + w * y))
            if self._s2 is not None:
                roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
                pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
                self._s2.push(msg.timestamp / 1e6, msg.position, msg.velocity, roll, pitch,
                              msg.angular_velocity, self._last_sp_ned)

    def map_cb(self, msg):
        """Store the latest projected OccupancyGrid from OctoMap and update planner cache."""
        self.occupancy_grid = msg
        try:
            self.planner_cache = SensorMapPlanner(msg, safety_margin=self.SAFETY_MARGIN)
        except Exception:
            pass

    def pc2_cb(self, msg):
        """Update the 3D OctoMap query from PointCloud2 voxel centers."""
        self.octomap_3d.update_from_pointcloud2(msg)

    def clicked_cb(self, msg):
        """RViz Publish Point -> 3D goal. Click a voxel on the floor you want."""
        ps = PoseStamped()
        ps.header = msg.header
        ps.pose.position.x = msg.point.x
        ps.pose.position.y = msg.point.y
        ps.pose.position.z = msg.point.z
        ps.pose.orientation.w = 1.0
        lyr = layer_for_z(msg.point.z)
        print(f"\n  3D goal clicked: ({msg.point.x:.2f}, {msg.point.y:.2f}, "
              f"z={msg.point.z:.2f})  ->  layer {lyr} (z={Z_LAYERS[lyr]:.1f} m)")
        self.goal_cb(ps)

    def goal_cb(self, msg):
        """Handle user clicking '2D Goal Pose' in RViz."""
        if self.state != 'READY':
            print("⚠️  Drone is not ready yet! Wait for exploration to complete.")
            return

        if self.occupancy_grid is None:
            print("⚠️  No sensor map available! The OctoMap hasn't built yet.")
            return

        if self.gz_pos is None:
            print("⚠️  No Gazebo position received.")
            return

        gx = msg.pose.position.x
        gy = msg.pose.position.y
        g_layer = None

        print(f"\n🎯  Goal received: ({gx:.2f}, {gy:.2f})")
        print(f"   Drone is at: ({self.gz_pos[0]:.2f}, {self.gz_pos[1]:.2f}, z={self.gz_pos[2]:.2f})")
        if getattr(self, '_home_xy', None) is None:      # AHPPA-S9: the start, for reposition
            self._home_xy = (float(self.gz_pos[0]), float(self.gz_pos[1]))
            self._repo_goal, self._repo_mem, self._repo_n = None, 0, 0

        # Try 2.5D planning if 3D data is available, else fall back to 2D
        path = None
        if self.octomap_3d.is_ready:
            print(f"   Planning with 2.5D multi-layer planner (3D data: {self.octomap_3d.num_voxels} voxels)...")
            self.octomap_3d.debug_summary()
            try:
                planner = MultiLayerPlanner(self._grid_for_goal(), self.octomap_3d,
                                            safety_margin=self.SAFETY_MARGIN, unknown_penalty=50.0)
                # Use standard A* (dense path) instead of Theta* (sparse path)
                gz = msg.pose.position.z
                s_layer = layer_for_z(self.gz_pos[2])
                g_layer = layer_for_z(gz) if gz > 0.3 else None
                if g_layer is not None:
                    print(f"   start layer {s_layer} (z={Z_LAYERS[s_layer]:.1f}) "
                          f"-> goal layer {g_layer} (z={Z_LAYERS[g_layer]:.1f})")
                path = self._plan_layers(planner, self.gz_pos[0], self.gz_pos[1], s_layer,
                                         gx, gy, g_layer)
                self._viz_kind = getattr(planner, 'last_memory', None)
            except Exception as e:
                print(f"   ⚠️  2.5D planner failed ({e}), falling back to 2D...")
                path = None

        if path:                                               # AHPPA-S28m
            path = self._s28m_storey_fix(path)
        if path is None and not self._fallback_ok(g_layer):
            print("   ❌ No 2.5D path, and the 2D fallback is refused above the ground floor. "
                  "Hovering.")
        elif path is None:
            print(f"   Planning with 2D A* (fallback)...")
            planner_2d = SensorMapPlanner(self.occupancy_grid, safety_margin=self.SAFETY_MARGIN, unknown_penalty=50.0)
            path_2d = planner_2d.plan(self.gz_pos[0], self.gz_pos[1], gx, gy)
            if path_2d:
                # Convert 2D path to 3D by adding default altitude
                path = [(x, y, self.ALTITUDE) for x, y in path_2d]

        if path:
            self.waypoints = densify_path(path)
            self.wp_idx = 0
            self.goal_xy = (gx, gy)
            self.goal_layer = g_layer if self.octomap_3d.is_ready else None
            self._set_state('NAVIGATING')
            self._publish_rviz_path(path)
            # Count altitude changes
            alt_changes = sum(1 for i in range(1, len(path))
                              if abs(path[i][2] - path[i-1][2]) > 0.1)
            print(f"   ✅ Path found — {len(path)} waypoints, {alt_changes} altitude changes. Flying!")
        else:
            print("   ❌ No path found. Try a different target.")

    # ── Control Loop ──────────────────────────────────────────────────────────────────

    def _uses_sim_time(self):
        try:
            return bool(self.get_parameter('use_sim_time').value)
        except Exception:
            return False

    def _now(self):
        """Seconds on the node clock: SIM time when use_sim_time:=true.
        Every timer in the navigator goes through this so stuck detection,
        retreat and frontier throttling all scale with the real-time factor.
        Before the first /clock message sim time reads 0; fall back to wall
        time only for that startup window so nothing waits forever."""
        t = self.get_clock().now().nanoseconds / 1e9
        return t if t > 0.0 else time.monotonic()

    RETRY_EVERY_S = 3.0      # no path: hover and replan this often ...
    RETRY_WINDOW_S = float(os.environ.get('AHPPA_RETRY_WINDOW_S', '60'))   # ... for this long before giving the goal up (AHPPA-S28h: env)

    def _diagnose_no_path(self):
        """Log what the map holds near the drone and the goal when no path is
        found (Stage 1: five v3.1 flights gave up with start AND goal 'in
        obstacle', one before any contact)."""
        try:
            import numpy as _np
            V = self.octomap_3d.voxel_centers
            pts = {'drone': (float(self.gz_pos[0]), float(self.gz_pos[1]), float(self.gz_pos[2]))}
            if self.goal_xy is not None:
                pts['goal'] = (float(self.goal_xy[0]), float(self.goal_xy[1]), float(self.gz_pos[2]))
            mem = len(getattr(_ahppa, 'MEMORY', []) or []) if _ahppa is not None else 0
            print(f"  🔎 [diag] no path: {0 if V is None else len(V)} occupied voxels, {mem} remembered contacts, "
                  f"remembered-only voxels {getattr(self.octomap_3d, 'remembered_only', '?')}")
            try:                                        # AHPPA-S13 dump
                ld = os.environ.get('AHPPA_LOG_DIR')
                if ld and V is not None:
                    self._np_k = getattr(self, '_np_k', 0) + 1
                    mm = self.octomap_3d.memory_only_mask()
                    g = self.occupancy_grid.info
                    _np.savez_compressed(f"{ld}/nopath_{self._np_k:02d}.npz", V=V,
                        mem=(mm if mm is not None else _np.zeros(len(V), bool)),
                        drone=_np.array(pts['drone']), goal=_np.array(pts.get('goal', (_np.nan,) * 3)),
                        t=self._now(), grid=_np.array([g.origin.position.x, g.origin.position.y,
                                                       g.resolution, g.width, g.height]),
                        margin=self.SAFETY_MARGIN)
            except Exception as e:
                print(f"  🔎 [diag] dump failed: {e}")
            if V is None or not len(V):
                return
            for k, (x, y, z) in pts.items():
                d = _np.hypot(V[:, 0] - x, V[:, 1] - y)
                for r in (0.5, 1.0):
                    m = d <= r
                    band = m & (_np.abs(V[:, 2] - z) <= 0.3)
                    zs = V[m, 2]
                    print(f"  🔎 [diag] {k} ({x:.2f}, {y:.2f}, {z:.2f}): within {r:.1f} m {int(m.sum())} voxels "
                          f"({int(band.sum())} in the +/-0.3 m band)"
                          + (f", z {zs.min():.2f}..{zs.max():.2f}" if m.any() else ""))
        except Exception as e:
            print(f"  🔎 [diag] failed: {e}")

    def _set_state(self, new_state):
        """Change navigator state and broadcast it on /nav_state (latched)."""
        self.state = new_state
        msg = String()
        msg.data = new_state
        self.nav_state_pub.publish(msg)

    def _check_crash(self):
        """True (and the vehicle killed) once tilt stays past the limit."""
        if self.state in ('INIT', 'CRASHED'):
            return self.state == 'CRASHED'
        _low = (self.gz_pos is not None and float(self.gz_pos[2]) < 0.35 and self.tilt_deg > 30.0
                and self.state in ('NAVIGATING', 'EXPLORING', 'READY', 'RETRY_WAIT')
                and not getattr(self, '_safe_landing', False))                    # AHPPA-S18c
        if _low:
            _n = self._now()
            self._low_since = getattr(self, '_low_since', None) or _n
            if _n - self._low_since >= 1.0:
                print(f"\n  💥 CRASH: fell, tilt {self.tilt_deg:.0f}° at z {float(self.gz_pos[2]):.2f} m for 1 s "
                      f"- force-disarming, no further setpoints or replans.")
                self._send_command(400, param1=0.0, param2=21196.0)
                self.waypoints, self.goal_xy, self.goal_layer = [], None, None
                self._set_state('CRASHED')
                return True
        else:
            self._low_since = None
        if self.tilt_deg < self.CRASH_TILT_DEG:
            self._tilt_since = None
            return False
        now = self._now()
        if self._tilt_since is None:
            self._tilt_since = now
            return False
        if now - self._tilt_since < self.CRASH_HOLD_S:
            return False
        print(f"\n  💥 CRASH: tilt {self.tilt_deg:.0f}° for {now - self._tilt_since:.2f} s "
              f"- force-disarming, no further setpoints or replans.")
        # MAV_CMD_COMPONENT_ARM_DISARM, param1 = 0 (disarm), param2 = 21196 (force)
        self._send_command(400, param1=0.0, param2=21196.0)
        self.waypoints = []
        self.goal_xy = None
        self.goal_layer = None
        if getattr(self, '_safe', None) is not None:
            print(f'  🛡️  [safety] ticks cut per rule: {self._safe.counts}')
        self._set_state('CRASHED')
        return True

    # ── AHPPA-S4 safety layer ────────────────────────────────────────────
    def _esf_cb(self, msg):
        ok = bool(msg.cs_ev_pos)
        if ok != self._ev_ok:
            print(f"  🛡️  [safety] EKF2 vision fusion {'back' if ok else 'LOST'}")
        self._ev_ok = ok

    def _safety_tick(self):
        """Stale odometry -> hold, then land. Feeds contact alarms to the guard.
        True when this tick's setpoint has been sent here."""
        now = self._now()
        mem = len(getattr(_ahppa, 'MEMORY', []) or []) if _ahppa is not None else 0
        if mem > self._safe_mem or self._recover is not None:
            self._safe.contact(now)
        self._safe_mem = mem
        if self.BAT_RTL and not self._safe_landing:                                  # AHPPA-S29f
            self._s29f_bat_check(now)
        if self.LOOP and not self._safe_landing:                                       # AHPPA-S30f
            try:
                self._s30f_tick(self._now())
            except Exception as e:
                print(f'  [S30f] loop tick failed: {e}')
        if self.ANCHOR and _ahppa is not None and not self._safe_landing:              # AHPPA-S29m
            try:
                self._s29m_tick(now)
            except Exception as e:
                print(f'  [S29m] anchor tick failed: {e}')
        if _ahppa is not None and not self._safe_landing and self.state == 'NAVIGATING':   # AHPPA-S29l
            try:
                self._s29l_pass(now)
            except Exception as e:
                print(f'  [S29l] pass check failed: {e}')
        if self._safe_landing:
            self._resume_check(now)                                                  # AHPPA-S19b
            return True     # AHPPA-S7A: a safety landing is final unless AHPPA_RESUME=1
        # AHPPA-S28v: a long replan blocks this node's executor, so odometry piles up unread and looks
        # stale. Count odometry age only from when the loop last ran normally, not across its own stall.
        lt = getattr(self, '_s28v_tick', None)
        self._s28v_tick = now
        if lt is not None and now - lt > float(os.environ.get('AHPPA_LOOP_STALL_S', '0.5')):
            self._s28v_resume = now
            self._s28v_n = getattr(self, '_s28v_n', 0) + 1
        t_od = self._t_odom if self._t_odom is not None else now
        t_od = max(t_od, getattr(self, '_s28v_resume', -1e9))
        st = self._safe.odom_state(now, t_od)
        if st == 'ok' or self.state not in ('NAVIGATING', 'RETRY_WAIT'):
            return False
        if st == 'land' and not self._safe_landing:
            print('  🛡️  [safety] no valid odometry for 3 s - LANDING')
            if self.goal_xy is not None:                                             # AHPPA-S19b
                _gz = Z_LAYERS[self.goal_layer] if self.goal_layer is not None else self.ALTITUDE
                self._resume_goal = (float(self.goal_xy[0]), float(self.goal_xy[1]), float(_gz))
            self._send_command(21)
            self._safe_landing = True
        elif st == 'hold':
            self._send_position(self.px4_pos[0], self.px4_pos[1], -self.current_alt, yaw=self.current_yaw)
        return True

    BAT_RTL = os.environ.get('AHPPA_BATTERY_RTL', '0') == '1'                    # AHPPA-S29f
    BAT_RESERVE = float(os.environ.get('AHPPA_BAT_RESERVE', '0.08'))
    BAT_V = float(os.environ.get('AHPPA_BAT_V', '0.25'))

    LOOP = os.environ.get('AHPPA_LOOP', '0') == '1'                             # AHPPA-S30f
    LOOP_PERIOD = float(os.environ.get('AHPPA_LOOP_PERIOD', '3.0'))
    LOOP_AGE = float(os.environ.get('AHPPA_LOOP_AGE', '25'))
    LOOP_MIN = int(os.environ.get('AHPPA_LOOP_MIN', '60'))
    LOOP_GAIN = float(os.environ.get('AHPPA_LOOP_GAIN', '1.5'))                  # AHPPA-S30f2: was 1.15
    LOOP_FIT = float(os.environ.get('AHPPA_LOOP_FIT', '0.5'))

    def _s30f_cb(self, msg):
        """AHPPA-S30f: keep the latest flight-height scan (estimate frame) and grow the place map (<= 2 Hz)."""
        lc = self._lc
        now = self._now()
        if self.gz_pos is None or not hasattr(self, 'yaw_enu') or now - lc['t_upd'] < 0.5:
            return
        P = self.octomap_3d._parse_pc2(msg)
        if P is None or len(P) == 0:
            return
        P = P[(np.abs(P[:, 2]) < 0.4) & (np.hypot(P[:, 0], P[:, 1]) < 6.0) & (np.hypot(P[:, 0], P[:, 1]) > 0.5)]
        if len(P) < 20:
            return
        c, s_ = math.cos(self.yaw_enu), math.sin(self.yaw_enu)
        X = self.gz_pos[0] + c * P[:, 0] - s_ * P[:, 1]
        Y = self.gz_pos[1] + s_ * P[:, 0] + c * P[:, 1]
        K = np.unique(np.stack([np.floor(X / 0.1), np.floor(Y / 0.1)], 1).astype(np.int64), axis=0)
        lc['t_upd'] = now
        lc['pts'] = (now, (K + 0.5) * 0.1, float(self.gz_pos[0]), float(self.gz_pos[1]))
        if now < lc['hold']:
            return                                       # a correction is being applied: do not map mid-slew
        cells = lc['cells']
        for k in map(tuple, K.tolist()):
            e = cells.get(k)
            if e is None:
                cells[k] = [now, now, 1]
            else:
                e[1] = now
                e[2] += 1

    LOOP_READJUST = os.environ.get('AHPPA_LOOP_READJUST', '1') == '1'             # AHPPA-S30g

    def _s30g_readjust(self, r):
        """AHPPA-S30g: after a loop correction, re-map what was mapped with the drifted pose and move the
        contact walls stored in that window by the same correction."""
        c, s_ = math.cos(r['th']), math.sin(r['th'])

        def mv(x, y):
            x0, y0 = x - r['px'], y - r['py']
            return r['px'] + c * x0 - s_ * y0 + r['dx'], r['py'] + s_ * x0 + c * y0 + r['dy']
        nm = 0
        if _ahppa is not None:
            for m in _ahppa.MEMORY:
                if m.get('t', -1e9) >= r['cut']:
                    m['cx'], m['cy'] = mv(m['cx'], m['cy'])
                    m['hx'], m['hy'] = c * m['hx'] - s_ * m['hy'], s_ * m['hx'] + c * m['hy']
                    nm += 1
        x0, y0, x1, y1 = r['box']
        (ax, ay), (bx, by) = mv(x0, y0), mv(x1, y1)
        x0, x1, y0, y1 = min(x0, ax, bx), max(x1, ax, bx), min(y0, ay, by), max(y1, ay, by)
        try:
            from octomap_msgs.srv import BoundingBoxQuery
            from geometry_msgs.msg import Point
            if getattr(self, '_s28l_cli', None) is None:
                self._s28l_cli = self.create_client(BoundingBoxQuery, os.environ.get(
                    'AHPPA_OCTOMAP_CLEAR_SRV', '/octomap_server/clear_bbox'))
            z = float(self.gz_pos[2])
            fz = 3.2 * math.floor((z + 0.2) / 3.2)
            req = BoundingBoxQuery.Request()
            req.min = Point(x=x0, y=y0, z=fz + 0.05)
            req.max = Point(x=x1, y=y1, z=fz + 3.15)
            ok = self._s28l_cli.service_is_ready()
            if ok:
                self._s28l_cli.call_async(req)
            nv = self.octomap_3d.drop_memory()
            print(f"  🗺️ [S30g] map re-adjusted after the loop closure: {'cleared' if ok else 'could not clear'} "
                  f"({x0:.1f}, {y0:.1f})-({x1:.1f}, {y1:.1f}) for re-mapping, {nv} stored voxels dropped, "
                  f"{nm} contact wall(s) moved", flush=True)
        except Exception as e:
            print(f"  [S30g] re-adjust failed: {e}")

    def _s30f_tick(self, now):
        """AHPPA-S30f: match the live scan to old, repeatedly seen cells; publish a correction if it is clear."""
        lc = self._lc
        if lc is not None and lc.get('readj') and now >= lc['readj']['t']:     # AHPPA-S30g
            self._s30g_readjust(lc.pop('readj'))
        if lc is None or lc['pts'] is None or now - lc['t_match'] < self.LOOP_PERIOD or now < lc['hold']:
            return
        lc['t_match'] = now
        t0, S, px, py = lc['pts']
        if now - t0 > 1.0 or len(S) < self.LOOP_MIN:
            return
        R = 7.0
        old = [k for k, e in lc['cells'].items() if e[0] < now - self.LOOP_AGE and e[2] >= 4
               and abs(k[0] * 0.1 - px) < R and abs(k[1] * 0.1 - py) < R]
        if len(old) < self.LOOP_MIN:
            return
        n = int(2 * R / 0.1) + 1
        gx0, gy0 = int(math.floor((px - R) / 0.1)), int(math.floor((py - R) / 0.1))
        G = np.zeros((n + 2, n + 2), dtype=bool)
        O = np.array(old, dtype=np.int64)
        oi, oj = O[:, 0] - gx0 + 1, O[:, 1] - gy0 + 1
        ok = (oi >= 1) & (oi <= n) & (oj >= 1) & (oj <= n)
        oi, oj = oi[ok], oj[ok]
        G0 = np.zeros((n + 2, n + 2), dtype=bool)                  # exact cells, for breaking ties
        G0[oi, oj] = True
        for a in (-1, 0, 1):                             # dilate by one cell: tolerance to discretisation
            for b in (-1, 0, 1):
                G[oi + a, oj + b] = True
        best, base, cand = None, 0, []
        sx, sy = S[:, 0] - px, S[:, 1] - py
        for th in (-2.0, -1.0, 0.0, 1.0, 2.0):
            c, s_ = math.cos(math.radians(th)), math.sin(math.radians(th))
            rx, ry = px + c * sx - s_ * sy, py + s_ * sx + c * sy
            for dx in np.arange(-0.5, 0.51, 0.1):
                for dy in np.arange(-0.5, 0.51, 0.1):
                    i = np.floor((rx + dx) / 0.1).astype(np.int64) - gx0 + 1
                    j = np.floor((ry + dy) / 0.1).astype(np.int64) - gy0 + 1
                    m = (i >= 0) & (i < n + 2) & (j >= 0) & (j < n + 2)
                    sc = int(G[i[m], j[m]].sum())
                    if th == 0.0 and abs(dx) < 1e-6 and abs(dy) < 1e-6:
                        base = sc
                    cand.append((sc, int(G0[i[m], j[m]].sum()), th, float(dx), float(dy)))
        top = max(c[0] for c in cand)
        sc, _, th, dx, dy = max((c for c in cand if c[0] >= top - 2), key=lambda c: (c[1], c[0]))
        if sc < self.LOOP_MIN or sc < self.LOOP_GAIN * max(base, 1) or (abs(th) < 1e-6 and math.hypot(dx, dy) < 0.05):
            lc['prev'] = None
            return
        # AHPPA-S30f2: no peak on the window edge, most of the scan explained, and the same answer twice
        edge = abs(abs(th) - 2.0) < 1e-6 or abs(abs(dx) - 0.5) < 1e-6 or abs(abs(dy) - 0.5) < 1e-6
        if edge or sc < self.LOOP_FIT * len(S):
            lc['rej'] = lc.get('rej', 0) + 1
            if lc['rej'] in (1, 10, 100):
                print(f"  🔁 [S30f2] loop match rejected ({'window edge' if edge else 'weak fit'} "
                      f"{sc}/{len(S)}; {lc['rej']} so far)", flush=True)
            lc['prev'] = None
            return
        pv = lc.get('prev')
        lc['prev'] = (th, dx, dy)
        if pv is None or abs(pv[0] - th) > 1.0 + 1e-6 or math.hypot(pv[1] - dx, pv[2] - dy) > 0.1 + 1e-6:
            return
        lc['prev'] = None
        lc['n'] += 1
        lc['pub'].publish(lc['F'](data=[math.radians(th), dx, dy, px, py]))
        L = math.hypot(dx, dy)
        lc['hold'] = now + max(L / 0.10, abs(th) / 1.0) + 2.0
        # old cells are the reference and stay; cells first seen since then were mapped in the drifted frame
        cut = now - self.LOOP_AGE
        recent = [k for k, e in lc['cells'].items() if e[0] >= cut]
        if self.LOOP_READJUST and recent:                                    # AHPPA-S30g: re-adjust after the slew
            R_ = np.array(recent, dtype=np.float64) * 0.1
            lc['readj'] = dict(t=lc['hold'], cut=cut, th=math.radians(th), dx=dx, dy=dy, px=px, py=py,
                               box=(float(R_[:, 0].min()) - 0.5, float(R_[:, 1].min()) - 0.5,
                                    float(R_[:, 0].max()) + 0.6, float(R_[:, 1].max()) + 0.6))
        lc['cells'] = {k: e for k, e in lc['cells'].items() if e[0] < cut}
        print(f"  🔁 [S30f] loop closure #{lc['n']}: the scan fits places seen before {sc}/{len(S)} cells against "
              f"{base} unshifted -> correcting {th:+.1f}°, ({dx:+.2f}, {dy:+.2f}) m", flush=True)

    ANCHOR = os.environ.get('AHPPA_ANCHOR', '0') == '1'                         # AHPPA-S29m

    def _s29m_cb(self, msg):
        now = self._now()
        if self._fresh is not None and now - self._fresh[0] < 0.5:
            return
        if self.gz_pos is None or not hasattr(self, 'yaw_enu'):
            return
        P = self.octomap_3d._parse_pc2(msg)
        if P is None or len(P) == 0:
            return
        P = P[(np.abs(P[:, 2]) < 0.4) & (np.hypot(P[:, 0], P[:, 1]) < 5.0)]
        if len(P) == 0:
            return
        c, s_ = math.cos(self.yaw_enu), math.sin(self.yaw_enu)
        X = self.gz_pos[0] + c * P[:, 0] - s_ * P[:, 1]
        Y = self.gz_pos[1] + s_ * P[:, 0] + c * P[:, 1]
        K = np.unique(np.stack([np.floor(X / 0.1), np.floor(Y / 0.1)], 1).astype(np.int64), axis=0)
        dil = set()
        for kx, ky in K.tolist():
            for a in (-1, 0, 1):
                for b in (-1, 0, 1):
                    dil.add((kx + a, ky + b))
        self._fresh = (now, (K.astype(np.float64) + 0.5) * 0.1, dil, set(map(tuple, K.tolist())))   # AHPPA-S29m2

    def _s29m_tick(self, now):
        fr = self._fresh
        mem = getattr(_ahppa, 'MEMORY', None)
        if not mem or fr is None or now - fr[0] > 1.5:
            return
        pts, dil = fr[1], fr[2]
        x, y = float(self.gz_pos[0]), float(self.gz_pos[1])
        for m in mem:                                            # capture a patch for new contacts
            if 'patch' not in m:
                q = pts - np.array([m['cx'], m['cy']])
                q = q[np.hypot(q[:, 0], q[:, 1]) < 2.5]
                if len(q) >= 30:
                    if len(q) > 300:
                        q = q[np.linspace(0, len(q) - 1, 300).astype(int)]
                    m['patch'] = q
        if now - self._anc_t < 3.0:
            return
        self._anc_t = now
        sh = [(dx * 0.1, dy * 0.1) for dx in range(-8, 9) for dy in range(-8, 9)]
        for m in mem:
            q = m.get('patch')
            if q is None or math.hypot(m['cx'] - x, m['cy'] - y) > 5.0:
                continue
            ex = fr[3]
            def score(sx, sy):
                k = np.floor((q + np.array([m['cx'] + sx, m['cy'] + sy])) / 0.1).astype(np.int64).tolist()
                return (sum((a, b) in dil for a, b in k) / len(q), sum((a, b) in ex for a, b in k) / len(q))
            base = score(0.0, 0.0)
            best, bv = (0.0, 0.0), base
            for sx, sy in sh:
                v = score(sx, sy)
                if (v[0], v[1], -math.hypot(sx, sy)) > (bv[0], bv[1], -math.hypot(*best)):
                    best, bv = (sx, sy), v
            bs, base = bv[0], base[0]
            if bs >= 0.5 and bs - base >= 0.15 and math.hypot(*best) >= 0.15:
                m['cx'] += best[0]; m['cy'] += best[1]
                m['anchored'] = m.get('anchored', 0) + 1
                print(f"  ⚓ [S29m] contact moved ({best[0]:+.1f}, {best[1]:+.1f}) m to follow the mapped structure "
                      f"(match {base:.2f} -> {bs:.2f})", flush=True)

    NARROW_LEAD = float(os.environ.get('AHPPA_NARROW_LEAD', '0.25'))              # AHPPA-S29o
    NARROW_CLR = float(os.environ.get('AHPPA_NARROW_CLR', '0.75'))

    def _s29o_clear(self):
        now = self._now()
        if now - getattr(self, '_s29o_ct', -1e9) < 0.2:
            return self._s29o_c
        self._s29o_ct, self._s29o_c = now, float('inf')
        V = getattr(self.octomap_3d, 'voxel_centers', None)
        if V is None or len(V) == 0 or self.gz_pos is None:
            return self._s29o_c
        x, y, z = (float(v) for v in self.gz_pos[:3])
        m = (np.abs(V[:, 2] - z) < 0.35) & (np.abs(V[:, 0] - x) < 1.5) & (np.abs(V[:, 1] - y) < 1.5)
        if m.any():
            self._s29o_c = float(np.hypot(V[m, 0] - x, V[m, 1] - y).min())
        return self._s29o_c

    def _s29l_pass(self, now):
        x, y = float(self.gz_pos[0]), float(self.gz_pos[1])
        pv = getattr(self, '_pass_prev', None)
        mem = getattr(_ahppa, 'MEMORY', None)
        last_c = max((m['t'] for m in mem), default=-1e9) if mem else -1e9
        quiet = (self._recover is None and self.tilt_deg < 8.0 and _ahppa.CLOCK() - last_c > 3.0)
        if pv is None or not quiet:
            self._pass_prev = (x, y)
            return
        if math.hypot(x - pv[0], y - pv[1]) < 0.1:
            return
        self._pass_prev = (x, y)
        if mem:
            _ahppa.report_pass(pv[0], pv[1], x, y)

    def _s29f_bat_cb(self, msg):
        if msg.remaining >= 0:
            self._bat.append((self._now(), float(msg.remaining)))
            if len(self._bat) > 4000:
                self._bat = self._bat[-2000:]

    def _s29f_bat_check(self, now):
        if self._bat_rtl or self.state not in ('NAVIGATING', 'RETRY_WAIT') or not self._bat:
            return
        home = getattr(self, '_home_xy', None)
        if home is None or self.gz_pos is None:
            return
        w = [(t, b) for t, b in self._bat if now - t <= 60.0]
        if len(w) < 10 or w[-1][0] - w[0][0] < 20.0:
            return
        n = len(w); mt = sum(t for t, _ in w) / n; mb = sum(b for _, b in w) / n
        vt = sum((t - mt) ** 2 for t, _ in w)
        rate = max(0.0, -sum((t - mt) * (b - mb) for t, b in w) / vt) if vt > 0 else 0.0
        d = math.hypot(self.gz_pos[0] - home[0], self.gz_pos[1] - home[1])
        need = rate * (1.5 * d / self.BAT_V + 30.0) + self.BAT_RESERVE
        b = w[-1][1]
        if now - self._bat_log >= 15.0:
            self._bat_log = now
            print(f"  🔋 [S29f] battery {b:.0%}, draining {rate * 60:.1%}/min, home {d:.1f} m needs {need:.0%}", flush=True)
        if b > need:
            return
        self._bat_rtl = True
        print(f"  🔋 [S29f] battery {b:.0%} <= {need:.0%} needed to get home: dropping the goal, RETURNING HOME", flush=True)
        ps = PoseStamped()
        ps.pose.position.x, ps.pose.position.y = float(home[0]), float(home[1])
        self._set_state('READY')                     # goal_cb only takes goals when READY (S29f3: was a bare name)
        self.goal_cb(ps)

    RESUME = os.environ.get('AHPPA_RESUME', '0') == '1'                          # AHPPA-S19b
    RESUME_OK_S = float(os.environ.get('AHPPA_RESUME_OK_S', '5'))
    RESUME_MAX = int(os.environ.get('AHPPA_RESUME_MAX', '2'))

    def _resume_check(self, now):
        if not self.RESUME or getattr(self, '_resume_goal', None) is None:
            return
        if getattr(self, '_resumes', 0) >= self.RESUME_MAX:
            return
        st = self._safe.odom_state(now, self._t_odom if self._t_odom is not None else now)
        if st != 'ok':
            self._resume_ok = None
            return
        self._resume_ok = getattr(self, '_resume_ok', None) or now
        if now - self._resume_ok < self.RESUME_OK_S or float(self.gz_pos[2]) > 0.35:
            return
        self._resumes = getattr(self, '_resumes', 0) + 1
        g = self._resume_goal
        print(f"  🔄 [resume] odometry valid for {now - self._resume_ok:.0f} s on the ground - taking off again "
              f"to resume goal ({g[0]:.2f}, {g[1]:.2f}) [{self._resumes}/{self.RESUME_MAX}]")
        self._safe_landing, self._resume_ok = False, None
        self._resume_pending = g
        self.EXPLORE_ON_START = False
        self._set_state('INIT')

    def _resume_tick(self):
        g = getattr(self, '_resume_pending', None)
        if g is None or self.state != 'READY' or float(self.gz_pos[2]) < self.ALTITUDE - 0.3:
            return False
        self._resume_pending = None
        m = PoseStamped()
        m.pose.position.x, m.pose.position.y, m.pose.position.z = g
        print(f"  🔄 [resume] airborne again at z {float(self.gz_pos[2]):.2f} m - re-sending the goal")
        self.goal_cb(m)
        return True

    def _safety_filter(self, dx, dy):
        x, y = float(self.gz_pos[0]), float(self.gz_pos[1])
        # horizontal distance to mapped voxels within +-0.25 m of flight height (floor and
        # ceiling excluded; +-0.4 m reached the 2.75 m ceiling from the 2.4 m layer)
        d_map = None
        pts = getattr(self.octomap_3d, 'voxel_centers', None)
        if pts is not None and len(pts):
            z = float(self.gz_pos[2])
            band = pts[np.abs(pts[:, 2] - z) <= 0.25]
            if len(band):
                d_map = float(np.sqrt(((band[:, :2] - (x, y)) ** 2).sum(1)).min())
        segs = []
        if _ahppa is not None and getattr(_ahppa, 'V3', False):
            try:
                segs = _ahppa.memory_segments()
            except Exception:
                segs = []
        c = self._safe.clearance(x, y, d_map, segs)
        dx, dy, why = self._safe.filter(self.gz_pos, (dx, dy), self._now(), self.tilt_deg, c)
        now = self._now()
        if why and (why != self._safe_why or now - self._safe_tprint > 5.0):
            print(f'  🛡️  [safety] {why}: lead cut to {math.hypot(dx, dy):.2f} m '
                  f'(clearance {c:.2f} m, tilt {self.tilt_deg:.0f}°)')
            self._safe_why, self._safe_tprint = why, now
        return dx, dy

    def control_loop(self):
        if self.px4_pos is None or self.gz_pos is None:
            return
        if self._check_crash():
            return            # CRASHED: no heartbeat, no setpoints, no replans

        if self.state == 'INIT':
            self._takeoff()
            return

        # Always send heartbeat when airborne
        self._heartbeat()
        if self._safe is not None and self._safety_tick():  # AHPPA-S4
            return

        if self.state == 'EXPLORING':
            self._explore_step()

        elif self.state == 'NAVIGATING':
            if self._people_tick():                               # AHPPA-S28
                return
            if self._exp_watch():                                 # AHPPA-S18b
                return
            if _ahppa is not None:
                if self._recovering():
                    return                 # backing off after an impact
                if S2_DETECT == 'learned':
                    if self._learned_contact():
                        return
                elif self._impact():
                    return
                if self._press():          # AHPPA-S12
                    return
                if self._dv_step():        # AHPPA-S15: it replanned (verify / confirm / reject)
                    return
                if self._rp_step():        # AHPPA-S21: re-probe an old wall
                    return
                _ahppa.observe(*self.gz_pos, goal_active=True)
                if _ahppa.deadlock_edge():
                    print(f"  🔒 [portfolio] DEADLOCK: moved < "
                          f"{_ahppa.WATCHDOG.min_disp:.2f} m in "
                          f"{_ahppa.WATCHDOG.window_s:.1f} s — replanning in ESCAPE")
                    h = self._stuck_heading()
                    if h is not None and self.gz_pos[2] >= self.STUCK_MIN_Z and self.ABLATION != 'react':
                        self._report_unmapped(h, 'watchdog')
                    self._replan()
                    return
                if S2_DETECT != 'learned' and self._fast_stuck():
                    self._replan()
                    return
            self._navigate_step()

        elif self.state == 'RETRY_WAIT':
            if _ahppa is not None:
                _ahppa.observe(*self.gz_pos, goal_active=False)   # a commanded hover, not a deadlock
            self._send_position(self.px4_pos[0], self.px4_pos[1], -self.current_alt, yaw=self.current_yaw)
            if self._now() >= self._retry['until']:
                self._set_state('NAVIGATING')
                self._replan()

        elif self.state == 'READY':
            if self._resume_tick():                               # AHPPA-S19b
                return
            if self._exp_tick():                                  # AHPPA-S18
                return
            if _ahppa is not None:
                _ahppa.observe(*self.gz_pos, goal_active=False)
            # Hover in place, at the altitude of the last goal reached
            self._send_position(self.px4_pos[0], self.px4_pos[1], -self.hold_alt)

    # ── Exploration Phase ─────────────────────────────────────────────────────

    def _explore_step(self):
        """Frontier-based autonomous exploration.

        State machine:
          INITIAL_SCAN → 360° at spawn to seed the OctoMap
          FINDING      → extract frontiers, pick best, plan A* path
          FLYING       → follow A* path to frontier centroid
          SCANNING     → 360° rotation at the frontier
          → back to FINDING (or DONE if no frontiers left)
        """

        # ── INITIAL_SCAN: 360° rotation at spawn to seed the map ──
        if self.frontier_phase == 'INITIAL_SCAN':
            self.scan_yaw += self.YAW_STEP
            self._send_position(
                self.px4_pos[0], self.px4_pos[1], -self.ALTITUDE,
                yaw=self.scan_yaw
            )
            if self.scan_yaw >= 2 * math.pi:
                self.scan_rotating = False
                self.frontier_scans = 1
                self.frontier_phase = 'FINDING'
                print("  ✅ Initial scan complete. Looking for frontiers...")
            return

        # ── FINDING: extract frontiers and plan a path ──
        if self.frontier_phase == 'FINDING':
            # Throttle: don't re-extract every tick
            now = self._now()
            if now - self.last_frontier_time < self.FRONTIER_INTERVAL:
                # Hover while waiting
                self._send_position(self.px4_pos[0], self.px4_pos[1], -self.ALTITUDE)
                return
            self.last_frontier_time = now

            if self.occupancy_grid is None:
                print("  ⏳ Waiting for OctoMap /projected_map...")
                self._send_position(self.px4_pos[0], self.px4_pos[1], -self.ALTITUDE)
                return

            # Extract and rank frontiers (ignoring known unreachable ones)
            frontiers = FrontierExtractor.extract(
                self.occupancy_grid, self.gz_pos[0], self.gz_pos[1],
                unreachable=self.unreachable_frontiers)

            if not frontiers:
                self.no_frontier_count += 1
                print(f"  🔍 No frontiers found ({self.no_frontier_count}/{self.NO_FRONTIER_LIMIT})")

                if self.no_frontier_count >= self.NO_FRONTIER_LIMIT:
                    # Exploration complete!
                    self._exploration_complete()
                    return
                else:
                    # Wait and try again
                    return

            # Reset miss counter on success
            self.no_frontier_count = 0

            print(f"\n  🗺️  Found {len(frontiers)} frontier clusters")
            
            # Try frontiers in order of score until we find one with a valid path
            path = None
            planner = SensorMapPlanner(self.occupancy_grid,
                                      safety_margin=self.SAFETY_MARGIN)
            
            for rank, (fx, fy, score, size) in enumerate(frontiers):
                print(f"     Option {rank+1}: ({fx:.1f}, {fy:.1f}) — "
                      f"{size} cells, score={score:.1f}")
                
                try:
                    path = planner.plan(
                        self.gz_pos[0], self.gz_pos[1],
                        fx, fy)
                except Exception as e:
                    print(f"       ❌ A* planning failed: {e}")
                    path = None

                if path and len(path) >= 2:
                    self.frontier_target = (fx, fy)
                    break
                else:
                    print(f"       ❌ No path to frontier. Blacklisting it.")
                    self.unreachable_frontiers.append((fx, fy))
                    path = None

            if path:
                self.frontier_path = densify_path(path)
                self.frontier_wp_idx = 1  # Skip the start point
                self.frontier_phase = 'FLYING'
                self._publish_rviz_path(path)
                print(f"     ✅ Path planned — {len(path)} waypoints. Flying!")
            else:
                print(f"     ❌ All frontiers unreachable. Skipping tick.")
                self.last_frontier_time = self._now() - self.FRONTIER_INTERVAL + 1.0
            return

        # ── FLYING: follow A* path to the frontier centroid ──
        if self.frontier_phase == 'FLYING':
            # 🛡️ REACTIVE SAFETY CHECK: Is the drone itself too close to a REAL obstacle?
            # Uses raw (uninflated) grid so we measure from actual walls, not inflated zones.
            if self.planner_cache is not None:
                obs_dist = self.planner_cache.nearest_obstacle_world_dist(
                    self.gz_pos[0], self.gz_pos[1])
                if obs_dist < 0.25:  # Within 25cm of a REAL wall!
                    print(f"  🚨 REACTIVE SAFETY: Drone is {obs_dist:.2f}m from real obstacle! "
                          f"Blacklisting frontier and retreating...")
                    # Blacklist THIS frontier so we don't keep returning to it
                    if self.frontier_target:
                        self.unreachable_frontiers.append(self.frontier_target)
                    self._initiate_retreat()
                    return

            # ── Stuck detection: if drone hasn't moved enough, retreat + new frontier
            now = self._now()
            if self.last_position_xy is not None:
                moved = math.hypot(
                    self.gz_pos[0] - self.last_position_xy[0],
                    self.gz_pos[1] - self.last_position_xy[1])
                if moved > self.STUCK_MOVE_THRESHOLD:
                    self.last_position_xy = (self.gz_pos[0], self.gz_pos[1])
                    self.last_position_time = now
                elif now - self.last_position_time > self.STUCK_TIME_LIMIT:
                    print(f"  🔒 STUCK DETECTED: No movement for {self.STUCK_TIME_LIMIT}s! "
                          f"Blacklisting frontier and retreating...")
                    if self.frontier_target:
                        self.unreachable_frontiers.append(self.frontier_target)
                    self._initiate_retreat()
                    return
            else:
                self.last_position_xy = (self.gz_pos[0], self.gz_pos[1])
                self.last_position_time = now

            # 1. Advance the actual path progress index to the closest waypoint ahead
            min_d = float('inf')
            best_idx = self.frontier_wp_idx
            for i in range(self.frontier_wp_idx, min(len(self.frontier_path), self.frontier_wp_idx + 20)):
                wp = self.frontier_path[i]
                d = math.hypot(wp[0] - self.gz_pos[0], wp[1] - self.gz_pos[1])
                if d < min_d:
                    min_d = d
                    best_idx = i
            self.frontier_wp_idx = best_idx

            # Check if we reached the end of the path
            if self.frontier_wp_idx >= len(self.frontier_path) - 1:
                final_wp = self.frontier_path[-1]
                d_final = math.hypot(final_wp[0] - self.gz_pos[0], final_wp[1] - self.gz_pos[1])
                if d_final < self.WP_REACH_DIST:
                    # Arrived at frontier — start scanning
                    self.frontier_phase = 'SCANNING'
                    self.scan_rotating = True
                    self.scan_yaw = 0.0
                    self.frontier_scans += 1
                    tx, ty = self.frontier_target
                    print(f"  📍 Frontier #{self.frontier_scans} reached "
                          f"at ({tx:.1f}, {ty:.1f}) — rotating 360°...")
                    return

            # 🛡️ Dynamic safety check: Ensure the path ahead is still free!
            if self.planner_cache is not None:
                end_idx = min(len(self.frontier_path), self.frontier_wp_idx + 10)
                for check_wp in self.frontier_path[self.frontier_wp_idx : end_idx]:
                    r, c = self.planner_cache.world_to_grid(check_wp[0], check_wp[1])
                    if not self.planner_cache.is_free(r, c):
                        print(f"  ⚠️ Path blocked by new obstacle! Aborting and replanning...")
                        # Track replans — too many in a short window = blacklist frontier
                        self.replan_timestamps.append(now)
                        self.replan_timestamps = [
                            t for t in self.replan_timestamps
                            if now - t < self.REPLAN_WINDOW_SEC]
                        if len(self.replan_timestamps) >= self.MAX_REPLANS_WINDOW:
                            print(f"  🚫 Too many replans ({len(self.replan_timestamps)} in "
                                  f"{self.REPLAN_WINDOW_SEC}s)! Blacklisting frontier.")
                            if self.frontier_target:
                                self.unreachable_frontiers.append(self.frontier_target)
                            self.replan_timestamps.clear()
                        self.frontier_phase = 'FINDING'
                        return

            # 2. Pure Pursuit: Look ahead for a stable yaw/velocity target
            LOOKAHEAD_DIST = 0.3  # Short lookahead prevents corner-cutting (was 0.8)
            target_wp = self.frontier_path[self.frontier_wp_idx]
            for i in range(self.frontier_wp_idx, len(self.frontier_path)):
                wp = self.frontier_path[i]
                d = math.hypot(wp[0] - self.gz_pos[0], wp[1] - self.gz_pos[1])
                target_wp = wp
                if d >= LOOKAHEAD_DIST:
                    break

            wx, wy = target_wp[0], target_wp[1]
            dx_enu = wx - self.gz_pos[0]
            dy_enu = wy - self.gz_pos[1]
            dist = math.hypot(dx_enu, dy_enu)

            # Velocity clamping with deceleration near frontier target
            final_wp = self.frontier_path[-1]
            dist_to_goal = math.hypot(
                final_wp[0] - self.gz_pos[0],
                final_wp[1] - self.gz_pos[1])

            # Base speed: 0.3 m/s (safe for indoor corridors, was 0.5)
            # Decelerate to 0.15 m/s when within 1.0m of the frontier target
            if dist_to_goal < 1.0:
                max_speed = 0.15
            else:
                max_speed = 0.3

            if dist > max_speed:
                scale = max_speed / dist
                dx_enu *= scale
                dy_enu *= scale

            fly_yaw = math.atan2(dx_enu, dy_enu)
            tgt_px4_x = self.px4_pos[0] + dy_enu
            tgt_px4_y = self.px4_pos[1] + dx_enu
            self._send_position(tgt_px4_x, tgt_px4_y, -self.ALTITUDE, yaw=fly_yaw)
            return

        # ── RETREATING: back away from danger, then replan ──
        if self.frontier_phase == 'RETREATING':
            now = self._now()
            if self.retreat_target is not None:
                # Hold the retreat position for RETREAT_DURATION seconds
                self._send_position(
                    self.retreat_target[0], self.retreat_target[1], -self.ALTITUDE)
                if now - self.retreat_start_time >= self.RETREAT_DURATION:
                    print(f"  ✅ Retreat complete. Finding new frontier...")
                    self.retreat_target = None
                    self.frontier_phase = 'FINDING'
                    self.last_position_xy = None  # Reset stuck detector
                    self.last_position_time = now
            else:
                # Shouldn't happen, but fallback
                self.frontier_phase = 'FINDING'
            return

        # ── SCANNING: 360° rotation at the frontier ──
        if self.frontier_phase == 'SCANNING':
            # Hold position at the safe end of the A* path (NOT the un-nudged frontier target!)
            safe_wp = self.frontier_path[-1]
            tx, ty = safe_wp[0], safe_wp[1]
            dx_enu = tx - self.gz_pos[0]
            dy_enu = ty - self.gz_pos[1]
            tgt_px4_x = self.px4_pos[0] + dy_enu
            tgt_px4_y = self.px4_pos[1] + dx_enu

            self.scan_yaw += self.YAW_STEP
            self._send_position(
                tgt_px4_x, tgt_px4_y, -self.ALTITUDE,
                yaw=self.scan_yaw
            )

            if self.scan_yaw >= 2 * math.pi:
                # Scan done — go find the next frontier
                self.scan_rotating = False
                self.frontier_phase = 'FINDING'
                self.frontier_target = None
                self.frontier_path = []
                print(f"  ✅ Scan #{self.frontier_scans} complete. "
                      f"Looking for next frontier...")
            return

    def _initiate_retreat(self):
        """Back away from danger by retreating along the last safe path segment."""
        # Find a safe position to retreat to: go backward along the path
        retreat_wp = None
        if self.frontier_path and self.frontier_wp_idx > 2:
            # Go back 3-5 waypoints along the path we came from
            retreat_idx = max(0, self.frontier_wp_idx - 5)
            retreat_wp = self.frontier_path[retreat_idx]
        
        if retreat_wp is not None:
            # Convert to PX4 NED
            dx_enu = retreat_wp[0] - self.gz_pos[0]
            dy_enu = retreat_wp[1] - self.gz_pos[1]
            self.retreat_target = (
                self.px4_pos[0] + dy_enu,
                self.px4_pos[1] + dx_enu)
        else:
            # No path history — just hover in place
            self.retreat_target = (self.px4_pos[0], self.px4_pos[1])

        self.frontier_phase = 'RETREATING'
        self.retreat_start_time = self._now()
        self.frontier_target = None
        self.frontier_path = []

    def _exploration_complete(self):
        """Called when no frontiers remain — the room is fully mapped."""
        self._set_state('READY')
        has_map = self.occupancy_grid is not None
        if has_map:
            info = self.occupancy_grid.info
            occupied = sum(1 for v in self.occupancy_grid.data if v > 50)
            print(f"\n  ✅ FRONTIER EXPLORATION COMPLETE!")
            print(f"     {self.frontier_scans} autonomous scans performed")
            print(f"     Sensor map: {info.width}x{info.height} cells, "
                  f"{occupied} obstacles detected")
        else:
            print(f"\n  ⚠️  Exploration done but no map received from OctoMap!")
            print(f"     Check that Terminal 8 (OctoMap Server) is running.")
        print(f"     Click '2D Goal Pose' in RViz to set a target.\n")

    # ── Navigation Phase ──────────────────────────────────────────────────────

    NARROW_DOOR = os.environ.get('AHPPA_NARROW_DOOR', '1') == '1'                 # AHPPA-S30h
    NARROW_MARGIN = float(os.environ.get('AHPPA_NARROW_MARGIN', '0.45'))
    NARROW_DOOR_LEAD = float(os.environ.get('AHPPA_NARROW_DOOR_LEAD', '0.15'))

    def _plan_layers(self, planner, sx, sy, sl, gx, gy, gl):
        """AHPPA-S30h wrapper: if no path at the normal margin, try once with NARROW_MARGIN."""
        path = self._plan_layers0(planner, sx, sy, sl, gx, gy, gl)
        if path is not None or not self.NARROW_DOOR or self.SAFETY_MARGIN <= self.NARROW_MARGIN:
            self._s30h_narrow = False if path is not None else getattr(self, '_s30h_narrow', False)
            return path
        try:
            p2 = MultiLayerPlanner(self._grid_for_goal(), self.octomap_3d,
                                   safety_margin=self.NARROW_MARGIN, unknown_penalty=50.0)
            if hasattr(planner, '_relief_start'):
                p2._relief_start = planner._relief_start
            path = self._plan_layers0(p2, sx, sy, sl, gx, gy, gl)
        except Exception as e:
            print(f"   [S30h] narrow-margin planning failed: {e}")
            path = None
        if path is not None:
            self._s30h_narrow = True
            _ahppa is not None and _ahppa.STATS.__setitem__('narrow', _ahppa.STATS.get('narrow', 0) + 1)
            print(f"  🚪 [S30h] no path at {self.SAFETY_MARGIN:.2f} m margin: a narrow passage fits at "
                  f"{self.NARROW_MARGIN:.2f} m - flying it slowly (lead {self.NARROW_DOOR_LEAD:.2f} m near walls)", flush=True)
        return path

    def _plan_layers0(self, planner, sx, sy, sl, gx, gy, gl):
        """Plan, doing any change of floor as a vertical leg in a clear column.

        Climbing: rise at the start, then fly level at the goal altitude.
        Descending: fly level at the current altitude, then drop at the goal.
        Either way the horizontal leg is flown at the HIGHER of the two
        altitudes, so the drone never crosses a railing, sill or atrium edge
        at railing height when it does not have to. On 2026-11-17 the layered
        planner put the climb near the goal and crossed the atrium railing at
        3.6 m (railing top 4.05 m) - into posts that had dropped out of the
        map. Falls back to the planner's own transitions when the column is
        not clear or the planner had to move the start/goal."""
        if getattr(self, 'viz_pub', None) is not None:
            self._viz_stock_path(planner, sx, sy, sl, gx, gy, gl)
        if gl is None or gl == sl:
            return planner.plan(sx, sy, gx, gy, start_layer=sl, goal_layer=gl)
        z0, z1 = Z_LAYERS[sl], Z_LAYERS[gl]
        lo, hi = min(z0, z1) - DRONE_CLEARANCE, max(z0, z1) + DRONE_CLEARANCE

        def _vz_ok(x, y):                                   # AHPPA-S28k: a straight climb/descent that
            vz = getattr(_ahppa, 'VZONES', None) if _ahppa is not None else None   # crosses a slab layer
            sl_idx = getattr(_ahppa, 'SLAB_IDX', ()) if _ahppa is not None else ()  # only inside a zone
            if not vz or not any(min(sl, gl) < i < max(sl, gl) for i in sl_idx):
                return True
            return any(x0 <= x <= x1 and y0 <= y <= y1 for x0, y0, x1, y1 in vz)
        try:
            if gl > sl and _vz_ok(sx, sy) and self.octomap_3d.is_column_clear(sx, sy, lo, hi, xy_radius=0.4):
                leg = planner.plan(sx, sy, gx, gy, start_layer=gl, goal_layer=gl)
                if leg and math.hypot(leg[0][0] - sx, leg[0][1] - sy) < 0.25:
                    print(f"   climb first: {z0:.1f} -> {z1:.1f} m at the start, then level")
                    return [(sx, sy, z0)] + [tuple(p) for p in leg]
            elif gl < sl and _vz_ok(gx, gy) and self.octomap_3d.is_column_clear(gx, gy, lo, hi, xy_radius=0.4):
                leg = planner.plan(sx, sy, gx, gy, start_layer=sl, goal_layer=sl)
                if leg and math.hypot(leg[-1][0] - gx, leg[-1][1] - gy) < 0.25:
                    print(f"   descend last: level at {z0:.1f} m, then {z0:.1f} -> {z1:.1f} m at the goal")
                    return [tuple(p) for p in leg] + [(gx, gy, z1)]
        except Exception as e:
            print(f"   (vertical-leg planning failed: {e}; using layered transitions)")
        return planner.plan(sx, sy, gx, gy, start_layer=sl, goal_layer=gl)

    def _s28m_storey_fix(self, path):
        """AHPPA-S28m: a slab may only be crossed inside a vertical zone (atrium). Planners
        that shortcut waypoints can turn 'fly to the atrium, then climb' into one diagonal
        that passes slab height outside it, and portfolio ESCAPE can pick a layer under the
        slab the drone stands above. Repair a diagonal whose climb end (or descent start)
        is in a zone into level-then-vertical; reject (None) what cannot be repaired."""
        vz = getattr(_ahppa, 'VZONES', None) if _ahppa is not None else None
        if not vz or not path:
            return path
        def in_slab(z):
            k = round(z / 3.2)
            return k >= 1 and 3.2 * k - 0.35 <= z <= 3.2 * k + 0.1
        def inz(x, y):
            return any(x0 <= x <= x1 and y0 <= y <= y1 for x0, y0, x1, y1 in vz)
        def bad(a, b):
            if abs(b[2] - a[2]) < 1e-6:
                return False
            n = max(1, int(math.ceil(math.dist(a, b) / 0.05)))
            for i in range(n + 1):
                f = i / n
                q = [a[j] + f * (b[j] - a[j]) for j in range(3)]
                if in_slab(q[2]) and not inz(q[0], q[1]):
                    return True
            return False
        out = []
        prev = tuple(float(v) for v in self.gz_pos[:3])
        fixed = 0
        for p in path:
            cur = (float(p[0]), float(p[1]), float(p[2]))
            if bad(prev, cur):
                if cur[2] > prev[2] and inz(cur[0], cur[1]):
                    mid = (cur[0], cur[1], prev[2])          # level to the zone, then climb
                elif cur[2] < prev[2] and inz(prev[0], prev[1]):
                    mid = (prev[0], prev[1], cur[2])         # descend in the zone, then level
                else:
                    mid = None
                if mid is None or bad(prev, mid) or bad(mid, cur):
                    print(f"  🚫 [S28m] path rejected: crosses a slab outside the atrium "
                          f"({prev[0]:.1f},{prev[1]:.1f},{prev[2]:.1f}) -> ({cur[0]:.1f},{cur[1]:.1f},{cur[2]:.1f})")
                    return None
                out.append(mid); fixed += 1
            out.append(cur)
            prev = cur
        if fixed:
            print(f"  🔧 [S28m] {fixed} slab crossing(s) moved inside the atrium")
        return out

    def _fallback_ok(self, goal_layer):
        """The 2D fallback plans at ALTITUDE (1.8 m) on the PROJECTED map, which
        flattens both floors. Upstairs it would fly into the slab (420.9 s,
        2026-11-17), so it is only allowed on the ground floor."""
        on_ground_floor = self.gz_pos is not None and self.gz_pos[2] < 2.6
        goal_down = goal_layer is None or Z_LAYERS[goal_layer] < 2.8
        return on_ground_floor and goal_down

    def _at_goal(self):
        """At the goal: within WP_REACH_DIST horizontally and 0.3 m vertically,
        and progress is within the last 0.3 m of the (densified) path.
        Requiring progress == LAST waypoint failed on a vertical descent:
        hovering 7 cm above the goal (normal PX4 settling) the closest point
        is the one 0.1 m above it, so the goal was never declared and the
        deadlock watchdog fired instead (re-fly, 2026-11-17, 210-214 s)."""
        if not self.waypoints:
            return False
        if self.wp_idx < len(self.waypoints) - 4:
            return False
        g = self.waypoints[-1]
        d = math.hypot(g[0] - self.gz_pos[0], g[1] - self.gz_pos[1])
        dz = abs(g[2] - self.gz_pos[2]) if len(g) == 3 else 0.0
        return d < self.WP_REACH_DIST and dz < 0.3

    def _wp_dist(self, wp):
        """Distance from the drone to a waypoint: 3D for (x, y, z) waypoints.
        Horizontal-only distance made a goal straight above the drone count as
        reached at once, and made every point of a vertical climb tie as
        'closest', so progress and lookahead never advanced up the climb."""
        if len(wp) == 3:
            return math.dist(wp, self.gz_pos[:3])
        return math.hypot(wp[0] - self.gz_pos[0], wp[1] - self.gz_pos[1])

    FAST_STUCK_S = 1.5       # v3: commanded forward but moved less than
    FAST_STUCK_M = 0.10      # FAST_STUCK_M (3D) in FAST_STUCK_S of sim time
    STUCK_MIN_Z = 0.5        # v3: no stuck barrier below this altitude (on the ground)
    # v3 MAPPED-OBSTACLE GUARD (Stage 1, 2026-12-05): a stop that a MAPPED
    # obstacle explains is not evidence of an unseen one. In two_panes (caged)
    # the drone was pressed into a visible room corner and the stuck detector
    # wrote 41 barriers there. If octomap voxels at flight height lie within
    # BODY_R + STUCK_GUARD_M ahead (within STUCK_GUARD_DEG of the heading), no
    # barrier is written; the drone just replans.
    BODY_R = float(os.environ.get('AHPPA_BODY_R', '0.30'))
    STUCK_GUARD_M = 0.25
    STUCK_GUARD_DEG = 60.0

    IMPACT_TILT_DEG = 10.0   # v3: tilt past this ...
    CALM_TILT_DEG = 5.0      # ... after IMPACT_CALM_S below this = a bump
    IMPACT_CALM_S = 1.0
    IMPACT_HIST_S = 1.5
    RECOVER_BACK_M = 0.6     # back off this far, along the surface normal
    RECOVER_MIN_S = 2.0      # and hold at least this long, until level again
    RECOVER_STEADY_S = 1.0   # "level again" = tilt < CALM, speed < RECOVER_MAX_SPEED
    RECOVER_MAX_SPEED = 0.2  #   and at the hold altitude, for RECOVER_STEADY_S
    RECOVER_MAX_S = 10.0     # replan anyway after this long

    def _impact(self):
        """AHPPA v3: a sudden tilt while cruising is a collision with
        something the map does not hold. Glass flight test (glass_test.sdf,
        2026-11-19): at 0.3 m/s the tilt went 0.3 -> 18.7 deg in 0.1 s on
        contact, normal cruise stayed below 3.4 deg; the drone survived the
        first bump and crashed on the second, after replanning the same way.
        So on the FIRST bump: remember a barrier where it hit, back off, level
        out, then replan in ESCAPE. Returns True when it fired."""
        if not getattr(_ahppa, 'V3', False) or self.gz_pos is None:
            return False
        now = self._now()
        x, y, z = (float(v) for v in self.gz_pos[:3])
        self._tilt_hist.append((now, float(self.tilt_deg), x, y, z))
        while self._tilt_hist and now - self._tilt_hist[0][0] > self.IMPACT_HIST_S:
            self._tilt_hist.pop(0)
        if self.tilt_deg < self.IMPACT_TILT_DEG:
            return False
        calm = [h for h in self._tilt_hist if now - self.IMPACT_CALM_S - 0.3 <= h[0] <= now - 0.3]
        if not calm or calm[0][0] > now - self.IMPACT_CALM_S or max(h[1] for h in calm) >= self.CALM_TILT_DEG:
            return False                    # not after calm flight: not a fresh bump
        pre = calm[-1]                      # last calm pose, ~0.3 s before
        old = calm[0]
        hx, hy = pre[2] - old[2], pre[3] - old[3]
        if math.hypot(hx, hy) < 0.05:       # was hovering: use the path direction
            h = self._stuck_heading()
            if h is None:
                return False
            hx, hy = h
        n = math.hypot(hx, hy)
        if self._departing(pre[2], pre[3], hx, hy):   # AHPPA-S10
            self._tilt_hist = []
            return False
        print(f"  💢 [v3] IMPACT: tilt {pre[1]:.1f} -> {self.tilt_deg:.1f}° near "
              f"({pre[2]:.2f}, {pre[3]:.2f}) moving ({hx / n:+.2f}, {hy / n:+.2f}) — "
              f"something the map does not hold")
        # phase 1 (BOUNCE_S): do not fight the bounce - hold wherever the
        # drone is - and measure which way it is thrown: that is the surface
        # normal. Glass flight 3: grazing the pane while flying ALONG it, the
        # heading was +y but the bounce went mostly -x, away from the glass;
        # backing off opposite the heading kept it scraping and it flipped.
        if self.ABLATION == 'memory':
            print("  [v3] ablation=memory: barrier written, no hold or back-off - replanning now")
            _ahppa.report_stuck(pre[2], pre[3], hx / n, hy / n, source='impact')
            self._tilt_hist = []
            self._replan()
            return True
        self._recover = dict(phase='bounce', t0=now, until=now + self.BOUNCE_S,
                             pre=pre, heading=(hx / n, hy / n),
                             start=(x, y), target=(x, y, pre[4]))
        self._tilt_hist = []
        self._recovering()
        return True

    # AHPPA-S10: an "impact" right after a contact, at the same place, while moving away
    # from it is the drone's own departure manoeuvre, not a new obstacle.
    DEPART = os.environ.get('AHPPA_V3_DEPART', '0') == '1'
    DEPART_R, DEPART_S, DEPART_COS = 1.0, 8.0, 0.3

    def _departing(self, x, y, hx, hy):
        if not self.DEPART or not getattr(_ahppa, 'MEMORY', None):
            return False
        m = _ahppa.MEMORY[-1]
        lx, ly = m['cx'] - m['hx'] * _ahppa.BAR_D, m['cy'] - m['hy'] * _ahppa.BAR_D
        n = math.hypot(hx, hy)
        if n < 1e-6:
            return False
        near = math.hypot(x - lx, y - ly) < self.DEPART_R
        recent = _ahppa.CLOCK() - m['t'] < self.DEPART_S
        away = (hx * m['hx'] + hy * m['hy']) / n < self.DEPART_COS
        if near and recent and away:
            print(f"  ↩️ [v3-S10] tilt while leaving the last contact at ({lx:.2f}, {ly:.2f}), "
                  f"heading ({hx / n:+.2f}, {hy / n:+.2f}) — own departure, not a new impact")
            return True
        return False

    BOUNCE_S = 0.3           # v3: watch the bounce this long to find the surface normal

    # Ablation (Stage 1): AHPPA_V3_ABLATION = "" (full v3/v3.1), "react" (detect,
    # hold and back off, but remember nothing) or "memory" (detect and write the
    # barrier, but replan at once without holding or backing off).
    ABLATION = os.environ.get('AHPPA_V3_ABLATION', '').strip().lower()

    def _bounce_done(self, r, now):
        """End of the bounce phase: barrier across the HEADING, back off
        opposite it. (Taking the bounce direction as the surface normal was
        tried and was 36-45 deg off in two glass flights: the post-impact
        swing dominates it. Every first contact in the flights was head-on,
        where the heading is exact.)"""
        pre, (hx, hy) = r['pre'], r['heading']
        if S2_LOCALISE and not r.get('s2'):
            hx, hy = self._s2_heading((hx, hy))
        nx, ny = -hx, -hy
        b = math.hypot(self.gz_pos[0] - r['start'][0], self.gz_pos[1] - r['start'][1])
        print(f"  [v3] bounced {b:.2f} m; barrier across the heading, backing off "
              f"{self.RECOVER_BACK_M:.1f} m")
        if self.ABLATION == 'react':
            print("  [v3] ablation=react: backing off without writing a barrier")
        else:
            _ahppa.report_stuck(pre[2], pre[3], -nx, -ny, source='impact')
        r.update(phase='back', until=now + self.RECOVER_MIN_S,
                 target=(pre[2] + nx * self.RECOVER_BACK_M, pre[3] + ny * self.RECOVER_BACK_M, pre[4]))

    def _recovering(self):
        """After an impact: bounce phase, then hold the back-off point; once
        RECOVER_MIN_S has passed and the drone is level, replan (ESCAPE, with
        the new barrier). Returns True while recovery is in progress."""
        r = self._recover
        if r is None:
            return False
        now = self._now()
        if r['phase'] == 'bounce':
            if now < r['until']:
                self._send_position(self.px4_pos[0], self.px4_pos[1], -r['target'][2],
                                    yaw=self.current_yaw)
                return True
            self._bounce_done(r, now)
        tx, ty, tz = r['target']
        # "level" must HOLD: in the first glass flight the tilt passed through
        # 5 deg for one tick mid-oscillation (18 -> 5.3 -> 28 deg) and the
        # replan started while the drone was still swinging
        prev = r.get('prev')
        speed = (math.dist(prev[1:], self.gz_pos[:3]) / max(1e-3, now - prev[0])) if prev else 9.9
        r['prev'] = (now, float(self.gz_pos[0]), float(self.gz_pos[1]), float(self.gz_pos[2]))
        steady = (self.tilt_deg < self.CALM_TILT_DEG and speed < self.RECOVER_MAX_SPEED
                  and abs(self.gz_pos[2] - tz) < 0.3)
        r['steady_since'] = (r.get('steady_since') or now) if steady else None
        held = r['steady_since'] is not None and now - r['steady_since'] >= self.RECOVER_STEADY_S
        if now >= r['until'] and (held or now - r['t0'] >= self.RECOVER_MAX_S):
            self._recover = None
            print(f"  [v3] {'steady again' if held else 'recovery timed out'} after "
                  f"{now - r['t0']:.1f} s — replanning around the remembered barrier")
            self._replan()
            return True
        dx, dy = tx - self.gz_pos[0], ty - self.gz_pos[1]
        d = math.hypot(dx, dy)
        if d > self.MAX_NAV_DELTA:                 # same clamp as the follower
            dx, dy = dx * self.MAX_NAV_DELTA / d, dy * self.MAX_NAV_DELTA / d
        # hold the CURRENT yaw: the default yaw=0 would add a turn to north
        # on top of the upset (glass flight 2, 2026-11-19)
        self._send_position(self.px4_pos[0] + dy, self.px4_pos[1] + dx, -tz, yaw=self.current_yaw)
        return True

    # AHPPA-S12: sustained press (see patch_s12.py)
    PRESS = os.environ.get('AHPPA_V3_PRESS', '0') == '1'
    PRESS_TILT_DEG = float(os.environ.get('AHPPA_PRESS_TILT', '8.0'))
    PRESS_S = float(os.environ.get('AHPPA_PRESS_S', '2.0'))

    def _press(self):
        if not self.PRESS or not getattr(_ahppa, 'V3', False) or not self.waypoints or self.gz_pos is None:
            self._press_t0 = None
            return False
        if self.gz_pos[2] < self.STUCK_MIN_Z or self.tilt_deg < self.PRESS_TILT_DEG:
            self._press_t0 = None
            return False
        now = self._now()
        if getattr(self, '_press_t0', None) is None:
            self._press_t0 = now
            return False
        if now - self._press_t0 < self.PRESS_S:
            return False
        self._press_t0 = None
        hx, hy = getattr(self, '_thrust_xy', (0.0, 0.0))
        n = math.hypot(hx, hy)
        if n < 0.05:
            h = self._stuck_heading()
            if h is None:
                return False
            hx, hy = h
            n = math.hypot(hx, hy)
        x, y = float(self.gz_pos[0]), float(self.gz_pos[1])
        print(f"  🫸 [v3-S12] PRESS: tilt >= {self.PRESS_TILT_DEG:.0f}° for {self.PRESS_S:.1f} s "
              f"(now {self.tilt_deg:.1f}°) at ({x:.2f}, {y:.2f}), leaning ({hx / n:+.2f}, {hy / n:+.2f})")
        _ahppa.report_stuck(x, y, hx / n, hy / n, source='press')
        self._replan()
        return True

    def _grid_for_goal(self, gxy=None, pad=1.5):
        """AHPPA-S28j: the occupancy grid, grown with unknown cells (-1) to hold the goal plus pad.
        The map only covers what the cameras have seen; a goal beyond it (a room behind a door not yet
        seen) left only a sliver of the doorway inside the grid, so no route existed (S28 tests)."""
        g = self.occupancy_grid
        gxy = gxy if gxy is not None else self.goal_xy
        if g is None or gxy is None or os.environ.get('AHPPA_GRID_PAD', '1') == '0':
            return g
        i = g.info; r = i.resolution; ox, oy = i.origin.position.x, i.origin.position.y
        x0, y0 = min(ox, gxy[0] - pad), min(oy, gxy[1] - pad)
        x1, y1 = max(ox + i.width * r, gxy[0] + pad), max(oy + i.height * r, gxy[1] + pad)
        if x0 >= ox and y0 >= oy and x1 <= ox + i.width * r and y1 <= oy + i.height * r:
            return g
        c0, r0 = int(math.ceil((ox - x0) / r)), int(math.ceil((oy - y0) / r))
        W = c0 + i.width + int(math.ceil((x1 - (ox + i.width * r)) / r))
        H = r0 + i.height + int(math.ceil((y1 - (oy + i.height * r)) / r))
        data = np.full((H, W), -1, dtype=np.int8)
        data[r0:r0 + i.height, c0:c0 + i.width] = np.asarray(g.data, dtype=np.int8).reshape(i.height, i.width)
        m = OccupancyGrid(); m.header = g.header; m.info = g.info.__class__()
        m.info.resolution = r; m.info.width, m.info.height = W, H
        m.info.origin.position.x, m.info.origin.position.y = ox - c0 * r, oy - r0 * r
        m.info.origin.position.z = i.origin.position.z; m.info.origin.orientation = i.origin.orientation
        m.data = data.ravel().tolist()
        return m

    # AHPPA-S28: people-aware layer (see stage28_code/patch_s28.py and ahppa/people.py)
    PEOPLE_DET = os.environ.get('AHPPA_PEOPLE_DET', 'sim')                  # AHPPA-S30d: sim | depth

    def _s30d_cb(self, msg):
        """AHPPA-S30d: keep the latest depth cloud in the estimate frame (at most 5 Hz)."""
        if self.gz_pos is None or not hasattr(self, 'yaw_enu'):
            return
        now = self._now()
        if now - self._dp_t < 0.2:
            return
        P = self.octomap_3d._parse_pc2(msg)
        if P is None or len(P) == 0:
            return
        c, s_ = math.cos(self.yaw_enu), math.sin(self.yaw_enu)
        X = self.gz_pos[0] + c * P[:, 0] - s_ * P[:, 1]
        Y = self.gz_pos[1] + s_ * P[:, 0] + c * P[:, 1]
        Z = self.gz_pos[2] + P[:, 2]
        W = np.stack([X, Y, Z], 1)
        W = W[np.hypot(P[:, 0], P[:, 1]) < self._dp.RANGE]
        fz = self._dp.floor_of(float(self.gz_pos[2]), self._dp_floors)
        objs = self._dp_trk.step(now, self._dp.blobs(W, fz))
        self._dp_t = now
        try:
            import json as _js
            with open('/tmp/ahppa_det.json.tmp', 'w') as f:
                _js.dump({'objs': objs}, f)
            os.replace('/tmp/ahppa_det.json.tmp', '/tmp/ahppa_det.json')
        except OSError:
            pass
        if self._dp_log is not None:
            for o in objs:
                self._dp_log.write(f"{now:.2f},{o[0]},{o[1]},{o[2]:.2f},{o[3]:.2f},{o[4]:.2f},{o[5]:.2f},{o[6]:.2f},"
                                   f"{self.gz_pos[0]:.2f},{self.gz_pos[1]:.2f},{self.gz_pos[2]:.2f}\n")
            self._dp_log.flush()

    PEOPLE_ON = os.environ.get('AHPPA_PEOPLE', '0') == '1'
    PEOPLE_VETO_M = float(os.environ.get('AHPPA_PEOPLE_VETO_M', '1.6'))
    PEOPLE_YIELD = os.environ.get('AHPPA_PEOPLE_YIELD', '1') == '1'

    def _people_init(self):
        self._ppl = None
        if not self.PEOPLE_ON or _ahppa is None:
            return
        try:
            import people as _pp
        except ImportError:
            from ahppa import people as _pp
        if self.PEOPLE_DET == 'depth':                                        # AHPPA-S30d
            _pp.FILE, _pp.P_DET, _pp.NOISE, _pp.RELATIVE = '/tmp/ahppa_det.json', 1.0, 0.0, False
            try:
                os.remove('/tmp/ahppa_det.json')                              # no detections from a previous flight
            except OSError:
                pass
            try:
                import depth_people as _dp
            except ImportError:
                from ahppa import depth_people as _dp
            self._dp, self._dp_trk, self._dp_pts, self._dp_t = _dp, _dp.MovingTracker(), None, -1e9
            self._dp_floors = [float(v) for v in os.environ.get('AHPPA_FLOORS', '0').split(',')]
            self._dp_log = None
            if os.environ.get('AHPPA_LOG_DIR'):
                try:
                    self._dp_log = open(os.path.join(os.environ['AHPPA_LOG_DIR'], 'people_det.csv'), 'w')
                    self._dp_log.write('t,name,kind,x,y,z0,r,h,drone_x,drone_y,drone_z\n')
                except OSError:
                    self._dp_log = None
            self.create_subscription(PointCloud2, os.environ.get('AHPPA_PEOPLE_DET_TOPIC', '/fused_points'),
                                     self._s30d_cb, 10)
            print('  👁 [S30d] people layer fed by the depth-camera person detector', flush=True)
        self._ppl = _pp.Tracker(int(os.environ.get('AHPPA_SEED', '0')))
        self._ppl_yield, self._ppl_cool, self._ppl_chk, self._ppl_log, self._ppl_rp = None, -1e9, -1e9, -1e9, -1e9
        self._ppl_wait = None                                    # AHPPA-S28s
        self._ppl_local = []
        nav, orig = self, _ahppa.report_stuck

        def veto(x, y, hx, hy, source='fast', **kw):                     # AHPPA-S30a2: pass doubt= through
            z = float(nav.gz_pos[2]) if nav.gz_pos is not None else 0.0
            nb = nav._ppl.near(x, y, z, nav.PEOPLE_VETO_M)
            if nb:
                t = nb[0]
                print(f"  🚶 [people] stop at ({x:.2f}, {y:.2f}) explained by {t['kind']} {t['name']} "
                      f"{math.hypot(t['x'] - x, t['y'] - y):.2f} m away - no wall ({source})")
                _ahppa.STATS['people_veto'] = _ahppa.STATS.get('people_veto', 0) + 1
                return False
            return orig(x, y, hx, hy, source=source, **kw)
        _ahppa.report_stuck = veto

        oc = self.octomap_3d
        occ = oc.is_column_clear

        def clear(x, y, z0, z1, xy_radius=0.3):
            if occ(x, y, z0, z1, xy_radius=xy_radius):
                return True
            for (_, px, py, pz, h) in (q[:5] for q in nav._ppl_local):   # voxels a person left behind (AHPPA-S29e2)
                if z1 >= pz - 0.3 and z0 <= pz + h + 0.3 and math.hypot(px - x, py - y) < 0.45 + xy_radius:
                    return True
            return False
        oc.is_column_clear = clear
        print(f"  🚶 [people] people-aware layer ON: detector range {_pp.RANGE:.0f} m, p_det {_pp.P_DET:.2f}, "
              f"noise {_pp.NOISE:.2f} m, stop veto {self.PEOPLE_VETO_M:.1f} m, yield {'on' if self.PEOPLE_YIELD else 'off'}")

    def _people_on_path(self, tracks, z):
        prev = (float(self.gz_pos[0]), float(self.gz_pos[1]), z)
        acc = 0.0
        for wp in self.waypoints[self.wp_idx:self.wp_idx + 60]:
            cur = (wp[0], wp[1], wp[2] if len(wp) == 3 else self.ALTITUDE)
            d = math.dist(prev, cur)
            n = max(1, int(math.ceil(d / 0.25)))
            for k in range(1, n + 1):
                f = k / n
                qx, qy, qz = (prev[i] + (cur[i] - prev[i]) * f for i in range(3))
                for t in tracks:
                    if not (t['z0'] - 0.5 <= qz <= t['z0'] + t['h'] + 0.5):
                        continue
                    for dt in (0.0, 0.5, 1.0, 1.5, 2.0):
                        if math.hypot(qx - t['x'] - t['vx'] * dt, qy - t['y'] - t['vy'] * dt) < t['r'] + 0.44 + 0.2:
                            return t
                if acc + d * f > 4.0:
                    return None
            acc += d
            prev = cur
        return None

    PEOPLE_WAIT = os.environ.get('AHPPA_PEOPLE_WAIT', '1') == '1'          # AHPPA-S28s
    PEOPLE_WAIT_R = float(os.environ.get('AHPPA_PEOPLE_WAIT_R', '4.0'))
    PEOPLE_GAP_S = float(os.environ.get('AHPPA_PEOPLE_GAP_S', '0.6'))
    PEOPLE_LANE_R = float(os.environ.get('AHPPA_PEOPLE_LANE_R', '1.4'))       # AHPPA-S28t
    PEOPLE_WAIT_MAX = float(os.environ.get('AHPPA_PEOPLE_WAIT_MAX', '25'))

    RETREAT = os.environ.get('AHPPA_RETREAT', '1') == '1'                  # AHPPA-S30b
    RETREAT_R = float(os.environ.get('AHPPA_RETREAT_R', '2.2'))
    ALT_ROUTE = os.environ.get('AHPPA_ALT_ROUTE', '1') == '1'
    ALT_AFTER_S = float(os.environ.get('AHPPA_ALT_AFTER_S', '30'))
    ALT_TTL_S = float(os.environ.get('AHPPA_ALT_TTL_S', '120'))

    def _s30b_alt(self, now, name, dt):
        """AHPPA-S30b: add dt s of waiting for `name`; past ALT_AFTER_S, block that person's lane and replan."""
        if not self.ALT_ROUTE or not name:
            return False
        w = self.__dict__.setdefault('_s30b_wait', {})
        w[name] = w.get(name, 0.0) + dt
        if w[name] < self.ALT_AFTER_S or any(q['name'] == name and q['until'] > _ahppa.CLOCK() for q in _ahppa.LANES):
            return False
        try:
            import crossing as _cx
        except ImportError:
            from ahppa import crossing as _cx
        smp = [(p[0], p[1], p[2]) for p in getattr(self._ppl, 'hist', [])
               if len(p) > 5 and p[5] == name and now - p[0] < 60.0]
        m = _cx.lane_model(smp)
        tr = next((t for t in _ahppa.PEOPLE if t['name'] == name), None)
        if m is None or tr is None:
            return False
        e0 = (m['cx'] + m['ux'] * m['s0'], m['cy'] + m['uy'] * m['s0'])
        e1 = (m['cx'] + m['ux'] * m['s1'], m['cy'] + m['uy'] * m['s1'])
        _ahppa.LANES.append(dict(x0=e0[0], y0=e0[1], x1=e1[0], y1=e1[1], r=tr['r'] + 0.3, z0=tr['z0'], h=tr['h'],
                                 until=_ahppa.CLOCK() + self.ALT_TTL_S, name=name))
        w[name] = 0.0
        _ahppa.STATS['people_alt'] = _ahppa.STATS.get('people_alt', 0) + 1
        print(f"  🔀 [S30b] waited {self.ALT_AFTER_S:.0f} s for {name}: blocking its {m['s1'] - m['s0']:.1f} m lane "
              f"for {self.ALT_TTL_S:.0f} s and looking for another route or floor", flush=True)
        self._ppl_wait, self._ppl_rp, self._ppl_wend = None, now, now
        self._replan()
        return True

    CROSS = os.environ.get('AHPPA_CROSS', '1') == '1'                     # AHPPA-S29e
    CROSS_V = float(os.environ.get('AHPPA_CROSS_V', '0.8'))
    CROSS_STEP = float(os.environ.get('AHPPA_CROSS_STEP', '1.0'))

    def _s29e_gate(self, now, t):
        """AHPPA-S29e: start a dash if the pacing person t leaves the crossing clear long enough."""
        try:
            import crossing as _cx
        except ImportError:
            from ahppa import crossing as _cx
        x, y = float(self.gz_pos[0]), float(self.gz_pos[1])
        smp = [(p[0], p[1], p[2]) for p in getattr(self._ppl, 'hist', [])
               if len(p) > 5 and p[5] == t['name'] and now - p[0] < 40.0]
        m = _cx.lane_model(smp)
        if m is None:
            return False
        path = [(x, y)] + [(w[0], w[1]) for w in self.waypoints[self.wp_idx:self.wp_idx + 80]]
        cl = t['r'] + 0.44 + 0.3
        cr = _cx.crossing(m, path, cl)
        if cr is None:
            return False
        s, _ = _cx.to_lane(m, t['x'], t['y'])
        vs = t['vx'] * m['ux'] + t['vy'] * m['uy']
        sgn = 1 if vs > 0.15 else (-1 if vs < -0.15 else 0)
        T = cr['d_exit'] / self.CROSS_V + 1.0
        ok = _cx.window_ok(m, s, sgn, cr, T, t['r'] + 0.44 + 0.25, paused=0.5 if sgn == 0 else 0.0)
        if now - getattr(self, '_cx_log', -1e9) >= 5.0 or ok:
            self._cx_log = now
            print(f"  🚦 [S29e] {t['name']} paces a {m['s1'] - m['s0']:.1f} m lane at {m['v']:.2f} m/s; crossing "
                  f"{cr['d_exit']:.1f} m needs {T:.1f} s: {'window open - dashing' if ok else 'not yet'}", flush=True)
        if not ok:
            return False
        self._dash = dict(t0=now, until=now + T + 3.0, ex=cr['x_exit'], ey=cr['y_exit'],
                          i_end=min(len(self.waypoints) - 1, self.wp_idx + cr['i_exit']), nz=float(self.px4_pos[2]))
        self._ppl_wait = None
        _ahppa.STATS['people_dash'] = _ahppa.STATS.get('people_dash', 0) + 1
        return self._s29e_dash_tick(now)

    def _s29e_dash_tick(self, now):
        d = self._dash
        x, y, z = (float(v) for v in self.gz_pos[:3])
        if now > d['until'] or math.hypot(d['ex'] - x, d['ey'] - y) < 0.35:
            print(f"  🏁 [S29e] dash {'done' if now <= d['until'] else 'timed out'} after {now - d['t0']:.1f} s - replanning", flush=True)
            self._dash, self._ppl_wend, self._ppl_rp = None, now, now
            self._replan()
            return True
        tgt = None
        pts = [(w[0], w[1]) for w in self.waypoints[self.wp_idx:d['i_end'] + 1]] + [(d['ex'], d['ey'])]
        for qx, qy in pts:                                  # furthest point in line of sight, within CROSS_STEP
            L = math.hypot(qx - x, qy - y)
            if L < 0.05:
                continue
            f = min(1.0, self.CROSS_STEP / L)
            cx, cy = x + (qx - x) * f, y + (qy - y) * f
            n = max(1, int(math.hypot(cx - x, cy - y) / 0.25))
            if all(self.octomap_3d.is_column_clear(x + (cx - x) * k / n, y + (cy - y) * k / n, z - 0.4, z + 0.4, xy_radius=0.45)
                   for k in range(1, n + 1)):
                tgt = (cx, cy)
                if f < 1.0:
                    break
            elif tgt is not None:
                break
        if tgt is None:
            tgt = pts[0]
        dx, dy = tgt[0] - x, tgt[1] - y
        self._send_position(float(self.px4_pos[0]) + dy, float(self.px4_pos[1]) + dx, d['nz'],
                            yaw=math.atan2(dx, dy) if math.hypot(dx, dy) > 0.2 else self.current_yaw)
        return True

    def _s28t_off_lane(self, now):
        """AHPPA-S28t: where to hold. A person who paces (e.g. across a doorway) walks the same lane again, so
        hold out of the lane they walked in the last 40 s: the smallest move (ENU dx, dy, at most 1.6 m) that
        leaves PEOPLE_LANE_R to every recent footprint on this storey, through mapped-free space."""
        x, y, z = (float(v) for v in self.gz_pos[:3])
        pts = [(p[1], p[2]) for p in getattr(self._ppl, 'hist', [])
               if now - p[0] < 40.0 and p[3] - 0.2 <= z < p[3] + 3.0 and math.hypot(p[1] - x, p[2] - y) < 6.0]
        R = self.RETREAT_R if self.RETREAT else self.PEOPLE_LANE_R          # AHPPA-S30b
        def clear_of(qx, qy):
            return min((math.hypot(qx - px, qy - py) for px, py in pts), default=99.0)
        if not pts or clear_of(x, y) >= R:
            return 0.0, 0.0
        best, bd = None, -1.0
        for dist in ((0.4, 0.8, 1.2, 1.6, 2.0, 2.5, 3.0) if self.RETREAT else (0.4, 0.8, 1.2, 1.6)):   # AHPPA-S30b
            for k in range(16):
                a = k * math.pi / 8.0
                ux, uy = math.cos(a), math.sin(a)
                qx, qy = x + ux * dist, y + uy * dist
                c = clear_of(qx, qy)
                if c <= bd:
                    continue
                if not all(self.octomap_3d.is_column_clear(x + ux * f, y + uy * f, z - 0.4, z + 0.4, xy_radius=0.5)
                           for f in [dist * j / 4.0 for j in range(1, 5)]):
                    continue
                best, bd = (ux * dist, uy * dist), c
            if bd >= R:
                break
        if best is None:
            return 0.0, 0.0
        print(f"  ↔  [S28t] holding {math.hypot(*best):.1f} m out of the walking lane ({bd:.2f} m from it)")
        return best

    def _s28s_wait_start(self, now, why):
        """AHPPA-S28s: hold where we are until the path ahead has been free of people for PEOPLE_GAP_S,
        instead of replanning straight back into a person who paces across a doorway."""
        dx, dy = self._s28t_off_lane(now)                           # AHPPA-S28t
        self._ppl_wait = dict(t0=now, until=now + self.PEOPLE_WAIT_MAX, clear=None, who='',
                              nx=float(self.px4_pos[0]) + dy, ny=float(self.px4_pos[1]) + dx,
                              nz=float(self.px4_pos[2]))
        _ahppa.STATS['people_wait'] = _ahppa.STATS.get('people_wait', 0) + 1
        print(f"  ⏸  [S28s] {why} - holding for a gap (max {self.PEOPLE_WAIT_MAX:.0f} s)")

    def _people_tick(self):
        """True when it commanded the drone this tick (yielding, or a replan)."""
        if self._ppl is None or self.gz_pos is None or self.px4_pos is None:
            return False
        now = self._now()
        x, y, z = (float(v) for v in self.gz_pos[:3])
        tr = self._ppl.update(now, x, y, z)
        _ahppa.PEOPLE[:] = tr
        _ahppa.PEOPLE_HIST[:] = [p for p in self._ppl.hist if math.hypot(p[1] - x, p[2] - y) < 12.0]
        self._ppl_local = [p for p in _ahppa.PEOPLE_HIST if math.hypot(p[1] - x, p[2] - y) < 6.0]
        if tr and now - self._ppl_log >= 5.0:
            self._ppl_log = now
            s = ', '.join(f"{t['name']}@{math.hypot(t['x'] - x, t['y'] - y):.1f}m" for t in tr[:4])
            print(f"  🚶 [people] tracking {len(tr)}: {s}")
        yd = self._ppl_yield
        if yd is not None:
            if now < yd['until']:
                self._send_position(yd['nx'], yd['ny'], yd['nz'], yaw=self.current_yaw)
                return True
            self._ppl_yield, self._ppl_cool = None, now
            if self.PEOPLE_WAIT:                                   # AHPPA-S28s
                self._s28s_wait_start(now, 'after the side-step')
                return True
            print('  🚶 [people] clear - replanning')
            self._replan()
            return True
        if self.PEOPLE_YIELD and now - self._ppl_cool > 2.0:
            for t in tr:
                if z > t['z0'] + t['h'] + 0.6:
                    continue                                   # well above the head
                R = t['r'] + 0.44 + 0.15                       # AHPPA-S28d
                if (x - t['x']) * t['vx'] + (y - t['y']) * t['vy'] <= 0.0:
                    continue                                   # not approaching
                best, bx, by = 1e9, 0.0, 0.0
                for k in range(7):
                    px, py = t['x'] + t['vx'] * 0.2 * k, t['y'] + t['vy'] * 0.2 * k
                    d = math.hypot(x - px, y - py)
                    if d < best:
                        best, bx, by = d, px, py
                if best >= R:
                    continue
                ux, uy = x - bx, y - by
                n = math.hypot(ux, uy)
                if n < 1e-3:
                    ux, uy = -t['vy'], t['vx']
                    n = math.hypot(ux, uy)
                    if n < 1e-3:
                        ux, uy, n = 1.0, 0.0, 1.0
                ux, uy = ux / n, uy / n
                step, go = 0.7, None                           # AHPPA-S28g: short steps into clear space only
                for ax, ay in ((ux, uy), (-uy, ux), (uy, -ux)):
                    if all(self.octomap_3d.is_column_clear(x + ax * f, y + ay * f, z - 0.4, z + 0.4, xy_radius=0.75) for f in (0.35, 0.7)):
                        go = (ax, ay)
                        break
                if go is None:
                    continue
                ax, ay = go
                self._ppl_wait = None                              # AHPPA-S28s
                self._dash = None                                  # AHPPA-S29e
                self._ppl_yield = dict(until=now + 1.5, nx=float(self.px4_pos[0]) + ay * step,
                                       ny=float(self.px4_pos[1]) + ax * step, nz=float(self.px4_pos[2]))
                _ahppa.STATS['people_yield'] = _ahppa.STATS.get('people_yield', 0) + 1
                print(f"  🚶 [people] {t['kind']} {t['name']} will pass {best:.2f} m from the drone - "
                      f"stepping {step:.1f} m to ({x + ax * step:.2f}, {y + ay * step:.2f})")
                self._send_position(self._ppl_yield['nx'], self._ppl_yield['ny'], self._ppl_yield['nz'], yaw=self.current_yaw)
                return True
        if getattr(self, '_dash', None) is not None:              # AHPPA-S29e: dash across the lane
            if self._s29e_dash_tick(now):
                return True
        wt = self._ppl_wait                                        # AHPPA-S28s: hold for a gap
        if wt is not None:
            blk = self._people_on_path(tr, z) if (tr and self.waypoints) else None
            if blk is not None and self.CROSS and self._s29e_gate(now, blk):   # AHPPA-S29e
                return True
            if blk is None:
                wt['clear'] = wt['clear'] or now
            else:
                wt['clear'], wt['who'] = None, blk['name']
                if self._s30b_alt(now, blk['name'], now - wt.get('tl', now)):      # AHPPA-S30b
                    return True
            wt['tl'] = now
            if (wt['clear'] is not None and now - wt['clear'] >= self.PEOPLE_GAP_S) or now > wt['until']:
                self._ppl_wait, self._ppl_rp, self._ppl_wend = None, now, now
                print(f"  ⏯  [S28s] {'gap - going' if now <= wt['until'] else 'waited too long - going anyway'}"
                      f" after {now - wt['t0']:.1f} s")
                self._replan()
                return True
            self._send_position(wt['nx'], wt['ny'], wt['nz'], yaw=self.current_yaw)
            return True
        if tr and self.waypoints and now - self._ppl_chk > 0.5 and now - self._ppl_rp > 3.0:
            self._ppl_chk = now
            t = self._people_on_path(tr, z)
            if t is not None and self.PEOPLE_WAIT and now - getattr(self, '_ppl_wend', -1e9) > 3.0 \
                    and math.hypot(t['x'] - x, t['y'] - y) < self.PEOPLE_WAIT_R:
                self._s28s_wait_start(now, f"{t['kind']} {t['name']} is crossing the path")
                return True
            if t is not None:
                self._ppl_rp = now
                print(f"  🚶 [people] {t['kind']} {t['name']} will cross the path - replanning round it")
                self._replan()
                return True
        return False

    # AHPPA-S15: detect-then-verify baseline (see stage15_code/patch_dv.py)
    DV = os.environ.get('AHPPA_DV', '0') == '1'
    DV_RANGE = float(os.environ.get('AHPPA_DV_RANGE', '4.0'))
    DV_FOV = math.radians(float(os.environ.get('AHPPA_DV_FOV_DEG', '80')))
    DV_INC = math.radians(float(os.environ.get('AHPPA_DV_INC_DEG', '60')))
    DV_P = float(os.environ.get('AHPPA_DV_P', '0.2'))


    # AHPPA-S18: exploration through NAVIGATING (see stage18_code/patch_explore.py)
    EXP = os.environ.get('AHPPA_EXPLORE', '0') == '1'
    EXP_S = float(os.environ.get('AHPPA_EXPLORE_S', '420'))
    EXP_WALL = float(os.environ.get('AHPPA_EXPLORE_WALL', '0.6'))
    EXP_REACH = float(os.environ.get('AHPPA_EXPLORE_REACH', '1.0'))   # AHPPA-S18b
    EXP_GOAL_S = float(os.environ.get('AHPPA_EXPLORE_GOAL_S', '45'))

    def _exp_watch(self):
        """AHPPA-S18b: end a frontier goal that is reached-enough or has taken too long."""
        if not self.EXP or getattr(self, '_exp_done', False) or getattr(self, '_exp_t0', None) is None:
            return False
        if self.goal_xy is None or getattr(self, '_exp_gt', None) is None:
            return False
        now = self._now()
        fx, fy = self._exp_goal
        d = math.hypot(fx - self.gz_pos[0], fy - self.gz_pos[1])
        why = None
        if now - self._exp_t0 > self.EXP_S:
            why = 'budget'
        elif d < self.EXP_REACH:
            why = f'within {d:.2f} m'
        elif now - self._exp_gt > self.EXP_GOAL_S:
            why = f'{now - self._exp_gt:.0f} s on it'
        if why is None:
            return False
        print(f'  🧭 [explore] frontier ({fx:.2f}, {fy:.2f}) visited ({why}) - next frontier')
        self._exp_gt = None
        self.waypoints, self.goal_xy, self.goal_layer = [], None, None
        self.hold_alt = float(self.gz_pos[2])
        self._set_state('READY')
        return True

    def _exp_known(self):
        g = self.occupancy_grid
        if g is None:
            return 0.0
        d = np.asarray(g.data)
        return float((d >= 0).sum()) * g.info.resolution ** 2

    def _exp_tick(self):
        if not self.EXP or getattr(self, '_exp_done', False) or getattr(self, '_home_xy', None) is None:
            return False
        now = self._now()
        if getattr(self, '_exp_t0', None) is None:
            self._exp_t0, self._exp_t, self._exp_log, self._exp_empty, self._exp_bad, self._exp_n = now, -1e9, -1e9, 0, [], 0
            print(f"  🧭 [explore] frontier exploration with contact memory, budget {self.EXP_S:.0f} s")
        if now - self._exp_log >= 5.0:
            self._exp_log = now
            print(f"  🧭 [explore] t={now - self._exp_t0:.0f} s known={self._exp_known():.1f} m2 goals={self._exp_n}")
        if now - self._exp_t0 > self.EXP_S:
            return self._exp_finish('time budget used')
        if now - self._exp_t < 2.0 or self.occupancy_grid is None:
            self._send_position(self.px4_pos[0], self.px4_pos[1], -self.hold_alt)
            return True
        self._exp_t = now
        if self.EXP_GAIN:                                                        # AHPPA-S29h: retry old frontiers
            bt = getattr(self, '_exp_bad_t', [])
            keep = [i for i, t in enumerate(bt) if now - t < self.EXP_RETRY_S]
            if len(keep) < len(self._exp_bad):
                self._exp_bad = [self._exp_bad[i] for i in keep if i < len(self._exp_bad)]
                self._exp_bad_t = [bt[i] for i in keep if i < len(self._exp_bad_t)]
        fr = FrontierExtractor.extract(self.occupancy_grid, self.gz_pos[0], self.gz_pos[1], unreachable=self._exp_bad)
        if self.EXP_GAIN and fr:                                                 # AHPPA-S29h: rank by gain
            fr = self._s29h_rank(fr)
        segs = _ahppa.memory_segments() if _ahppa is not None else []
        def near_wall(fx, fy):
            for x0, y0, x1, y1 in segs:
                dx, dy = x1 - x0, y1 - y0
                L2 = dx * dx + dy * dy
                t = 0.0 if L2 < 1e-9 else max(0.0, min(1.0, ((fx - x0) * dx + (fy - y0) * dy) / L2))
                if math.hypot(fx - x0 - t * dx, fy - y0 - t * dy) < self.EXP_WALL:
                    return True
            return False
        fr = [f for f in fr if not near_wall(f[0], f[1])]
        if not fr and self.EXP_GAIN:                                             # AHPPA-S29h2: small frontiers
            _mc = FrontierExtractor.MIN_CLUSTER_SIZE
            try:
                FrontierExtractor.MIN_CLUSTER_SIZE = 1
                fr = FrontierExtractor.extract(self.occupancy_grid, self.gz_pos[0], self.gz_pos[1],
                                               unreachable=self._exp_bad[-3:])
            finally:
                FrontierExtractor.MIN_CLUSTER_SIZE = _mc
            fr = [f for f in fr if not near_wall(f[0], f[1])]
            if fr:
                print(f"  🧭 [S29h2] no regular frontier left; {len(fr)} small one(s) found - continuing")
                fr = self._s29h_rank(fr)
        if not fr:
            self._exp_empty += 1
            if self._exp_empty >= 5:
                return self._exp_finish('no frontiers left')
            self._send_position(self.px4_pos[0], self.px4_pos[1], -self.hold_alt)
            return True
        self._exp_empty = 0
        from types import SimpleNamespace as NS
        for fx, fy, score, size in fr[:5]:
            self._exp_bad.append((fx, fy))
            if not hasattr(self, '_exp_bad_t'):
                self._exp_bad_t = []
            while len(self._exp_bad_t) < len(self._exp_bad) - 1:
                self._exp_bad_t.append(now)
            self._exp_bad_t.append(now)                                          # AHPPA-S29h
            print(f"  🧭 [explore] frontier ({fx:.2f}, {fy:.2f}), {size} cells")
            self.goal_cb(NS(pose=NS(position=NS(x=float(fx), y=float(fy), z=float(self.hold_alt)))))
            if self.state == 'NAVIGATING':
                self._exp_n += 1
                self._exp_gt, self._exp_goal = self._now(), (float(fx), float(fy))   # AHPPA-S18b
                return True
        self._send_position(self.px4_pos[0], self.px4_pos[1], -self.hold_alt)
        return True

    EXP_GAIN = os.environ.get('AHPPA_EXPLORE_GAIN', '1') == '1'                 # AHPPA-S29h
    EXP_GAIN_R = float(os.environ.get('AHPPA_EXPLORE_GAIN_R', '2.0'))
    EXP_RETRY_S = float(os.environ.get('AHPPA_EXPLORE_RETRY_S', '90'))

    def _s29h_rank(self, fr):
        g = self.occupancy_grid.info
        H, W, res = g.height, g.width, g.resolution
        unk = (np.asarray(self.occupancy_grid.data).reshape(H, W) < 0).astype(np.int32)
        I = np.zeros((H + 1, W + 1), np.int64)
        I[1:, 1:] = unk.cumsum(0).cumsum(1)
        k = max(1, int(self.EXP_GAIN_R / res))
        x0, y0 = float(self.gz_pos[0]), float(self.gz_pos[1])
        out = []
        for f in fr:
            c = int((f[0] - g.origin.position.x) / res); r = int((f[1] - g.origin.position.y) / res)
            r0, r1, c0, c1 = max(0, r - k), min(H, r + k + 1), max(0, c - k), min(W, c + k + 1)
            gain = (I[r1, c1] - I[r0, c1] - I[r1, c0] + I[r0, c0]) * res * res
            u = gain / (1.0 + 0.3 * math.hypot(f[0] - x0, f[1] - y0))
            out.append((u, gain, f))
        out.sort(key=lambda t: -t[0])
        if out:
            u, gain, f = out[0]
            print(f"  🧭 [S29h] best frontier ({f[0]:.2f}, {f[1]:.2f}): {gain:.1f} m2 unknown within {self.EXP_GAIN_R:.1f} m")
        return [t[2] for t in out]

    def _exp_finish(self, why):
        self._exp_done = True
        print(f"  ✅ FRONTIER EXPLORATION COMPLETE ({why}): {self._exp_n} frontier goals, "
              f"known {self._exp_known():.1f} m2 after {self._now() - self._exp_t0:.0f} s")
        return False


    # AHPPA-S21: forgetting by re-probing (see stage21_code/patch_reprobe.py)
    RP = os.environ.get('AHPPA_REPROBE', '0') == '1'
    RP_AGE = float(os.environ.get('AHPPA_REPROBE_AGE', '20'))

    def _rp_plan(self):
        planner = MultiLayerPlanner(self._grid_for_goal(), self.octomap_3d,
                                    safety_margin=self.SAFETY_MARGIN, unknown_penalty=50.0)
        self._rp_planner = planner                                               # AHPPA-S21e
        return self._plan_layers(planner, self.gz_pos[0], self.gz_pos[1], layer_for_z(self.gz_pos[2]),
                                 self.goal_xy[0], self.goal_xy[1], self.goal_layer)

    @staticmethod
    def _rp_len(pts):
        return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts[:-1], pts[1:]))

    def _rp_line(self):
        a = self._rp
        if a is None or self.gz_pos is None or not a.get('near'):
            return False
        z = float(self.gz_pos[2])                     # AHPPA-S28o: hold_alt can be stale (1.8 m from the
        if getattr(self, 'hold_alt', None) is not None and abs(float(self.hold_alt) - z) < 0.6:   # ground floor)
            z = float(self.hold_alt)
        self.waypoints = densify_path([(float(self.gz_pos[0]), float(self.gz_pos[1]), z), (a['tx'], a['ty'], z)])
        self.wp_idx = 0
        return True

    def _rp_end(self, msg):
        print(msg)
        self.goal_xy = self._rp['goal']
        self._rp = None
        self._replan()
        return True

    def _rp_step(self):
        if not self.RP or _ahppa is None or self.gz_pos is None or self.goal_xy is None:
            return False
        now = self._now()
        x, y = float(self.gz_pos[0]), float(self.gz_pos[1])
        if not hasattr(self, '_rp'):
            self._rp, self._rp_t, self._rp_cool = None, -1e9, {}
        a = self._rp
        if a is not None:
            mem = _ahppa.MEMORY
            if len(mem) > a['n0']:
                m = mem[-1]                                                         # AHPPA-S29n
                if _ahppa._seg_dist(m['cx'], m['cy'], a['seg']) > 1.0:
                    self._rp_cool, self._rp_t = {}, -1e9
                    return self._rp_end(f"  🔁 [S29n] contact at ({m['cx']:.2f}, {m['cy']:.2f}) is "
                                        f"{_ahppa._seg_dist(m['cx'], m['cy'], a['seg']):.1f} m from the probed wall: "
                                        f"not evidence about it - probe abandoned, may retry")
                return self._rp_end(f"  🔁 [reprobe] contact at the wall: kept")
            if a.get('near'):
                if (x - a['cx']) * a['ux'] + (y - a['cy']) * a['uy'] > 0.4:
                    ids = a['ids']
                    mem[:] = [m for m in mem if id(m) not in ids]
                    return self._rp_end(f"  🔁 [reprobe] flew through the remembered wall at ({a['cx']:.2f}, {a['cy']:.2f}): "
                                        f"forgotten ({len(ids)} contacts dropped)")
                hist = a.setdefault('hist', [])
                hist.append((now, x, y))
                while hist and now - hist[0][0] > 1.5:
                    hist.pop(0)
                if (now - a['t0'] > 2.0 and now - hist[0][0] > 1.2 and math.hypot(x - hist[0][1], y - hist[0][2]) < 0.12
                        and _ahppa._seg_dist(x, y, a['seg']) < 0.8):
                    _ahppa.report_stuck(x, y, a['ux'], a['uy'], source='probe')
                    return self._rp_end(f"  🔁 [reprobe] stopped against the wall: kept")
            elif math.hypot(x - a['ax'], y - a['ay']) < 0.4:
                a['near'], a['t0'] = True, now
                print(f"  🔁 [reprobe] at the approach point: flying straight through the remembered wall")
                self._replan()
                return True
            if now - a['t0'] > (30.0 if a.get('near') else 60.0):
                return self._rp_end(f"  🔁 [reprobe] timed out: wall kept")
            return False
        if now - self._rp_t < 5.0 or not _ahppa.MEMORY or not self.waypoints:
            return False
        def _why(key, r):                                                     # AHPPA-S21d
            if getattr(self, '_rp_why', {}).get(key) != r:
                self.__dict__.setdefault('_rp_why', {})[key] = r
                print(f'  🔁 [reprobe] skip wall of {len(key)} contacts: {r}')
        self._rp_t = now
        mem = list(_ahppa.MEMORY)
        base = self._rp_len([(x, y)] + [(w[0], w[1]) for w in self.waypoints[self.wp_idx:]])
        try:                                                                    # AHPPA-S21e
            _fp = self._rp_plan()
            _fk = getattr(getattr(self, '_rp_planner', None), 'last_memory', None)
        except Exception:
            _fp, _fk = None, None
        sealed = (not _fp) or (_fk is not None and _fk != _ahppa.ladder()[0])
        for c in _ahppa._clusters(mem):
            key = tuple(sorted(id(mem[j]) for j in c))
            _ck = (round(sum(mem[j]['cx'] for j in c) / len(c)), round(sum(mem[j]['cy'] for j in c) / len(c)))
            if (now - min(mem[j]['t'] for j in c) < self.RP_AGE or now - max(mem[j]['t'] for j in c) < 10.0
                    or now - self._rp_cool.get(_ck, -1e9) < 60.0):
                _why(key, 'too new or probed in the last 60 s')
                continue
            grp = [mem[j] for j in c]
            _ahppa.MEMORY[:] = [m for j, m in enumerate(mem) if j not in c]
            try:
                path = self._rp_plan()
            except Exception as e:
                path = None
                _why(key, f'plan error {type(e).__name__}: {e}')
            finally:
                _ahppa.MEMORY[:] = mem
            if not path:
                _why(key, 'no path without it')
                continue
            pts = [(x, y)] + [(w[0], w[1]) for w in path]
            L = self._rp_len(pts)
            if not sealed and not (L < 0.7 * base and base - L > 3.0):          # AHPPA-S21e
                _why(key, f'not worth it: {L:.1f} m without it against {base:.1f} m')
                continue
            x0, y0, x1, y1 = _ahppa.memory_segments(grp, 'bar')[0]
            Ls = math.hypot(x1 - x0, y1 - y0)
            if Ls < 1e-6:
                continue
            d = ((x1 - x0) / Ls, (y1 - y0) / Ls)
            hit = self._dv_cross(pts, dict(c=((x0 + x1) / 2, (y0 + y1) / 2), d=d, L=Ls))
            if hit is None:
                _why(key, 'the shorter route does not cross it')
                continue
            ix, iy, ux, uy = hit
            self._rp_cool[_ck] = now                                       # AHPPA-S21f
            self._rp = dict(ids={id(m) for m in grp}, n0=len(mem), goal=self.goal_xy, t0=now, near=False,
                            cx=ix, cy=iy, ux=ux, uy=uy, ax=ix - ux * 1.2, ay=iy - uy * 1.2,
                            tx=ix + ux * 0.6, ty=iy + uy * 0.6, seg=(x0, y0, x1, y1))
            print(f"  🔁 [reprobe] the wall at ({ix:.2f}, {iy:.2f}) is {now - max(m['t'] for m in grp):.0f} s old and "
                  f"costs {base - L:.1f} m ({base:.1f} against {L:.1f})"
                  f"{'; full memory seals every route' if sealed else ''}: flying in to check it")   # AHPPA-S21e
            self.goal_xy = (self._rp['ax'], self._rp['ay'])
            self._replan()
            return True
        return False

    def _s30e_cb(self, msg):
        """AHPPA-S30e: add each new pane proposal [x0, y0, x1, y1, z0, z1] (map frame)."""
        v = list(msg.data)
        for i in range(0, len(v) - 5, 6):
            x0, y0, x1, y1, z0, z1 = (float(q) for q in v[i:i + 6])
            L = math.hypot(x1 - x0, y1 - y0)
            if L < 0.2:
                continue
            c = ((x0 + x1) / 2, (y0 + y1) / 2)
            if any(math.hypot(p['c'][0] - c[0], p['c'][1] - c[1]) < 0.5 for p in self._dv_panes):
                continue
            d = ((x1 - x0) / L, (y1 - y0) / L)
            self._dv_panes.append(dict(c=c, n=(d[1], -d[0]), d=d, L=L, z0=z0, z1=z1))
            print(f"  👁 [S30e] glass detector proposes a {L:.1f} m pane at ({c[0]:.2f}, {c[1]:.2f}) "
                  f"[{len(self._dv_panes)} known]", flush=True)

    def _dv_init(self):
        self._dv_panes, self._dv_state, self._dv_t, self._dv_active = [], {}, -1e9, None
        if not self.DV or _ahppa is None:
            return
        if os.environ.get('AHPPA_DV_SOURCE', 'world') == 'topic':                   # AHPPA-S30e
            from std_msgs.msg import Float32MultiArray as _F32A
            self.create_subscription(_F32A, os.environ.get('AHPPA_DV_TOPIC', '/ahppa/glass_proposals'),
                                     self._s30e_cb, 10)
            self._dv_rng = np.random.default_rng(int(os.environ.get('AHPPA_SEED', '0')) + 151)
            self._dv_blind = set()
            _ahppa.DV_ON_CONFIRM = self._dv_confirm
            print("  👁 [S30e] detect-then-verify fed by an external glass detector on "
                  f"{os.environ.get('AHPPA_DV_TOPIC', '/ahppa/glass_proposals')}", flush=True)
            return
        try:
            from s2_dataset import world_shapes
            w = os.environ.get('WORLD', 'glass_test')
            path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'worlds', w + '.sdf')
            for kind, dims, pz, hidden in world_shapes(path):
                if not hidden or kind != 'box':
                    continue
                sx, sy, sz = dims
                if sx > 13 and sy > 9:
                    continue
                x, y, z, yaw = pz[0], pz[1], pz[2], pz[5]
                if sx <= sy:
                    n, L = (math.cos(yaw), math.sin(yaw)), sy
                else:
                    n, L = (-math.sin(yaw), math.cos(yaw)), sx
                self._dv_panes.append(dict(c=(x, y), n=n, d=(-n[1], n[0]), L=L, z0=z - sz / 2, z1=z + sz / 2))
            self._dv_rng = np.random.default_rng(int(os.environ.get('AHPPA_SEED', '0')) + 151)
            _rr = np.random.default_rng(int(os.environ.get('AHPPA_SEED', '0')) + 152)   # AHPPA-S16
            _rec = float(os.environ.get('AHPPA_DV_RECALL', '1.0'))
            self._dv_blind = {k for k in range(len(self._dv_panes)) if _rr.random() >= _rec}
            print(f"  👁 [DV] recall {_rec:.2f}: detector blind to panes {sorted(self._dv_blind)}")
            _ahppa.DV_ON_CONFIRM = self._dv_confirm
            print(f"  👁 [DV] detect-then-verify baseline: {len(self._dv_panes)} panes a glass detector can propose")
        except Exception as e:
            print(f"  👁 [DV] init failed: {e}")
            self._dv_panes = []

    @staticmethod
    def _dv_cross(pts, g):
        """First crossing of the polyline pts with pane g: (x, y, ux, uy) or None."""
        hl = g['L'] / 2
        ax, ay = g['c'][0] - g['d'][0] * hl, g['c'][1] - g['d'][1] * hl
        bx, by = g['c'][0] + g['d'][0] * hl, g['c'][1] + g['d'][1] * hl
        for (px, py), (qx, qy) in zip(pts[:-1], pts[1:]):
            rx, ry, sx, sy = qx - px, qy - py, bx - ax, by - ay
            den = rx * sy - ry * sx
            if abs(den) < 1e-9:
                continue
            t = ((ax - px) * sy - (ay - py) * sx) / den
            u = ((ax - px) * ry - (ay - py) * rx) / den
            if 0.0 <= t <= 1.0 and 0.0 <= u <= 1.0:
                L = math.hypot(rx, ry)
                return px + rx * t, py + ry * t, rx / L, ry / L
        return None

    def _dv_line(self):
        """While verifying: fly straight at the proposed pane (a deliberate approach, as in Chen et
        al.), not around it: the planner would avoid the parts of the pane the depth camera saw."""
        a = self._dv_active
        if a is None or self.gz_pos is None or not a.get('near'):
            return False
        z = float(self.gz_pos[2])                     # AHPPA-S28o: hold_alt can be stale (1.8 m from the
        if getattr(self, 'hold_alt', None) is not None and abs(float(self.hold_alt) - z) < 0.6:   # ground floor)
            z = float(self.hold_alt)
        self.waypoints = densify_path([(float(self.gz_pos[0]), float(self.gz_pos[1]), z), (a['tx'], a['ty'], z)])
        self.wp_idx = 0
        return True

    def _dv_confirm(self):
        a = self._dv_active
        if a is None:
            return
        self._dv_state[a['k']] = 'verified'
        self.goal_xy = a['goal']
        self._dv_active = None

    def _dv_step(self):
        if not self._dv_panes or self.gz_pos is None:
            return
        now = self._now()
        x, y, z = float(self.gz_pos[0]), float(self.gz_pos[1]), float(self.gz_pos[2])
        a = self._dv_active
        if a is not None and not a.get('near') and math.hypot(x - a['ax'], y - a['ay']) < 0.4:
            a['near'], a['t0'] = True, now                  # at the approach point: now straight in
            print(f"  👆 [DV] at the approach point: flying straight at pane {a['k']}")
            self._replan()
            return True
        if a is not None and ((now - a['t0'] > (30.0 if a.get('near') else 60.0))
                              or math.hypot(x - a['tx'], y - a['ty']) < 0.35):
            print(f"  ⚠️ [DV] no contact at proposed pane {a['k']}: rejected")   # checked every tick:
            self._dv_state[a['k']] = 'rejected'                                 # before _at_goal (0.25 m)
            _ahppa.DV_TARGET = None
            self._dv_active = None
            self.goal_xy = a['goal']
            self._replan()
            return True
        if a is not None:
            hist = a.setdefault('hist', [])
            hist.append((now, x, y))
            while hist and now - hist[0][0] > 1.5:
                hist.pop(0)
            seg = _ahppa.DV_TARGET['seg'] if _ahppa.DV_TARGET else None
            if (seg is not None and a.get('near') and now - a['t0'] > 2.0 and hist and now - hist[0][0] > 1.2
                    and math.hypot(x - hist[0][1], y - hist[0][2]) < 0.12 and _ahppa._seg_dist(x, y, seg) < 0.8):
                _ahppa.VERIFIED.append(seg)                 # stopped against the proposed pane: confirmed
                print(f"  ✅ [DV] the touch confirms pane {a['k']} (stopped {_ahppa._seg_dist(x, y, seg):.2f} m from it): "
                      f"mapped as a full wall ({len(_ahppa.VERIFIED)} verified)")
                _ahppa.DV_TARGET = None
                self._dv_confirm()
                self._replan()
                return True
        if now - self._dv_t < 0.2:
            return
        self._dv_t = now
        fx, fy = math.sin(self.current_yaw), math.cos(self.current_yaw)      # NED yaw -> ENU heading
        for k, g in enumerate(self._dv_panes):                                # detector
            if k in self._dv_state or k in getattr(self, '_dv_blind', ()) or not (g['z0'] <= z <= g['z1']):   # AHPPA-S16
                continue
            t = max(-g['L'] / 2, min(g['L'] / 2, (x - g['c'][0]) * g['d'][0] + (y - g['c'][1]) * g['d'][1]))
            vx, vy = g['c'][0] + g['d'][0] * t - x, g['c'][1] + g['d'][1] * t - y
            r = math.hypot(vx, vy)
            if r > self.DV_RANGE or r < 1e-3:
                continue
            if (vx * fx + vy * fy) / r < math.cos(self.DV_FOV / 2):
                continue
            if abs(vx * g['n'][0] + vy * g['n'][1]) / r < math.cos(self.DV_INC):
                continue
            if self._dv_rng.random() < self.DV_P:
                self._dv_state[k] = 'proposed'
                print(f"  👁 [DV] detector proposes pane {k} ({r:.1f} m away) at ({x:.2f}, {y:.2f})")
        if self._dv_active is not None:                                       # verifying
            return
        if not self.waypoints or self.goal_xy is None:
            return
        pts = [(x, y)] + [(w[0], w[1]) for w in self.waypoints[self.wp_idx:]]
        for k, st in list(self._dv_state.items()):
            if st != 'proposed':
                continue
            g = self._dv_panes[k]
            hit = self._dv_cross(pts, g)
            if hit is None:
                continue
            ix, iy, ux, uy = hit
            hl = g['L'] / 2
            e = self._dv_rng.normal(0.0, 0.1, 4)
            seg = (g['c'][0] - g['d'][0] * hl + e[0], g['c'][1] - g['d'][1] * hl + e[1],
                   g['c'][0] + g['d'][0] * hl + e[2], g['c'][1] + g['d'][1] * hl + e[3])
            self._dv_active = dict(k=k, t0=now, tx=ix + ux * 0.6, ty=iy + uy * 0.6, goal=self.goal_xy,
                                   ax=ix - ux * 1.2, ay=iy - uy * 1.2, near=False)
            _ahppa.DV_TARGET = dict(k=k, seg=seg)
            self._dv_state[k] = 'verifying'
            print(f"  👆 [DV] the path crosses proposed pane {k} at ({ix:.2f}, {iy:.2f}): flying in to verify by touch")
            self.goal_xy = (self._dv_active['ax'], self._dv_active['ay'])   # plan to 1.2 m short of it
            self._replan()
            return True

    def _stuck_heading(self):
        """Direction the follower is trying to go: toward the first waypoint
        at least 0.3 m ahead (the pure-pursuit target). None at the end."""
        if not self.waypoints or self.gz_pos is None:
            return None
        # start from the CLOSEST waypoint, as _navigate_step does: wp_idx can
        # lag behind the drone (right after a replan it is 0), and a target
        # behind the drone would put the barrier on the wrong side
        hi = min(len(self.waypoints), self.wp_idx + 20)
        k = min(range(self.wp_idx, hi), key=lambda i: self._wp_dist(self.waypoints[i]), default=self.wp_idx)
        for wp in self.waypoints[k:]:
            dx, dy = wp[0] - self.gz_pos[0], wp[1] - self.gz_pos[1]
            if math.hypot(dx, dy) >= 0.3:
                return dx, dy
        return None

    S2_REFRACT_S = 2.0       # Stage 2: at most one learned alarm per 2 s (as scored offline)

    def _s2_heading(self, h):
        """Stage 2 localisation: the direction INTO the touched surface, from the learned
        surface normal; falls back to h (the heading) when the model has too little history."""
        n = math.hypot(*h)
        nv = self._s2.surface_normal() if self._s2 is not None else None
        if nv is None:
            return (h[0] / n, h[1] / n)
        print(f"  📐 [s2] surface normal ({nv[0]:+.2f}, {nv[1]:+.2f}); heading was "
              f"({h[0] / n:+.2f}, {h[1] / n:+.2f}) — barrier laid along the surface")
        return (-float(nv[0]), -float(nv[1]))

    def _learned_contact(self):
        """Stage 2: the learned detector replaces both the tilt rule and the stuck rule.
        A bump (tilted) gets the v3 hold / back-off / replan; a press (level, the caged case)
        writes the barrier and replans at once, as the stuck rule does."""
        if self._s2 is None or not getattr(_ahppa, 'V3', False) or not self.waypoints:
            return False
        now = self._now()
        x, y, z = (float(v) for v in self.gz_pos[:3])
        self._s2_hist.append((now, float(self.tilt_deg), x, y, z))
        while self._s2_hist and now - self._s2_hist[0][0] > 1.5:
            self._s2_hist.pop(0)
        if z < self.STUCK_MIN_Z or now - self._s2_last < self.S2_REFRACT_S:
            return False
        g = self.waypoints[-1]
        if math.hypot(g[0] - x, g[1] - y) < 0.5:
            return False
        p = self._s2.probability()
        if p < self._s2.thr:
            return False
        h = self._stuck_heading()
        if h is None:
            return False
        if self.tilt_deg >= self.CALM_TILT_DEG and self._departing(x, y, h[0], h[1]):   # AHPPA-S10
            self._s2_last = now
            return False
        self._s2_last = now
        hx, hy = self._s2_heading(h) if S2_LOCALISE else (h[0] / math.hypot(*h), h[1] / math.hypot(*h))
        print(f"  🤖 [s2] learned CONTACT p={p:.2f}, tilt {self.tilt_deg:.1f}° at ({x:.2f}, {y:.2f}) "
              f"into ({hx:+.2f}, {hy:+.2f}) — something the map does not hold")
        if self.tilt_deg >= self.CALM_TILT_DEG:
            pre = next((s for s in reversed(self._s2_hist) if now - s[0] >= 0.3), self._s2_hist[0])
            self._recover = dict(phase='bounce', t0=now, until=now + self.BOUNCE_S, pre=pre,
                                 heading=(hx, hy), start=(x, y), target=(x, y, pre[4]), s2=True)
            self._recovering()
            return True
        self._report_unmapped((hx, hy), 'learned')
        self._replan()
        return True

    def _mapped_ahead(self, h):
        """Nearest mapped voxel (flight height +-0.4 m) within the guard cone
        ahead of the drone along heading h, or None."""
        pts = getattr(self.octomap_3d, 'voxel_centers', None)
        if pts is None or len(pts) == 0:
            return None
        x, y, z = (float(v) for v in self.gz_pos[:3])
        n = math.hypot(*h)
        if n < 1e-6:
            return None
        hx, hy = h[0] / n, h[1] / n
        R = self.BODY_R + self.STUCK_GUARD_M
        q = pts[(np.abs(pts[:, 2] - z) <= 0.4) & (np.abs(pts[:, 0] - x) <= R) & (np.abs(pts[:, 1] - y) <= R)]
        if not len(q):
            return None
        dx, dy = q[:, 0] - x, q[:, 1] - y
        d = np.hypot(dx, dy)
        cosmin = math.cos(math.radians(self.STUCK_GUARD_DEG))
        ok = (d <= R) & ((dx * hx + dy * hy) >= cosmin * np.maximum(d, 1e-6))
        return float(d[ok].min()) if ok.any() else None

    def _report_unmapped(self, h, source):
        """report_stuck unless a mapped obstacle ahead explains the stop."""
        d = self._mapped_ahead(h)
        if d is not None:
            print(f"  🛡️ [v3] stop explained by a MAPPED obstacle {d:.2f} m ahead — no barrier ({source})")
            return False
        doubt = source == 'fast' and self._s30a_doubt()
        return _ahppa.report_stuck(self.gz_pos[0], self.gz_pos[1], *h, source=source, doubt=doubt)

    DOUBT_TILT = float(os.environ.get('AHPPA_DOUBT_TILT', '3.75'))                 # AHPPA-S30a
    DOUBT_DECEL = float(os.environ.get('AHPPA_DOUBT_DECEL', '1.09'))
    DOUBT_VEND = float(os.environ.get('AHPPA_DOUBT_VEND', '0.07'))

    def _s30a_doubt(self):
        """AHPPA-S30a: True when the last 1.5 s show no sign of an impact: low tilt, no sharp deceleration,
        and the drone still creeping (a stall or a stop for something, not a hit)."""
        H = list(getattr(self, '_tilt_hist', []))          # (t, tilt, x, y, z), last IMPACT_HIST_S = 1.5 s
        if len(H) < 6:
            return False
        tilt = max(h[1] for h in H)
        sp = []                                                          # AHPPA-S30a3: 0.2 s baseline
        j = 0
        for i in range(len(H)):
            while j < len(H) and H[j][0] - H[i][0] < 0.2:
                j += 1
            if j >= len(H):
                break
            sp.append((H[i][0], math.hypot(H[j][2] - H[i][2], H[j][3] - H[i][3]) / (H[j][0] - H[i][0])))
        if len(sp) < 4:
            return False
        tN = H[-1][0]
        end = [v for t, v in sp if t >= tN - 0.3] or [sp[-1][1]]
        vend = sum(end) / len(end)
        dec = 0.0
        for i, (ti, vi) in enumerate(sp):
            for tj, vj in sp[i + 1:]:
                if tj - ti > 0.3:
                    break
                dec = max(dec, (vi - vj) / max(tj - ti, 0.05))
        d = tilt <= self.DOUBT_TILT and dec <= self.DOUBT_DECEL and vend > self.DOUBT_VEND
        print(f"  🔍 [S30a] contact evidence: tilt {tilt:.1f}°, decel {dec:.2f} m/s², speed now {vend:.2f} m/s "
              f"-> {'DOUBTFUL' if d else 'impact-like'}", flush=True)
        return d

    def _fast_stuck(self):
        """AHPPA v3: True (once, then the history restarts) when the drone has
        been COMMANDED along a path for FAST_STUCK_S but moved less than
        FAST_STUCK_M. Unlike the 6 s watchdog this cannot fire while the
        drone hovers to plan (the history restarts with every new path) or
        settles at the goal (not checked within 0.5 m of the last waypoint).
        Pressed against an obstacle the map does not hold (glass, thin posts),
        every planner would keep sending it into the same spot; reporting it
        writes a barrier into the planner's stuck memory."""
        if _ahppa is None or not getattr(_ahppa, 'V3', False) or not self.waypoints:
            return False
        if self._stuck_wps is not self.waypoints:            # new path: restart
            self._stuck_wps, self._stuck_hist = self.waypoints, []
        if self.gz_pos[2] < self.STUCK_MIN_Z:                # on the ground (landed, or
            self._stuck_hist = []                            # knocked down): not a blockage
            return False
        g = self.waypoints[-1]
        if math.hypot(g[0] - self.gz_pos[0], g[1] - self.gz_pos[1]) < 0.5:
            self._stuck_hist = []
            return False
        h = self._stuck_heading()
        if h is None:
            return False
        now = self._now()
        self._stuck_hist.append((now, float(self.gz_pos[0]), float(self.gz_pos[1]), float(self.gz_pos[2])))
        while self._stuck_hist and now - self._stuck_hist[0][0] > self.FAST_STUCK_S:
            self._stuck_hist.pop(0)
        if now - self._stuck_hist[0][0] < self.FAST_STUCK_S - 0.1:
            return False                                     # window not full yet
        a, b = self._stuck_hist[0], self._stuck_hist[-1]
        moved = math.dist(a[1:], b[1:])
        span = max(math.dist(p[1:], a[1:]) for p in self._stuck_hist)
        if span >= self.FAST_STUCK_M:
            return False
        print(f"  🧱 [v3] commanded toward a waypoint {math.hypot(*h):.2f} m ahead but moved "
              f"{moved:.2f} m in {b[0] - a[0]:.1f} s — stuck on something the map does not hold")
        self._stuck_hist = []
        if self.ABLATION == 'react':
            return True                                      # replan, but remember nothing
        if S2_LOCALISE:
            h = self._s2_heading(h)
        self._report_unmapped(h, 'fast')
        return True                                          # replan either way

    def _navigate_step(self):
        """Follow path waypoints to the goal with velocity + altitude clamping."""

        # 1. Advance path progress index to the closest waypoint
        min_d = float('inf')
        best_idx = self.wp_idx
        for i in range(self.wp_idx, min(len(self.waypoints), self.wp_idx + 20)):
            wp = self.waypoints[i]
            d = self._wp_dist(wp)
            if d < min_d:
                min_d = d
                best_idx = i
        self.wp_idx = best_idx

        # Check if we reached the final destination
        if (getattr(self, '_repo_goal', None) is not None and self._at_goal()     # AHPPA-S9
                and math.hypot(self._home_xy[0] - self.gz_pos[0], self._home_xy[1] - self.gz_pos[1])
                <= self.WP_REACH_DIST + 0.1):
            self.goal_xy, self._repo_goal = self._repo_goal, None
            print('  ↩️  [reposition] back at the start - planning to the goal with hull-level memory')
            self._replan()
            return
        if self._at_goal() and self.goal_xy is not None:  # AHPPA-S7C: the requested goal, not the path end
            dg = math.hypot(self.goal_xy[0] - self.gz_pos[0], self.goal_xy[1] - self.gz_pos[1])
            if dg > self.WP_REACH_DIST + 0.1:
                now = self._now()
                if now - getattr(self, '_edge_t', -1e9) > 2.0:
                    self._edge_t = now
                    self._edge_n = getattr(self, '_edge_n', 0) + 1
                    print(f'  🗺️  [goal] path ended {dg:.2f} m short of the goal (goal beyond the map so far) '
                          f'- replanning (#{self._edge_n})')
                    self._replan()
                return
        if self._at_goal():
            final_wp = self.waypoints[-1]
            if len(final_wp) == 3:
                self.hold_alt = float(final_wp[2])
            print(f"  🎉 DESTINATION REACHED at z={self.gz_pos[2]:.2f} m! Set a new goal in RViz.")
            if getattr(self, '_bat_rtl', False):                                     # AHPPA-S29f
                b = self._bat[-1][1] if self._bat else float('nan')
                print(f"  🔋 [S29f] home with {b:.0%} battery - LANDING", flush=True)
                self._send_command(21)
                self._safe_landing = True
            if self._safe is not None:
                print(f'  🛡️  [safety] ticks cut per rule: {self._safe.counts}')
            self.waypoints = []
            self.goal_xy = None
            self.goal_layer = None
            self._set_state('READY')
            return

        # Obstacle avoidance: periodically check if path is still clear
        self.avoidance_tick += 1
        if (self.avoidance_tick % self.AVOIDANCE_CHECK_INTERVAL == 0
                and self.goal_xy is not None
                and self.occupancy_grid is not None):
            if self._path_blocked():
                print("  ⚠️  Obstacle detected on path! Replanning...")
                self._replan()
                return
            # AHPPA-S8: a new ultrasonic obstacle near the rest of the path
            if self._sonar is not None and self._sonar.version != self._sonar_v:
                self._sonar_v = self._sonar.version
                ahead = [w[:2] for w in self.waypoints[self.wp_idx:self.wp_idx + 40]]
                if ahead and self._sonar.near_path(ahead, self.SAFETY_MARGIN):
                    self._s8_replans += 1
                    print(f'  🔊 [sonar] obstacle on the path that the camera map does not hold - replanning (#{self._s8_replans})')
                    self._replan()
                    return

        # 2. Pure pursuit lookahead for smooth steering
        LOOKAHEAD_DIST = S3_LOOKAHEAD  # AHPPA-S3 (default 0.3; short lookahead prevents corner-cutting)
        target_wp = self.waypoints[self.wp_idx]
        for i in range(self.wp_idx, len(self.waypoints)):
            wp = self.waypoints[i]
            d = self._wp_dist(wp)
            target_wp = wp
            if d >= LOOKAHEAD_DIST:
                break

        # Support both 2D (x,y) and 3D (x,y,z) waypoints
        if len(target_wp) == 3:
            wx, wy, wz = target_wp
        else:
            wx, wy = target_wp
            wz = self.ALTITUDE

        # Relative delta in Gazebo ENU
        dx_enu = wx - self.gz_pos[0]
        dy_enu = wy - self.gz_pos[1]
        dist = math.hypot(dx_enu, dy_enu)

        # Velocity clamping: limit target distance so drone moves smoothly
        if dist > self.MAX_NAV_DELTA:
            scale = self.MAX_NAV_DELTA / dist
            dx_enu *= scale
            dy_enu *= scale

        if self._safe is not None:  # AHPPA-S4: cap the setpoint lead
            dx_enu, dy_enu = self._safety_filter(dx_enu, dy_enu)
        if self.NARROW_LEAD > 0:                                                 # AHPPA-S29o
            c = self._s29o_clear()
            n = math.hypot(dx_enu, dy_enu)
            lead = self.NARROW_DOOR_LEAD if getattr(self, '_s30h_narrow', False) else self.NARROW_LEAD   # S30h
            if c < self.NARROW_CLR and n > lead:
                dx_enu, dy_enu = dx_enu * lead / n, dy_enu * lead / n
                self._s29o_n = getattr(self, '_s29o_n', 0) + 1
                if self._now() - getattr(self, '_s29o_t', -1e9) > 5.0:
                    self._s29o_t = self._now()
                    print(f'  🐢 [S29o] {c:.2f} m from a wall: slow through the tight space (lead {self.NARROW_LEAD:.2f} m)')
        if S8_SLOW and self._sonar_r is not None:  # AHPPA-S8: suspected glass ahead -> approach slowly
            vox = getattr(self.octomap_3d, 'voxel_centers', None)
            cap = _slowdown_cap((float(self.gz_pos[0]), float(self.gz_pos[1])), self.yaw_enu, self._sonar_r,
                                (dx_enu, dy_enu), vox, z=float(self.gz_pos[2]))
            n = math.hypot(dx_enu, dy_enu)
            if cap is not None and n > cap:
                dx_enu, dy_enu = dx_enu * cap / n, dy_enu * cap / n
                self._s8_slow_ticks += 1
                if self._now() - self._s8_tprint > 3.0:
                    self._s8_tprint = self._now()
                    print(f'  🔊 [sonar] suspected glass ahead (echo the camera does not see): lead capped to {cap:.2f} m')

        # Altitude smoothing: interpolate toward target altitude
        alt_diff = wz - self.current_alt
        if abs(alt_diff) > self.MAX_ALT_DELTA:
            alt_diff = math.copysign(self.MAX_ALT_DELTA, alt_diff)
        self.current_alt += self.ALT_SMOOTH * alt_diff

        # Convert ENU delta → NED target
        tgt_px4_x = self.px4_pos[0] + dy_enu
        tgt_px4_y = self.px4_pos[1] + dx_enu
        tgt_px4_z = -self.current_alt   # Smoothed altitude (NED = negative up)

        # Yaw smoothing: interpolate toward target instead of snapping
        target_yaw = math.atan2(wx - self.gz_pos[0], wy - self.gz_pos[1])
        yaw_diff = target_yaw - self.current_yaw
        yaw_diff = (yaw_diff + math.pi) % (2 * math.pi) - math.pi
        self.current_yaw += self.YAW_SMOOTH * yaw_diff
        self._send_position(tgt_px4_x, tgt_px4_y, tgt_px4_z, yaw=self.current_yaw)

        # 3. Print progress if we reached the lookahead waypoint
        if dist < self.WP_REACH_DIST:
            alt_str = f", alt={wz:.1f}m" if len(target_wp) == 3 else ""
            print(f"  📍 WP {self.wp_idx}/{len(self.waypoints)} — {dist:.2f}m{alt_str}")

    PATH_CHECK_HORIZON_M = 5.0    # how far ahead the segment check looks
    PATH_CHECK_STEP_M = 0.10      # sample spacing along each segment

    def _path_blocked(self):
        """Check if the path ahead collides with latest OctoMap (3D-aware)."""
        if self.occupancy_grid is None:
            return False
        if self.octomap_3d.is_ready and self._segments_blocked():
            return True

        # Check next 5 waypoints
        check_end = min(self.wp_idx + 5, len(self.waypoints))

        for i in range(self.wp_idx, check_end):
            wp = self.waypoints[i]
            wx, wy = wp[0], wp[1]
            wz = wp[2] if len(wp) == 3 else self.ALTITUDE

            # 3D check using OctoMap3DQuery
            if self.octomap_3d.is_ready:
                if not self.octomap_3d.is_column_clear(wx, wy,
                        wz - 0.3, wz + 0.3, xy_radius=0.3):
                    return True
            else:
                # Fallback: 2D check on projected map
                info = self.occupancy_grid.info
                raw = np.array(self.occupancy_grid.data).reshape(
                    (info.height, info.width))
                margin_cells = int(math.ceil(self.SAFETY_MARGIN / info.resolution))
                c = int((wx - info.origin.position.x) / info.resolution)
                r = int((wy - info.origin.position.y) / info.resolution)
                for dr in range(-margin_cells, margin_cells + 1):
                    for dc in range(-margin_cells, margin_cells + 1):
                        cr, cc = r + dr, c + dc
                        if (0 <= cr < info.height and 0 <= cc < info.width
                                and raw[cr, cc] > 50):
                            return True
        return False

    def _segments_blocked(self):
        """Sample the STRAIGHT SEGMENTS from the drone through the upcoming
        waypoints, up to PATH_CHECK_HORIZON_M ahead.

        The waypoint check below only looks at the next 5 waypoints. On the
        dense stock A* path that is ~0.5 m ahead; on an any-angle or smoothed
        path (AHPPA v2, Lazy Theta*) waypoints can be metres apart, and a
        wall the map learns about BETWEEN two waypoints was never checked -
        the drone would fly the segment into it. Found by the mission
        simulator (benchmark/mission_sim.py), 2026-11-19."""
        if self.gz_pos is None or not self.waypoints:
            return False
        prev = (float(self.gz_pos[0]), float(self.gz_pos[1]), float(self.gz_pos[2]))
        acc = 0.0
        for wp in self.waypoints[self.wp_idx:]:
            cur = (wp[0], wp[1], wp[2] if len(wp) == 3 else self.ALTITUDE)
            d = math.dist(prev, cur)
            n = max(1, int(math.ceil(d / self.PATH_CHECK_STEP_M)))
            for k in range(1, n + 1):
                f = k / n
                x = prev[0] + (cur[0] - prev[0]) * f
                y = prev[1] + (cur[1] - prev[1]) * f
                z = prev[2] + (cur[2] - prev[2]) * f
                if not self.octomap_3d.is_column_clear(x, y, z - 0.3, z + 0.3, xy_radius=0.3):
                    return True
                if acc + d * f > self.PATH_CHECK_HORIZON_M:
                    return False
            acc += d
            prev = cur
        return False

    def _replan(self):
        if getattr(self, '_dv_active', None) is not None and self._dv_line():   # AHPPA-S15
            return
        if getattr(self, '_rp', None) is not None and self._rp_line():          # AHPPA-S21
            return
        """Replan from current position to stored goal (3D-aware)."""
        if _ahppa is not None and getattr(_ahppa, 'SNAP', 0) > 0 and self.occupancy_grid is not None:   # AHPPA-S23
            try:
                _i = self.occupancy_grid.info
                _f = _ahppa.set_frame_from_grid(np.array(self.occupancy_grid.data).reshape((_i.height, _i.width)) > 50)
                if _f is not None and getattr(self, '_snap_said', None) != round(math.degrees(_f)):
                    self._snap_said = round(math.degrees(_f))
                    print(f"  📐 [S23] map wall frame {math.degrees(_f):.0f} deg (mod 90)")
            except Exception as e:
                print(f"  📐 [S23] frame estimate failed: {e}")
        if self.goal_xy is None or self.occupancy_grid is None:
            return
        # AHPPA-S9 reposition (Theorem 3): a new contact sends the drone back to the start first
        if (_ahppa is not None and getattr(_ahppa, 'REPOSITION', False)
                and getattr(self, '_home_xy', None) is not None):
            mem = len(getattr(_ahppa, 'MEMORY', []) or [])
            if mem > self._repo_mem:
                self._repo_mem = mem
                if self._repo_goal is None:
                    self._repo_n += 1
                    self._repo_goal = self.goal_xy
                    self.goal_xy = self._home_xy
                    print(f'  ↩️  [reposition] contact #{self._repo_n}: returning to the start '
                          f'({self._home_xy[0]:.2f}, {self._home_xy[1]:.2f}) before replanning')

        # Hover while replanning. Keep the current yaw: the default yaw=0 made
        # PX4 turn the drone toward north for the whole planning time
        # (found in the glass flights, 2026-11-19).
        self._send_position(self.px4_pos[0], self.px4_pos[1], -self.current_alt,
                            yaw=self.current_yaw)

        path = None
        # Try 2.5D replan first
        if self.octomap_3d.is_ready:
            try:
                planner = MultiLayerPlanner(self._grid_for_goal(), self.octomap_3d,
                                            safety_margin=self.SAFETY_MARGIN, unknown_penalty=50.0)
                # Use standard A* (dense path) instead of Theta* (sparse path)
                path = self._plan_layers(planner, self.gz_pos[0], self.gz_pos[1],
                                         layer_for_z(self.gz_pos[2]),
                                         self.goal_xy[0], self.goal_xy[1], self.goal_layer)
                self._viz_kind = getattr(planner, 'last_memory', None)
            except Exception as e:                                        # AHPPA-S28i: never silent
                import traceback
                print(f"  ❗ 2.5D planning raised {type(e).__name__}: {e}")
                traceback.print_exc(limit=4, file=sys.stdout)
                path = None
            if not path and os.environ.get('AHPPA_DUMP_NOPATH') and 'planner' in locals():   # AHPPA-S28i
                try:
                    d = os.environ.get('AHPPA_LOG_DIR', '/tmp')
                    k = getattr(self, '_dump_n', 0); self._dump_n = k + 1
                    np.savez_compressed(os.path.join(d, f'nopath_{k:02d}.npz'),
                                        grids=np.asarray(planner._grids if hasattr(planner, '_grids') else planner.layer_grids, dtype=bool),
                                        origin=np.array([planner.origin_x, planner.origin_y]), res=planner.resolution,
                                        start=np.array(self.gz_pos[:3], dtype=float), goal=np.array([self.goal_xy[0], self.goal_xy[1], -1 if self.goal_layer is None else self.goal_layer]),
                                        zlayers=np.array(Z_LAYERS),
                                        vox=np.asarray(getattr(self.octomap_3d, 'voxel_centers', np.zeros((0, 3))))[::1],
                                        mem=np.asarray(self.octomap_3d.memory_only_mask() if hasattr(self.octomap_3d, 'memory_only_mask') else np.zeros(0, bool)))
                    print(f"  💾 no-path map saved: nopath_{k:02d}.npz")
                except Exception as e2:
                    print(f"  (no-path dump failed: {e2})")

        # Fallback to 2D - ground floor only
        if path:                                               # AHPPA-S28m
            path = self._s28m_storey_fix(path)
        if path is None and not self._fallback_ok(self.goal_layer):
            print("  ❌ Replan: no 2.5D path; 2D fallback refused above the ground floor.")
        elif path is None:
            planner_2d = SensorMapPlanner(self.occupancy_grid, safety_margin=self.SAFETY_MARGIN, unknown_penalty=50.0)
            path_2d = planner_2d.plan(self.gz_pos[0], self.gz_pos[1],
                                      self.goal_xy[0], self.goal_xy[1])
            if path_2d:
                path = [(x, y, self.ALTITUDE) for x, y in path_2d]

        if path:
            self.waypoints = densify_path(path)
            self.wp_idx = 0
            self._publish_rviz_path(path)
            print(f"  ✅ Replanned — {len(path)} waypoints. Resuming!")
            if getattr(self, '_retry', None):
                print(f"  ✅ path found after {self._retry['n']} retries")
            self._retry = None
        else:
            self._diagnose_no_path()
            if (os.environ.get('AHPPA_NOPATH_FRESH', '0') == '1'           # AHPPA-S13
                    and not getattr(self, '_retry', None) and not getattr(self, '_s13_fresh', False)):
                n = self.octomap_3d.drop_memory()
                print(f"  🧹 [S13] no path: dropped {n} memory-only voxels, replanning on the current map")
                self._s13_fresh = True
                try:
                    self._replan()
                finally:
                    self._s13_fresh = False
                return
            now = self._now()
            r = getattr(self, '_retry', None) or dict(first=now, n=0)
            if self.goal_xy is not None and now - r['first'] < self.RETRY_WINDOW_S:
                r['n'] += 1
                r['until'] = now + self.RETRY_EVERY_S
                self._retry = r
                if r['n'] == 2:
                    self._s28l_clear_storey(now)          # AHPPA-S28l
                self.waypoints = []
                self.hold_alt = float(self.gz_pos[2])        # AHPPA-S28p: hover where we are, not at a stale altitude
                print(f"  ⏳ No path yet — hovering, retry #{r['n']} in {self.RETRY_EVERY_S:.0f} s "
                      f"(gives up after {self.RETRY_WINDOW_S:.0f} s)")
                self._set_state('RETRY_WAIT')
                return
            self._retry = None
            print("  ❌ Replan failed — hovering. Try a new goal.")
            print("  🛑 GOAL ABANDONED after retries")
            self.waypoints = []
            self.goal_xy = None
            self.goal_layer = None
            self._set_state('READY')

    # ── Takeoff ───────────────────────────────────────────────────────────────

    # -- AHPPA-S28l: drift-stale map refresh -----------------------------------
    def _s28l_clear_storey(self, now):
        """No path after retries: the map holds walls placed by an older, drifted pose
        estimate (VIO drift reaches ~1 m and a few degrees by the top floor), so the same
        wall appears twice and doors/corridors close. Ask octomap_server to clear this
        storey near the drone and forget stored voxels; the 360 rig re-maps it from the
        current estimate within a second. Contact memory (glass) is kept separately."""
        if os.environ.get('AHPPA_NOPATH_CLEAR', '0') != '1':
            return
        if now - getattr(self, '_s28l_t', -1e9) < float(os.environ.get('AHPPA_NOPATH_CLEAR_GAP_S', '40')):
            return
        self._s28l_t = now
        try:
            from octomap_msgs.srv import BoundingBoxQuery
            from geometry_msgs.msg import Point
            if getattr(self, '_s28l_cli', None) is None:
                self._s28l_cli = self.create_client(BoundingBoxQuery, os.environ.get(
                    'AHPPA_OCTOMAP_CLEAR_SRV', '/octomap_server/clear_bbox'))
            x, y, z = (float(v) for v in self.gz_pos[:3])
            fz = 3.2 * math.floor((z + 0.2) / 3.2)
            R = float(os.environ.get('AHPPA_NOPATH_CLEAR_R', '10'))
            req = BoundingBoxQuery.Request()
            req.min = Point(x=x - R, y=y - R, z=fz + 0.05)
            req.max = Point(x=x + R, y=y + R, z=fz + 3.15)
            if not self._s28l_cli.service_is_ready():
                print("  🧽 [S28l] clear_bbx service not available")
                return
            self._s28l_cli.call_async(req)
            n = self.octomap_3d.drop_memory()
            print(f"  🧽 [S28l] no path: cleared storey z {fz + 0.05:.1f}-{fz + 3.15:.1f} within {R:.0f} m "
                  f"and {n} stored voxels; re-mapping from the current pose")
        except Exception as e:
            print(f"  🧽 [S28l] clear failed: {e}")

    def _takeoff(self):
        print("  🚀 Takeoff sequence starting...")

        hover_z = -self.ALTITUDE
        print("  ⏳ Sending warmup heartbeats...")
        for _ in range(30):
            self._heartbeat()
            self._send_position(self.px4_pos[0], self.px4_pos[1], hover_z)
            rclpy.spin_once(self, timeout_sec=0.05)
            time.sleep(0.05)

        print("  ⚙️  OFFBOARD mode...")
        self._send_command(176, param1=1.0, param2=6.0)
        time.sleep(0.5)

        for _ in range(10):
            self._heartbeat()
            self._send_position(self.px4_pos[0], self.px4_pos[1], hover_z)
            rclpy.spin_once(self, timeout_sec=0.05)
            time.sleep(0.1)

        print("  🔋 Arming motors...")
        self._send_command(400, param1=1.0)
        time.sleep(0.5)

        self.frontier_phase = 'INITIAL_SCAN'
        self.scan_rotating = True
        self.scan_yaw = 0.0
        print(f"\n  ✅ Airborne at {self.ALTITUDE}m!")
        if self.EXPLORE_ON_START:
            self._set_state('EXPLORING')
            print(f"  🔄 Starting FRONTIER-BASED exploration...")
            print(f"     Initial 360° scan at spawn to seed OctoMap...\n")
        else:
            self._set_state('READY')
            print(f"  ⏸  Holding position — frontier exploration disabled.")
            print(f"     Use RViz 'Publish Point' to send a 3D goal.")
            print(f"     Enable exploring with: --ros-args -p explore:=true\n")

    # ── Helpers ───────────────────────────────────────────────────────────────

    def _s28q_start(self):
        """AHPPA-S28q: the node is single-threaded, so a long replan (the people ladder can run
        three planners of 7-16 s each) stops all setpoints; PX4 then trips the offboard-loss
        failsafe and lands. A daemon thread re-sends the heartbeat and the last setpoint
        whenever the control loop has been silent for 0.4 s, so the drone holds still while
        the planner thinks."""
        self._s28q_last = None
        if os.environ.get('AHPPA_KEEPALIVE', '1') != '1':
            return
        import threading
        self._s28q_n = 0
        def run():
            while rclpy.ok():
                time.sleep(0.1)
                last = self._s28q_last
                if last is None or time.monotonic() - last[0] < 0.4:
                    continue
                try:
                    ts = int(self.get_clock().now().nanoseconds / 1000)
                    hb = OffboardControlMode(); hb.position = True; hb.timestamp = ts
                    self.offboard_pub.publish(hb)
                    m = last[1]; m.timestamp = ts
                    self.setpoint_pub.publish(m)
                    self._s28q_n += 1
                    if self._s28q_n in (1, 50) or self._s28q_n % 600 == 0:
                        print(f"  💓 [S28q] control loop busy - holding last setpoint ({self._s28q_n} keep-alives)")
                except Exception:
                    pass
        threading.Thread(target=run, daemon=True).start()

    def _heartbeat(self):
        msg = OffboardControlMode()
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.offboard_pub.publish(msg)

    def _s28n_floor_clamp(self, z_ned):
        """AHPPA-S28n: outside a vertical zone (atrium) the drone cannot change storey, so no
        setpoint may take it below this storey's floor + 0.9 m. The storey is updated only
        while the drone is inside a zone (or still on the ground floor). Guards every
        behaviour that sends setpoints (planner paths, yield, escape, press), not just paths."""
        vz = getattr(_ahppa, 'VZONES', None) if _ahppa is not None else None
        if not vz or os.environ.get('AHPPA_STOREY_FLOOR', '1') != '1':
            return z_ned
        try:
            x, y, zc = (float(v) for v in self.gz_pos[:3])
        except Exception:
            return z_ned
        inz = any(x0 <= x <= x1 and y0 <= y <= y1 for x0, y0, x1, y1 in vz)
        top = int(os.environ.get('AHPPA_TOP_STOREY', '2'))      # never above the top floor
        st = min(max(int(math.floor((zc + 0.2) / 3.2)), 0), top)
        cur = getattr(self, '_s28n_storey', None)
        mid = 3.2 * st + 1.0 <= zc <= 3.2 * st + 2.6               # AHPPA-S28p: clearly inside storey st
        if cur is None or inz or mid:                         # (not near a slab, where noise could mislead)
            self._s28n_storey = cur = st
        cap = float(os.environ.get('AHPPA_STOREY_MAX_AGL', '2.4'))   # AHPPA-S28u: ceiling cap (3.0 m storeys,
        hi = 3.2 * (top if inz else cur) + cap                         # 0.44 m cage); setpoints that hold the
        if -float(z_ned) > hi:                                         # current z can otherwise ratchet upward
            t = time.time()
            if t - getattr(self, '_s28u_said', 0) > 5:
                self._s28u_said = t
                import inspect
                fr = inspect.stack()[2]
                print(f"  🛑 [S28u] setpoint {-float(z_ned):.2f} m above the storey {top if inz else cur} ceiling cap "
                      f"({hi:.2f} m) - clamped (from {fr.function}:{fr.lineno})")
            return -hi
        if cur <= 0 or inz:
            return z_ned
        lo = 3.2 * cur + float(os.environ.get('AHPPA_STOREY_MIN_AGL', '1.4'))   # above glass balustrades (1.1 m)
        if -float(z_ned) < lo:
            t = time.time()
            if t - getattr(self, '_s28n_said', 0) > 5:
                self._s28n_said = t
                import inspect
                fr = inspect.stack()[2]
                print(f"  🛑 [S28n] setpoint {-float(z_ned):.2f} m below storey {cur} minimum "
                      f"({lo:.2f} m) outside the atrium - clamped (from {fr.function}:{fr.lineno})")
            return -lo
        return z_ned

    def _send_position(self, x, y, z, yaw=0.0):
        z = self._s28n_floor_clamp(z)                         # AHPPA-S28n
        msg = TrajectorySetpoint()
        msg.position = [float(x), float(y), float(z)]
        msg.yaw = float(yaw)
        self._last_sp_ned = (float(x), float(y))
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        if S3_DELAY_S > 0:  # AHPPA-S3: control delay - setpoints reach PX4 late
            now = self.get_clock().now().nanoseconds / 1e9
            q = getattr(self, '_s3_q', None)
            if q is None:
                import collections
                q = self._s3_q = collections.deque()
            q.append((now + S3_DELAY_S, msg))
            while q and q[0][0] <= now:
                self.setpoint_pub.publish(q.popleft()[1])
            return
        self.setpoint_pub.publish(msg)
        self._s28q_last = (time.monotonic(), msg)               # AHPPA-S28q

    def _send_command(self, cmd_id, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.command = cmd_id
        msg.param1 = param1
        msg.param2 = param2
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.command_pub.publish(msg)

    # Unseen obstacles per world, for the demo overlay only: (cx, cy, cz, sx, sy, sz, label)
    VIZ_GHOSTS = {'glass_test': [(4.0, 0.85, 1.4, 0.05, 7.3, 2.8,
                                  'glass pane: invisible to the depth cameras')]}
    VIZ_KIND_RGB = {'bar': (1.0, 0.35, 0.1), 'hull': (1.0, 0.8, 0.1), 'dot': (0.9, 0.2, 0.9)}

    def _viz_stock_path(self, planner, sx, sy, sl, gx, gy, gl):
        """Demo overlay only: plan the same request with the STOCK layered A*
        (the planner AHPPA replaces) and publish it, so RViz can show both."""
        import contextlib, io
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                sp = MultiLayerPlanner.plan(planner, sx, sy, gx, gy, start_layer=sl, goal_layer=gl)
        except Exception:
            sp = None
        self._viz_stock = [tuple(p) for p in sp] if sp else None
        if not hasattr(self, 'stock_pub'):
            self.stock_pub = self.create_publisher(Path, '/ahppa/stock_path', 10)
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        for wp in (self._viz_stock or []):
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x, ps.pose.position.y = float(wp[0]), float(wp[1])
            ps.pose.position.z = float(wp[2]) if len(wp) == 3 else self.ALTITUDE
            msg.poses.append(ps)
        self.stock_pub.publish(msg)

    def _viz_tick(self):
        if self.gz_pos is None:
            return
        now = self.get_clock().now().to_msg()
        ms = []

        def mk(ns, i, typ, rgba, scale):
            m = Marker()
            m.header.frame_id, m.header.stamp = 'map', now
            m.ns, m.id, m.type, m.action = ns, i, typ, Marker.ADD
            m.pose.orientation.w = 1.0
            m.color.r, m.color.g, m.color.b, m.color.a = (float(v) for v in rgba)
            m.scale.x, m.scale.y, m.scale.z = (float(v) for v in scale)
            ms.append(m)
            return m

        def pt(x, y, z):
            q = PointStamped().point
            q.x, q.y, q.z = float(x), float(y), float(z)
            return q

        x, y, z = (float(v) for v in self.gz_pos[:3])
        d = mk('drone', 0, Marker.SPHERE, (0.1, 0.9, 0.3, 1.0), (0.45, 0.45, 0.2))
        d.pose.position = pt(x, y, z)
        if not self._viz_trail or math.dist(self._viz_trail[-1], (x, y, z)) > 0.05:
            self._viz_trail.append((x, y, z))
        if len(self._viz_trail) > 1:
            t = mk('trail', 0, Marker.LINE_STRIP, (0.1, 0.9, 0.3, 0.8), (0.04, 0, 0))
            t.points = [pt(*p) for p in self._viz_trail[-3000:]]

        for i, (cx, cy, cz, sx, sy, sz, lab) in enumerate(self.VIZ_GHOSTS.get(self._viz_world, [])):
            g = mk('unseen obstacle', i, Marker.CUBE, (0.35, 0.75, 1.0, 0.25), (sx, sy, sz))
            g.pose.position = pt(cx, cy, cz)
            tx = mk('unseen obstacle label', i, Marker.TEXT_VIEW_FACING, (0.6, 0.85, 1.0, 1.0), (0, 0, 0.3))
            tx.pose.position, tx.text = pt(cx, cy + sy / 2 - 0.8, cz + sz / 2 + 0.35), lab

        mem = list(getattr(_ahppa, 'MEMORY', [])) if _ahppa is not None else []
        kind = self._viz_kind if self._viz_kind in self.VIZ_KIND_RGB else 'bar'
        if mem:
            r, g_, b = self.VIZ_KIND_RGB[kind]
            for i, (x0, y0, x1, y1) in enumerate(_ahppa.memory_segments(mem, kind)):
                L = math.hypot(x1 - x0, y1 - y0)
                w = mk('contact memory', i, Marker.CUBE, (r, g_, b, 0.55), (max(L, 0.1), 0.12, 2.4))
                w.pose.position = pt((x0 + x1) / 2, (y0 + y1) / 2, 1.3)
                a = math.atan2(y1 - y0, x1 - x0)
                w.pose.orientation.z, w.pose.orientation.w = math.sin(a / 2), math.cos(a / 2)
            c = mk('contacts', 0, Marker.SPHERE_LIST, (1.0, 0.15, 0.15, 1.0), (0.22, 0.22, 0.22))
            bd = getattr(_ahppa, 'BAR_D', 0.3)
            c.points = [pt(m_['cx'] - m_['hx'] * bd, m_['cy'] - m_['hy'] * bd, 1.8) for m_ in mem]
        # clear barrier slots no longer used (fusion merges barriers)
        for i in range(len([m_ for m_ in ms if m_.ns == 'contact memory']), 30):
            m = Marker()
            m.header.frame_id, m.header.stamp, m.ns, m.id, m.action = 'map', now, 'contact memory', i, Marker.DELETE
            ms.append(m)

        def plen(P_):
            return sum(math.dist(P_[i][:2], P_[i + 1][:2]) for i in range(len(P_) - 1)) if P_ and len(P_) > 1 else 0.0
        sp, ap = getattr(self, '_viz_stock', None), getattr(self, '_viz_ahppa', None)
        if sp and ap:
            cm = mk('comparison', 0, Marker.TEXT_VIEW_FACING, (1.0, 1.0, 1.0, 1.0), (0, 0, 0.32))
            cm.pose.position = pt(x, y, z + 1.4)
            cm.text = (f"stock A*: {plen(sp):.1f} m, {len(sp)} waypoints   |   "
                       f"AHPPA: {plen(ap):.1f} m, {len(ap)} waypoints")
        v = _os.environ.get('AHPPA_DEMO_LABEL') or ('v2 (no contact memory)' if not getattr(_ahppa, 'V3', False)
             else 'v3.1 (fusion)' if getattr(_ahppa, 'FUSE', False) else 'v3')
        st = mk('status', 0, Marker.TEXT_VIEW_FACING, (1.0, 1.0, 1.0, 1.0), (0, 0, 0.35))
        st.pose.position = pt(x, y, z + 0.8)
        st.text = (f"AHPPA {v} | contacts remembered: {len(mem)}"
                   + (f" | memory level: {kind}" if mem else ""))
        arr = MarkerArray()
        arr.markers = ms
        self.viz_pub.publish(arr)

    def _publish_rviz_path(self, coords):
        """Draw the planned path as a line in RViz (supports 2D and 3D coords)."""
        self._viz_ahppa = [tuple(c) for c in coords]
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        for wp in coords:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = wp[0]
            ps.pose.position.y = wp[1]
            ps.pose.position.z = wp[2] if len(wp) == 3 else self.ALTITUDE
            msg.poses.append(ps)
        self.path_pub.publish(msg)


# ─────────────────────────────────────────────────────────────────────────────
#  MAIN
# ─────────────────────────────────────────────────────────────────────────────
def main():
    rclpy.init()
    node = AutonomousNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\n  🛬 Landing...")
        node._send_command(21)  # MAV_CMD_NAV_LAND
        time.sleep(2)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        print("  ✅ Navigator stopped.")


if __name__ == '__main__':
    main()
