"""Stage 8 ultrasonic layer: arcs converge on the surface, misses never come from silence,
and the slowdown cue fires for an unseen echo but not for a wall the camera also sees."""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
for p in (os.path.join(HERE, "..", "planners", "ahppa"), os.path.join(HERE, "..", "ahppa_nav", "planners", "ahppa")):
    sys.path.insert(0, p)
import sonar_layer as sl  # noqa: E402

N = len(sl.SENSOR_YAWS_DEG)


def _ranges(front):
    r = [float("nan")] * N
    r[0] = front
    return r


def test_wall_ahead_is_marked_where_it_is():
    L = sl.SonarLayer()
    for x in np.arange(0.0, 2.0, 0.1):           # approach a wall at x = 4 head-on
        L.update((x, 0.0), 0.0, _ranges(4.0 - x - sl.MOUNT_R))
    occ = L.occupied_points()
    near = occ[np.abs(occ[:, 0] - 4.0) < 0.2]
    assert len(near) > 0 and len(near) >= 0.8 * len(occ)


def test_silence_clears_nothing():
    L = sl.SonarLayer()
    for _ in range(3):
        L.update((0.0, 0.0), 0.0, _ranges(2.0))
    n = len(L.occupied_points())
    for _ in range(20):
        L.update((0.0, 0.0), 0.0, [float("nan")] * N)   # glass at a steep angle: no echo
    assert len(L.occupied_points()) == n


def test_slowdown_only_for_unseen_echo():
    r = _ranges(1.0)
    cap = sl.slowdown_cap((0.0, 0.0), 0.0, r, (1.0, 0.0), None)
    assert cap is not None and 0.35 <= cap < 1.5
    wall = np.array([[0.3 + 1.0, y, 1.8] for y in np.arange(-1, 1, 0.1)])
    assert sl.slowdown_cap((0.0, 0.0), 0.0, r, (1.0, 0.0), wall, z=1.8) is None
    assert sl.slowdown_cap((0.0, 0.0), 0.0, r, (-1.0, 0.0), None) is None     # echo behind: no cap
    assert sl.slowdown_cap((0.0, 0.0), 0.0, _ranges(3.0), (1.0, 0.0), None) is None   # far: no cap
