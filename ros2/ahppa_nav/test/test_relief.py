"""v3.3 start relief (AHPPA-S7B): only frees cells, only near the drone, never on the line."""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
for p in (os.path.join(HERE, "..", "planners", "ahppa"), os.path.join(HERE, "..", "planners"),
          os.path.join(HERE, "..", "ahppa_nav", "planners", "ahppa"), os.path.join(HERE, "..", "ahppa_nav", "planners")):
    sys.path.insert(0, p)
import portfolio as P  # noqa: E402


class _G:
    resolution, origin_x, origin_y, height, width, safety_margin_m = 0.1, 0.0, 0.0, 100, 100, 0.55


def _setup():
    ys = np.arange(2, 8, 0.05)
    r = np.floor(ys / 0.1).astype(int)
    c = np.full_like(r, 50)
    yy, xx = np.mgrid[0:100, 0:100]
    px, py = (xx + .5) * .1, (yy + .5) * .1
    dl = np.where((py >= 2) & (py <= 8), np.abs(px - 5.05),
                  np.hypot(px - 5.05, np.minimum(abs(py - 2), abs(py - 8))))
    return dl <= 0.85, r, c, px, py


def test_relief():
    mask, r, c, px, py = _setup()
    f = P.PortfolioPlanner._relieve
    assert (f(_G, mask, r, c, 3.0, 5.0) == mask).all()          # start outside: unchanged
    m2 = f(_G, mask, r, c, 4.45, 5.0)                             # drifted 0.6 m from the line
    assert not m2[50, 44]                                         # start freed
    assert m2[50, 46] and m2[50, 47] and m2[50, 55]               # no closer to the line
    far = np.hypot(px - 4.45, py - 5.0) > 1.36
    assert (m2[far] == mask[far]).all()                           # only near the drone
    assert (m2 <= mask).all()                                     # only frees cells
    assert (f(_G, mask, r, c, 4.97, 5.0) == mask).all()          # on the line: no relief
