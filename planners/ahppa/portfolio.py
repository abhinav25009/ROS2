#!/usr/bin/env python3
"""PortfolioPlanner - AHPPA as a drop-in subclass of MultiLayerPlanner.

WHY A SUBCLASS AND NOT A WRAPPER
    navigator_astar builds the planner in two places with multi-line
    constructor calls and calls .plan() from four. A subclass with the same
    constructor signature means NOTHING in the navigator changes except one
    import line - no edits to call sites, no edits to constructor calls.
    Turn it on and off with an environment variable, so A/B testing is a
    shell prefix rather than a re-patch.

WHY THE DISPATCHER IS MODULE-LEVEL
    MultiLayerPlanner is rebuilt on every replan. A dispatcher owned by the
    instance would be reconstructed with it, resetting its hysteresis and
    dwell every single time, so the mode would always start at OPEN and the
    hysteresis would never do anything. Mode is a property of the vehicle
    over time, so it lives here and survives planner rebuilds.

CLOCK
    Dwell timing defaults to time.monotonic(), which is WALL clock. The
    simulation runs at ~0.63 real-time factor, so a 0.5 s dwell becomes
    ~0.8 s of sim time. Install sim time with set_clock() from the node to
    make it exact - mixing wall and sim time has caused three separate bugs
    in this project already.

DEADLOCK -> ESCAPE (wired 2026-11-17)
    Before this, nothing in the live stack ever passed deadlock= to the
    dispatcher, so ESCAPE was reachable only in the offline selftest. Now the
    navigator calls observe() every control tick; it feeds a module-level
    DeadlockWatchdog on the installed (sim) clock. While the watchdog is
    tripped, every plan() is dispatched in ESCAPE. The navigator triggers one
    replan on each new trip (see deadlock_edge()).

LOG
    Every portfolio plan() appends a row to logs/ahppa/portfolio_<stamp>.csv
    in the repo - NOT /tmp, which the VM wipes on reboot (the October flight
    CSVs were lost that way). Override the directory with AHPPA_LOG_DIR.

USE
    export AHPPA_PORTFOLIO=1     # off unless set
"""
import csv
import datetime
import gc
import math
import os
import pickle
import select
import signal
import sys
import time

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.dirname(os.path.dirname(_HERE))
sys.path.insert(0, _HERE)
sys.path.insert(0, REPO_ROOT)

from planners.planner_3d import MultiLayerPlanner, Z_LAYERS, DEFAULT_LAYER   # noqa: E402
from clearance_feature import ClearanceEstimator              # noqa: E402
from dispatcher import (HysteresisDispatcher, OPEN, MEDIUM,   # noqa: E402
                        DENSE, ESCAPE)
from lazy_theta import LazyThetaStar                          # noqa: E402
from clearance_astar import ClearanceAStar                    # noqa: E402
from watchdog import DeadlockWatchdog                         # noqa: E402
from refine import shortcut, refine                            # noqa: E402

# -- vehicle-level state, deliberately not per planner instance ------------
FEATURE = ClearanceEstimator()
DISPATCH = HysteresisDispatcher()
# 30 samples at 0.2 s = a 6 s window of SIM time. The navigator's control
# loop runs at 20 Hz; feeding every tick would make the window 1.5 s, short
# enough to trip during an ordinary hover-turn at a waypoint.
WATCHDOG = DeadlockWatchdog(samples=30, min_displacement=0.30, rearm_s=5.0)
WATCHDOG_PERIOD_S = 0.2
# Wall-clock budget for the OPEN / DENSE / ESCAPE member on each plan(); past
# it the member gives up and the plan falls back to stock A*. Without it Lazy
# Theta* searched 17-23 s before failing on 3 of 1,320 benchmark queries, and
# the fallback then ran past the 30 s cap (the drone would hover all that
# time). 5 s keeps 93% of Lazy Theta*'s successful plans; the 6.6% it cuts
# fall back to stock A*, ~3% longer. AHPPA_MEMBER_BUDGET_S=0 disables it.
MEMBER_BUDGET_S = float(os.environ.get('AHPPA_MEMBER_BUDGET_S', '5.0'))

# RACE (AHPPA_RACE=1, off by default until flight-tested)
#   Choosing a member per query from features known before planning never beat
#   the best single member on the 44-layout benchmark (tradeoff_headroom.py):
#   which planner is fastest depends on the route, and the route is unknown
#   until someone plans it. So don't predict - run both. Lazy Theta* and stock
#   A* are forked into two child processes (they inherit the map, nothing is
#   copied; the GIL rules out threads). If Lazy Theta* finishes first its path
#   is taken and stock A* is killed; if stock finishes first at t_s, Lazy
#   Theta* gets until (1 + RACE_WAIT) * t_s, else stock's path is used.
#   RACE_WAIT trades time for length: 0 = never slower than stock (simulated
#   -1.8% length, median 199 vs 298 ms); 2 = most of Lazy Theta*'s -4%.
#   Deadlock (ESCAPE) still goes to clearance A*, sequentially. Any fork or
#   child failure falls back to the sequential path; a child that runs past
#   RACE_HARD_S is killed and stock A* is run in-process.
RACE = os.environ.get('AHPPA_RACE', '0') not in ('0', '', 'false')
RACE_WAIT = float(os.environ.get('AHPPA_RACE_WAIT', '0.0'))
RACE_HARD_S = float(os.environ.get('AHPPA_RACE_HARD_S', '30.0'))
RACE_MODE = 'RACE'
# Benchmark only: wait for BOTH children and record both finish times, so any
# RACE_WAIT can be evaluated afterwards from one run. Never set in flight.
RACE_OBSERVE = os.environ.get('AHPPA_RACE_OBSERVE', '0') not in ('0', '', 'false')
# AHPPA v2 (AHPPA_V2=1, off by default until flight-tested)
#   The 44-layout benchmark (analyse_v2.py) showed the clearance dispatcher
#   never beat a single planner, and that line-of-sight smoothing of the A*
#   path recovers ~90% of Lazy Theta*'s length saving for ~2% more time, while
#   Lazy Theta* restricted to a 1 m corridor around that smoothed path returns
#   Lazy Theta*'s own path on ~99% of queries. So v2 is:
#     normal     stock A* -> shortcut()          (hover ~ stock A* time)
#                + corridor Lazy Theta* refine() if AHPPA_V2_REFINE=sync
#     deadlock   clearance A* -> shortcut()      (ESCAPE, unchanged trigger)
#   with stock A* as the fallback for any failure.
V2 = os.environ.get('AHPPA_V2', '0') not in ('0', '', 'false')
V2_REFINE = os.environ.get('AHPPA_V2_REFINE', 'off')       # off | sync
V2_MODE = 'V2'
# AHPPA v3 (AHPPA_V3=1, implies V2; off by default until flight-tested)
#   Real deadlocks come from obstacles the MAP DOES NOT HOLD (flight test
#   2026-11-17, run 3: pinned against railing posts the OctoMap had lost;
#   ESCAPE replanned the same route). Every planner replans through such an
#   obstacle forever, because to the map it is free space. v3 adds STUCK
#   MEMORY: when the drone is stuck - the watchdog trips, or the navigator
#   reports "commanded forward but not moving" (report_stuck) - a virtual
#   barrier BAR_W wide is written BAR_D ahead of the drone, across the
#   direction it was trying to go, into every planner built afterwards, and
#   the next plan is made in ESCAPE. If the memory blocks every route (a post
#   in the middle of the only doorway), the plan is retried with each barrier
#   cut to the single contact point, then without memory.
#   stuck_sim.py (7 unseen-obstacle maps x 30 missions): 180/180 missions vs
#   60/180 for every other planner, contact time -94%; no false triggers on
#   the 44 ordinary layouts.
V3 = os.environ.get('AHPPA_V3', '0') not in ('0', '', 'false')
V2 = V2 or V3
# 4 m: a 'wall hypothesis' - the obstacles maps miss indoors (glass walls,
# railings, netting) are long and straight. stuck_sim.py sensitivity (6 maps
# x 30): stuck events per mission 1.2 m 3.41, 2 m 2.88, 4 m 2.75, 8 m 3.18
# (8 m seals real passages: 76 relaxations). In the PX4 glass flights every
# crash came from a 2nd contact just past the end of a 1.2 m barrier.
BAR_W = float(os.environ.get('AHPPA_V3_BAR_W', '4.0'))
BAR_D = 0.30
# Extra inflation around remembered barriers: where exactly the unseen
# surface is, is uncertain, and in the glass flights the rotors touched with
# the drone centre 0.30-0.39 m from the pane - inside the 0.40 m margin's
# tracking-error budget. Applies to memory only, not to sensed obstacles.
MEMORY_EXTRA_M = float(os.environ.get('AHPPA_V3_MEMORY_EXTRA_M', '0.3'))
# GAP-AWARE BAR ENDS (AHPPA_V3_GAP_AWARE=1, default OFF: stuck_sim v31 x210, bumps/mission 1.55 -> 1.85 and 1 zigzag failure; the two_panes failures had already relaxed to hull). Stage-1 PX4 flights
# 2026-12-05 (two_panes, caged): a contact 0.3 m from the true end of a pane
# drew a bar 2 m PAST that end, which with the wall beyond left a one-cell
# corridor; the planner squeezed the drone along the room wall and it stuck
# there. The wall hypothesis is only a guess beyond the outermost contact, so
# each bar end now stops OPEN_MIN short (in free C-space) of the next mapped
# obstacle along the surface line: the unknown stretch is left open to probe
# rather than sealed. Never shorter than HULL_EXT (known glass). In open
# space nothing changes (full BAR_W / 2).
GAP_AWARE = os.environ.get('AHPPA_V3_GAP_AWARE', '0') not in ('0', '', 'false')
OPEN_MIN = float(os.environ.get('AHPPA_V3_OPEN_MIN', '0.5'))
EXTEND = os.environ.get('AHPPA_V3_EXTEND', '0') == '1'                    # AHPPA-S29c
EXT_MAX = float(os.environ.get('AHPPA_V3_EXT_MAX', '4.0'))
# AHPPA-S7B v3.3: start relief under drift (see _relieve)
RELIEF = os.environ.get('AHPPA_V3_RELIEF', '0') not in ('0', '', 'false')
RELIEF_EPS = 0.05                   # the drone may not get closer than (current distance - this)
RELIEF_MIN = 0.10                   # never relieve onto the barrier line itself
RELIEF_PAD = 0.5                    # relief region: full inflation + this, around the drone
# v3.1 SURFACE FUSION (AHPPA_V3_FUSE=1, default on): PX4 glass flights
# 2026-11-19 (20-flight batch): a barrier is drawn across the HEADING, so a
# drone that hits a flat pane at an angle gets a barrier tilted against the
# pane; the next route slipped past its tip and hit the same pane again
# (three contacts on one pane in 4 of 10 v3 flights; each contact crashed the
# drone with p ~ 0.5). Contacts are points ON the unseen surface: barriers
# whose centres lie within FUSE_D of each other on one line (residual <=
# FUSE_TOL) and whose headings run INTO that line (|heading . line| <=
# FUSE_COS) and agree with each other (FUSE_AGREE) are merged into one segment along the fitted line, spanning the
# contacts plus BAR_W / 2 at each end (the wall hypothesis, now pointed the
# right way).
#   And when memory seals every route the ladder is bar -> HULL (the measured
#   span of the contacts + HULL_EXT, which is known glass) -> dot -> none,
#   instead of dropping straight to single points: in 2 of 10 flights the
#   'dot' fallback sent the drone back into the pane it had already hit.
FUSE = os.environ.get('AHPPA_V3_FUSE', '1') not in ('0', '', 'false')
FUSE_D = float(os.environ.get('AHPPA_V3_FUSE_D', '5.0'))   # AHPPA-S9: configurable (theory, Remark 2)
REPOSITION = os.environ.get('AHPPA_V3_REPOSITION', '0') not in ('0', '', 'false')  # AHPPA-S9
FUSE_TOL = 0.4
FUSE_COS = 0.8
FUSE_AGREE = 0.5                    # headings within 60 deg: same face, not an L corner
HULL_EXT = 0.5
MEMORY_MAX = 30                     # oldest barriers are dropped first
# AHPPA-S3 BUMPER BASELINE (AHPPA_BUMPER=1): what a standard costmap bumper layer does
# (e.g. Nav2 range/bumper sensor sources): mark a small obstacle at the contact point and
# clear it after a timeout. No wall hypothesis, no surface fusion, no permanent memory.
BUMPER = os.environ.get('AHPPA_BUMPER', '0') not in ('0', '', 'false')
BUMPER_TTL = float(os.environ.get('AHPPA_BUMPER_TTL', '15'))
if BUMPER:
    BAR_W, FUSE = 0.6, False
PRUNE = os.environ.get('AHPPA_V3_PRUNE', '0') == '1'       # AHPPA-S22
PRUNE_MAX = int(os.environ.get('AHPPA_V3_PRUNE_MAX', '1'))
MEMORY = []                         # dicts: cx, cy, hx, hy (unit heading), t
PASS = os.environ.get('AHPPA_V3_PASS', '1') == '1'                    # AHPPA-S29l
FREE_PTS = []                       # (x, y): points the drone flew through (trim bar ends)
PASS_LOG = []                       # (t, kind, x, y)
SONAR_THIN = os.environ.get('AHPPA_SONAR_THIN', '0') == '1'           # AHPPA-S20
SONAR_THIN_M = float(os.environ.get('AHPPA_SONAR_THIN_M', '0.45'))
# AHPPA-S28: people-aware layer. The navigator fills these from its tracker (ahppa/people.py).
VZONES = [tuple(float(v) for v in z.split(',')) for z in os.environ.get('AHPPA_VERTICAL_ZONES', '').split('/') if z.strip()]   # AHPPA-S28d
SLAB_IDX = tuple(int(v) for v in os.environ.get('AHPPA_SLAB_LAYERS', '').split(',') if v.strip())   # AHPPA-S28f
STOREY_LOCK = tuple(int(v) for v in os.environ.get('AHPPA_STOREY_LOCK', '').split(',') if v.strip())   # AHPPA-S28b
PEOPLE = []                          # active tracks: dict(name, kind, x, y, z0, r, h, vx, vy, t)
LANES = []                           # AHPPA-S30b: dict(x0, y0, x1, y1, r, z0, h, until, name)
PEOPLE_HIST = []                     # (t, x, y, z0, h) recent track points (phantom-voxel clearing)
PEOPLE_EXTRA_M = float(os.environ.get('AHPPA_PEOPLE_EXTRA_M', '0.35'))
PEOPLE_CLEAR_Z = float(os.environ.get('AHPPA_PEOPLE_CLEAR_Z', '0.5'))
PEOPLE_CLEAR_R = float(os.environ.get('AHPPA_PEOPLE_CLEAR_R', '0.45'))
PEOPLE_PRED = tuple(float(v) for v in os.environ.get('AHPPA_PEOPLE_PRED', '0,0.5,1.0,1.5,2.0').split(','))
SONAR_PTS = None                    # AHPPA-S8: (N, 2) occupied cells of the ultrasonic layer, set by the navigator
_escape_request = False
CLOCK = time.monotonic
CLOCK_IS_SIM = False
STATS = {OPEN: 0, MEDIUM: 0, DENSE: 0, ESCAPE: 0, RACE_MODE: 0, V2_MODE: 0}

_last_obs_t = None
_seen_trips = 0
_log_path = None


def set_clock(fn):
    """Install the node's sim-time source: set_clock(lambda: node.get_clock()
    .now().nanoseconds / 1e9)."""
    global CLOCK, CLOCK_IS_SIM
    CLOCK = fn
    CLOCK_IS_SIM = True


def enabled():
    return os.environ.get('AHPPA_PORTFOLIO', '0') not in ('0', '', 'false')


SLAB = os.environ.get('AHPPA_V3_SLAB', '1' if os.environ.get('AHPPA_VOXEL', '0') == '1' else '0') == '1'   # S24; S30c
SLAB_H = float(os.environ.get('AHPPA_V3_SLAB_H', '0.45' if os.environ.get('AHPPA_VOXEL', '0') == '1' else '0.35'))
SLAB_FULL = os.environ.get('AHPPA_V3_SLAB_FULL', '1') == '1'                 # AHPPA-S30c
SLAB_FULL_D = 1.5


def _slab_full_mark():
    """AHPPA-S30c: two contacts within SLAB_FULL_D at heights more than SLAB_H apart -> both full height."""
    if not SLAB_FULL:
        return
    for i, m in enumerate(MEMORY):
        if m.get('full') or m.get('cz') is None:
            continue
        for n in MEMORY[:i] + MEMORY[i + 1:]:
            if n.get('cz') is None:
                continue
            if math.hypot(m['cx'] - n['cx'], m['cy'] - n['cy']) <= SLAB_FULL_D and abs(m['cz'] - n['cz']) > SLAB_H:
                if not (m.get('full') and n.get('full')):
                    print(f"  🧱 [S30c] contacts at {min(m['cz'], n['cz']):.1f} m and {max(m['cz'], n['cz']):.1f} m on one "
                          f"surface: treating it as full height", flush=True)
                m['full'] = n['full'] = True
                break
LAST_Z = None


def observe(x, y, z, goal_active):
    """Feed one pose to the deadlock watchdog. Call every control tick; it
    down-samples to WATCHDOG_PERIOD_S itself. Returns True while deadlocked."""
    global _last_obs_t, LAST_Z
    LAST_Z = float(z)                                                        # AHPPA-S24
    t = CLOCK()
    if not goal_active:
        WATCHDOG.update(x, y, z, t, goal_active=False)
        _last_obs_t = None
        return False
    # 1 ms slack: four 50 ms ticks sum to 0.19999... in floating point, which
    # would otherwise stretch every sample to five ticks and the window to 7.5 s
    if _last_obs_t is not None and t - _last_obs_t < WATCHDOG_PERIOD_S - 1e-3:
        return WATCHDOG.tripped
    _last_obs_t = t
    return WATCHDOG.update(x, y, z, t, goal_active=True)


def deadlock_edge():
    """True exactly once per new watchdog trip, so the caller replans once
    per deadlock rather than every tick while it lasts."""
    global _seen_trips
    if WATCHDOG.trips > _seen_trips:
        _seen_trips = WATCHDOG.trips
        return True
    return False


# AHPPA-S15 detect-then-verify baseline (stage15_code/patch_dv.py)
VERIFIED = []          # (x0, y0, x1, y1): panes a detector proposed and a touch confirmed
DV_TARGET = None       # dict(k, seg): the pane being verified now
DV_ON_CONFIRM = None   # navigator callback


def _seg_dist(x, y, sg):
    x0, y0, x1, y1 = sg
    dx, dy = x1 - x0, y1 - y0
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((x - x0) * dx + (y - y0) * dy) / L2))
    return math.hypot(x - x0 - t * dx, y - y0 - t * dy)


DOUBT = os.environ.get('AHPPA_DOUBT', '1') == '1'                                # AHPPA-S30a
DOUBT_TTL = float(os.environ.get('AHPPA_DOUBT_TTL', '20'))
DOUBT_CONFIRM_D = 1.0


def _doubt_expire():
    """AHPPA-S30a: drop doubtful barriers older than DOUBT_TTL that no later contact confirmed."""
    if not DOUBT:
        return
    t = CLOCK()
    old = [m for m in MEMORY if m.get('doubt') and t - m['t'] >= DOUBT_TTL]
    if old:
        MEMORY[:] = [m for m in MEMORY if not (m.get('doubt') and t - m['t'] >= DOUBT_TTL)]
        print(f"  🌫️ [S30a] {len(old)} doubtful contact(s) expired unconfirmed after {DOUBT_TTL:.0f} s "
              f"({len(MEMORY)} barriers left)", flush=True)


def report_stuck(x, y, hx, hy, source='fast', doubt=False):
    """v3: the drone is stuck at (x, y) while trying to move along (hx, hy).
    Remember a barrier there and make the next plan an ESCAPE plan. No-op
    unless AHPPA_V3=1. Returns True if a barrier was stored."""
    global _escape_request, DV_TARGET
    if not V3:
        return False
    n = (hx * hx + hy * hy) ** 0.5
    if n < 1e-6:
        return False
    _cx, _cy = x + hx / n * BAR_D, y + hy / n * BAR_D                              # AHPPA-S30a
    _conf = [m for m in MEMORY if math.hypot(m['cx'] - _cx, m['cy'] - _cy) <= DOUBT_CONFIRM_D]
    if DOUBT and _conf:
        if any(m.get('doubt') for m in _conf):
            print(f"  ✔️ [S30a] a second contact confirms {sum(1 for m in _conf if m.get('doubt'))} doubtful "
                  f"barrier(s) nearby", flush=True)
        for m in _conf:
            m['doubt'] = False
        doubt = False
    MEMORY.append(dict(cx=_cx, cy=_cy,
                       hx=hx / n, hy=hy / n, t=CLOCK(), src=source, cz=LAST_Z,   # AHPPA-S24: cz
                       doubt=bool(DOUBT and doubt)))
    del MEMORY[:-MEMORY_MAX]
    _escape_request = True
    print(f"  🧱 [portfolio] stuck ({source}) at ({x:.2f}, {y:.2f}) heading "
          f"({hx / n:+.2f}, {hy / n:+.2f}) -> barrier #{len(MEMORY)}, next plan in ESCAPE"
          + (" [S30a: DOUBTFUL, expires unless confirmed]" if MEMORY[-1].get('doubt') else ""))
    if DV_TARGET is not None and _seg_dist(x, y, DV_TARGET['seg']) < 1.2:     # AHPPA-S15
        VERIFIED.append(DV_TARGET['seg'])
        print(f"  ✅ [DV] the touch confirms pane {DV_TARGET['k']}: mapped as a full wall "
              f"({len(VERIFIED)} verified)")
        DV_TARGET = None
        if DV_ON_CONFIRM is not None:
            DV_ON_CONFIRM()
    return True


def _clusters(mem):
    """Greedy grouping of barriers into straight surfaces (see FUSE)."""
    cl = []
    for i, m in enumerate(mem):
        for c in cl:
            pts = np.array([[mem[j]['cx'], mem[j]['cy']] for j in c] + [[m['cx'], m['cy']]])
            if min(np.hypot(*(pts[:-1] - pts[-1]).T)) > FUSE_D:
                continue
            ctr = pts.mean(0)
            d = np.linalg.svd(pts - ctr)[2][0]
            res = np.abs((pts - ctr) @ np.array([-d[1], d[0]]))
            heads = [(mem[j]['hx'], mem[j]['hy']) for j in c] + [(m['hx'], m['hy'])]
            agree = all(hx * m['hx'] + hy * m['hy'] >= FUSE_AGREE for hx, hy in heads[:-1])
            if agree and res.max() <= FUSE_TOL and all(abs(hx * d[0] + hy * d[1]) <= FUSE_COS for hx, hy in heads):
                c.append(i)
                break
        else:
            cl.append([i])
    return cl


def _bumper_expire():
    if BUMPER:
        t = CLOCK()
        MEMORY[:] = [m for m in MEMORY if t - m['t'] < BUMPER_TTL]


SNAP = float(os.environ.get('AHPPA_V3_SNAP', '0'))                       # AHPPA-S23
SNAP_FRAME = None                                                         # radians, set by the navigator


def set_frame_from_grid(occ):
    """Dominant wall direction (mod 90 deg) of a 0/1 occupancy array; None if too little structure."""
    global SNAP_FRAME
    a = np.asarray(occ, dtype=float)
    if a.ndim != 2 or a.sum() < 50:
        return None
    for _ in range(3):                            # box blur: oblique walls are staircases on the grid
        a = (a + np.roll(a, 1, 0) + np.roll(a, -1, 0) + np.roll(a, 1, 1) + np.roll(a, -1, 1)) / 5.0
    gy, gx = np.gradient(a)
    m = np.hypot(gx, gy)
    k = m > 0.02
    if k.sum() < 50:
        return None
    th = np.arctan2(gy[k], gx[k])
    z = (m[k] * np.exp(4j * th)).sum()            # circular mean with period 90 deg
    if abs(z) < 0.1 * m[k].sum():
        return None                                # no dominant direction
    SNAP_FRAME = float(np.mod(np.angle(z) / 4, np.pi / 2)) % (np.pi / 2 - 1e-9)
    return SNAP_FRAME


def _snap_dir(hx, hy):
    """Wall normal (hx, hy) rotated onto the map frame if within SNAP deg, else unchanged."""
    if SNAP <= 0 or SNAP_FRAME is None:
        return hx, hy
    a = math.atan2(hy, hx)
    k = round((a - SNAP_FRAME) / (math.pi / 2))
    t = SNAP_FRAME + k * math.pi / 2
    if abs(math.degrees(math.atan2(math.sin(a - t), math.cos(a - t)))) > SNAP:
        return hx, hy
    return math.cos(t), math.sin(t)


def memory_segments(mem=None, kind='bar', fuse=None, free_len=None, clearance=0.0):
    """Remembered barriers as segments (x0, y0, x1, y1). kind: 'bar' (wall
    hypothesis), 'hull' (measured span only), 'dot' (contact points).
    free_len(x, y, ux, uy, max_d) -> free distance along (ux, uy) in the
    sensed C-space map; with it (and GAP_AWARE) each 'bar' end is clipped to
    leave `clearance` of opening before the next mapped obstacle."""
    if mem is None:
        _bumper_expire()  # AHPPA-S3
        _doubt_expire()   # AHPPA-S30a
    mem = MEMORY if mem is None else mem
    fuse = FUSE if fuse is None else fuse
    if kind == 'dot':
        return [(m['cx'], m['cy'], m['cx'], m['cy']) for m in mem]
    isbar = kind in ('bar', 'barx')                                     # AHPPA-S29c2
    half = BAR_W / 2 if isbar else HULL_EXT
    clip = isbar and GAP_AWARE and free_len is not None

    def ext(px, py, ux, uy):
        if kind == 'barx' and free_len is not None:                    # AHPPA-S29c/c2
            d = free_len(px, py, ux, uy, EXT_MAX)
            if d < EXT_MAX - 1e-6:
                return max(HULL_EXT, d + 0.1)          # join the frame (+0.1: overlap its cells)
            if not clip:
                return half
        if not clip:
            return half
        d = free_len(px, py, ux, uy, half + clearance)
        return min(half, max(HULL_EXT, d - clearance))

    segs = []
    for c in (_clusters(mem) if fuse else [[i] for i in range(len(mem))]):
        if len(c) == 1:
            m = mem[c[0]]
            _hx, _hy = _snap_dir(m['hx'], m['hy']) if isbar else (m['hx'], m['hy'])   # AHPPA-S23
            ctr, d, lo, hi = np.array([m['cx'], m['cy']]), np.array([-_hy, _hx]), 0.0, 0.0
        else:
            pts = np.array([[mem[j]['cx'], mem[j]['cy']] for j in c])
            ctr = pts.mean(0)
            d = np.linalg.svd(pts - ctr)[2][0]
            t = (pts - ctr) @ d
            lo, hi = t.min(), t.max()
        e0, e1 = ctr + d * lo, ctr + d * hi
        ea, eb = ext(e0[0], e0[1], -d[0], -d[1]), ext(e1[0], e1[1], d[0], d[1])
        if isbar and FREE_PTS:                                              # AHPPA-S29l: trim at free points
            nrm = np.array([-d[1], d[0]])
            for fx, fy in FREE_PTS:
                q = np.array([fx, fy]) - ctr
                if abs(q @ nrm) > 0.3:
                    continue
                tq = q @ d
                if tq < lo:
                    ea = min(ea, max(0.0, lo - tq - 0.5))
                elif tq > hi:
                    eb = min(eb, max(0.0, tq - hi - 0.5))
        a = e0 - d * ea
        b = e1 + d * eb
        segs.append((a[0], a[1], b[0], b[1]))
    return segs


def _seg_cross(p0, p1, q0, q1):
    """Intersection point of segments p0p1 and q0q1, or None."""
    r = (p1[0] - p0[0], p1[1] - p0[1]); sv = (q1[0] - q0[0], q1[1] - q0[1])
    den = r[0] * sv[1] - r[1] * sv[0]
    if abs(den) < 1e-12:
        return None
    w = (q0[0] - p0[0], q0[1] - p0[1])
    t = (w[0] * sv[1] - w[1] * sv[0]) / den
    u = (w[0] * r[1] - w[1] * r[0]) / den
    if 0.0 <= t <= 1.0 and 0.0 <= u <= 1.0:
        return (p0[0] + t * r[0], p0[1] + t * r[1])
    return None


def report_pass(x0, y0, x1, y1):
    """AHPPA-S29l: the drone moved from (x0, y0) to (x1, y1) with no impact. Returns what changed or None."""
    if not PASS or not V3 or BUMPER or not MEMORY:
        return None
    cl = _clusters(MEMORY) if FUSE else [[i] for i in range(len(MEMORY))]
    for c in cl:
        sg = memory_segments([MEMORY[j] for j in c], 'bar')
        if not sg:
            continue
        a0, b0, a1, b1 = sg[0]
        p = _seg_cross((x0, y0), (x1, y1), (a0, b0), (a1, b1))
        if p is None:
            continue
        pts = np.array([[MEMORY[j]['cx'], MEMORY[j]['cy']] for j in c])
        ctr = pts.mean(0)
        if len(c) > 1:
            d = np.linalg.svd(pts - ctr)[2][0]
        else:
            d = np.array([-MEMORY[c[0]]['hy'], MEMORY[c[0]]['hx']])
        t = (pts - ctr) @ d
        tp = (np.array(p) - ctr) @ d
        if t.min() - 0.3 <= tp <= t.max() + 0.3:
            gone = set(c)
            MEMORY[:] = [m for j, m in enumerate(MEMORY) if j not in gone]
            PASS_LOG.append((CLOCK(), 'forget', p[0], p[1]))
            print(f"  🕊️  [S29l] flew through a remembered wall at ({p[0]:.2f}, {p[1]:.2f}) between its contacts "
                  f"with no impact: the pane is gone, forgetting {len(gone)} contact(s)")
            return 'forget'
        FREE_PTS.append((float(p[0]), float(p[1])))
        PASS_LOG.append((CLOCK(), 'trim', p[0], p[1]))
        print(f"  ✂️  [S29l] flew through the guessed end of a remembered wall at ({p[0]:.2f}, {p[1]:.2f}): trimming it there")
        return 'trim'
    return None


def ladder():
    """Memory levels tried in turn when memory seals every route."""
    if not MEMORY:
        return ('none',)
    if REPOSITION:                      # AHPPA-S9: Theorem 3 plans at hull level
        return ('hull', 'dot', 'none') if FUSE else ('dot', 'none')
    x = ('barx',) if EXTEND else ()                                     # AHPPA-S29c2
    return x + (('bar', 'hull', 'dot', 'none') if FUSE else ('bar', 'dot', 'none'))


def clear_memory():
    global _escape_request
    MEMORY.clear()
    _escape_request = False


def _log(row):
    """Append one plan record to the persistent CSV. Never raises."""
    global _log_path
    try:
        if _log_path is None:
            d = os.environ.get('AHPPA_LOG_DIR',
                               os.path.join(REPO_ROOT, 'logs', 'ahppa'))
            os.makedirs(d, exist_ok=True)
            stamp = datetime.datetime.now().strftime('%Y-%m-%d_%H-%M-%S')
            _log_path = os.path.join(d, f'portfolio_{stamp}.csv')
            with open(_log_path, 'w', newline='') as f:
                csv.writer(f).writerow(list(row))
            print(f"  [portfolio] logging plans -> {_log_path}")
        with open(_log_path, 'a', newline='') as f:
            csv.writer(f).writerow(list(row.values()))
    except Exception as e:                          # logging must never
        print(f"  [portfolio] log write failed: {e}")  # take down a plan


class PortfolioPlanner(MultiLayerPlanner):
    def __init__(self, occupancy_grid_msg, octomap_3d, safety_margin=0.25,
                 unknown_penalty=3.0):
        super().__init__(occupancy_grid_msg, octomap_3d,
                         safety_margin=safety_margin,
                         unknown_penalty=unknown_penalty)
        kw = dict(resolution=self.resolution, origin_x=self.origin_x,
                  origin_y=self.origin_y)
        self._grids = np.asarray(self.layer_grids, dtype=bool)
        self._lt = LazyThetaStar(list(Z_LAYERS), **kw)
        self._ca = ClearanceAStar(list(Z_LAYERS), d_safe=0.6, weight=3.0, **kw)
        self._lt.time_budget_s = self._ca.time_budget_s = MEMBER_BUDGET_S or None
        self.last_mode = None
        self.last_gave_up = None
        self.last_race = None
        self.last_memory = None
        self.safety_margin_m = float(safety_margin)

    # -- AHPPA-S28: people-aware layer ----------------------------------------
    def _build_layer_grid(self, base_grid, z_alt):
        """Remove the voxels a tracked person or robot left along its recent path (they are
        not walls); its current position is blocked again by _apply_people."""
        g = super()._build_layer_grid(base_grid, z_alt)
        if not PEOPLE_HIST:
            return g
        pts = [(x, y) for (_, x, y, z0, h) in (q[:5] for q in PEOPLE_HIST) if z0 - 0.3 <= z_alt <= z0 + h + 0.3]   # AHPPA-S29e2
        if not pts:
            return g
        g = np.array(g, copy=True)
        res, R = self.resolution, PEOPLE_CLEAR_R
        k = int(math.ceil(R / res))
        H, W = g.shape
        for x, y in pts:
            rc = int(math.floor((y - self.origin_y) / res)); cc = int(math.floor((x - self.origin_x) / res))
            r0, r1, c0, c1 = max(0, rc - k), min(H, rc + k + 1), max(0, cc - k), min(W, cc + k + 1)
            if r0 >= r1 or c0 >= c1:
                continue
            yy = self.origin_y + (np.arange(r0, r1) + 0.5) * res
            xx = self.origin_x + (np.arange(c0, c1) + 0.5) * res
            disk = (xx[None, :] - x) ** 2 + (yy[:, None] - y) ** 2 <= R * R
            sub = g[r0:r1, c0:c1]
            sub[disk] = 0
        return g

    def _apply_lanes(self, sx, sy, gx, gy):
        """AHPPA-S30b: block each remembered walking lane (a capsule) on the layers the walker occupies."""
        tnow = CLOCK()
        LANES[:] = [q for q in LANES if q['until'] > tnow]
        if not LANES:
            return
        L = len(self.layer_grids)
        res, H, W = self.resolution, self.height, self.width
        xs = self.origin_x + (np.arange(W) + 0.5) * res
        ys = self.origin_y + (np.arange(H) + 0.5) * res
        blk = np.zeros((L, H, W), dtype=bool)
        for q in LANES:
            lay = [i for i, zl in enumerate(list(Z_LAYERS)[:L]) if q['z0'] - 0.5 <= zl <= q['z0'] + q['h'] + PEOPLE_CLEAR_Z]
            if not lay:
                continue
            R = q['r'] + self.safety_margin_m
            dx, dy = q['x1'] - q['x0'], q['y1'] - q['y0']
            L2 = max(dx * dx + dy * dy, 1e-9)
            px, py = xs[None, :] - q['x0'], ys[:, None] - q['y0']
            t = np.clip((px * dx + py * dy) / L2, 0.0, 1.0)
            d2 = (px - t * dx) ** 2 + (py - t * dy) ** 2
            cap = d2 <= R * R
            for ex, ey in ((sx, sy), (gx, gy)):               # never over the start or goal
                cap &= (xs[None, :] - ex) ** 2 + (ys[:, None] - ey) ** 2 > 0.5 ** 2
            for i in lay:
                blk[i] |= cap
        if blk.any():
            self.layer_grids = [np.where(blk[i], 1, g).astype(np.asarray(g).dtype) for i, g in enumerate(self.layer_grids)]
            self._grids = np.asarray(self._grids, dtype=bool) | blk
            print(f"    [S30b] {len(LANES)} walking lane(s) blocked - looking for another route", flush=True)

    def _apply_people(self, sx, sy, gx, gy, pred=None, extra=None):
        """Block a disk round each tracked person or robot at its predicted positions, on the
        layers from its feet to PEOPLE_CLEAR_Z above its head. Never over the start or goal."""
        if not PEOPLE:
            return
        L = len(self.layer_grids)
        res, H, W = self.resolution, self.height, self.width
        blk = np.zeros((L, H, W), dtype=bool)
        n = 0
        for p in PEOPLE:
            lay = [i for i, zl in enumerate(list(Z_LAYERS)[:L])
                   if p['z0'] - 0.5 <= zl <= p['z0'] + p['h'] + PEOPLE_CLEAR_Z]
            if not lay:
                continue
            R0 = p['r'] + self.safety_margin_m + (PEOPLE_EXTRA_M if extra is None else extra)
            for dt in (PEOPLE_PRED if pred is None else pred):
                px, py = p['x'] + p['vx'] * dt, p['y'] + p['vy'] * dt
                R = R0
                for ex, ey in ((sx, sy), (gx, gy)):
                    d = math.hypot(ex - px, ey - py)
                    if d < R + 0.2:
                        R = max(0.0, d - 0.2)
                if R <= res:
                    continue
                k = int(math.ceil(R / res))
                rc = int(math.floor((py - self.origin_y) / res)); cc = int(math.floor((px - self.origin_x) / res))
                r0, r1, c0, c1 = max(0, rc - k), min(H, rc + k + 1), max(0, cc - k), min(W, cc + k + 1)
                if r0 >= r1 or c0 >= c1:
                    continue
                yy = self.origin_y + (np.arange(r0, r1) + 0.5) * res
                xx = self.origin_x + (np.arange(c0, c1) + 0.5) * res
                disk = (xx[None, :] - px) ** 2 + (yy[:, None] - py) ** 2 <= R * R
                for i in lay:
                    blk[i, r0:r1, c0:c1] |= disk
                n += 1
        if n:
            self.layer_grids = [np.where(blk[i], 1, g).astype(np.asarray(g).dtype) for i, g in enumerate(self.layer_grids)]
            self._grids = np.asarray(self._grids, dtype=bool) | blk
            STATS['people'] = STATS.get('people', 0) + 1
            print(f"    [people] keep-out round {len(PEOPLE)} tracked object(s), {n} predicted disks")

    # -- race ------------------------------------------------------------------
    @staticmethod
    def _spawn(fn):
        """Fork a child that runs fn() and pickles its result down a pipe.
        Returns (pid, read_fd). The child never returns into the caller."""
        r, w = os.pipe()
        pid = os.fork()
        if pid == 0:                                  # child
            code = 1
            try:
                os.close(r)
                gc.disable()                          # short-lived: never collect
                try:
                    signal.signal(signal.SIGALRM, signal.SIG_DFL)
                except Exception:
                    pass
                nul = os.open(os.devnull, os.O_WRONLY)
                os.dup2(nul, 1)                       # planners print; not here
                out = fn()
                data = pickle.dumps(out, protocol=pickle.HIGHEST_PROTOCOL)
                view = memoryview(data)
                while view:
                    view = view[os.write(w, view):]
                code = 0
            except BaseException:
                pass
            finally:
                os._exit(code)                        # no atexit, no ROS teardown
        os.close(w)
        return pid, r

    @staticmethod
    def _collect(fd):
        chunks = []
        while True:
            b = os.read(fd, 1 << 20)
            if not b:
                break
            chunks.append(b)
        try:
            return pickle.loads(b''.join(chunks)), True
        except Exception:
            return None, False                        # child crashed

    def _race(self, sx, sy, gx, gy, start_layer, goal_layer, start, goal):
        """Returns (path, winner, info). winner in {'lt', 'stock', None}."""
        t0 = time.perf_counter()
        lt, base = self._lt, MultiLayerPlanner.plan
        jobs = {'lt': lambda: (lt.plan(self._grids, start, goal), lt.gave_up),
                'stock': lambda: (base(self, sx, sy, gx, gy, start_layer, goal_layer), None)}
        kids = {}                                     # fd -> (name, pid)
        res, t_done = {}, {}
        try:
            # A collection in the child would walk - and so write to, and so
            # copy - every object the parent owns (copy-on-write). freeze()
            # parks them all in a generation the child's GC never visits.
            gc.freeze()
            try:
                for name, fn in jobs.items():
                    pid, fd = self._spawn(fn)
                    kids[fd] = (name, pid)
            finally:
                gc.unfreeze()
            hard = t0 + RACE_HARD_S
            while kids:
                now = time.perf_counter()
                lt_ok = bool(res.get('lt', (None,))[0])
                if RACE_OBSERVE:
                    limit = hard                      # benchmark: time both
                elif lt_ok:
                    break                             # Lazy Theta* path in hand
                elif 'stock' in res and res['stock'][0]:
                    if 'lt' in res:
                        break                         # lt failed, stock is it
                    limit = t0 + (1.0 + RACE_WAIT) * (t_done['stock'] - t0)
                else:
                    limit = hard                      # nothing usable yet
                if now >= limit:
                    break
                ready, _, _ = select.select(list(kids), [], [], limit - now)
                for fd in ready:
                    name, pid = kids.pop(fd)
                    out, ok = self._collect(fd)
                    os.close(fd)
                    os.waitpid(pid, 0)
                    t_done[name] = time.perf_counter()
                    res[name] = out if ok else (None, 'crashed')
        finally:
            for fd, (name, pid) in kids.items():      # losers / stragglers
                try:
                    os.kill(pid, signal.SIGKILL)
                    os.waitpid(pid, 0)
                except OSError:
                    pass
                os.close(fd)
        info = {f't_{k}': round(v - t0, 4) for k, v in t_done.items()}
        info['lt_gave_up'] = (res.get('lt') or (None, None))[1]
        p_lt = (res.get('lt') or (None,))[0]
        p_st = (res.get('stock') or (None,))[0]
        self.last_race = dict(info, p_lt=p_lt, p_stock=p_st)
        # One rule for both modes (live breaks early, so it agrees with this):
        # Lazy Theta* wins if it has a path and stock has none, or it finished
        # by (1 + RACE_WAIT) x stock's time.
        if p_lt and (not p_st or 't_lt' in info and 't_stock' not in info
                     or info.get('t_lt', 1e9) <= (1.0 + RACE_WAIT) * info.get('t_stock', 0.0)):
            return p_lt, 'lt', info
        if p_st:
            return p_st, 'stock', info
        return None, None, info

    def _mode_for(self, sx, sy, sl):
        vox = getattr(self.octomap_3d, 'voxel_centers', None)
        t = FEATURE.tightness(vox, (sx, sy, Z_LAYERS[sl]))
        # now= is a KEYWORD: the real signature is
        #   update(density, deadlock=False, now=None)
        # so passing the clock positionally made every query report a
        # deadlock (any non-zero float is truthy) and forced ESCAPE on
        # all 23 plans of the 2026-10-25 flight. deadlock= is now the
        # watchdog's real state, fed by observe().
        return DISPATCH.update(t, deadlock=WATCHDOG.tripped, now=CLOCK()), t

    def _plan_v2(self, sx, sy, gx, gy, sl, gl, deadlock):
        mode = ESCAPE if deadlock else V2_MODE
        self.last_mode = mode
        self.last_gave_up = None
        self.last_race = None
        STATS[mode] = STATS.get(mode, 0) + 1
        start = (sx, sy, Z_LAYERS[sl])
        goal = (gx, gy, Z_LAYERS[gl])
        t0 = time.perf_counter()
        p, used, err, note = None, mode, '', ''
        try:
            if deadlock:
                q = self._ca.plan(self._grids, start, goal)
                self.last_gave_up = self._ca.gave_up
                if q:
                    p, used = shortcut(self._lt, self._grids, q), 'ESCAPE:ca+ps'
            if not p:
                q = MultiLayerPlanner.plan(self, sx, sy, gx, gy, sl, gl)
                if q:
                    p, used = shortcut(self._lt, self._grids, q), 'A*+ps'
                    if V2_REFINE == 'sync':
                        t1 = time.perf_counter()
                        r = refine(self._lt, self._grids, p, radius=1.0, budget_s=MEMBER_BUDGET_S or 5.0)
                        note = f"refine {1000 * (time.perf_counter() - t1):.0f} ms"
                        if r is not p:
                            p, used = r, 'A*+ps+clt'
        except Exception as e:
            err = f"{type(e).__name__}: {e}"
            print(f"    [portfolio] v2 failed ({err}), falling back to grid A*")
            p = None
        if not p:
            used = f"{mode}->A*"
            p = MultiLayerPlanner.plan(self, sx, sy, gx, gy, sl, gl)
        ms = (time.perf_counter() - t0) * 1000.0
        if p:
            print(f"    [portfolio] {mode} {used}  {len(p)} waypoints  {ms:.0f} ms")
        _log(dict(t=round(CLOCK(), 3), sim_clock=int(CLOCK_IS_SIM), mode=mode,
                  planner=used, deadlock=int(deadlock),
                  clearance='', tightness='',
                  sx=round(sx, 2), sy=round(sy, 2), s_layer=sl,
                  gx=round(gx, 2), gy=round(gy, 2), g_layer=gl,
                  ms=round(ms, 2), n=len(p) if p else 0, ok=int(bool(p)),
                  error=err, note=note))
        return p

    # -- v3: stuck memory -------------------------------------------------------
    def _memory_cells(self, kind, mem=None):
        """Grid cells of the remembered barriers at memory level `kind`
        (see memory_segments). mem: a subset of MEMORY (AHPPA-S24)."""
        rs, cs = [], []
        step = self.resolution / 2
        for x0, y0, x1, y1 in memory_segments(MEMORY if mem is None else mem, kind, free_len=self._free_len,
                                              clearance=self.safety_margin_m + MEMORY_EXTRA_M + OPEN_MIN):
            n = max(1, int(math.ceil(math.hypot(x1 - x0, y1 - y0) / step)))
            ts = np.linspace(0.0, 1.0, n + 1)
            xs, ys = x0 + (x1 - x0) * ts, y0 + (y1 - y0) * ts
            rs.append(np.floor((ys - self.origin_y) / self.resolution).astype(np.int64))
            cs.append(np.floor((xs - self.origin_x) / self.resolution).astype(np.int64))
        if not rs:
            return np.zeros(0, np.int64), np.zeros(0, np.int64)
        r, c = np.concatenate(rs), np.concatenate(cs)
        ok = (r >= 0) & (r < self.height) & (c >= 0) & (c < self.width)
        return r[ok], c[ok]

    def _free_len(self, x, y, ux, uy, max_d):
        """Free distance from (x, y) along (ux, uy) in the SENSED map (the
        layer grids as built, inflated by the safety margin), checked on the
        flight layers (1.0-2.5 m); leaving the grid counts as blocked."""
        g = getattr(self, '_sensed_grids', None)
        if g is None:
            g = self._grids
        ls = [i for i, z in enumerate(Z_LAYERS) if 1.0 <= z <= 2.5] or [0]
        step = self.resolution / 2
        for k in range(1, int(max_d / step) + 1):
            px, py = x + ux * step * k, y + uy * step * k
            r = int(math.floor((py - self.origin_y) / self.resolution))
            c = int(math.floor((px - self.origin_x) / self.resolution))
            if not (0 <= r < self.height and 0 <= c < self.width) or g[ls, r, c].any():
                return step * (k - 1)
        return max_d

    def _verified_cells(self):
        """AHPPA-S15: grid cells of the detector-proposed, touch-verified panes."""
        rs, cs = [], []
        step = self.resolution / 2
        for x0, y0, x1, y1 in VERIFIED:
            n = max(1, int(math.ceil(math.hypot(x1 - x0, y1 - y0) / step)))
            ts = np.linspace(0.0, 1.0, n + 1)
            rs.append(np.floor((y0 + (y1 - y0) * ts - self.origin_y) / self.resolution).astype(np.int64))
            cs.append(np.floor((x0 + (x1 - x0) * ts - self.origin_x) / self.resolution).astype(np.int64))
        if not rs:
            return np.zeros(0, np.int64), np.zeros(0, np.int64)
        r, c = np.concatenate(rs), np.concatenate(cs)
        ok = (r >= 0) & (r < self.height) & (c >= 0) & (c < self.width)
        return r[ok], c[ok]

    def _with_memory(self, kind, sonar=False):
        """Install grids = sensed map + inflated memory (every layer: an
        unseen obstacle that stopped the drone is assumed floor to ceiling)
        + (AHPPA-S8) the ultrasonic layer, inflated by the safety margin like the sensed map.
        Returns the previous (layer_grids, _grids) to restore."""
        saved = (self.layer_grids, self._grids)
        self._sensed_grids = saved[1]
        if SLAB and kind != 'none' and MEMORY and any(m.get('cz') is not None for m in MEMORY):   # AHPPA-S24
            return self._with_memory_slab(kind, sonar, saved)
        r, c = self._memory_cells(kind) if kind != 'none' else (np.zeros(0, np.int64), np.zeros(0, np.int64))
        mask = None
        if len(r):
            mask = np.zeros((self.height, self.width), dtype=np.uint8)
            mask[r, c] = 1
            mask = self._inflate(mask, self.safety_margin_m + MEMORY_EXTRA_M).astype(bool)
            if RELIEF and getattr(self, '_relief_start', None) is not None:
                mask = self._relieve(mask, r, c, *self._relief_start)
        vr, vc = self._verified_cells()                                   # AHPPA-S15
        if len(vr):
            vm = np.zeros((self.height, self.width), dtype=np.uint8)
            vm[vr, vc] = 1
            vm = self._inflate(vm, self.safety_margin_m).astype(bool)
            mask = vm if mask is None else (mask | vm)
        if sonar and SONAR_PTS is not None and len(SONAR_PTS):
            sr = np.floor((SONAR_PTS[:, 1] - self.origin_y) / self.resolution).astype(np.int64)
            sc = np.floor((SONAR_PTS[:, 0] - self.origin_x) / self.resolution).astype(np.int64)
            ok = (sr >= 0) & (sr < self.height) & (sc >= 0) & (sc < self.width)
            if ok.any():
                sm = np.zeros((self.height, self.width), dtype=np.uint8)
                sm[sr[ok], sc[ok]] = 1
                sm = self._inflate(sm, SONAR_THIN_M if sonar == 'thin' else self.safety_margin_m).astype(bool)   # AHPPA-S20
                mask = sm if mask is None else (mask | sm)
        if mask is not None:
            self.layer_grids = [np.where(mask, 1, g).astype(np.asarray(g).dtype) for g in saved[0]]
            self._grids = saved[1] | mask[None, :, :]
        return saved

    def _with_memory_slab(self, kind, sonar, saved):                         # AHPPA-S24
        """As _with_memory, but each contact blocks only the layers near the altitude it happened at."""
        _slab_full_mark()                                                    # AHPPA-S30c
        L = len(saved[0])
        extra = None
        vr, vc = self._verified_cells()
        if len(vr):
            vm = np.zeros((self.height, self.width), dtype=np.uint8)
            vm[vr, vc] = 1
            extra = self._inflate(vm, self.safety_margin_m).astype(bool)
        if sonar and SONAR_PTS is not None and len(SONAR_PTS):
            sr = np.floor((SONAR_PTS[:, 1] - self.origin_y) / self.resolution).astype(np.int64)
            sc = np.floor((SONAR_PTS[:, 0] - self.origin_x) / self.resolution).astype(np.int64)
            ok = (sr >= 0) & (sr < self.height) & (sc >= 0) & (sc < self.width)
            if ok.any():
                sm = np.zeros((self.height, self.width), dtype=np.uint8)
                sm[sr[ok], sc[ok]] = 1
                sm = self._inflate(sm, SONAR_THIN_M if sonar == 'thin' else self.safety_margin_m).astype(bool)
                extra = sm if extra is None else (extra | sm)
        cache, masks = {}, []
        for li in range(L):
            zl = Z_LAYERS[li] if li < len(Z_LAYERS) else None
            sub = [m for m in MEMORY if m.get('cz') is None or zl is None or m.get('full')
                   or abs(m['cz'] - zl) <= SLAB_H]                          # AHPPA-S30c: full-height marks
            key = tuple(id(m) for m in sub)
            if key not in cache:
                mk = None
                if sub:
                    r, c = self._memory_cells(kind, sub)
                    if len(r):
                        mk = np.zeros((self.height, self.width), dtype=np.uint8)
                        mk[r, c] = 1
                        mk = self._inflate(mk, self.safety_margin_m + MEMORY_EXTRA_M).astype(bool)
                        if RELIEF and getattr(self, '_relief_start', None) is not None:
                            mk = self._relieve(mk, r, c, *self._relief_start)
                if extra is not None:
                    mk = extra if mk is None else (mk | extra)
                cache[key] = mk
            masks.append(cache[key])
        if all(m is None for m in masks):
            return saved
        z = np.zeros((self.height, self.width), dtype=bool)
        full = np.stack([z if m is None else m for m in masks])
        self.layer_grids = [np.where(full[i], 1, g).astype(np.asarray(g).dtype) for i, g in enumerate(saved[0])]
        self._grids = saved[1] | full
        return saved

    def _relieve(self, mask, r, c, sx, sy):
        """v3.3 (AHPPA-S7B): if the start is inside the memory inflation, shrink the inflation
        near the drone to its current distance from the barrier cells (minus RELIEF_EPS)."""
        res = self.resolution
        sr = int(math.floor((sy - self.origin_y) / res)); sc = int(math.floor((sx - self.origin_x) / res))
        if not (0 <= sr < self.height and 0 <= sc < self.width) or not mask[sr, sc]:
            return mask
        core = np.unique(np.stack([r, c], 1), axis=0)
        cx = self.origin_x + (core[:, 1] + 0.5) * res; cy = self.origin_y + (core[:, 0] + 0.5) * res
        d_s = float(np.min(np.hypot(cx - sx, cy - sy)))
        keep_r = d_s - RELIEF_EPS
        if keep_r < RELIEF_MIN:
            return mask                              # on the line: a real contact, no relief
        R = self.safety_margin_m + MEMORY_EXTRA_M + RELIEF_PAD
        k = int(math.ceil(R / res))
        r0, r1 = max(0, sr - k), min(self.height, sr + k + 1)
        c0, c1 = max(0, sc - k), min(self.width, sc + k + 1)
        rr, cc = np.mgrid[r0:r1, c0:c1]
        px = self.origin_x + (cc + 0.5) * res; py = self.origin_y + (rr + 0.5) * res
        local = np.hypot(px - sx, py - sy) <= R
        near = (core[:, 0] >= r0 - 2 * k) & (core[:, 0] < r1 + 2 * k) & (core[:, 1] >= c0 - 2 * k) & (core[:, 1] < c1 + 2 * k)
        ncx, ncy = cx[near], cy[near]
        dcore = np.min(np.hypot(px[..., None] - ncx, py[..., None] - ncy), axis=-1) if len(ncx) else np.full(px.shape, np.inf)
        out = mask.copy()
        sub = out[r0:r1, c0:c1]
        sub[local & (dcore >= keep_r)] = False
        STATS['relief'] = STATS.get('relief', 0) + 1
        print(f"    [portfolio] v3.3 relief: start {d_s:.2f} m from a barrier (inside its inflation); "
              f"inflation near the drone shrunk to {keep_r:.2f} m")
        return out

    def _plan_pruned(self, sx, sy, gx, gy, sl, gl, esc, use_sonar):     # AHPPA-S22
        full = MEMORY[:]
        cl = _clusters(full) if FUSE else [[i] for i in range(len(full))]
        weak = [c for c in cl if len(c) <= PRUNE_MAX]
        weak.sort(key=lambda c: (len(c), 0 if all(full[j].get('src') == 'impact' for j in c) else 1,
                                 -max(full[j]['t'] for j in c)))
        for c in weak:
            MEMORY[:] = [m for j, m in enumerate(full) if j not in c]
            try:
                saved = self._with_memory('bar', use_sonar)
                try:
                    p = self._plan_v2(sx, sy, gx, gy, sl, gl, esc)
                finally:
                    self.layer_grids, self._grids = saved
            finally:
                MEMORY[:] = full
            if p:
                m = full[c[0]]
                print(f"    [portfolio] S22 prune: planned without the weakest surface "
                      f"({len(c)} bar(s), {m.get('src')}) at ({m['cx']:.2f}, {m['cy']:.2f}); other bars kept")
                return p
        return None

    def _plan_v3(self, sx, sy, gx, gy, sl, gl, deadlock):
        """v2 planning on the map plus stuck memory; ESCAPE after a watchdog
        trip OR a navigator stuck report. Memory that seals every route is
        relaxed: bars -> (v3.1: measured hulls ->) contact points -> none."""
        global _escape_request
        esc = deadlock or _escape_request
        tried = []
        self._relief_start = (sx, sy)                  # AHPPA-S7B
        son = SONAR_PTS is not None and len(SONAR_PTS) > 0           # AHPPA-S8
        steps = [(k, son) for k in ladder()] + ([('none', 'thin')] if son and SONAR_THIN else []) + ([('none', False)] if son else [])   # AHPPA-S20
        if PRUNE and len(ladder()) > 1 and ladder()[0] == 'bar':          # AHPPA-S22
            steps = steps[:1] + [('prune', son)] + steps[1:]
        for kind, use_sonar in steps:
            if kind == 'prune':                                            # AHPPA-S22
                p = self._plan_pruned(sx, sy, gx, gy, sl, gl, esc, use_sonar)
                tried.append(kind)
                if p:
                    break
                continue
            if use_sonar == 'thin':                                   # AHPPA-S20
                print('    [portfolio] sonar layer sealed every route; planning with it thinned')
            if not use_sonar and son:
                print('    [portfolio] sonar layer sealed every route; planning without it')
            saved = self._with_memory(kind, use_sonar) if (kind != 'none' or use_sonar or VERIFIED) else None
            try:
                p = self._plan_v2(sx, sy, gx, gy, sl, gl, esc)
            finally:
                if saved is not None:
                    self.layer_grids, self._grids = saved
            tried.append(kind)
            if p:
                break
        if p:
            _escape_request = False
            if len(tried) > 1:
                print(f"    [portfolio] v3: memory sealed every route; planned with memory '{kind}'")
        self.last_memory = kind if p else None
        return p

    def plan(self, sx, sy, gx, gy, start_layer=None, goal_layer=None):
        if not enabled():
            return super().plan(sx, sy, gx, gy, start_layer, goal_layer)
        L = len(Z_LAYERS)
        sl = DEFAULT_LAYER if start_layer is None else int(start_layer)      # AHPPA-S30c
        sl = max(0, min(L - 1, sl))
        gl = sl if goal_layer is None else int(goal_layer)
        gl = max(0, min(L - 1, gl))
        deadlock = bool(WATCHDOG.tripped)
        base = (list(self.layer_grids), self._grids)                     # AHPPA-S28c
        for rung in (('full',) if not (PEOPLE or LANES) else ('full', 'now', 'off')):   # S28e; S30b: lanes too
            self.layer_grids, self._grids = list(base[0]), base[1]
            if rung == 'full':
                self._apply_people(sx, sy, gx, gy)            # AHPPA-S28
                self._apply_lanes(sx, sy, gx, gy)             # AHPPA-S30b
            elif rung == 'off':
                print('    [people] still sealed; planning without the keep-out (yield reflex only)')
                STATS['people_off'] = STATS.get('people_off', 0) + 1
            else:
                print("    [people] keep-out sealed every route; planning round current positions only")
                STATS['people_now'] = STATS.get('people_now', 0) + 1
                self._apply_people(sx, sy, gx, gy, pred=(0.0,), extra=0.25 - self.safety_margin_m + 0.44)
            if SLAB_IDX and VZONES:                        # AHPPA-S28d: slabs are solid outside the zones
                H, W, res = self.height, self.width, self.resolution
                xs = self.origin_x + (np.arange(W) + 0.5) * res
                ys = self.origin_y + (np.arange(H) + 0.5) * res
                inz = np.zeros((H, W), dtype=bool)
                for x0, y0, x1, y1 in VZONES:
                    inz |= ((ys[:, None] >= y0) & (ys[:, None] <= y1)) & ((xs[None, :] >= x0) & (xs[None, :] <= x1))
                g = np.asarray(self._grids, dtype=bool).copy()
                lg = list(self.layer_grids)
                for i in SLAB_IDX:
                    if 0 <= i < L:
                        g[i] |= ~inz
                        lg[i] = np.where(inz, lg[i], 1).astype(np.asarray(lg[i]).dtype)
                self._grids, self.layer_grids = g, lg
            if STOREY_LOCK:                                # AHPPA-S28b
                lo = max([i for i in STOREY_LOCK if i < min(sl, gl)], default=-1) + 1
                hi = min([i for i in STOREY_LOCK if i > max(sl, gl)], default=L) - 1
                if lo > 0 or hi < L - 1:
                    self.layer_grids = [np.ones_like(np.asarray(g)) if (i < lo or i > hi) else g
                                        for i, g in enumerate(self.layer_grids)]
                    g = np.asarray(self._grids, dtype=bool).copy()
                    g[:lo] = True; g[hi + 1:] = True
                    self._grids = g
            if V3:
                p = self._plan_v3(sx, sy, gx, gy, sl, gl, deadlock)
            elif V2:
                p = self._plan_v2(sx, sy, gx, gy, sl, gl, deadlock)
            else:
                break
            if p:
                return p
        if V3 or V2:
            return p
        if RACE and not deadlock:
            mode, tight = RACE_MODE, 0.0              # no prediction needed
        else:
            try:
                mode, tight = self._mode_for(sx, sy, sl)
            except Exception:
                mode, tight = MEDIUM, 0.0
        self.last_mode = mode
        STATS[mode] = STATS.get(mode, 0) + 1

        start = (sx, sy, Z_LAYERS[sl])
        goal = (gx, gy, Z_LAYERS[gl])
        t0 = time.perf_counter()
        p, used, err, note = None, mode, '', ''
        member = self._lt if mode == OPEN else self._ca if mode in (DENSE, ESCAPE) else None
        self.last_gave_up = None
        self.last_race = None
        try:
            if mode == RACE_MODE:
                p, winner, info = self._race(sx, sy, gx, gy, start_layer, goal_layer,
                                             start, goal)
                used = f"RACE:{winner}" if winner else used
                self.last_gave_up = info.get('lt_gave_up')
                note = ' '.join(f"{k}={v}" for k, v in info.items() if v is not None)
            elif member is not None:
                p = member.plan(self._grids, start, goal)
                self.last_gave_up = member.gave_up
                if member.gave_up:
                    err = f"gave up ({member.gave_up})"
        except Exception as e:
            err = f"{type(e).__name__}: {e}"
            print(f"    [portfolio] {mode} failed ({err}), "
                  f"falling back to grid A*")
            p = None
        else:
            if p and mode == RACE_MODE:
                print(f"    [portfolio] RACE won by {used[5:]}  ({note})  "
                      f"{len(p)} waypoints")
            elif mode == RACE_MODE:
                print(f"    [portfolio] RACE: neither child returned a path ({note}) "
                      f"-> stock A* in-process")
            elif p:
                print(f"    [portfolio] {mode}  clearance "
                      f"{FEATURE.last_clearance:.2f} m  tight {tight:.2f}  "
                      f"{len(p)} waypoints   {dict(STATS)}")
            elif mode != MEDIUM:
                # Never fall through silently: without this the log shows only
                # the stock planner's message and the portfolio looks inactive.
                why = (f"over its {MEMBER_BUDGET_S:g} s budget"
                       if self.last_gave_up == 'budget' else
                       'expansion limit' if self.last_gave_up == 'expansions' else 'NO PATH')
                print(f"    [portfolio] {mode} returned {why} "
                      f"(clearance {FEATURE.last_clearance:.2f} m, "
                      f"tight {tight:.2f}) -> stock A*")
        if not p:
            # MEDIUM is the stock planner, and so is every fallback path
            used = MEDIUM if mode == MEDIUM else f"{mode}->A*"
            p = super().plan(sx, sy, gx, gy, start_layer, goal_layer)
        ms = (time.perf_counter() - t0) * 1000.0

        _log(dict(t=round(CLOCK(), 3), sim_clock=int(CLOCK_IS_SIM), mode=mode,
                  planner=used, deadlock=int(deadlock),
                  clearance=round(float(FEATURE.last_clearance), 3),
                  tightness=round(float(tight), 4),
                  sx=round(sx, 2), sy=round(sy, 2), s_layer=sl,
                  gx=round(gx, 2), gy=round(gy, 2), g_layer=gl,
                  ms=round(ms, 2), n=len(p) if p else 0, ok=int(bool(p)),
                  error=err, note=note))
        return p
