import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'ahppa_nav', 'planners', 'ahppa'))
from safety import SafetyGuard, point_segment_dist  # noqa: E402


def G(**kw):
    return SafetyGuard(body_r=0.44, **kw)


def test_point_segment_dist():
    assert point_segment_dist(0, 1, -1, 0, 1, 0) == 1.0
    assert math.isclose(point_segment_dist(3, 0, -1, 0, 1, 0), 2.0)
    assert point_segment_dist(0, 0, 0, 0, 0, 0) == 0.0


def test_open_space_is_untouched():
    g = G()
    dx, dy, why = g.filter((0, 0, 1.8), (1.5, 0.0), t=100.0, tilt=2.0, clearance=5.0)
    assert (dx, dy, why) == (1.5, 0.0, None)


def test_proximity_cap_is_monotone_and_bounded():
    g = G()
    caps = [g.lead_cap(c, 100.0, 0.0)[0] for c in (-0.5, 0.0, 0.25, 0.5, 1.0, 1.5, 3.0)]
    assert caps == sorted(caps)
    assert caps[0] == g.LEAD_MIN and caps[-1] == g.LEAD_MAX


def test_proximity_scales_direction_preserved():
    g = G()
    dx, dy, why = g.filter((0, 0, 1.8), (1.2, 0.9), t=100.0, tilt=0.0, clearance=0.25)
    assert why == 'proximity'
    assert math.isclose(math.hypot(dx, dy), g.LEAD_MIN, rel_tol=1e-9)
    assert math.isclose(math.atan2(dy, dx), math.atan2(0.9, 1.2), rel_tol=1e-9)


def test_contact_cap_expires():
    g = G()
    g.contact(10.0)
    assert g.lead_cap(5.0, 12.0, 0.0) == (g.LEAD_MIN, 'contact')
    assert g.lead_cap(5.0, 10.0 + g.CONTACT_HOLD_S + 0.1, 0.0) == (g.LEAD_MAX, None)


def test_tilt_hold_hysteresis():
    g = G()
    assert g.lead_cap(5.0, 0.0, g.TILT_HOLD + 1)[0] == 0.0
    assert g.lead_cap(5.0, 0.1, g.TILT_RELEASE + 1)[0] == 0.0      # still held
    assert g.lead_cap(5.0, 0.2, g.TILT_RELEASE - 1)[0] == g.LEAD_MAX


def test_clearance_uses_barriers_and_body():
    g = G()
    c = g.clearance(0.0, 0.0, d_map=3.0, segments=[(1.0, -1.0, 1.0, 1.0)])
    assert math.isclose(c, 1.0 - 0.44)
    assert math.isclose(g.clearance(0.0, 0.0, None, []), float('inf'))


def test_odom_state():
    g = G()
    assert g.odom_state(10.0, 9.8) == 'ok'
    assert g.odom_state(10.0, 9.0) == 'hold'
    assert g.odom_state(10.0, 5.0) == 'land'


def test_fence_clamps():
    g = G(fence=(-1, 1, -1, 1, 0.5, 2.5))
    dx, dy, why = g.filter((0.9, 0, 1.8), (1.0, 0.0), t=0.0, tilt=0.0, clearance=5.0)
    assert math.isclose(0.9 + dx, 1.0) and why == 'fence'
    assert g.clamp_z(3.0) == 2.5 and g.clamp_z(0.1) == 0.5


def test_counts():
    g = G()
    g.filter((0, 0, 1.8), (1.5, 0), t=0.0, tilt=0.0, clearance=0.0)
    g.filter((0, 0, 1.8), (1.5, 0), t=0.0, tilt=0.0, clearance=0.0)
    assert g.counts == {'proximity': 2}


def test_lite_mode_never_cuts_the_lead():
    # AHPPA-S7A: lite keeps only stale/lost estimate + fence; no proximity, contact or tilt cut
    g = SafetyGuard(body_r=0.44, mode="lite")
    g.contact(0.0)
    for clear, tilt in ((0.0, 0.0), (0.3, 40.0), (2.0, 90.0)):
        assert g.lead_cap(clear, 1.0, tilt) == (g.LEAD_MAX, None)
    dx, dy, why = g.filter((0, 0, 1.8), (1.2, 0.0), 1.0, 40.0, 0.0)
    assert (dx, dy, why) == (1.2, 0.0, None)


def test_lite_mode_keeps_estimate_and_fence_rules():
    g = SafetyGuard(body_r=0.44, mode="lite", fence=(-1, 1, -1, 1, 0, 3))
    assert g.odom_state(10.0, 9.9) == "ok"
    assert g.odom_state(10.0, 9.0) == "hold"
    assert g.odom_state(10.0, 6.0) == "land"
    dx, dy, why = g.filter((0.5, 0, 1.8), (1.2, 0.0), 1.0, 0.0, 5.0)
    assert math.isclose(dx, 0.5) and why == "fence"
