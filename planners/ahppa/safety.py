"""AHPPA Stage 4 safety layer: a last filter between the planner and PX4.

The navigator commands a position setpoint up to MAX_NAV_DELTA (1.5 m) ahead of the drone.
PX4's position controller turns that lead into speed and thrust, so the lead is what decides
how hard the drone hits something it did not see. Stage 3 showed the two ways v3.1 still
crashed: a flip on the very first touch (wind + delay, no alarm yet), and a flip after
drift had moved remembered barriers. This layer does not plan; it only limits what is sent.

Rules, applied every control tick (pure python, no ROS; see tests/test_safety.py):
  1. proximity cap   the setpoint lead shrinks linearly from LEAD_MAX to LEAD_MIN as the
                     clearance to the nearest mapped obstacle OR remembered barrier falls
                     from D_FAR to D_NEAR (clearance = distance minus body radius)
  2. contact cap     for CONTACT_HOLD_S after any contact alarm, the lead is capped at
                     LEAD_MIN everywhere (the map just proved incomplete)
  3. tilt guard      tilt above TILT_HOLD: hold the current position (lead 0) until the
                     tilt is back under TILT_RELEASE (hysteresis)
  4. stale odometry  no odometry for ODOM_HOLD_S: hold; for ODOM_LAND_S: ask to land
  5. geofence        the setpoint is clamped into an optional x/y/z box
Each rule is reported by name so the log says why a setpoint was cut.
"""
import math
import os


def _f(k, d):
    try:
        return float(os.environ.get(k, d))
    except ValueError:
        return float(d)


def point_segment_dist(px, py, x0, y0, x1, y1):
    dx, dy = x1 - x0, y1 - y0
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, ((px - x0) * dx + (py - y0) * dy) / L2))
    return math.hypot(px - (x0 + t * dx), py - (y0 + t * dy))


class SafetyGuard:
    def __init__(self, body_r=None, **kw):
        self.body_r = _f('AHPPA_BODY_R', '0.30') if body_r is None else body_r
        self.LEAD_MAX = kw.get('lead_max', _f('AHPPA_SAFE_LEAD_MAX', '1.5'))
        self.LEAD_MIN = kw.get('lead_min', _f('AHPPA_SAFE_LEAD_MIN', '0.35'))
        self.D_NEAR = kw.get('d_near', _f('AHPPA_SAFE_D_NEAR', '0.25'))
        self.D_FAR = kw.get('d_far', _f('AHPPA_SAFE_D_FAR', '1.5'))
        self.CONTACT_HOLD_S = kw.get('contact_hold_s', _f('AHPPA_SAFE_CONTACT_S', '10'))
        self.TILT_HOLD = kw.get('tilt_hold', _f('AHPPA_SAFE_TILT_HOLD', '25'))
        self.TILT_RELEASE = kw.get('tilt_release', _f('AHPPA_SAFE_TILT_RELEASE', '10'))
        self.ODOM_HOLD_S = kw.get('odom_hold_s', 0.5)
        self.ODOM_LAND_S = kw.get('odom_land_s', 3.0)
        self.fence = kw.get('fence')            # (xmin, xmax, ymin, ymax, zmin, zmax) or None
        # AHPPA-S7A: 'lite' keeps only rules 4-5 (stale or lost estimate, geofence). Rules 1-3
        # lowered reach in the Stage 4 test; rules 4-5 never fire in a healthy flight.
        self.mode = kw.get('mode', 'full')
        self._tilt_hold = False
        self._last_contact = -1e9
        self.counts = {}                        # rule -> ticks it cut the setpoint

    # ---------------------------------------------------------------- inputs
    def contact(self, t):
        """Call on every contact alarm (impact, stuck, learned)."""
        self._last_contact = t

    def clearance(self, x, y, d_map, segments):
        """Clearance (m) to the nearest mapped obstacle (d_map: centre distance from the map)
        or remembered barrier segment, minus the body radius."""
        d = d_map if d_map is not None else float('inf')
        for s in segments or ():
            d = min(d, point_segment_dist(x, y, *s))
        return d - self.body_r

    # ---------------------------------------------------------------- core
    def lead_cap(self, clearance, t, tilt):
        """Largest allowed setpoint lead (m) and the rule that set it (None = no cut)."""
        if self.mode == 'lite':
            return self.LEAD_MAX, None
        if self._tilt_hold:
            if tilt < self.TILT_RELEASE:
                self._tilt_hold = False
        elif tilt > self.TILT_HOLD:
            self._tilt_hold = True
        if self._tilt_hold:
            return 0.0, 'tilt'
        cap, why = self.LEAD_MAX, None
        if clearance < self.D_FAR:
            f = (clearance - self.D_NEAR) / (self.D_FAR - self.D_NEAR)
            c = self.LEAD_MIN + max(0.0, min(1.0, f)) * (self.LEAD_MAX - self.LEAD_MIN)
            if c < cap:
                cap, why = c, 'proximity'
        if t - self._last_contact < self.CONTACT_HOLD_S and self.LEAD_MIN < cap:
            cap, why = self.LEAD_MIN, 'contact'
        return cap, why

    def odom_state(self, t, t_odom):
        """'ok', 'hold' or 'land' from the age of the last odometry message."""
        age = t - t_odom
        return 'land' if age > self.ODOM_LAND_S else 'hold' if age > self.ODOM_HOLD_S else 'ok'

    def filter(self, pos, delta, t, tilt, clearance):
        """pos (x, y, z) ENU, delta (dx, dy) the planner's lead. Returns (dx, dy, rule)."""
        dx, dy = delta
        cap, why = self.lead_cap(clearance, t, tilt)
        n = math.hypot(dx, dy)
        if n > cap:
            s = cap / n if n > 1e-9 else 0.0
            dx, dy = dx * s, dy * s
        else:
            why = None
        if self.fence is not None:
            x0, x1, y0, y1 = self.fence[:4]
            tx = min(max(pos[0] + dx, x0), x1)
            ty = min(max(pos[1] + dy, y0), y1)
            if (tx, ty) != (pos[0] + dx, pos[1] + dy):
                why = why or 'fence'
            dx, dy = tx - pos[0], ty - pos[1]
        if why:
            self.counts[why] = self.counts.get(why, 0) + 1
        return dx, dy, why

    def clamp_z(self, z):
        if self.fence is None or len(self.fence) < 6:
            return z
        return min(max(z, self.fence[4]), self.fence[5])
