"""AHPPA-S29e: timed crossing of a lane that a person paces.

A person who paces (for example back and forth in front of a doorway) never leaves the path for
long, so "wait until the path is clear for 2 s" waits forever and hovering beside the lane gets
the drone struck at the turnaround (Stage 28). Instead:

  lane_model(samples)        fit the lane from the person's recent track: axis, ends, walking speed,
                             pause at the ends. None if the person does not pace a straight lane.
  predict(model, s, sgn, t)  where along the lane the person will be after t seconds (bounce model).
  crossing(model, path, clear_lat)
                             the stretch of the planned path that lies inside the lane corridor:
                             lane coordinates it spans and the path length to leave it.
  window_ok(...)             True if the person stays clear of that stretch for the whole crossing.

Pure functions, no ROS: the navigator calls them from its people tick.
"""
import math


def lane_model(samples, min_len=1.0, max_lat=0.45, min_n=10):
    """samples: [(t, x, y)] of one person, oldest first. Returns dict(cx, cy, ux, uy, s0, s1, v, pause)."""
    if len(samples) < min_n:
        return None
    n = len(samples)
    mx = sum(p[1] for p in samples) / n
    my = sum(p[2] for p in samples) / n
    sxx = sum((p[1] - mx) ** 2 for p in samples) / n
    syy = sum((p[2] - my) ** 2 for p in samples) / n
    sxy = sum((p[1] - mx) * (p[2] - my) for p in samples) / n
    a = 0.5 * math.atan2(2 * sxy, sxx - syy)
    ux, uy = math.cos(a), math.sin(a)
    s = [(p[1] - mx) * ux + (p[2] - my) * uy for p in samples]
    lat = [abs(-(p[1] - mx) * uy + (p[2] - my) * ux) for p in samples]
    ss = sorted(s)
    s0, s1 = ss[int(0.03 * (n - 1))], ss[int(0.97 * (n - 1))]
    if s1 - s0 < min_len or sorted(lat)[int(0.9 * (n - 1))] > max_lat:
        return None
    # must actually go back and forth: at least one reversal of direction
    ds = [s[i + 1] - s[i] for i in range(n - 1)]
    sg = [1 if d > 0.05 else -1 if d < -0.05 else 0 for d in ds]
    sg = [g for g in sg if g]
    if not any(sg[i] != sg[i + 1] for i in range(len(sg) - 1)):
        return None
    sp = []
    for i in range(n - 1):
        dt = samples[i + 1][0] - samples[i][0]
        if dt > 1e-3:
            v = abs(ds[i]) / dt
            if 0.15 < v < 3.0:
                sp.append(v)
    if not sp:
        return None
    v = sorted(sp)[len(sp) // 2]
    return dict(cx=mx, cy=my, ux=ux, uy=uy, s0=s0, s1=s1, v=v, pause=1.0)


def to_lane(m, x, y):
    """(s along the lane, signed lateral offset)."""
    dx, dy = x - m['cx'], y - m['cy']
    return dx * m['ux'] + dy * m['uy'], -dx * m['uy'] + dy * m['ux']


def predict(m, s, sgn, t, paused=0.0):
    """Position along the lane after t s, starting at s moving in direction sgn (+1/-1).
    Bounces between s0 and s1 with a pause at each end. paused: time already spent paused."""
    s0, s1, v, P = m['s0'], m['s1'], m['v'], m['pause']
    s = min(max(s, s0), s1)
    if sgn == 0:
        sgn = 1 if s - s0 < s1 - s else -1
    left = t
    if paused > 0:
        w = max(0.0, P - paused)
        if left <= w:
            return s
        left -= w
    for _ in range(100):
        end = s1 if sgn > 0 else s0
        d = abs(end - s)
        if left <= d / v:
            return s + sgn * v * left
        left -= d / v
        s = end
        if left <= P:
            return s
        left -= P
        sgn = -sgn
    return s


def crossing(m, path, clear_lat):
    """path: [(x, y)] from the drone onwards. Returns dict(s_lo, s_hi, d_exit, i_exit) for the first
    stretch inside the lane corridor (|lateral| < clear_lat within the lane's span + clear_lat), or None."""
    acc, inside, s_lo, s_hi = 0.0, False, None, None
    prev = path[0] if path else None
    pts = []
    for i in range(1, len(path)):                    # resample every 0.1 m
        x0, y0 = path[i - 1]
        x1, y1 = path[i]
        L = math.hypot(x1 - x0, y1 - y0)
        k = max(1, int(math.ceil(L / 0.1)))
        for j in range(1 if pts else 0, k + 1):
            f = j / k
            pts.append((x0 + (x1 - x0) * f, y0 + (y1 - y0) * f, i))
    if not pts:
        return None
    for j, (x, y, i) in enumerate(pts):
        if j:
            acc += math.hypot(x - pts[j - 1][0], y - pts[j - 1][1])
        s, l = to_lane(m, x, y)
        inn = abs(l) < clear_lat and m['s0'] - clear_lat <= s <= m['s1'] + clear_lat
        if inn:
            inside = True
            s_lo = s if s_lo is None else min(s_lo, s)
            s_hi = s if s_hi is None else max(s_hi, s)
        elif inside:
            return dict(s_lo=s_lo, s_hi=s_hi, d_exit=acc, i_exit=i, x_exit=x, y_exit=y)
    return None if not inside else dict(s_lo=s_lo, s_hi=s_hi, d_exit=acc, i_exit=pts[-1][2],
                                       x_exit=pts[-1][0], y_exit=pts[-1][1])


def window_ok(m, s, sgn, cr, T, clear_s, paused=0.0, dt=0.1):
    """True if the person stays more than clear_s (along the lane) from [s_lo, s_hi] for T seconds."""
    k = 0
    while k * dt <= T:
        p = predict(m, s, sgn, k * dt, paused)
        gap = cr['s_lo'] - p if p < cr['s_lo'] else (p - cr['s_hi'] if p > cr['s_hi'] else 0.0)
        if gap < clear_s:
            return False
        k += 1
    return True
