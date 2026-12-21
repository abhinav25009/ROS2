"""AHPPA Stage 2 learned contact model, numpy only (runs inside the navigator).

  TreeEnsemble  - evaluates gradient-boosted trees exported by export_trees.py
  ContactModel  - keeps a 50 Hz history of odometry + the navigator's own setpoint,
                  computes the same causal features as the training code
                  (s2_dataset.features), returns a contact probability, and on a
                  contact estimates the touched surface's normal.
Feature definitions are imported from s2_dataset so training and flight can never
drift apart."""
import math
import numpy as np

try:
    from s2_dataset import features as _features
except ImportError:                                  # installed copy next to the planner
    from .s2_dataset import features as _features

HZ = 50
HIST = 100                                           # 2 s of history; longest feature window is 1.5 s


class TreeEnsemble:
    def __init__(self, Z, p):
        self.f, self.t = Z[p + '_feat'], Z[p + '_split']
        self.l, self.r = Z[p + '_left'], Z[p + '_right']
        self.leaf, self.v, self.nl = Z[p + '_leaf'], Z[p + '_val'], Z[p + '_nanleft']
        self.base, self.depth = float(Z[p + '_base']), int(Z[p + '_depth'])
        self.rows = np.arange(self.f.shape[0])

    def raw(self, x):
        x = np.asarray(x, float)
        i = np.zeros(len(self.rows), int)
        for _ in range(self.depth):
            leaf = self.leaf[self.rows, i]
            if leaf.all():
                break
            xv = x[self.f[self.rows, i]]
            go_l = np.where(np.isnan(xv), self.nl[self.rows, i], xv <= self.t[self.rows, i])
            i = np.where(leaf, i, np.where(go_l, self.l[self.rows, i], self.r[self.rows, i]))
        return self.base + self.v[self.rows, i].sum()

    def proba(self, x):
        return 1.0 / (1.0 + math.exp(-self.raw(x)))


class ContactModel:
    KEYS = ('x', 'y', 'z', 'vx', 'vy', 'vz', 'roll', 'pitch', 'gyr0', 'gyr1', 'gyr2',
            'sp_position0', 'sp_position1')

    def __init__(self, path, cage):
        Z = np.load(path)
        self.det = TreeEnsemble(Z, 'det')
        self.cos, self.sin = TreeEnsemble(Z, 'cos'), TreeEnsemble(Z, 'sin')
        self.feats = [str(s) for s in Z['det_feats']]
        self.thr = float(Z['det_thr'])
        self.cage = float(cage)
        self.buf = {k: [] for k in self.KEYS}
        self.last_t = None

    def push(self, t, ned_pos, ned_vel, roll, pitch, gyro, sp_ned_xy):
        """one odometry sample (PX4 NED); decimated to 50 Hz. Returns True when a new sample was stored."""
        if self.last_t is not None and t - self.last_t < 1.0 / HZ - 1e-3:
            return False
        self.last_t = t
        vals = (ned_pos[0], ned_pos[1], ned_pos[2], ned_vel[0], ned_vel[1], ned_vel[2], roll, pitch,
                gyro[0], gyro[1], gyro[2],
                sp_ned_xy[0] if sp_ned_xy is not None else np.nan,
                sp_ned_xy[1] if sp_ned_xy is not None else np.nan)
        for k, v in zip(self.KEYS, vals):
            b = self.buf[k]; b.append(float(v))
            if len(b) > HIST:
                del b[0]
        return True

    def _arrays(self):
        f = {k: np.asarray(v, float) for k, v in self.buf.items()}
        z = np.zeros(len(f['x']))
        for a in range(3):                          # IMU peaks are not available from odometry
            f[f'acc{a}_pk'] = z; f[f'gyr{a}_pk'] = z
        f['acc0'] = z; f['acc1'] = z
        return f

    def probability(self):
        if len(self.buf['x']) < 80:
            return 0.0
        F, _ = _features(self._arrays())
        return self.det.proba(np.array([F[k][-1] for k in self.feats]))

    def surface_normal(self):
        """ENU unit normal of the touched surface (pointing at the drone), estimated at the
        moment of the alarm from the last 1.5 s of history. None if there is too little data."""
        f = self._arrays()
        r = anchored_features(f['y'], f['x'], f['vy'], f['vx'], f['sp_position1'], f['sp_position0'],
                              len(f['x']) - 1, self.cage)
        if r is None:
            return None
        fv, u, p = r
        th = math.atan2(self.sin.raw(fv), self.cos.raw(fv))
        nvec = -u * math.cos(th) + p * math.sin(th)          # theta is measured from -u towards p
        return nvec / np.hypot(*nvec)


def anchored_features(x, y, vx, vy, spx, spy, a, cage):
    """Localisation features looking back from the alarm sample a (ENU arrays, 50 Hz).
    The touch started an unknown 0.2-1.0 s before a, so nothing is anchored to the onset.
    Returns (features, u, p): u = commanded direction 0.8 s before the alarm, p = its left normal."""
    ib = a - 40
    if ib < 35:
        return None
    u = np.array([spx[ib] - x[ib], spy[ib] - y[ib]])
    if not np.all(np.isfinite(u)) or np.hypot(*u) < 1e-3:
        u = np.array([vx[ib], vy[ib]])
    if np.hypot(*u) < 1e-3:
        return None
    u = u / np.hypot(*u); p = np.array([-u[1], u[0]])
    fv = [float(cage)]
    for k in (5, 10, 25, 50):
        dv = np.array([vx[a] - vx[a - k], vy[a] - vy[a - k]]); fv += [dv @ u, dv @ p]
    for k in (10, 25, 50, 75):
        dp = np.array([x[a] - x[a - k], y[a] - y[a - k]]); fv += [dp @ u, dp @ p]
    for k in (0, 40, 60):
        v = np.array([vx[a - k], vy[a - k]]); fv += [v @ u, v @ p]
    return np.array(fv, float), u, p
