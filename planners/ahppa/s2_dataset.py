#!/usr/bin/env python3
"""Stage 2 dataset: per-flight 50 Hz features + ground-truth contact labels.
  python s2_dataset.py FEAT_DIR WORLD_DIR STAGE1_RESULTS_JSON OUT_PKL

Ground truth comes from the world geometry, not from any detector: a sample is
'in contact' when the drone's horizontal reach (0.39 m bare x500 rotor tips,
0.44 m cage) overlaps a collision box/cylinder of the world at flight height.
Each collision is tagged hidden (no matching visual: unseen glass, hidden posts)
or mapped (walls, visible obstacles).  PX4 local frame is NED with the same
origin as the Gazebo world, so x_enu = y_ned, y_enu = x_ned."""
import glob, json, os, pickle, re, sys
import xml.etree.ElementTree as ET
import numpy as np

R_BARE, R_CAGE, TOL = 0.39, 0.44, 0.08   # TOL: EKF offset + cage give; caged drones pressed on glass sit 0.44-0.51 m from it
HZ = 50


def pose6(el):
    p = el.find('pose') if el is not None else None
    return np.array([float(v) for v in p.text.split()]) if p is not None and p.text else np.zeros(6)


def compose(a, b):                       # yaw-only composition (all worlds are upright)
    c, s = np.cos(a[5]), np.sin(a[5])
    return np.array([a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2], 0, 0, a[5] + b[5]])


def geom(g):
    b, c = g.find('box'), g.find('cylinder')
    if b is not None:
        return ('box', [float(v) for v in b.find('size').text.split()])
    if c is not None:
        return ('cyl', [float(c.find('radius').text), float(c.find('length').text)])
    return None


def world_shapes(path):
    """[(kind, dims, pose6_world, hidden)] for every box/cylinder collision."""
    out = []
    root = ET.parse(path).getroot()
    flagged = any(v.find('visibility_flags') is not None for v in root.iter('visual'))   # AHPPA-S27
    for m in root.iter('model'):
        if flagged and m.get('name', '').startswith(('pc_', 'bot_', 'slide_', 'people_', 'cam_')):
            continue
        mp = pose6(m)
        for ln in m.findall('link'):
            lp = compose(mp, pose6(ln))
            vis = []
            for v in ln.findall('visual'):
                gv = geom(v.find('geometry'))
                if gv and not (flagged and v.find('visibility_flags') is not None):   # S27 flags: hidden from robot cameras
                    vis.append((gv, tuple(np.round(pose6(v)[:3], 3))))
            for c in ln.findall('collision'):
                gc = geom(c.find('geometry'))
                if not gc:
                    continue
                pc = pose6(c)
                if flagged:                     # S27b: tower3 keeps every glass collision in model 'glass'
                    out.append((gc[0], gc[1], compose(lp, pc), m.get('name') == 'glass')); continue
                hidden = not any(gv[0] == gc[0] and np.allclose(gv[1], gc[1], atol=1e-3) and
                                 np.allclose(pv, pc[:3], atol=1e-3) for gv, pv in vis)
                out.append((gc[0], gc[1], compose(lp, pc), hidden))
    return out


def clearance(shapes, x, y, z):
    """Horizontal distance from (x, y) to each shape footprint, inf if z is outside it.
    Returns (min over hidden, min over mapped), each an array over samples."""
    dh, dm = np.full(len(x), np.inf), np.full(len(x), np.inf)
    for kind, dims, p, hidden in shapes:
        if kind == 'box':
            hz = dims[2] / 2
            if dims[0] > 13 and dims[1] > 9:      # ceiling / floor slab
                continue
            c, s = np.cos(-p[5]), np.sin(-p[5])
            lx, ly = c * (x - p[0]) - s * (y - p[1]), s * (x - p[0]) + c * (y - p[1])
            d = np.hypot(np.maximum(np.abs(lx) - dims[0] / 2, 0), np.maximum(np.abs(ly) - dims[1] / 2, 0))
        else:
            hz = dims[1] / 2
            d = np.maximum(np.hypot(x - p[0], y - p[1]) - dims[0], 0)
        d = np.where(np.abs(z - p[2]) <= hz + 0.1, d, np.inf)
        if hidden:
            dh = np.minimum(dh, d)
        else:
            dm = np.minimum(dm, d)
    return dh, dm


def roll_sum(a, n):
    c = np.concatenate([[0], np.cumsum(a)])
    i = np.arange(len(a))
    return c[i + 1] - c[np.maximum(i + 1 - n, 0)]


def roll_max(a, n):
    from numpy.lib.stride_tricks import sliding_window_view
    p = np.concatenate([np.full(n - 1, a[0]), a])
    return sliding_window_view(p, n).max(axis=1)


def lag(a, n):
    return np.concatenate([np.full(n, a[0]), a[:-n]]) if n else a


def features(f):
    """Causal per-sample features from signals the navigator can read online."""
    x, y, z = f['y'], f['x'], -f['z']                       # ENU
    vx, vy = f['vy'], f['vx']
    spx, spy = f['sp_position1'], f['sp_position0']
    has_sp = np.isfinite(spx)
    dx, dy = np.where(has_sp, spx - x, 0), np.where(has_sp, spy - y, 0)
    cmd = np.hypot(dx, dy)
    ux, uy = dx / np.maximum(cmd, 1e-3), dy / np.maximum(cmd, 1e-3)
    spd = np.hypot(vx, vy)
    v_along = vx * ux + vy * uy
    tilt = np.degrees(np.arccos(np.clip(np.cos(f['roll']) * np.cos(f['pitch']), -1, 1)))
    accpk = np.sqrt(f['acc0_pk'] ** 2 + f['acc1_pk'] ** 2 + f['acc2_pk'] ** 2)
    gyrpk = np.sqrt(f['gyr0_pk'] ** 2 + f['gyr1_pk'] ** 2 + f['gyr2_pk'] ** 2)
    gyr = np.sqrt(f['gyr0'] ** 2 + f['gyr1'] ** 2 + f['gyr2'] ** 2)
    acch = np.hypot(f['acc0'], f['acc1'])                     # body-horizontal specific force
    F = dict(cmd=cmd, spd=spd, v_along=v_along, tilt=tilt, gyr=gyr, accpk=accpk, gyrpk=gyrpk, acch=acch)
    for n, tag in ((5, '01'), (10, '02'), (25, '05'), (50, '10'), (75, '15')):
        mv = np.hypot(x - lag(x, n), y - lag(y, n))
        F[f'moved_{tag}'] = mv
        F[f'progress_{tag}'] = mv / np.maximum(roll_sum(np.minimum(cmd, 1.0), n) / HZ, 0.02)
        F[f'dv_along_{tag}'] = v_along - lag(v_along, n)
        F[f'dspd_{tag}'] = spd - lag(spd, n)
        F[f'dtilt_{tag}'] = tilt - lag(tilt, n)
        F[f'accpk_max_{tag}'] = roll_max(accpk, n)
        F[f'gyrpk_max_{tag}'] = roll_max(gyrpk, n)
        F[f'tilt_max_{tag}'] = roll_max(tilt, n)
        F[f'cmd_mean_{tag}'] = roll_sum(cmd, n) / n
    F['calm_10'] = 1.0 * (roll_max(tilt, 50) < 5)
    F['calm_10'] = lag(F['calm_10'], 1)
    return F, dict(x=x, y=y, z=z, ux=ux, uy=uy, vx=vx, vy=vy, cmd=cmd, tilt=tilt, has_sp=has_sp)


def events(mask, t, merge=1.0):
    """[(t_on, t_off)] of runs where mask is true, merging gaps < merge s."""
    ev = []
    on = None
    for i in range(len(mask)):
        if mask[i] and on is None:
            on = t[i]
        if not mask[i] and on is not None:
            ev.append([on, t[i - 1]]); on = None
    if on is not None:
        ev.append([on, t[-1]])
    m = []
    for e in ev:
        if m and e[0] - m[-1][1] < merge:
            m[-1][1] = e[1]
        else:
            m.append(e)
    return m


if __name__ == '__main__':
    FEAT, WDIR, RES, OUT = sys.argv[1:5]
    res = {r['dir']: r for r in json.load(open(RES))}
    shapes = {os.path.basename(p)[:-4]: world_shapes(p) for p in glob.glob(WDIR + '/*.sdf')}
    data = []
    for p in sorted(glob.glob(FEAT + '/*.npz')):
        d = os.path.basename(p)[:-4]
        if d not in res:
            continue
        r = res[d]
        f = dict(np.load(p))
        F, K = features(f)
        R = R_CAGE if r['cage'] else R_BARE
        dh, dm = clearance(shapes[r['world']], K['x'], K['y'], K['z'])
        air = K['z'] > 0.5
        # crash: first time tilt exceeds 60 deg; drop everything 1 s after it
        cr = np.nonzero(K['tilt'] > 60)[0]
        end = cr[0] + HZ if len(cr) else len(K['tilt'])
        valid = air & (np.arange(len(air)) < end)
        c_h = (dh < R + TOL) & valid
        c_m = (dm < R + TOL) & valid
        data.append(dict(dir=d, label=r['label'], world=r['world'], cage=r['cage'], variant=r['variant'],
                         outcome=r['outcome'], part=r['part'], t=f['t'], F=F, K=K, valid=valid,
                         dh=dh, dm=dm, R=R, contact_hidden=c_h, contact_mapped=c_m,
                         ev_hidden=events(c_h, f['t']), ev_mapped=events(c_m, f['t']),
                         crash_t=f['t'][cr[0]] if len(cr) else None))
    pickle.dump(data, open(OUT, 'wb'))
    nh = sum(len(x['ev_hidden']) for x in data); nm = sum(len(x['ev_mapped']) for x in data)
    print(f'{len(data)} flights, {sum(x["valid"].sum() for x in data) / HZ / 3600:.2f} airborne hours, '
          f'{nh} hidden-obstacle contacts, {nm} mapped-obstacle contacts')
