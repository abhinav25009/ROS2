#!/usr/bin/env python3
"""Stage 27 driver for tower3: moves the moving obstacles in step with sim time.
  walkers' collision bodies follow the actors' scripted waypoints; delivery robots drive back and forth;
  sliding glass doors open and close on their own periods.   python3 dyn_driver.py WORLD DYN_JSON [LOG.csv]"""
import json, math, os, sys, time
os.environ.setdefault('PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION', 'python')
from gz.transport13 import Node
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.clock_pb2 import Clock

W, D = sys.argv[1], json.load(open(sys.argv[2]))
HOLD = set(filter(None, os.environ.get('HOLD_OPEN', '').split(',')))     # sliding doors kept open (e.g. the entrance)
LOG = open(sys.argv[3], 'w') if len(sys.argv) > 3 else None
STATE = os.environ.get('AHPPA_PEOPLE_FILE', '/tmp/ahppa_dyn.json')   # S28: ground truth for the simulated person detector
STILL = D.get('still', [])                                            # [name, x, y, floor_z, height]
node = Node(); SIM = [None]
node.subscribe(Clock, f'/world/{W}/clock', lambda m: SIM.__setitem__(0, m.sim.sec + m.sim.nsec * 1e-9))
DRONE = [None]                                                        # AHPPA-S28r: drone truth, so the detector can be relative


def _drone_cb(m):
    for p in m.pose:
        if 'x500' in p.name.lower():
            DRONE[0] = [p.position.x, p.position.y, p.position.z]
            return


node.subscribe(Pose_V, f'/world/{W}/dynamic_pose/info', _drone_cb)


def walker_xy(wps, t):
    T = wps[-1][0]; t = t % T
    for a, b in zip(wps, wps[1:]):
        if a[0] <= t <= b[0]:
            f = (t - a[0]) / max(b[0] - a[0], 1e-6)
            return a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2])
    return wps[0][1], wps[0][2]


def bot_pose(path, speed, t):
    (x0, y0), (x1, y1) = path; L = math.hypot(x1 - x0, y1 - y0); per = 2 * L / speed + 4.0   # 2 s turn at each end
    s = t % per
    if s < L / speed:
        f = s * speed / L; return x0 + f * (x1 - x0), y0 + f * (y1 - y0), math.atan2(y1 - y0, x1 - x0)
    s -= L / speed
    if s < 2.0:
        return x1, y1, math.atan2(y1 - y0, x1 - x0) + math.pi * s / 2.0
    s -= 2.0
    if s < L / speed:
        f = s * speed / L; return x1 + f * (x0 - x1), y1 + f * (y0 - y1), math.atan2(y0 - y1, x0 - x1)
    s -= L / speed
    return x0, y0, math.atan2(y0 - y1, x0 - x1) + math.pi * s / 2.0


def slide_frac(per, ph, t):
    s = (t + ph) % per; q = per / 2.0          # closed, opening (1.5 s), open, closing (1.5 s)
    if s < q - 1.5: return 0.0
    if s < q: return (s - (q - 1.5)) / 1.5
    if s < per - 1.5: return 1.0
    return 1.0 - (s - (per - 1.5)) / 1.5


def add(msg, name, x, y, z, yaw=0.0):
    p = msg.pose.add(); p.name = name; p.position.x, p.position.y, p.position.z = x, y, z
    p.orientation.z, p.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)


if LOG:
    LOG.write('t,name,x,y,z\n')
print(f'dyn_driver: {len(D["walkers"])} walkers, {len(D["bots"])} robots, {len(D["sliders"])} sliding doors', flush=True)
last = -1.0
while True:
    time.sleep(0.05)
    t = SIM[0]
    if t is None or t - last < 0.05:
        continue
    last = t
    m = Pose_V()
    for n, w in D['walkers'].items():
        x, y = walker_xy(w['wps'], t); add(m, w['proxy'], x, y, w['floor_z'])
    for n, b in D['bots'].items():
        x, y, yw = bot_pose(b['path'], b['speed'], t); add(m, n, x, y, b['floor_z'], yw)
    for n, sd in D['sliders'].items():
        f = 1.0 if n in HOLD else slide_frac(sd['period'], sd['phase'], t); c, o = sd['closed'], sd['open']
        add(m, n, c[0] + f * o[0], c[1] + f * o[1], c[2])
    ok, rep = node.request(f'/world/{W}/set_pose_vector', m, Pose_V, Boolean, 500)
    objs = []
    for n, w in D['walkers'].items():
        x, y = walker_xy(w['wps'], t); objs.append([w['proxy'], 'person', x, y, w['floor_z'], 0.25, 1.8])
    for n, b in D['bots'].items():
        x, y, _ = bot_pose(b['path'], b['speed'], t); objs.append([n, 'robot', x, y, b['floor_z'], 0.4, 1.06])
    for n, x, y, fz, h in STILL:
        objs.append([n, 'person', x, y, fz, 0.3, h])
    try:
        with open(STATE + '.tmp', 'w') as f:
            json.dump({'t': t, 'objs': objs, 'drone': DRONE[0]}, f)
        os.replace(STATE + '.tmp', STATE)
    except OSError:
        pass
    if LOG and int(t * 2) != int(last * 2 - 0.1):
        for p in m.pose:
            LOG.write(f'{t:.2f},{p.name},{p.position.x:.3f},{p.position.y:.3f},{p.position.z:.3f}\n')
