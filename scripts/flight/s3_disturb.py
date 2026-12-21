#!/usr/bin/env python3
"""Stage 3 disturbances in Gazebo: gusty wind and an unmodelled payload, applied as a persistent
force on the drone's base_link through the world's ApplyLinkWrench system.
  AHPPA_WIND=F      mean horizontal wind force in N (direction from AHPPA_SEED), with gusts
                    (Ornstein-Uhlenbeck, 2 s time constant, sigma = 0.5 F), updated every 0.5 s.
                    1 N on the 2 kg x500 is roughly a 4-5 m/s breeze.
  AHPPA_PAYLOAD=kg  extra mass the controller was not told about (constant downward force).
  python3 s3_disturb.py WORLD LOGFILE"""
import math, os, re, subprocess, sys, time
import random

W, LOG = sys.argv[1], sys.argv[2]
F = float(os.environ.get('AHPPA_WIND', '0') or 0)
M = float(os.environ.get('AHPPA_PAYLOAD', '0') or 0)
rnd = random.Random(int(float(os.environ.get('AHPPA_SEED', '0') or 0)) + 31)
if F <= 0 and M <= 0:
    sys.exit(0)


def gz(*a):
    return subprocess.run(['gz', *a], capture_output=True, text=True, timeout=10).stdout


name = None
for _ in range(60):
    m = re.search(r'(x500\S*_\d+)', gz('model', '--list'))
    if m:
        name = m.group(1); break
    time.sleep(2)
if name is None:
    print('no x500 model found'); sys.exit(1)
ent = f'entity: {{name: "{name}::base_link", type: LINK}}'
th = rnd.uniform(0, 2 * math.pi)
gx = gy = 0.0
log = open(LOG, 'a')
print(f'disturb {name}: wind {F} N toward {math.degrees(th):.0f} deg, payload {M} kg', file=log, flush=True)
dt, tau = 0.5, 2.0
while True:
    a = math.exp(-dt / tau); s = 0.5 * F * math.sqrt(1 - a * a)
    gx = a * gx + rnd.gauss(0, s); gy = a * gy + rnd.gauss(0, s)
    fx, fy, fz = F * math.cos(th) + gx, F * math.sin(th) + gy, -9.81 * M
    gz('topic', '-t', f'/world/{W}/wrench/clear', '-m', 'gz.msgs.Entity', '-p', f'name: "{name}::base_link", type: LINK')
    gz('topic', '-t', f'/world/{W}/wrench/persistent', '-m', 'gz.msgs.EntityWrench',
       '-p', f'{ent}, wrench: {{force: {{x: {fx:.3f}, y: {fy:.3f}, z: {fz:.3f}}}}}')
    print(f'{time.time():.1f} {fx:.2f} {fy:.2f} {fz:.2f}', file=log, flush=True)
    time.sleep(dt)
