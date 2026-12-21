#!/usr/bin/env python3
"""AHPPA Stage 8 (simulation only): ultrasonic rangers around the drone.

Gazebo's depth cameras never see 'hidden' obstacles (collision, no visual). Ultrasound does
see glass, so this node ray-casts the world's COLLISION geometry (both hidden and visible)
from the drone's true pose, as a ring of ultrasonic sensors would.

Model, per sensor (defaults; env AHPPA_SONAR_*):
  8 sensors, every 45 deg, mounted 0.30 m from the centre, at flight height
  cone 25 deg (9 rays), range 0.25-4.0 m, 10 Hz
  echo only from a ray that meets the surface within 25 deg of normal incidence
      (smooth glass and walls reflect ultrasound specularly; a steep pane sends it away)
  range noise sigma = 0.01 + 0.01 r m; 5 % of readings dropped (no echo)
Publishes std_msgs/Float32MultiArray /sonar/ranges (nan = no echo), and logs
$AHPPA_LOG_DIR/sonar.csv with, for scoring, whether each echo came from a hidden obstacle.
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
for p in (os.path.join(REPO, 'planners', 'ahppa'), os.path.join(REPO, 'planners')):
    sys.path.insert(0, p)
from s2_dataset import world_shapes, clearance  # noqa: E402
from sonar_layer import SENSOR_YAWS_DEG, HALF_CONE, R_MIN, R_MAX, MOUNT_R  # noqa: E402


REAL = os.environ.get('AHPPA_SONAR_REAL', '0') == '1'                  # AHPPA-S26


def _env(k, d):
    try:
        return float(os.environ.get(k, d))
    except ValueError:
        return float(d)


class SonarModel:
    def __init__(self, shapes, seed=0, rays=9, max_inc_deg=None, drop=None):
        self.shapes = shapes
        self.rays = rays
        self.cos_inc = math.cos(math.radians(_env('AHPPA_SONAR_INC_DEG', 25.0) if max_inc_deg is None else max_inc_deg))
        self.drop = _env('AHPPA_SONAR_DROP', 0.05) if drop is None else drop
        self.rng = np.random.default_rng(seed + 97)

    def _field(self, x, y, z):
        dh, dm = clearance(self.shapes, x, y, np.full(len(x), z))
        return np.minimum(dh, dm), dh <= dm

    def measure(self, x, y, z, yaw):
        """Returns (ranges, hidden_flags): one per sensor; nan / False when no echo."""
        S = len(SENSOR_YAWS_DEG)
        a = yaw + np.radians(np.repeat(SENSOR_YAWS_DEG, self.rays)) + \
            np.tile(np.linspace(-HALF_CONE, HALF_CONE, self.rays), S)
        sa = yaw + np.radians(np.repeat(SENSOR_YAWS_DEG, self.rays))
        ox, oy = x + MOUNT_R * np.cos(sa), y + MOUNT_R * np.sin(sa)
        dx, dy = np.cos(a), np.sin(a)
        t = np.zeros(len(a))
        hit = np.zeros(len(a), bool)
        alive = np.ones(len(a), bool)
        for _ in range(60):                       # sphere tracing on the 2D distance field
            if not alive.any():
                break
            idx = np.nonzero(alive)[0]
            d, _h = self._field(ox[idx] + t[idx] * dx[idx], oy[idx] + t[idx] * dy[idx], z)
            h = d < 0.01
            hit[idx[h]] = True
            alive[idx[h]] = False
            t[idx[~h]] += np.maximum(d[~h], 0.005)
            far = t > R_MAX
            alive &= ~far
        # incidence: ray direction against the surface normal (gradient of the distance field)
        rng = np.full(S, np.nan)
        hid = np.zeros(S, bool)
        e = 0.01
        for s in range(S):
            best = None
            for k in range(s * self.rays, (s + 1) * self.rays):
                if not hit[k] or t[k] < R_MIN:
                    continue
                px, py = ox[k] + t[k] * dx[k] - 0.02 * dx[k], oy[k] + t[k] * dy[k] - 0.02 * dy[k]
                f = lambda u, v: self._field(np.array([u]), np.array([v]), z)[0][0]
                g = np.array([f(px + e, py) - f(px - e, py), f(px, py + e) - f(px, py - e)])
                ng = np.linalg.norm(g)
                if ng < 1e-9:
                    continue
                if -(dx[k] * g[0] + dy[k] * g[1]) / ng < self.cos_inc:
                    continue                      # specular: the echo goes elsewhere
                if best is None or t[k] < best:
                    best = t[k]
                    hid[s] = bool(self._field(np.array([px]), np.array([py]), z)[1][0])
            if best is not None and REAL:                                   # AHPPA-S26
                u = self.rng.random()
                if self.rng.random() < 0.09 or u < 0.005:
                    hid[s] = False                                          # no echo / >4 m outlier
                elif u < 0.01:
                    rng[s] = self.rng.uniform(0.0, 0.05)                    # near-zero outlier
                elif u < 0.18:
                    rng[s] = best + self.rng.choice((-1.0, 1.0)) * (0.1 + abs(self.rng.normal(0, 0.25)))
                else:
                    rng[s] = best + self.rng.normal(0, 0.014)
            elif best is not None and self.rng.random() >= self.drop:
                rng[s] = best + self.rng.normal(0, 0.01 + 0.01 * best)
            else:
                hid[s] = False
        return rng, hid


def main():
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import Float32MultiArray
    from tf2_msgs.msg import TFMessage

    class SimSonar(Node):
        def __init__(self):
            super().__init__('sim_sonar')
            self.declare_parameter('truth_topic', '/sim_vio/truth')
            w = os.environ.get('WORLD', 'glass_test')
            self.model = SonarModel(world_shapes(os.path.join(REPO, 'worlds', w + '.sdf')),
                                    seed=int(_env('AHPPA_SEED', 0)))
            self.pose = None
            self.pub = self.create_publisher(Float32MultiArray, '/sonar/ranges', 10)
            self.create_subscription(TFMessage, str(self.get_parameter('truth_topic').value), self.cb, 10)
            self.create_timer(1.0 / _env('AHPPA_SONAR_RATE', 10.0), self.tick)
            d = os.environ.get('AHPPA_LOG_DIR')
            self.csv = open(os.path.join(d, 'sonar.csv'), 'w') if d else None
            if self.csv:
                self.csv.write('t,x,y,z,yaw,' + ','.join(f'r{i},h{i}' for i in range(len(SENSOR_YAWS_DEG))) + '\n')
            print(f'  [sonar] {len(SENSOR_YAWS_DEG)} ultrasonic rangers, cone {math.degrees(2 * HALF_CONE):.0f} deg, '
                  f'range {R_MIN}-{R_MAX} m, world {w} ({len(self.model.shapes)} shapes)', flush=True)

        def cb(self, msg):
            for tf in msg.transforms:
                if tf.child_frame_id.lower().startswith('x500'):
                    t, q = tf.transform.translation, tf.transform.rotation
                    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                    self.pose = (t.x, t.y, t.z, yaw)
                    return

        def tick(self):
            if self.pose is None or self.pose[2] < 0.5:
                return
            x, y, z, yaw = self.pose
            r, h = self.model.measure(x, y, z, yaw)
            m = Float32MultiArray()
            m.data = [float(v) for v in r]
            self.pub.publish(m)
            if self.csv:
                now = self.get_clock().now().nanoseconds / 1e9
                self.csv.write(f'{now:.2f},{x:.3f},{y:.3f},{z:.3f},{yaw:.4f},' +
                               ','.join(f'{v:.3f},{int(hh)}' for v, hh in zip(r, h)) + '\n')
                self.csv.flush()

    rclpy.init()
    rclpy.spin(SimSonar())


if __name__ == '__main__':
    main()
