#!/usr/bin/env python3
"""AHPPA Stage 6: simulated visual-inertial odometry (VIO) for PX4 SITL hardware rehearsals.

Stands in for a tracking camera (RealSense T265, ModalAI VOXL, OAK-D VIO, ...). It reads the
simulator's true pose, corrupts it the way VIO errs, and sends it to PX4 as external vision
(/fmu/in/vehicle_visual_odometry). PX4 is configured with GPS off and EKF2 fusing vision, so
the drone's only position knowledge is this drifting estimate - as indoors on real hardware.

Error model (all from env, seeded by AHPPA_SEED):
  AHPPA_VIO_SCALE  0.01   per-axis scale error std (1 % of displacement)
  AHPPA_VIO_RW     0.02   random-walk drift, m per sqrt(m travelled) (x, y; z half)
  AHPPA_VIO_YAW    0.10   yaw random walk, deg per sqrt(s); rotates the estimate about the start
  AHPPA_VIO_NOISE  0.01   white position noise std, m
  AHPPA_VIO_LAT_MS 30     latency, ms (PX4 told via EKF2_EV_DELAY)
  AHPPA_VIO_RATE   30     output rate, Hz
  AHPPA_VIO_DROP   0      dropouts per minute (each 0.5-1.5 s with no output)

Frames: output is NED, origin = the drone's start position, north aligned with the world
(as if the operator aligned the take-off heading with the building map). Writes the start
pose (ENU, world) to $AHPPA_LOG_DIR/vio_origin.txt and a CSV of true vs reported pose.

  python3 sim_vio.py --ros-args -p use_sim_time:=true -p truth_topic:=/sim_vio/truth
"""
import math
import os
import sys
import collections

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from tf2_msgs.msg import TFMessage
from px4_msgs.msg import VehicleOdometry
from std_msgs.msg import Float32MultiArray   # AHPPA-S30f

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from frames import enu_to_ned_pos, enu_flu_to_ned_frd_quat, quat_to_mat, mat_to_quat, rotz  # noqa: E402


def env(k, d):
    try:
        return float(os.environ.get(k, d))
    except ValueError:
        return d


class SimVIO(Node):
    def __init__(self):
        super().__init__('sim_vio')
        self.declare_parameter('truth_topic', '/sim_vio/truth')
        self.scale_sd = env('AHPPA_VIO_SCALE', 0.01)
        self.rw = env('AHPPA_VIO_RW', 0.02)
        self.yaw_rw = math.radians(env('AHPPA_VIO_YAW', 0.10))
        self.noise = env('AHPPA_VIO_NOISE', 0.01)
        self.lat = env('AHPPA_VIO_LAT_MS', 30) / 1000.0
        self.period = 1.0 / env('AHPPA_VIO_RATE', 30)
        self.drop_pm = env('AHPPA_VIO_DROP', 0)
        lo = os.environ.get('AHPPA_VIO_LOSS', '')  # AHPPA-S7A
        self.loss = tuple(float(v) for v in lo.split(':')) if lo else None
        self.t_first = None
        self.rng = np.random.default_rng(int(env('AHPPA_SEED', 0)) + 61)
        self.scale = 1.0 + self.rng.normal(0, self.scale_sd, 3)
        self.drift = np.zeros(3)
        self.yaw_err = 0.0
        self.p0 = None
        self.prev = None          # (t, true position) of the last sample
        self.q = collections.deque()
        self.drop_until = -1.0
        self.n = 0
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE, depth=5)
        self.pub = self.create_publisher(VehicleOdometry, '/fmu/in/vehicle_visual_odometry', qos)
        self.create_subscription(TFMessage, str(self.get_parameter('truth_topic').value), self.cb, 10)
        self.create_timer(0.005, self.flush)
        # AHPPA-S30f: loop-closure correction (SE(2): yaw a, translation t), target and applied
        self.lc_tgt = [0.0, 0.0, 0.0]
        self.lc_app = [0.0, 0.0, 0.0]
        self.lc_v = env('AHPPA_LOOP_SLEW_V', 0.10)
        self.lc_w = math.radians(env('AHPPA_LOOP_SLEW_W', 1.0))
        self.lc_t = None
        self.create_subscription(Float32MultiArray, '/ahppa/loop_correction', self.lc_cb, 10)
        d = os.environ.get('AHPPA_LOG_DIR', '')
        self.csv = open(os.path.join(d, 'vio.csv'), 'w', buffering=1) if d else None
        if self.csv:
            self.csv.write('t,tx,ty,tz,ex,ey,ez,yaw_err_deg,dropped\n')
        self.origin_file = os.path.join(d, 'vio_origin.txt') if d else None
        print(f'\n  Simulated VIO -> /fmu/in/vehicle_visual_odometry  scale err {(self.scale - 1).round(4).tolist()}, '
              f'rw {self.rw} m/sqrt(m), yaw rw {math.degrees(self.yaw_rw):.2f} deg/sqrt(s), '
              f'noise {self.noise} m, latency {self.lat * 1000:.0f} ms, {1 / self.period:.0f} Hz, '
              f'dropouts {self.drop_pm}/min\n')

    def lc_cb(self, msg):
        """AHPPA-S30f: compose an increment (rotate dyaw about (px, py), then shift (dx, dy)) into the target."""
        if len(msg.data) < 5:
            return
        da, dx, dy, px, py = (float(v) for v in msg.data[:5])
        a0, tx, ty = self.lc_tgt
        c, s_ = math.cos(da), math.sin(da)
        rx, ry = tx - px, ty - py
        self.lc_tgt = [a0 + da, c * rx - s_ * ry + px + dx, s_ * rx + c * ry + py + dy]
        print(f'  [vio] loop correction {math.degrees(da):+.2f} deg, ({dx:+.2f}, {dy:+.2f}) m -> total '
              f'{math.degrees(self.lc_tgt[0]):+.2f} deg, ({self.lc_tgt[1]:+.2f}, {self.lc_tgt[2]:+.2f}) m', flush=True)

    def lc_step(self, now):
        """Move the applied correction towards the target at the slew limits."""
        dt = 0.0 if self.lc_t is None else max(0.0, min(0.2, now - self.lc_t))
        self.lc_t = now
        ga, gx, gy = self.lc_tgt
        a, x, y = self.lc_app
        da = max(-self.lc_w * dt, min(self.lc_w * dt, ga - a))
        L = math.hypot(gx - x, gy - y)
        f = 1.0 if L <= self.lc_v * dt or L < 1e-9 else self.lc_v * dt / L
        self.lc_app = [a + da, x + (gx - x) * f, y + (gy - y) * f]

    def cb(self, msg):
        tr = None
        for t in msg.transforms:
            if t.child_frame_id.startswith('x500'):
                tr = t.transform
                break
        if tr is None:
            return
        now = self.get_clock().now().nanoseconds / 1e9
        p = np.array([tr.translation.x, tr.translation.y, tr.translation.z])
        qt = np.array([tr.rotation.w, tr.rotation.x, tr.rotation.y, tr.rotation.z])
        if self.p0 is None:
            self.p0 = p.copy()
            if self.origin_file:
                with open(self.origin_file, 'w') as f:
                    f.write(f'{p[0]:.4f} {p[1]:.4f} {p[2]:.4f}\n')
            print(f'  [vio] origin (world ENU) {p.round(3).tolist()}')
            self.prev = (now, p)
            return
        tp, pp = self.prev
        dt = now - tp
        if dt < self.period:
            return
        step = float(np.linalg.norm(p - pp))
        vel = (p - pp) / dt
        self.prev = (now, p)
        # drift grows with distance travelled (x, y) and, for yaw, with time
        s = self.rw * math.sqrt(step)
        self.drift += self.rng.normal(0, 1, 3) * np.array([s, s, 0.5 * s])
        self.yaw_err += self.rng.normal(0, self.yaw_rw * math.sqrt(dt))
        Ry = rotz(self.yaw_err)
        est = Ry @ (self.scale * (p - self.p0)) + self.drift + self.rng.normal(0, self.noise, 3)
        q_est = mat_to_quat(Ry @ quat_to_mat(qt))
        v_est = Ry @ vel + self.rng.normal(0, 0.03, 3)
        self.lc_step(now)                                                   # AHPPA-S30f
        if any(abs(v) > 1e-9 for v in self.lc_app):
            Rc = rotz(self.lc_app[0])
            est = Rc @ est + np.array([self.lc_app[1], self.lc_app[2], 0.0])
            q_est = mat_to_quat(Rc @ quat_to_mat(q_est))
            v_est = Rc @ v_est
        # dropouts
        if self.drop_pm > 0 and now >= self.drop_until and self.rng.random() < self.drop_pm / 60.0 * dt:
            self.drop_until = now + self.rng.uniform(0.5, 1.5)
            print(f'  [vio] dropout for {self.drop_until - now:.1f} s')
        dropped = now < self.drop_until
        self.t_first = now if self.t_first is None else self.t_first
        if self.loss and self.loss[0] <= now - self.t_first < self.loss[0] + self.loss[1]:
            if not getattr(self, '_loss_said', False):
                print(f'  [vio] scripted tracking loss for {self.loss[1]:.1f} s'); self._loss_said = True
            dropped = True
        if self.csv:
            self.csv.write(f'{now:.3f},{p[0] - self.p0[0]:.3f},{p[1] - self.p0[1]:.3f},{p[2] - self.p0[2]:.3f},'
                           f'{est[0]:.3f},{est[1]:.3f},{est[2]:.3f},{math.degrees(self.yaw_err + self.lc_app[0]):.3f},{int(dropped)}\n')
        if dropped:
            return
        m = VehicleOdometry()
        m.pose_frame = VehicleOdometry.POSE_FRAME_NED
        m.position = [float(v) for v in enu_to_ned_pos(est)]
        m.q = [float(v) for v in enu_flu_to_ned_frd_quat(q_est)]
        m.velocity_frame = VehicleOdometry.VELOCITY_FRAME_NED
        m.velocity = [float(v) for v in enu_to_ned_pos(v_est)]
        m.angular_velocity = [float('nan')] * 3
        pv = max(self.noise, 0.01) ** 2
        m.position_variance = [pv, pv, pv]
        m.orientation_variance = [1e-4, 1e-4, 1e-4]
        m.velocity_variance = [0.03 ** 2] * 3
        m.reset_counter = 0
        m.quality = 100
        self.q.append((now + self.lat, now, m))

    def flush(self):
        now = self.get_clock().now().nanoseconds / 1e9
        while self.q and self.q[0][0] <= now:
            _, t_sample, m = self.q.popleft()
            m.timestamp = int(now * 1e6)
            m.timestamp_sample = int(t_sample * 1e6)
            self.pub.publish(m)
            self.n += 1


def main():
    rclpy.init()
    n = SimVIO()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
