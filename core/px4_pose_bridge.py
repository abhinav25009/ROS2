#!/usr/bin/env python3
"""AHPPA Stage 6: map pose from PX4's own state estimate (no simulator ground truth).

On a real drone nothing publishes /world/<w>/dynamic_pose/info. This node turns PX4's
EKF2 output (/fmu/out/vehicle_odometry, NED/FRD, origin = where the estimator started)
into the map-frame pose the rest of the stack consumes:

  /ahppa/pose  tf2_msgs/TFMessage  map -> x500_est   (same message type as the Gazebo topic,
                                                       so the navigator and TF broadcaster only
                                                       change their pose_topic parameter)
  /ahppa/odom  nav_msgs/Odometry   for RViz and logging

The map frame is ENU. Parameters origin_x/y/z/yaw place PX4's local origin in the map
(all zero = the map starts at the take-off point, heading of the estimator's frame).

  python3 px4_pose_bridge.py --ros-args -p origin_z:=0.0
"""
import math
import os
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
from px4_msgs.msg import VehicleOdometry

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from frames import ned_to_enu_pos, ned_frd_to_enu_flu_quat, quat_to_mat, mat_to_quat, rotz  # noqa: E402


class PoseBridge(Node):
    def __init__(self):
        super().__init__('px4_pose_bridge')
        for k in ('origin_x', 'origin_y', 'origin_z', 'origin_yaw_deg'):
            self.declare_parameter(k, 0.0)
        g = lambda k: float(self.get_parameter(k).value)  # noqa: E731
        self.o = np.array([g('origin_x'), g('origin_y'), g('origin_z')])
        self.Ro = rotz(math.radians(g('origin_yaw_deg')))
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE, depth=5)
        self.create_subscription(VehicleOdometry, '/fmu/out/vehicle_odometry', self.cb, qos)
        self.pub = self.create_publisher(TFMessage, '/ahppa/pose', 10)
        self.odom = self.create_publisher(Odometry, '/ahppa/odom', 10)
        self.n, self.bad, self.resets = 0, 0, None
        self.t_last = None
        self.create_timer(2.0, self.health)
        print(f'\n  PX4 pose bridge: /fmu/out/vehicle_odometry -> /ahppa/pose '
              f'(map origin {self.o.round(2).tolist()}, yaw {g("origin_yaw_deg"):.1f} deg)\n')

    def cb(self, m):
        p = np.array(m.position, float)
        q = np.array(m.q, float)
        if not np.isfinite(p).all() or not np.isfinite(q).all():
            self.bad += 1
            return
        if self.resets is not None and m.reset_counter != self.resets:
            print(f'  [pose] estimator reset (counter {self.resets} -> {m.reset_counter})')
        self.resets = m.reset_counter
        pe = self.o + self.Ro @ ned_to_enu_pos(p)
        qe = mat_to_quat(self.Ro @ quat_to_mat(ned_frd_to_enu_flu_quat(q)))
        stamp = self.get_clock().now().to_msg()
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, 'map', 'x500_est'
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = map(float, pe)
        (t.transform.rotation.w, t.transform.rotation.x,
         t.transform.rotation.y, t.transform.rotation.z) = map(float, qe)
        self.pub.publish(TFMessage(transforms=[t]))
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, 'map', 'base_link'
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = map(float, pe)
        o.pose.pose.orientation = t.transform.rotation
        v = np.array(m.velocity, float)
        if np.isfinite(v).all():
            ve = self.Ro @ ned_to_enu_pos(v)
            o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.linear.z = map(float, ve)
        self.odom.publish(o)
        self.n += 1
        self.t_last = self.get_clock().now().nanoseconds / 1e9

    def health(self):
        now = self.get_clock().now().nanoseconds / 1e9
        if self.t_last is None:
            print('  [pose] waiting for PX4 odometry ...')
        elif now - self.t_last > 0.5:
            print(f'  [pose] PX4 odometry stale for {now - self.t_last:.1f} s')
        if self.bad:
            print(f'  [pose] {self.bad} odometry messages without a valid position (EKF not converged)')
            self.bad = 0


def main():
    rclpy.init()
    n = PoseBridge()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
