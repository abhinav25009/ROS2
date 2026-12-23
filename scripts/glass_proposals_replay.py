#!/usr/bin/env python3
"""S30e test publisher: stands in for a glass detector by publishing the world's hidden panes on
/ahppa/glass_proposals (std_msgs/Float32MultiArray, [x0, y0, x1, y1, z0, z1] per pane) once a second.
A real detector replaces this node; the navigator side (AHPPA_DV_SOURCE=topic) is the same.
  python3 glass_proposals_replay.py WORLD_SDF"""
import math, os, sys, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'planners'))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'planners', 'ahppa'))
import rclpy
from std_msgs.msg import Float32MultiArray
from s2_dataset import world_shapes

panes = []
for kind, dims, pz, hidden in world_shapes(sys.argv[1]):
    if not hidden or kind != 'box':
        continue
    sx, sy, sz = dims
    if sx > 13 and sy > 9:
        continue
    x, y, z, yaw = pz[0], pz[1], pz[2], pz[5]
    L, (dx, dy) = (sy, (-math.sin(yaw), math.cos(yaw))) if sx <= sy else (sx, (math.cos(yaw), math.sin(yaw)))
    panes += [x - dx * L / 2, y - dy * L / 2, x + dx * L / 2, y + dy * L / 2, z - sz / 2, z + sz / 2]
rclpy.init()
n = rclpy.create_node('glass_proposals_replay')
pub = n.create_publisher(Float32MultiArray, '/ahppa/glass_proposals', 10)
print(f'publishing {len(panes) // 6} panes', flush=True)
while rclpy.ok():
    pub.publish(Float32MultiArray(data=[float(v) for v in panes]))
    rclpy.spin_once(n, timeout_sec=1.0)
