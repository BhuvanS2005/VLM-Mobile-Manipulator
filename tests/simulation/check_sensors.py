#!/usr/bin/env python3
"""Live sensor / TF check against the running simulation (no synthetic data).

For every sensor topic: rate measured in SIM time from header stamps (so a real-time factor < 1
does not distort it), and whether the payload changes between
messages (non-constant). For TF: every URDF link must resolve to base_footprint, and
odom -> base_footprint must exist. Exit code 0 only if every check passes.

    source scripts/env.sh && python3 tests/simulation/check_sensors.py [--window 8]
"""
import argparse
import hashlib
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan, PointCloud2
import tf2_ros

# topic: (type, minimum acceptable Hz, payload extractor for change detection)
TOPICS = {
    '/scan': (LaserScan, 10.0, lambda m: m.ranges.tobytes()),
    '/lidar_3d/points': (PointCloud2, 5.0, lambda m: bytes(m.data)),
    '/imu': (Imu, 50.0, lambda m: repr((m.linear_acceleration, m.angular_velocity)).encode()),
    '/odom': (Odometry, 15.0, lambda m: repr((m.pose.pose, m.twist.twist, m.header.stamp)).encode()),
    '/joint_states': (JointState, 20.0, lambda m: repr((m.position, m.header.stamp)).encode()),
    '/depth_camera/image': (Image, 5.0, lambda m: bytes(m.data)),
    '/depth_camera/depth_image': (Image, 5.0, lambda m: bytes(m.data)),
    '/depth_camera/points': (PointCloud2, 5.0, lambda m: bytes(m.data)),
    '/depth_camera/camera_info': (CameraInfo, 5.0, lambda m: repr(m.header.stamp).encode()),
    '/ptz_camera/image_raw': (Image, 5.0, lambda m: bytes(m.data)),
    '/wrist_camera/image_raw': (Image, 5.0, lambda m: bytes(m.data)),
}
TF_FRAMES = ['base_link', 'imu_link', 'front_laser_link', 'lidar_3d_link', 'mast_link',
             'ptz_camera_optical_frame', 'depth_camera_optical_frame', 'wrist_camera_optical_frame',
             'arm_base_link', 'arm_shoulder_link', 'arm_upper_link', 'arm_forearm_link',
             'arm_wrist_link', 'gripper_base_link', 'gripper_left_finger', 'gripper_right_finger',
             'front_left_wheel', 'front_right_wheel', 'rear_left_wheel', 'rear_right_wheel']


class Checker(Node):
    def __init__(self):
        super().__init__('m1_sensor_check')
        self.stats = {t: {'n': 0, 'hashes': set(), 't0': None, 't1': None, 'frame': ''}
                      for t in TOPICS}
        for topic, (typ, _, extract) in TOPICS.items():
            self.create_subscription(typ, topic, self._cb(topic, extract), qos_profile_sensor_data)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

    def _cb(self, topic, extract):
        def cb(msg):
            s = self.stats[topic]
            st = getattr(msg, 'header', None)
            now = st.stamp.sec + st.stamp.nanosec * 1e-9 if st else time.monotonic()
            s['t0'] = s['t0'] or now
            s['t1'] = now
            s['n'] += 1
            s['frame'] = getattr(getattr(msg, 'header', None), 'frame_id', '')
            if len(s['hashes']) < 50:
                s['hashes'].add(hashlib.md5(extract(msg)).hexdigest())
        return cb


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--window', type=float, default=8.0)
    args = ap.parse_args()
    rclpy.init()
    node = Checker()
    end = time.monotonic() + args.window
    clock = []
    node.create_subscription(Clock, '/clock', lambda m: clock.append(
        (time.monotonic(), m.clock.sec + m.clock.nanosec * 1e-9)), 10)
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    if len(clock) > 1:
        print(f'real-time factor: {(clock[-1][1] - clock[0][1]) / (clock[-1][0] - clock[0][0]):.2f}')
    ok = True
    print(f'{"topic":30} {"Hz":>6} {"min":>5} {"distinct":>8}  frame_id  result')
    for topic, (_, min_hz, _) in TOPICS.items():
        s = node.stats[topic]
        hz = (s['n'] - 1) / (s['t1'] - s['t0']) if s['n'] > 1 and s['t1'] > s['t0'] else 0.0
        changing = len(s['hashes']) > 1
        passed = hz >= min_hz and changing
        ok &= passed
        print(f'{topic:30} {hz:6.1f} {min_hz:5.0f} {len(s["hashes"]):8d}  {s["frame"]:<26}'
              f' {"PASS" if passed else "FAIL"}')
    missing = []
    for f in TF_FRAMES + ['odom']:
        try:
            if f == 'odom':
                node.tf_buffer.lookup_transform('odom', 'base_footprint', rclpy.time.Time())
            else:
                node.tf_buffer.lookup_transform('base_footprint', f, rclpy.time.Time())
        except tf2_ros.TransformException:
            missing.append(f)
    print(f'TF: {len(TF_FRAMES) + 1 - len(missing)}/{len(TF_FRAMES) + 1} frames resolve'
          f'{"" if not missing else " MISSING: " + ", ".join(missing)}'
          f' {"PASS" if not missing else "FAIL"}')
    ok &= not missing
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
