"""Localization quality monitor.

Every scan: transform the scan endpoints into the map with the CURRENT localization (TF map->laser)
and measure the fraction lying on mapped obstacles (match ratio). Also reads AMCL covariance.
  OK        ratio >= ok_ratio and AMCL std within limits
  DEGRADED  ratio between lost_ratio and ok_ratio, or AMCL std too large
  LOST      ratio < lost_ratio, or no usable map->laser transform, continuously for >= lost_hold_s
            (a single bad scan or a TF lookup a few ms late is only DEGRADED)
Publishes /localization/status (mm_interfaces/LocalizationStatus) at scan rate (throttled).
"""
import math

import numpy as np
import rclpy
import tf2_ros
from geometry_msgs.msg import PoseWithCovarianceStamped
from mm_interfaces.msg import LocalizationStatus
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from navigation.geometry import Grid, occupied_distance, scan_match_ratio


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class LocalizationMonitor(Node):
    def __init__(self):
        super().__init__('localization_monitor')
        p = self.declare_parameter
        self.ok_ratio = p('ok_ratio', 0.6).value
        self.lost_ratio = p('lost_ratio', 0.4).value
        self.lost_hold = p('lost_hold_s', 2.0).value
        self.max_std_xy = p('max_std_xy', 0.3).value
        self.max_std_yaw = p('max_std_yaw', 0.25).value
        self.tol = p('match_tolerance', 0.15).value
        self.rate = p('rate_hz', 4.0).value
        self.map = self.dist = None
        self.std_xy = self.std_yaw = -1.0
        self.low_since = None
        self.last_pub = -1e9
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl, 10)
        self.create_subscription(LaserScan, '/scan_filtered', self.on_scan, qos_profile_sensor_data)
        self.pub = self.create_publisher(LocalizationStatus, '/localization/status', 10)
        self.get_logger().info('localization_monitor ready')

    def on_map(self, m):
        data = np.array(m.data, np.int16).reshape(m.info.height, m.info.width)
        self.map = Grid(data, m.info.resolution, m.info.origin.position.x,
                        m.info.origin.position.y)
        self.dist = occupied_distance(self.map)

    def on_amcl(self, m):
        c = m.pose.covariance
        self.std_xy = math.sqrt(max(c[0], c[7], 0.0))
        self.std_yaw = math.sqrt(max(c[35], 0.0))

    def on_scan(self, scan):
        now = scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9
        if now - self.last_pub < 1.0 / self.rate:
            return
        self.last_pub = now
        st = LocalizationStatus()
        st.header.stamp, st.header.frame_id = scan.header.stamp, 'map'
        st.std_xy, st.std_yaw = float(self.std_xy), float(self.std_yaw)
        if self.map is None:
            st.state, st.reason, st.match_ratio = 'UNKNOWN', 'no map yet', -1.0
            self.pub.publish(st)
            return
        t = None
        try:
            t = self.tf_buffer.lookup_transform('map', scan.header.frame_id, scan.header.stamp,
                                                rclpy.duration.Duration(seconds=0.1))
        except tf2_ros.TransformException:
            try:   # TF a few ms behind the scan: use the latest transform if it is recent
                lt = self.tf_buffer.lookup_transform('map', scan.header.frame_id, rclpy.time.Time())
                age = now - (lt.header.stamp.sec + lt.header.stamp.nanosec * 1e-9)
                t = lt if age < 0.3 else None
            except tf2_ros.TransformException:
                t = None
        if t is None:
            self._bad(now, st, 'no recent map->laser transform', -1.0)
            return
        pose = (t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation))
        ratio, n = scan_match_ratio(scan.ranges, scan.angle_min, scan.angle_increment,
                                    scan.range_max, pose, self.map, self.dist, self.tol)
        if ratio is None:
            st.state, st.reason, st.match_ratio = 'DEGRADED', f'only {n} valid beams', -1.0
            self.pub.publish(st)
            return
        st.match_ratio = ratio
        cov_bad = (self.std_xy > self.max_std_xy) or (self.std_yaw > self.max_std_yaw)
        if ratio < self.lost_ratio:
            self._bad(now, st, f'scan matches map only {ratio:.2f}', ratio)
            return
        else:
            self.low_since = None
            if ratio < self.ok_ratio or cov_bad:
                st.state = 'DEGRADED'
                st.reason = f'scan match {ratio:.2f}' + (
                    f', AMCL std {self.std_xy:.2f} m / {self.std_yaw:.2f} rad' if cov_bad else '')
            else:
                st.state, st.reason = 'OK', f'scan match {ratio:.2f}'
        self.pub.publish(st)

    def _bad(self, now, st, reason, ratio):
        self.low_since = self.low_since if self.low_since is not None else now
        held = now - self.low_since
        st.match_ratio = float(ratio)
        st.state = 'LOST' if held >= self.lost_hold else 'DEGRADED'
        st.reason = f'{reason} (for {held:.1f} s)'
        self.pub.publish(st)


def main():
    rclpy.init()
    node = LocalizationMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
