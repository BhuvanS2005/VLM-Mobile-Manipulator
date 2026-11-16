"""Obstacle point clouds for Nav2 costmaps and the collision monitor.

- depth: builds a downsampled cloud from /depth_camera/depth_image + camera_info in the optical
  frame (gz's own /depth_camera/points uses X-forward coordinates but is labelled with the optical
  frame, so it cannot be used directly - verified in M3).
- lidar_3d: passes /lidar_3d/points through.
- scan: /scan -> /scan_filtered with beams that hit the robot itself set to +inf (the front laser
  sees the rims of the front wheels at (0.44, +-0.36) - measured in M3; unfiltered they stop the
  collision monitor and pollute SLAM/AMCL).
All: drop non-finite points and points on the robot itself (robot box in base_footprint), so the
robot's own arm/mast never appears as an obstacle. Clouds keep their sensor frame (correct
raytracing origin for clearing).
Publishes /obstacles/depth_points and /obstacles/lidar3d_points (sensor_msgs/PointCloud2).
"""
import numpy as np
import rclpy
import tf2_ros
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, LaserScan, PointCloud2, PointField
from sensor_msgs_py import point_cloud2 as pc2


def tf_matrix(t):
    q = t.transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    T = np.eye(4)
    T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    tr = t.transform.translation
    T[:3, 3] = [tr.x, tr.y, tr.z]
    return T


def make_cloud(header, pts):
    fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
              for i, n in enumerate('xyz')]
    return pc2.create_cloud(header, fields, pts.astype(np.float32))


class ObstacleCloud(Node):
    def __init__(self):
        super().__init__('obstacle_cloud')
        p = self.declare_parameter
        self.base = p('robot_frame', 'base_footprint').value
        self.robot_box = list(p('robot_box', [-0.50, 0.57, -0.42, 0.42, -0.10, 1.20]).value)
        self.step = p('depth_pixel_step', 4).value
        self.depth_range = list(p('depth_range', [0.3, 4.0]).value)
        self.depth_rate = p('depth_rate_hz', 5.0).value
        self.lidar_rate = p('lidar_rate_hz', 5.0).value
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.pub_depth = self.create_publisher(PointCloud2, '/obstacles/depth_points', 5)
        self.pub_lidar = self.create_publisher(PointCloud2, '/obstacles/lidar3d_points', 5)
        self.sync = ApproximateTimeSynchronizer(
            [Subscriber(self, Image, '/depth_camera/depth_image', qos_profile=qos_profile_sensor_data),
             Subscriber(self, CameraInfo, '/depth_camera/camera_info',
                        qos_profile=qos_profile_sensor_data)], queue_size=5, slop=0.05)
        self.sync.registerCallback(self.on_depth)
        self.create_subscription(PointCloud2, '/lidar_3d/points', self.on_lidar,
                                 qos_profile_sensor_data)
        self.pub_scan = self.create_publisher(LaserScan, '/scan_filtered', qos_profile_sensor_data)
        self.scan_margin = p('scan_self_margin', 0.03).value
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.last = {'depth': -1e9, 'lidar': -1e9}
        self.get_logger().info('obstacle_cloud ready')

    def _throttle(self, key, stamp, rate):
        t = stamp.sec + stamp.nanosec * 1e-9
        if t - self.last[key] < 1.0 / rate:
            return True
        self.last[key] = t
        return False

    def _not_robot(self, pts, frame, stamp, box=None):
        try:
            T = tf_matrix(self.tf_buffer.lookup_transform(
                self.base, frame, stamp, rclpy.duration.Duration(seconds=0.1)))
        except tf2_ros.TransformException:
            return None
        b = pts @ T[:3, :3].T + T[:3, 3]
        x0, x1, y0, y1, z0, z1 = box or self.robot_box
        inside = (b[:, 0] > x0) & (b[:, 0] < x1) & (b[:, 1] > y0) & (b[:, 1] < y1) & \
                 (b[:, 2] > z0) & (b[:, 2] < z1)
        return ~inside

    def on_depth(self, img, info):
        if self._throttle('depth', img.header.stamp, self.depth_rate):
            return
        d = np.frombuffer(img.data, np.float32).reshape(img.height, img.width)
        s = self.step
        vs, us = np.mgrid[0:img.height:s, 0:img.width:s]
        z = d[vs, us]
        ok = np.isfinite(z) & (z > self.depth_range[0]) & (z < self.depth_range[1])
        K = np.array(info.k).reshape(3, 3)
        z, u, v = z[ok], us[ok].astype(np.float64), vs[ok].astype(np.float64)
        pts = np.stack([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z], axis=1)
        keep = self._not_robot(pts, img.header.frame_id, img.header.stamp)
        if keep is None:
            return
        self.pub_depth.publish(make_cloud(img.header, pts[keep]))

    def on_scan(self, msg):
        r = np.array(msg.ranges, np.float32)
        a = msg.angle_min + msg.angle_increment * np.arange(len(r))
        pts = np.stack([r * np.cos(a), r * np.sin(a), np.zeros_like(r)], axis=1).astype(np.float64)
        finite = np.isfinite(r)
        pts[~finite] = 0.0
        m, b = self.scan_margin, self.robot_box
        keep = self._not_robot(pts, msg.header.frame_id, msg.header.stamp,
                               [b[0] - m, b[1] + m, b[2] - m, b[3] + m, b[4], b[5]])
        if keep is None:
            return
        r[finite & ~keep] = np.inf
        msg.ranges = r.tolist()
        self.pub_scan.publish(msg)

    def on_lidar(self, msg):
        if self._throttle('lidar', msg.header.stamp, self.lidar_rate):
            return
        pts = pc2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        pts = pts[np.isfinite(pts).all(axis=1)].astype(np.float64)
        keep = self._not_robot(pts, msg.header.frame_id, msg.header.stamp)
        if keep is None:
            return
        self.pub_lidar.publish(make_cloud(msg.header, pts[keep]))


def main():
    rclpy.init()
    node = ObstacleCloud()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
