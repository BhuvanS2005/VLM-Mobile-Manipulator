"""RGB-D object + surface perception node.

Subscribes to the RGB-D camera, segments red/blue/green objects, localises them in 3D with depth
and TF, tracks them over repeated observations and publishes:
  /perception/objects   mm_interfaces/DetectedObjectArray  (map frame)
  /perception/surfaces  mm_interfaces/DetectedSurfaceArray (map frame, destination candidates)
  /perception/debug_image sensor_msgs/Image (annotated, only computed when subscribed)
"""
import math
import time

import numpy as np
import rclpy
import tf2_ros
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Point, Vector3
from message_filters import ApproximateTimeSynchronizer, Subscriber
from mm_interfaces.msg import (DetectedObject, DetectedObjectArray, DetectedSurface,
                               DetectedSurfaceArray)
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from perception import vision
from perception.held_filter import HeldFilter, dist_to_path
from perception.tracker import Tracker


def _tf_to_matrix(t):
    q = t.transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    T = np.eye(4)
    T[:3, :3] = R
    tr = t.transform.translation
    T[:3, 3] = [tr.x, tr.y, tr.z]
    return T


def _stamp(sec):
    return TimeMsg(sec=int(sec), nanosec=int((sec % 1) * 1e9))


class ObjectPerception(Node):
    def __init__(self):
        super().__init__('object_perception')
        p = self.declare_parameter
        self.cfg = {
            'image_topic': p('image_topic', '/depth_camera/image').value,
            'depth_topic': p('depth_topic', '/depth_camera/depth_image').value,
            'info_topic': p('info_topic', '/depth_camera/camera_info').value,
            'target_frame': p('target_frame', 'map').value,
            'robot_frame': p('robot_frame', 'base_footprint').value,
            'robot_box': list(p('robot_box', [-0.55, 0.6, -0.45, 0.45, -0.05, 1.3]).value),
            'process_rate_hz': p('process_rate_hz', 4.0).value,
            'min_depth': p('min_depth', 0.25).value, 'max_depth': p('max_depth', 4.0).value,
            'tf_timeout_s': p('tf_timeout_s', 0.2).value,
            'motion_max_rot': p('motion_max_rot', 0.15).value,
            'motion_max_lin': p('motion_max_lin', 0.15).value,
            'colors': list(p('colors', ['red', 'blue', 'green']).value),
            'min_blob_px': p('min_blob_px', 40).value,
            'min_valid_depth_fraction': p('min_valid_depth_fraction', 0.5).value,
            'bottle_min_height': p('bottle_min_height', 0.18).value,
            'neck_width_ratio': p('neck_width_ratio', 0.65).value,
            'box_cyl_height_split': p('box_cyl_height_split', 0.11).value,
            'cylinder_radius_range': list(p('cylinder_radius_range', [0.015, 0.05]).value),
            'assoc_distance': p('assoc_distance', 0.15).value,
            'history': p('history', 20).value,
            'absence_timeout_s': p('absence_timeout_s', 3.0).value,
            'occlusion_margin': p('occlusion_margin', 0.15).value,
            'surface_z_range': list(p('surface_z_range', [0.2, 1.0]).value),
            'surface_cell': p('surface_cell', 0.05).value,
            'surface_min_area': p('surface_min_area', 0.06).value,
            'surface_min_width': p('surface_min_width', 0.2).value,
            'surface_max_vertical_fraction': p('surface_max_vertical_fraction', 0.4).value,
            'surface_z_tol': p('surface_z_tol', 0.012).value,
            'surface_assoc_distance': p('surface_assoc_distance', 0.6).value,
            'surface_absence_timeout_s': p('surface_absence_timeout_s', 4.0).value,
            'surface_types': list(p('surface_types', ['placement_area', 'table', 'shelf']).value),
        }
        for c in self.cfg['colors']:
            self.cfg[f'{c}_ranges'] = list(p(f'{c}_ranges', [0.0, 0.0, 0.0, 0.0]).value)
        for s in self.cfg['surface_types']:
            self.cfg[f'{s}_hsv'] = list(p(f'{s}_hsv', [0.0, 0.0, 0.0, 0.0]).value)

        self.objects = Tracker(self.cfg['assoc_distance'], self.cfg['history'],
                               self.cfg['absence_timeout_s'])
        self.surfaces = Tracker(self.cfg['surface_assoc_distance'], 5,
                                self.cfg['surface_absence_timeout_s'], id_prefix='surface_')
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        # which track is in the gripper (grasp server); expires if the messages stop
        self.held = HeldFilter(p('held_ttl_s', 3.0).value)
        self.held_radius = p('held_radius_m', 0.12).value          # obs centre -> TCP
        self.near_gripper_diag_m = p('near_gripper_diag_m', 0.30).value
        self.ignore_type_near_gripper_m = p('ignore_type_near_gripper_m', 0.0).value
        self.busy_path_radius = p('busy_path_radius_m', 0.25).value
        self.surface_merge_dist = p('surface_merge_dist_m', 0.30).value
        # two same-colour object tracks closer than this are ONE object (smallest object is 0.06 m
        # wide, so two real objects' centres are >= 0.06 m apart); M13: a partly occluded red bottle
        # was tracked twice, 2 cm apart, and identity became "ambiguous"
        self.object_merge_dist = p('object_merge_dist_m', 0.045).value
        self.tcp_offset = p('tcp_offset', 0.126).value
        self.last_near_log = -1e9
        self.tcp_src = {'stamp': 0, 'latest': 0, 'none': 0}
        self.create_subscription(String, '/manipulation/held',
                                 lambda m: self.held.on_message(m.data, self._clock_now()), 10)
        self.pub_obj = self.create_publisher(DetectedObjectArray, '/perception/objects', 10)
        self.pub_surf = self.create_publisher(DetectedSurfaceArray, '/perception/surfaces', 10)
        self.pub_dbg = self.create_publisher(Image, '/perception/debug_image', 2)
        subs = [Subscriber(self, Image, self.cfg['image_topic'], qos_profile=qos_profile_sensor_data),
                Subscriber(self, Image, self.cfg['depth_topic'], qos_profile=qos_profile_sensor_data),
                Subscriber(self, CameraInfo, self.cfg['info_topic'],
                           qos_profile=qos_profile_sensor_data)]
        self.sync = ApproximateTimeSynchronizer(subs, queue_size=5, slop=0.05)
        self.sync.registerCallback(self.on_frame)
        self.last_proc = -1e9
        # display-only debug stream (website camera panel): every camera frame, capped, with the
        # latest boxes; only computed while someone subscribes; failures never touch perception
        self.last_dbg = []
        self.last_dbg_pub = -1e9
        self.debug_rate = p('debug_image_rate_hz', 8.0).value
        self.get_logger().info('object_perception ready')

    # -------------------------------------------------------------- helpers
    def _clock_now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _lookup(self, target, source, stamp):
        try:
            t = self.tf_buffer.lookup_transform(
                target, source, stamp, rclpy.duration.Duration(seconds=self.cfg['tf_timeout_s']))
            return _tf_to_matrix(t)
        except tf2_ros.TransformException as e:
            self.get_logger().debug(f'TF {source}->{target}: {e}')   # frame skipped
            return None

    def _camera_still(self, frame, stamp, T_now, dt=0.2):
        """True if the camera moved less than motion_max_rot/lin over the last dt (sim) seconds."""
        now = rclpy.time.Time.from_msg(stamp)
        if now.nanoseconds < dt * 1e9:          # just after sim start: no history yet
            return False                        # (M6: subtracting made a negative time -> crash)
        t = now - rclpy.duration.Duration(seconds=dt)
        try:
            T_prev = _tf_to_matrix(self.tf_buffer.lookup_transform(self.cfg['target_frame'], frame, t))
        except tf2_ros.TransformException:
            return False
        R = T_prev[:3, :3].T @ T_now[:3, :3]
        ang = math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2)))
        lin = np.linalg.norm(T_now[:3, 3] - T_prev[:3, 3])
        return ang / dt <= self.cfg['motion_max_rot'] and lin / dt <= self.cfg['motion_max_lin']

    def _visibility_fn(self, T_cam_world, K, depth):
        def vis(p_world):
            r = vision.project(T_cam_world, K, np.asarray(p_world, float), depth.shape)
            if r is None or r[2] > self.cfg['max_depth']:
                return 'out_of_view'
            u, v, zc = r
            h, w = depth.shape
            if not (8 <= u < w - 8 and 8 <= v < h - 8):
                return 'out_of_view'
            patch = depth[max(0, int(v) - 2):int(v) + 3, max(0, int(u) - 2):int(u) + 3]
            patch = patch[np.isfinite(patch)]
            if patch.size == 0:
                return 'occluded'          # no depth there: cannot claim absence
            if np.median(patch) < zc - self.cfg['occlusion_margin']:
                return 'occluded'
            return 'visible'
        return vis

    # -------------------------------------------------------------- main callback
    def on_frame(self, img, dmsg, info):
        now = img.header.stamp.sec + img.header.stamp.nanosec * 1e-9
        self._debug_frame(img, now)
        if now - self.last_proc < 1.0 / self.cfg['process_rate_hz']:
            return
        self.last_proc = now
        rgb = np.frombuffer(img.data, np.uint8).reshape(img.height, img.width, 3)
        if rgb.max() == 0:                  # first frames from the renderer can be black
            self.publish(img.header.stamp, now)   # heartbeat: tracks unchanged (last_seen kept)
            return
        depth = np.frombuffer(dmsg.data, np.float32).reshape(dmsg.height, dmsg.width)
        K = np.array(info.k).reshape(3, 3)
        T_w_c = self._lookup(self.cfg['target_frame'], img.header.frame_id, img.header.stamp)
        T_r_c = self._lookup(self.cfg['robot_frame'], img.header.frame_id, img.header.stamp)
        if T_w_c is None or T_r_c is None:
            # frame skipped (TF not yet available at the image stamp, e.g. while the base moves):
            # still publish the tracks as a heartbeat; every track keeps its own last_seen time
            self.publish(img.header.stamp, now)
            return
        T_c_w = np.linalg.inv(T_w_c)
        still = self._camera_still(img.header.frame_id, img.header.stamp, T_w_c)
        cam_pos = T_w_c[:3, 3]
        color_ranges = {c: self.cfg[f'{c}_ranges'] for c in self.cfg['colors']}
        blobs, hsv = vision.find_blobs(rgb, color_ranges, self.cfg['min_blob_px'])

        held_id = self.held.active(self._clock_now())
        arm_busy, busy_work = self.held.busy(self._clock_now())
        T_w_g = self._lookup(self.cfg['target_frame'], 'gripper_base_link', img.header.stamp)
        if T_w_g is None:
            # the arm's TF at the exact image stamp is often not there yet (M11: d_tcp=None let
            # fragments through): base pose at the image stamp + the arm's latest base->gripper
            T_r_g = self._lookup(self.cfg['robot_frame'], 'gripper_base_link', rclpy.time.Time())
            if T_r_g is not None:
                T_w_g = T_w_c @ np.linalg.inv(T_r_c) @ T_r_g
                self.tcp_src['latest'] += 1
            else:
                self.tcp_src['none'] += 1
        else:
            self.tcp_src['stamp'] += 1
        tcp = (T_w_g @ np.array([0.0, 0.0, self.tcp_offset, 1.0]))[:3] if T_w_g is not None else None
        if sum(self.tcp_src.values()) % 200 == 0:
            self.get_logger().info(f'gripper TF source counts: {dict(self.tcp_src)}')
        obs, dbg = [], []
        for b in blobs:
            pts_c, frac = vision.blob_points(b, depth, K, self.cfg['min_depth'], self.cfg['max_depth'])
            if pts_c is None or frac < self.cfg['min_valid_depth_fraction']:
                if pts_c is None and frac == 0.0 and b.area >= self.cfg['min_blob_px']:
                    # visible colour blob without usable depth: report, never localise
                    self.objects.mark_depth_missing(b.color, now)
                    dbg.append((b, 'no depth'))
                continue
            inside_robot = vision.in_box(vision.transform(T_r_c, pts_c), self.cfg['robot_box'])
            if inside_robot.mean() > 0.5:
                continue
            pts_w = vision.transform(T_w_c, pts_c[~inside_robot])
            if len(pts_w) < 10:
                continue
            otype, scores, centre, size, feats = vision.classify_object(pts_w, cam_pos, self.cfg)
            d_tcp = float(np.linalg.norm(np.asarray(centre) - tcp)) if tcp is not None else None
            near = d_tcp is not None and d_tcp < self.held_radius
            d_path = dist_to_path(centre, tcp, busy_work) if (tcp is not None and arm_busy) else None
            busy_here = (d_path is not None and d_path < self.busy_path_radius) or (
                held_id is not None and d_tcp is not None and d_tcp < self.busy_path_radius)
            no_vote = (near and held_id is not None) or busy_here or (
                d_tcp is not None and d_tcp < self.ignore_type_near_gripper_m) or (
                d_path is not None and d_path < self.busy_path_radius)
            obs.append({'key': b.color, 'name': f'{b.color}_obj', 'position': centre,
                        'position_reliable': still,
                        'type': otype, 'color_conf': b.color_conf, 'depth_valid': True,
                        'near_gripper': near, 'no_type_vote': no_vote, 'no_new_track': busy_here,
                        'diag': f'arm_busy={arm_busy} held={held_id or "-"} '
                                f'd_tcp={d_tcp if d_tcp is None else round(d_tcp, 3)} still={still}',
                        'raw': {'size': size, 'feats': feats, 'scores': scores}})
            if d_tcp is not None and d_tcp < self.near_gripper_diag_m and \
                    time.monotonic() - self.last_near_log > 1.0:
                self.last_near_log = time.monotonic()
                self.get_logger().info(f'near-gripper obs: {b.color} {otype} d_tcp={d_tcp:.3f} '
                                       f'held={held_id or "-"} arm_busy={arm_busy} '
                                       f'type_vote={"no" if no_vote else "yes"}')
            dbg.append((b, f'{b.color} {otype}'))
        rel = self.held.pop_release()
        if rel is not None:
            ok = self.objects.relocate(rel[0], rel[1], now)
            self.get_logger().info(f'released {rel[0]} at ({rel[1][0]:.2f}, {rel[1][1]:.2f}, '
                                   f'{rel[1][2]:.2f}): track moved={ok}')
        before = set(self.objects.tracks)
        self.objects.update(now, obs, self._visibility_fn(T_c_w, K, depth), held_id=held_id)
        for kept, gone in self.objects.merge_duplicates(self.object_merge_dist):
            self.get_logger().info(f'object track {gone} merged into {kept} (same colour, same place)')
        for tid in set(self.objects.tracks) - before:          # every new object track, with context
            if tid not in self.objects.tracks:
                continue
            t = self.objects.tracks[tid]
            src = next((o for o in obs if o['key'] == t.key and
                        np.linalg.norm(np.asarray(o['position']) - t.position) < 1e-6), None)
            self.get_logger().info(f'new track {tid} at ({t.position[0]:.2f}, {t.position[1]:.2f}, '
                                   f'{t.position[2]:.2f}) type {src["type"] if src else "?"} '
                                   f'{src["diag"] if src else ""}')

        # surfaces from a subsampled cloud (every 4th pixel)
        vs, us = np.mgrid[0:depth.shape[0]:4, 0:depth.shape[1]:4]
        d = depth[vs, us]
        ok = np.isfinite(d) & (d > self.cfg['min_depth']) & (d < self.cfg['max_depth'])
        pc = vision.backproject(us[ok].astype(float), vs[ok].astype(float), d[ok], K)
        not_robot = ~vision.in_box(vision.transform(T_r_c, pc), self.cfg['robot_box'])
        pw = vision.transform(T_w_c, pc[not_robot])
        hsv_px = hsv[vs[ok], us[ok]][not_robot]
        surf_obs = [{'key': s.surface_type, 'name': s.surface_type, 'position': s.center,
                     'depth_valid': True, 'raw': s}
                    for s in vision.find_surfaces(pw, hsv_px, self.cfg)]
        matched = self.surfaces.update(now, surf_obs, self._visibility_fn(T_c_w, K, depth))
        for kept, gone in self.surfaces.merge_duplicates(self.surface_merge_dist):
            matched.discard(gone)
            self.get_logger().info(f'surface {gone} merged into {kept} (same type, same place)')
        # surfaces are static furniture: keep the geometry of the most complete recent view,
        # but always take free-space info from views at least 70 % as complete
        for tid in matched:
            t = self.surfaces.tracks.get(tid)
            if t is None:
                continue
            best = getattr(t, 'best_obs', None)
            if best is None or t.last_obs.area >= 0.7 * best.area:
                t.best_obs = t.last_obs if best is None or t.last_obs.area >= best.area else \
                    vision.SurfaceObservation(**{**best.__dict__,
                                                 'free_fraction': t.last_obs.free_fraction,
                                                 'free_spot': t.last_obs.free_spot,
                                                 'free_spot_radius': t.last_obs.free_spot_radius})

        self.publish(img.header.stamp, now)
        self.last_dbg = [(b.bbox, label) for b, label in dbg]

    # -------------------------------------------------------------- output
    def publish(self, stamp, now):
        frame = self.cfg['target_frame']
        arr = DetectedObjectArray()
        arr.header.stamp, arr.header.frame_id = stamp, frame
        for t in self.objects.tracks.values():
            m = DetectedObject()
            m.header.stamp, m.header.frame_id = _stamp(t.last_seen), frame
            m.id, m.object_type, m.color = t.id, t.object_type, t.key
            m.type_confidence = float(t.type_confidence)
            m.color_confidence = float(t.color_confidence)
            m.confidence = float(m.type_confidence * m.color_confidence)
            p = t.position
            m.position = Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))
            size = (t.last_obs or {}).get('size', np.zeros(3))
            m.size = Vector3(x=float(size[0]), y=float(size[1]), z=float(size[2]))
            std = t.position_std
            m.position_std = float(std) if np.isfinite(std) else 1e3
            m.n_observations = t.n_obs
            m.first_seen, m.last_seen = _stamp(t.first_seen), _stamp(t.last_seen)
            m.depth_valid, m.in_view = bool(t.depth_valid), bool(t.in_view)
            arr.objects.append(m)
        self.pub_obj.publish(arr)

        sarr = DetectedSurfaceArray()
        sarr.header.stamp, sarr.header.frame_id = stamp, frame
        for t in self.surfaces.tracks.values():
            s = getattr(t, 'best_obs', None) or t.last_obs
            m = DetectedSurface()
            m.header.stamp, m.header.frame_id = _stamp(t.last_seen), frame
            m.id, m.surface_type, m.color = t.id, t.key, s.color
            p = s.center
            m.center = Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))
            m.size = Vector3(x=float(s.size[0]), y=float(s.size[1]), z=0.0)
            m.area, m.free_fraction = float(s.area), float(s.free_fraction)
            m.free_spot = Point(x=float(s.free_spot[0]), y=float(s.free_spot[1]),
                                z=float(s.free_spot[2]))
            m.free_spot_radius = float(s.free_spot_radius)
            m.confidence = float(min(1.0, t.n_obs / 5.0))
            m.n_observations = t.n_obs
            m.first_seen, m.last_seen = _stamp(t.first_seen), _stamp(t.last_seen)
            m.in_view = bool(t.in_view)
            sarr.surfaces.append(m)
        self.pub_surf.publish(sarr)

    def _debug_frame(self, img, now):
        try:
            if self.pub_dbg.get_subscription_count() == 0 or \
                    now - self.last_dbg_pub < 1.0 / self.debug_rate:
                return
            self.last_dbg_pub = now
            rgb = np.frombuffer(img.data, np.uint8).reshape(img.height, img.width, 3)
            self.publish_debug(img, rgb, self.last_dbg)
        except Exception as e:      # noqa: BLE001 - display path must never break perception
            self.get_logger().warn(f'debug image skipped: {e}', throttle_duration_sec=10.0)

    def publish_debug(self, img, rgb, dbg):
        import cv2
        out = rgb.copy()
        for bbox, label in dbg:
            x, y, w, h = bbox
            cv2.rectangle(out, (x, y), (x + w, y + h), (255, 255, 0), 2)
            cv2.putText(out, label, (x, max(10, y - 3)), cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                        (255, 255, 0), 1)
        m = Image()
        m.header, m.height, m.width, m.encoding = img.header, img.height, img.width, 'rgb8'
        m.step = img.width * 3
        m.data = out.tobytes()
        self.pub_dbg.publish(m)


def main():
    rclpy.init()
    node = ObjectPerception()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
