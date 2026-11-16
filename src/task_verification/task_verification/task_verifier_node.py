"""/verification/verify_task: checks a parsed task against live perception (object, destination,
identity). Collects fresh observations for a configurable window before a negative decision."""
import json
import math
import threading
import time

import tf2_ros

import rclpy
from mm_interfaces.msg import DetectedObjectArray, DetectedSurfaceArray
from mm_interfaces.srv import VerifyTask
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from task_verification.verifier import Result, verify


def _sec(t):
    return t.sec + t.nanosec * 1e-9


def obj_dict(o):
    return {'id': o.id, 'object_type': o.object_type, 'color': o.color,
            'type_confidence': o.type_confidence, 'color_confidence': o.color_confidence,
            'confidence': o.confidence, 'x': o.position.x, 'y': o.position.y, 'z': o.position.z,
            'position_std': o.position_std, 'n_observations': o.n_observations,
            'last_seen': _sec(o.last_seen), 'first_seen': _sec(o.first_seen),
            'depth_valid': o.depth_valid, 'in_view': o.in_view}


def surf_dict(s):
    return {'id': s.id, 'surface_type': s.surface_type, 'x': s.center.x, 'y': s.center.y,
            'z': s.center.z, 'sx': s.size.x, 'sy': s.size.y, 'area': s.area, 'free_fraction': s.free_fraction,
            'free_spot': [s.free_spot.x, s.free_spot.y, s.free_spot.z],
            'free_spot_radius': s.free_spot_radius, 'n_observations': s.n_observations,
            'last_seen': _sec(s.last_seen), 'in_view': s.in_view}


class TaskVerifier(Node):
    def __init__(self):
        super().__init__('task_verifier')
        p = self.declare_parameter
        self.window = p('observation_window_s', 3.0).value
        self.perception_timeout = p('perception_timeout_s', 2.0).value
        self.cfg = {
            'object': {k: p(f'object.{k}', v).value for k, v in {
                'min_observations': 5, 'min_type_confidence': 0.7, 'min_color_confidence': 0.6,
                'max_position_std': 0.06, 'max_age_s': 120.0, 'competitor_max_age_s': 120.0,
                'memory_max_age_s': 1800.0}.items()},
            'destination': {k: p(f'destination.{k}', v).value for k, v in {
                'types': ['placement_area', 'table', 'shelf'], 'min_observations': 3,
                'max_age_s': 600.0, 'min_area': 0.15, 'height_range': [0.25, 0.80],
                'min_free_radius': 0.06}.items()},
            'place_spot': {k: p(f'place_spot.{k}', v).value for k, v in {
                'place_radius': 0.035, 'object_gap': 0.03, 'finger_half_span': 0.074,
                'finger_gap': 0.02, 'lateral_margin': 0.05, 'inset': 0.15, 'step': 0.05,
                'end_margin': 0.15}.items()},
        }
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.lock = threading.Lock()
        self.objects, self.surfaces = [], []
        self.last_obj_rx = self.last_surf_rx = None
        sub_group = ReentrantCallbackGroup()
        self.create_subscription(DetectedObjectArray, '/perception/objects', self.on_objects, 10,
                                 callback_group=sub_group)
        self.create_subscription(DetectedSurfaceArray, '/perception/surfaces', self.on_surfaces, 10,
                                 callback_group=sub_group)
        self.create_service(VerifyTask, '/verification/verify_task', self.on_verify,
                            callback_group=MutuallyExclusiveCallbackGroup())
        self.get_logger().info(f'task_verifier ready: {self.cfg}')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_objects(self, msg):
        with self.lock:
            self.objects = [obj_dict(o) for o in msg.objects]
            self.last_obj_rx = self.now()

    def on_surfaces(self, msg):
        with self.lock:
            self.surfaces = [surf_dict(s) for s in msg.surfaces]
            self.last_surf_rx = self.now()

    def _evaluate(self, task, scope):
        with self.lock:
            objs, surfs, rx = list(self.objects), list(self.surfaces), self.last_obj_rx
        now = self.now()
        if rx is None or now - rx > self.perception_timeout:
            r = Result('PERCEPTION_UNAVAILABLE', 'Perception data is not available, so the task '
                                                 'cannot be verified. Please try again.',
                       reasons=['no recent /perception/objects'])
            return r, Result('NOT_REQUIRED'), r, objs, surfs
        return (*verify(task, objs, surfs, now, self.cfg, scope,
                        {'robot_pose': self.robot_pose()}), objs, surfs)

    def robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        except tf2_ros.TransformException:
            return None
        q = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def on_verify(self, req, res):
        try:
            task = json.loads(req.task_json)
        except json.JSONDecodeError as e:
            res.valid, res.needs_user, res.message = False, False, f'invalid task json: {e}'
            res.object_status = res.destination_status = 'ERROR'
            return res
        scope = req.scope or 'all'
        window = req.observation_window_s or self.window
        start = self.now()
        # positive decisions may return early; negative ones wait for the full window of fresh data
        while True:
            obj, dst, summary, objs, surfs = self._evaluate(task, scope)
            elapsed = self.now() - start
            if summary.ok or summary.status == 'PERCEPTION_UNAVAILABLE' and elapsed > window \
                    or elapsed >= window:
                break
            time.sleep(0.1)
        res.valid = summary.ok
        res.needs_user = summary.state == 'WAITING_FOR_USER'
        res.object_status, res.destination_status = obj.status, dst.status
        res.object_id, res.destination_id = obj.id, dst.id
        res.message = summary.message
        res.details_json = json.dumps({
            'object': obj.as_dict(), 'destination': dst.as_dict(), 'state': summary.state,
            'scope': scope, 'window_s': window, 'time': self.now(),
            'objects': objs, 'surfaces': surfs})
        self.get_logger().info(f'verify[{scope}] {task.get("target_object")} -> '
                               f'{obj.status}/{dst.status}: {summary.message}')
        return res


def main():
    rclpy.init()
    node = TaskVerifier()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
