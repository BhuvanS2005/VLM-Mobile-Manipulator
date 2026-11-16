"""Grasp server: /manipulation/pick and /manipulation/place (mm_interfaces actions).

Pipeline (pick): fresh perceived object (map) -> base_footprint -> grasp pose (level tool, TCP at
the object's centre axis, `grasp_height` above its bottom) -> planar IK -> MoveIt plans a collision-
aware joint-space move to the pre-grasp (planning scene = perceived support surface + objects) ->
straight approach (IK waypoints, each validated by MoveIt /check_state_validity) -> close gripper ->
verify grasp from finger positions -> attach object in the scene -> straight lift (validated) ->
re-check fingers -> MoveIt move to the carry pose. Bounded retries (max_retries) on grasp failure.
Place: surface -> place point (inset from the edge facing the robot) -> MoveIt above it -> straight
lower -> open -> detach -> straight retreat -> MoveIt to the observe pose -> verify the placement with
FRESH perception (same colour/type, on the surface, upright height, near the intended point).
Real Gazebo contacts only: nothing is teleported.
"""
import math
import threading
import time

import numpy as np
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
import rclpy
import tf2_ros
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Point, Pose
from mm_interfaces.action import Pick, Place
from mm_interfaces.msg import DetectedObjectArray, DetectedSurfaceArray
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject, Constraints,
                             JointConstraint, MotionPlanRequest, PlanningOptions, PlanningScene,
                             RobotState)
from moveit_msgs.srv import ApplyPlanningScene, GetStateValidity
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from trajectory_msgs.msg import JointTrajectoryPoint

from manipulation.held_flag import HeldFlag
from manipulation.kinematics import ARM_JOINTS, PlanarArm
from navigation.geometry import required_clearance

GRIPPER = ['gripper_left_finger_joint', 'gripper_right_finger_joint']
# wall-clock waits must cover sim-time motions at a real-time factor down to MIN_RTF (measured ~0.5-0.6;
# M5: a 90 s wall wait expired while a MoveIt execution was still running and later SUCCEEDED)
MIN_RTF = 0.4
LEVEL = math.pi / 2           # tool z axis pointing along the robot's +x
OBJ_DIMS = {'bottle': (0.033, 0.25), 'cylinder': (0.03, 0.12), 'box': (0.035, 0.10)}  # radius, height


def _sec(t):
    return t.sec + t.nanosec * 1e-9


def _tf_matrix(t):
    q = t.transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    T = np.eye(4)
    T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    T[:3, 3] = [t.transform.translation.x, t.transform.translation.y, t.transform.translation.z]
    return T


class Fail(Exception):
    def __init__(self, code, msg):
        super().__init__(msg)
        self.code = code


class GraspServer(Node):
    def __init__(self):
        super().__init__('grasp_server')
        p = self.declare_parameter
        self.cfg = {k: p(k, v).value for k, v in {
            'tcp_offset': 0.126, 'grasp_height': 0.15, 'pre_grasp_back': 0.08, 'lift': 0.10,
            'carry_xz': [0.45, 0.66], 'place_clearance': 0.01, 'place_inset': 0.15,
            'gripper_open': 0.04, 'gripper_close': 0.0, 'min_grip': 0.004, 'max_grip': 0.035,
            'max_lateral_error': 0.02, 'max_target_age_s': 2.0, 'max_retries': 2,
            'linear_speed': 0.03, 'observe_pose': [-0.23, -1.16, 0.35, 1.45],
            'place_verify_timeout_s': 15.0, 'place_tolerance': 0.06}.items()}
        self.spot_cfg = {k: p(f'place_spot.{k}', v).value for k, v in {
            'place_radius': 0.035, 'object_gap': 0.03, 'finger_half_span': 0.074,
            'finger_gap': 0.02, 'lateral_margin': 0.05, 'inset': 0.15, 'step': 0.05,
            'end_margin': 0.15}.items()}
        urdf = p('robot_description', '').value
        self.arm = PlanarArm(urdf, tcp_offset=self.cfg['tcp_offset'])
        cb = ReentrantCallbackGroup()
        self.objects, self.surfaces, self.joints = {}, {}, {}
        self.create_subscription(DetectedObjectArray, '/perception/objects',
                                 lambda m: setattr(self, 'objects', {o.id: o for o in m.objects}),
                                 10, callback_group=cb)
        self.create_subscription(DetectedSurfaceArray, '/perception/surfaces',
                                 lambda m: setattr(self, 'surfaces', {s.id: s for s in m.surfaces}),
                                 10, callback_group=cb)
        self.create_subscription(JointState, '/joint_states',
                                 lambda m: self.joints.update(zip(m.name, m.position)), 20,
                                 callback_group=cb)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.move_group = ActionClient(self, MoveGroup, '/move_action', callback_group=cb)
        self.arm_fjt = ActionClient(self, FollowJointTrajectory,
                                    '/arm_controller/follow_joint_trajectory', callback_group=cb)
        self.grip_fjt = ActionClient(self, FollowJointTrajectory,
                                     '/gripper_controller/follow_joint_trajectory', callback_group=cb)
        self.validity = self.create_client(GetStateValidity, '/check_state_validity',
                                           callback_group=cb)
        self.apply_scene = self.create_client(ApplyPlanningScene, '/apply_planning_scene',
                                              callback_group=cb)
        self.busy = threading.Lock()
        self.held = None                    # dict(color, type, radius, height, grasp_dz)
        self.attached_id = None             # object attached to the gripper in MoveIt's scene
        # which perception track is in the gripper -> perception ignores its type votes
        self.held_flag = HeldFlag()
        self.pub_held = self.create_publisher(
            String, '/manipulation/held',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.publish_held()
        self.create_timer(1.0, self.publish_held)
        ActionServer(self, Pick, '/manipulation/pick', self.exec_pick,
                     goal_callback=lambda _: GoalResponse.REJECT if self.busy.locked()
                     else GoalResponse.ACCEPT,
                     cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=cb)
        ActionServer(self, Place, '/manipulation/place', self.exec_place,
                     goal_callback=lambda _: GoalResponse.REJECT if self.busy.locked()
                     else GoalResponse.ACCEPT,
                     cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=cb)
        self.get_logger().info('grasp_server ready (planar IK + MoveIt move_group)')

    # ================================================================ low-level helpers
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _wait(self, fut, timeout):
        done = threading.Event()
        fut.add_done_callback(lambda _: done.set())
        return fut.result() if done.wait(timeout) else None

    def q_arm(self):
        return [self.joints.get(j, 0.0) for j in ARM_JOINTS]

    def to_base(self, x, y, z, frame='map'):
        t = self.tf_buffer.lookup_transform('base_footprint', frame, rclpy.time.Time(),
                                            rclpy.duration.Duration(seconds=1.0))
        return (_tf_matrix(t) @ np.array([x, y, z, 1.0]))[:3]

    def to_map(self, p):
        t = self.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time(),
                                            rclpy.duration.Duration(seconds=1.0))
        return (_tf_matrix(t) @ np.array([*p, 1.0]))[:3]

    def robot_state(self, q_arm=None, grip=None):
        js = JointState()
        names = list(ARM_JOINTS) + GRIPPER
        q = list(q_arm if q_arm is not None else self.q_arm())
        g = grip if grip is not None else [self.joints.get(j, 0.0) for j in GRIPPER]
        js.name, js.position = names, [float(v) for v in q + list(g)]
        return RobotState(joint_state=js, is_diff=True)

    def state_valid(self, q, grip=None):
        if not self.validity.wait_for_service(timeout_sec=5.0):
            raise Fail('PLAN_FAILED', 'check_state_validity not available')
        req = GetStateValidity.Request(robot_state=self.robot_state(q, grip), group_name='arm')
        r = self._wait(self.validity.call_async(req), 10.0)
        if r is None:
            raise Fail('PLAN_FAILED', 'check_state_validity timed out')
        return r.valid, [f'{c.contact_body_1}<->{c.contact_body_2}' for c in r.contacts][:4]

    def fjt(self, client, names, points, timeout):
        if not client.wait_for_server(timeout_sec=10.0):
            raise Fail('PLAN_FAILED', f'{client._action_name} not available')
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = names
        g.trajectory.points = points
        h = self._wait(client.send_goal_async(g), 10.0)
        if h is None or not h.accepted:
            raise Fail('PLAN_FAILED', 'trajectory rejected')
        r = self._wait(h.get_result_async(), timeout)
        if r is None:
            raise Fail('PLAN_FAILED', 'trajectory timed out')
        return r.result.error_code

    def gripper(self, pos, sec=2.5):
        pt = JointTrajectoryPoint(positions=[float(pos), float(pos)],
                                  time_from_start=Duration(sec=int(sec), nanosec=int((sec % 1) * 1e9)))
        self.fjt(self.grip_fjt, GRIPPER, [pt], sec / MIN_RTF + 20)
        time.sleep(0.5)
        return [self.joints.get(j, 0.0) for j in GRIPPER]

    def move_joints(self, q, what):
        """Collision-aware joint-space move planned and executed by MoveIt move_group."""
        if not self.move_group.wait_for_server(timeout_sec=10.0):
            raise Fail('PLAN_FAILED', 'move_group not available')
        req = MotionPlanRequest(group_name='arm', num_planning_attempts=3, allowed_planning_time=5.0,
                                max_velocity_scaling_factor=0.5, max_acceleration_scaling_factor=0.5)
        req.start_state.is_diff = True
        c = Constraints()
        for name, v in zip(ARM_JOINTS, q):
            c.joint_constraints.append(JointConstraint(joint_name=name, position=float(v),
                                                       tolerance_above=0.005, tolerance_below=0.005,
                                                       weight=1.0))
        req.goal_constraints = [c]
        goal = MoveGroup.Goal(request=req, planning_options=PlanningOptions(plan_only=False))
        h = self._wait(self.move_group.send_goal_async(goal), 10.0)
        if h is None or not h.accepted:
            raise Fail('PLAN_FAILED', f'{what}: move_group rejected the goal')
        r = self._wait(h.get_result_async(), 300.0)
        if r is None or r.result.error_code.val != 1:
            code = r.result.error_code.val if r else 'timeout'
            raise Fail('PLAN_FAILED', f'{what}: MoveIt planning/execution failed (code {code})')
        err = max(abs(a - b) for a, b in zip(self.q_arm(), q))
        if err > 0.03:
            raise Fail('PLAN_FAILED', f'{what}: arm off target by {err:.3f} rad after execution')

    def linear(self, start_xz, end_xz, what, grip=None):
        """Straight TCP segment: IK waypoints, every state validated by MoveIt, then executed."""
        path = self.arm.line(start_xz, end_xz, LEVEL, self.q_arm())
        if path is None:
            raise Fail('OUT_OF_REACH', f'{what}: no continuous IK along the segment')
        for q in path[::3] + [path[-1]]:
            ok, contacts = self.state_valid(q, grip)
            if not ok:
                raise Fail('PLAN_FAILED', f'{what}: waypoint in collision {contacts}')
        dist = math.hypot(end_xz[0] - start_xz[0], end_xz[1] - start_xz[1])
        T = max(1.0, dist / self.cfg['linear_speed'])
        pts = []
        for i, q in enumerate(path):
            t = T * (i + 1) / len(path)
            pts.append(JointTrajectoryPoint(positions=[float(v) for v in q],
                                            time_from_start=Duration(sec=int(t),
                                                                     nanosec=int((t % 1) * 1e9))))
        code = self.fjt(self.arm_fjt, ARM_JOINTS, pts, T / MIN_RTF + 30)
        if code != 0:
            raise Fail('PLAN_FAILED', f'{what}: execution error {code}')

    # ---------------------------------------------------------------- planning scene
    def scene(self, objects=(), remove_ids=(), attach=None, detach=None):
        ps = PlanningScene(is_diff=True)
        for oid, kind, dims, pos in objects:
            co = CollisionObject(id=oid, operation=CollisionObject.ADD)
            co.header.frame_id = 'base_footprint'
            prim = SolidPrimitive(type=SolidPrimitive.BOX if kind == 'box' else SolidPrimitive.CYLINDER,
                                  dimensions=[float(d) for d in dims])
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = (float(v) for v in pos)
            pose.orientation.w = 1.0
            co.primitives, co.primitive_poses = [prim], [pose]
            ps.world.collision_objects.append(co)
        for oid in remove_ids:
            co = CollisionObject(id=oid, operation=CollisionObject.REMOVE)
            co.header.frame_id = 'base_footprint'
            ps.world.collision_objects.append(co)
        if attach:
            oid, radius, height, dz = attach
            self.attached_id = oid
            aco = AttachedCollisionObject(link_name='gripper_base_link',
                                          touch_links=['gripper_base_link', 'gripper_left_finger',
                                                       'gripper_right_finger'])
            aco.object.id = oid
            aco.object.header.frame_id = 'gripper_base_link'
            aco.object.operation = CollisionObject.ADD
            prim = SolidPrimitive(type=SolidPrimitive.CYLINDER, dimensions=[height, radius])
            pose = Pose()
            # object axis is vertical = gripper x axis when the tool is level (pointing +x)
            pose.position.z = float(self.cfg['tcp_offset'])
            pose.position.x = float(-(height / 2 - dz))   # object centre relative to the grasp point
            pose.orientation.y, pose.orientation.w = math.sin(math.pi / 4), math.cos(math.pi / 4)
            aco.object.primitives, aco.object.primitive_poses = [prim], [pose]
            ps.robot_state.attached_collision_objects.append(aco)
            ps.robot_state.is_diff = True
        if detach:
            self.attached_id = None
            aco = AttachedCollisionObject(link_name='gripper_base_link')
            aco.object.id = detach
            aco.object.operation = CollisionObject.REMOVE
            ps.robot_state.attached_collision_objects.append(aco)
            ps.robot_state.is_diff = True
            co = CollisionObject(id=detach, operation=CollisionObject.REMOVE)
            co.header.frame_id = 'base_footprint'
            ps.world.collision_objects.append(co)
        if not self.apply_scene.wait_for_service(timeout_sec=10.0):
            raise Fail('PLAN_FAILED', 'apply_planning_scene not available')
        r = self._wait(self.apply_scene.call_async(ApplyPlanningScene.Request(scene=ps)), 10.0)
        if r is None or not r.success:
            raise Fail('PLAN_FAILED', 'planning scene update failed')

    def publish_held(self):
        self.pub_held.publish(String(data=self.held_flag.message(self.now())))

    def set_held_flag(self, track_id=None, clear_reason=None, released_at=None):
        if track_id:
            self.held_flag.grasping(track_id)
        elif self.held_flag.holding:
            self.held_flag.clear(clear_reason, released_at)
        else:
            return
        self.get_logger().info(f'held flag: {self.held_flag.track_id or "cleared"} '
                               f'({self.held_flag.reason})')
        self.publish_held()

    def set_arm_busy(self, busy, work=None, reason=''):
        """Arm leaving / back at the observe pose (perception: no type votes on its path)."""
        if busy:
            self.held_flag.busy(work)
        elif self.held_flag.arm_busy:
            self.held_flag.idle(reason)
            self.get_logger().info(f'arm busy cleared ({reason})')
        else:
            return
        self.publish_held()

    def clear_stale_attached(self):
        """MoveIt must not keep an object attached to the gripper when nothing is held (a stale
        attached body made the observe pose 'in collision' after a failed task, run 095603)."""
        if self.held is None and self.attached_id:
            self.get_logger().warn(f'removing stale attached object {self.attached_id} from the '
                                   f'planning scene (nothing is held)')
            try:
                self.scene(detach=self.attached_id)
            except Fail as e:
                self.get_logger().error(f'could not clear {self.attached_id}: {e}')

    def scene_from_perception(self, exclude_id=''):
        """Perceived surfaces (boxes from the floor to their top) and objects (cylinders), in
        base_footprint, within 2.5 m of the robot."""
        objs = []
        for s in self.surfaces.values():
            c = self.to_base(s.center.x, s.center.y, s.center.z)
            if math.hypot(c[0], c[1]) > 2.5:
                continue
            objs.append((f'surface_{s.id}', 'box', [s.size.x + 0.04, s.size.y + 0.04, s.center.z],
                         [c[0], c[1], s.center.z / 2]))
        for o in self.objects.values():
            if o.id == exclude_id:
                continue
            c = self.to_base(o.position.x, o.position.y, o.position.z)
            if math.hypot(c[0], c[1]) > 2.5:
                continue
            r, h = OBJ_DIMS.get(o.object_type, (0.04, max(0.05, o.size.z)))
            objs.append((f'object_{o.id}', 'cylinder', [h, r + 0.01], [c[0], c[1], c[2]]))
        return objs

    # ================================================================ pick
    def exec_pick(self, gh):
        """Any outcome other than a confirmed grasp (incl. unexpected exceptions) clears the
        held flag, so it can never stay stuck."""
        res = None
        try:
            res = self._exec_pick(gh)
            return res
        finally:
            if res is None or (not res.success and res.error_code != 'ALREADY_HOLDING'):
                self.set_held_flag(clear_reason='pick did not succeed')
                self.set_arm_busy(False, reason='pick did not succeed (after recovery)')

    def _exec_pick(self, gh):
        with self.busy:
            res = Pick.Result()
            attempts, fb = 0, Pick.Feedback()
            retries = gh.request.max_retries if gh.request.max_retries >= 0 else self.cfg['max_retries']
            last = None
            if self.held is not None:
                # never open the gripper with an object in it (it would drop on the floor)
                h = self.held
                res.success, res.error_code, res.attempts = False, 'ALREADY_HOLDING', 0
                res.message = (f'I am still holding the {h["color"]} {h["type"]} from an earlier '
                               f'task, so I cannot pick another object. The arm did not move.')
                self.get_logger().warn(f'pick refused: {res.message}')
                gh.abort()
                return res
            self.clear_stale_attached()
            while attempts <= retries:
                attempts += 1
                fb.attempt = attempts
                try:
                    width = self._pick_once(gh, fb)
                    res.success, res.error_code, res.grip_width, res.attempts = True, 'NONE', width, attempts
                    res.message = f'grasped {gh.request.object_id} (finger {width:.4f} m), attempt {attempts}'
                    gh.succeed()
                    self.get_logger().info(res.message)
                    return res
                except Fail as e:
                    last = e
                    self.get_logger().warn(f'pick attempt {attempts}: {e.code}: {e}')
                    self._recover_after_failed_grasp()
                    if e.code != 'GRASP_FAILED' or gh.is_cancel_requested:
                        break                     # only grasp failures are retried
                    fb.phase = 'RETRY'
                    gh.publish_feedback(fb)
                    time.sleep(2.0)               # let perception re-observe the object
            self.set_held_flag(clear_reason='pick failed or cancelled')
            res.success, res.attempts = False, attempts
            res.error_code = last.code if last else 'GRASP_FAILED'
            res.message = f'{last}' if last else 'grasp failed'
            if gh.is_cancel_requested:
                res.error_code = 'CANCELED'
                gh.canceled()
            else:
                gh.abort()
            return res

    def _recover_after_failed_grasp(self):
        """Safe state: open, retreat straight back if possible, observe pose; drop scene state."""
        try:
            self.held = None
            self.set_held_flag(clear_reason='grasp failed / cancelled: recovery')
            self.clear_stale_attached()
            self.gripper(self.cfg['gripper_open'])
            p, _ = self.arm.tcp(self.q_arm())
            back = (p[0] - self.cfg['pre_grasp_back'], p[2] + 0.02)
            try:
                self.linear((p[0], p[2]), back, 'retreat')
            except Fail:
                pass
            self.move_joints(self.cfg['observe_pose'], 'observe pose')
        except Exception as e:      # noqa: BLE001 - recovery must not raise
            self.get_logger().error(f'recovery: {e}')

    def _pick_once(self, gh, fb):
        c = self.cfg
        fb.phase = 'RESOLVING'
        gh.publish_feedback(fb)
        o = self.objects.get(gh.request.object_id)
        if o is None:
            # the track id may change between observations: accept a single same colour/type track
            raise Fail('NO_TARGET', f'object {gh.request.object_id} is not in current perception')
        age = self.now() - _sec(o.last_seen)
        if age > c['max_target_age_s'] or not o.depth_valid:
            raise Fail('STALE_TARGET', f'object observation is {age:.1f} s old (max '
                                       f'{c["max_target_age_s"]}) or has no depth')
        ob = self.to_base(o.position.x, o.position.y, o.position.z)
        r, h = OBJ_DIMS.get(o.object_type, (0.035, float(o.size.z)))
        if abs(ob[1]) > c['max_lateral_error']:
            raise Fail('NOT_ALIGNED', f'object is {ob[1]:+.3f} m off the arm plane '
                                      f'(max {c["max_lateral_error"]})')
        bottom = ob[2] - h / 2
        gx, px = ob[0], ob[0] - c['pre_grasp_back']
        # grasp height: nominal first, then slightly higher on the body (wider reach band)
        base_dz = min(c['grasp_height'], 0.6 * h)
        q_pre = q_grasp = None
        for dz in (base_dz, base_dz + 0.01, base_dz + 0.02, base_dz + 0.03):
            if dz > 0.75 * h:            # stay on the body, below a bottle's shoulder/neck
                break
            gz = bottom + dz
            q_pre = self.arm.ik(px, gz, LEVEL, q_ref=self.q_arm())
            q_grasp = self.arm.ik(gx, gz, LEVEL)
            if q_pre and q_grasp:
                break
        if not q_pre or not q_grasp:
            raise Fail('OUT_OF_REACH', f'grasp x {gx:.3f} / pre-grasp x {px:.3f} outside the '
                                       f'level-tool workspace for grasp heights '
                                       f'{base_dz:.2f}..{base_dz + 0.03:.2f} m')
        self.get_logger().info(f'pick {o.id}: object in base ({ob[0]:.3f}, {ob[1]:+.3f}, '
                               f'{ob[2]:.3f}), grasp TCP ({gx:.3f}, {gz:.3f}), pre ({px:.3f})')
        # planning scene: surfaces + other objects + the target itself (avoid it on the way)
        target_id = f'object_{o.id}'
        self.scene(self.scene_from_perception(exclude_id=o.id) +
                   [(target_id, 'cylinder', [h, r + 0.005], list(ob))])
        fb.phase = 'OPENING'
        gh.publish_feedback(fb)
        self.gripper(c['gripper_open'])
        fb.phase = 'PRE_GRASP'
        gh.publish_feedback(fb)
        self.set_arm_busy(True, [o.position.x, o.position.y, o.position.z])
        self.move_joints(q_pre[0], 'pre-grasp')
        # the fingers must reach around the target: remove it from the scene for the approach
        self.scene(remove_ids=[target_id])
        fb.phase = 'APPROACH'
        gh.publish_feedback(fb)
        self.linear((px, gz), (gx, gz), 'approach', grip=[c['gripper_open']] * 2)
        fb.phase = 'CLOSING'
        gh.publish_feedback(fb)
        self.set_held_flag(o.id)       # the PERCEPTION track id (target_id is MoveIt's name)
        g = self.gripper(c['gripper_close'], sec=3.0)
        fb.phase = 'VERIFYING'
        gh.publish_feedback(fb)
        width = float(np.mean(g))
        self.get_logger().info(f'gripper after closing: {g[0]:.4f} / {g[1]:.4f}')
        if width < c['min_grip'] or width > c['max_grip']:
            raise Fail('GRASP_FAILED', f'grasp not confirmed: finger opening {width:.4f} m '
                                       f'(expected {c["min_grip"]}..{c["max_grip"]})')
        self.held = {'id': target_id, 'color': o.color, 'type': o.object_type, 'radius': r,
                     'height': h, 'dz': dz}
        self.scene(attach=(target_id, r, h, dz))
        fb.phase = 'LIFTING'
        gh.publish_feedback(fb)
        self.linear((gx, gz), (gx, gz + c['lift']), 'lift', grip=g)
        g2 = [self.joints.get(j, 0.0) for j in GRIPPER]
        if float(np.mean(g2)) < c['min_grip']:
            raise Fail('GRASP_FAILED', f'object slipped during the lift (finger {np.mean(g2):.4f})')
        fb.phase = 'CARRY'
        gh.publish_feedback(fb)
        self.set_arm_busy(True, None)          # carrying: only the gripper itself
        cx, cz = c['carry_xz']
        q_carry = self.arm.ik(cx, cz, LEVEL, q_ref=self.q_arm())
        if not q_carry:
            raise Fail('OUT_OF_REACH', 'carry pose unreachable')
        self.move_joints(q_carry[0], 'carry pose')
        g3 = [self.joints.get(j, 0.0) for j in GRIPPER]
        if float(np.mean(g3)) < c['min_grip']:
            raise Fail('GRASP_FAILED', f'object lost while moving to carry (finger {np.mean(g3):.4f})')
        return float(np.mean(g3))

    # ================================================================ place
    def exec_place(self, gh):
        with self.busy:
            res = Place.Result()
            try:
                pos = self._place(gh)
                res.success, res.error_code = True, 'NONE'
                res.placed_position = Point(x=float(pos[0]), y=float(pos[1]), z=float(pos[2]))
                res.message = (f'placement verified at ({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f})')
                gh.succeed()
            except Fail as e:
                res.success, res.error_code, res.message = False, e.code, str(e)
                if gh.is_cancel_requested:
                    res.error_code = 'CANCELED'
                    gh.canceled()
                else:
                    gh.abort()
            finally:
                self.set_held_flag(clear_reason='place finished, failed or cancelled')
                self.set_arm_busy(False, reason='place finished, failed or cancelled')
            self.get_logger().info(f'place -> {res.error_code}: {res.message}')
            return res

    def _place(self, gh):
        c, fb = self.cfg, Place.Feedback()
        held = self.held
        g = [self.joints.get(j, 0.0) for j in GRIPPER]
        if held is None or float(np.mean(g)) < c['min_grip']:
            raise Fail('NOT_HOLDING', 'no object is held')
        fb.phase = 'RESOLVING'
        gh.publish_feedback(fb)
        s = self.surfaces.get(gh.request.surface_id)
        if s is None:
            raise Fail('NO_SURFACE', f'surface {gh.request.surface_id} not in perception')
        # entry point of the robot's +x ray into the surface rectangle (map, axis-aligned)
        corners = [self.to_base(s.center.x + sx * s.size.x / 2, s.center.y + sy * s.size.y / 2,
                                s.center.z) for sx in (-1, 1) for sy in (-1, 1)]
        xs = [p[0] for p in corners]
        ys = [p[1] for p in corners]
        if not (min(ys) < -0.05 and max(ys) > 0.05):
            raise Fail('OUT_OF_REACH', 'surface is not in front of the arm')
        x_entry = min(xs)
        px = x_entry + c['place_inset']
        # free space (fresh perception): clearance for the object AND the open gripper fingers
        # from every object standing on this surface (the held object is above it: ignored);
        # the base's lateral error is already where we are, so no lateral margin here
        target_map = self.to_map([px, 0.0, s.center.z])
        cfg_now = dict(self.spot_cfg, lateral_margin=0.0)
        for o in self.objects.values():
            if not 0.0 < o.position.z - s.center.z < 0.20:
                continue
            d = math.hypot(o.position.x - target_map[0], o.position.y - target_map[1])
            need = required_clearance(0.035, cfg_now)
            if d < need:
                raise Fail('NO_FREE_SPACE', f'No free space: the {o.color} {o.object_type} is '
                                            f'{d:.2f} m from the place point (needs {need:.2f} m '
                                            f'for the object and the open gripper). The arm did '
                                            f'not move.')
        pz = s.center.z + held['dz'] + c['place_clearance']
        above = pz + 0.08
        q_above = self.arm.ik(px, above, LEVEL, q_ref=self.q_arm())
        q_place = self.arm.ik(px, pz, LEVEL, q_ref=q_above[0] if q_above else None)
        if not q_place or not q_above:
            raise Fail('OUT_OF_REACH', f'place point ({px:.3f}, {pz:.3f}) outside the workspace; '
                                       f'the arm did not move')
        self.get_logger().info(f'place on {s.id}: TCP ({px:.3f}, {pz:.3f}) (edge at {x_entry:.3f}), '
                               f'map ({target_map[0]:.2f}, {target_map[1]:.2f})')
        self.scene(self.scene_from_perception())
        # reachability with MoveIt BEFORE committing: both arm states collision-free in the scene
        for name, q in (('above the place point', q_above[0]), ('place', q_place[0])):
            ok, contacts = self.state_valid(q, g)
            if not ok:
                raise Fail('OUT_OF_REACH', f'MoveIt: the {name} pose is in collision {contacts}; '
                                           f'the arm did not move')
        fb.phase = 'ABOVE'
        gh.publish_feedback(fb)
        self.set_arm_busy(True, target_map)
        self.move_joints(q_above[0], 'above place point')
        fb.phase = 'LOWERING'
        gh.publish_feedback(fb)
        # the held object will touch the surface at the end: drop the surface from the scene
        self.scene(remove_ids=[f'surface_{s.id}'])
        self.linear((px, above), (px, pz), 'lower', grip=g)
        fb.phase = 'RELEASING'
        gh.publish_feedback(fb)
        t_release = self.now()
        self.gripper(c['gripper_open'])
        self.scene(detach=held['id'])
        self.set_held_flag(clear_reason='released on the surface',
                           released_at=[target_map[0], target_map[1], s.center.z + held['height'] / 2])
        self.held = None
        fb.phase = 'RETREATING'
        gh.publish_feedback(fb)
        # up first (open fingers clear the object; the reach band is wide above z 0.6), then back
        # (M5: a diagonal retreat ending at x ~0.72, z 0.58 fell outside the level-tool band)
        self.linear((px, pz), (px, pz + 0.06), 'retreat up', grip=[c['gripper_open']] * 2)
        self.linear((px, pz + 0.06), (px - c['pre_grasp_back'], pz + 0.06), 'retreat back',
                    grip=[c['gripper_open']] * 2)
        self.move_joints(c['observe_pose'], 'observe pose')
        self.set_arm_busy(False, reason='arm back at the observe pose after placing')
        # ---- verify with FRESH perception (arm is out of the camera view now)
        fb.phase = 'VERIFYING'
        gh.publish_feedback(fb)
        h = held['height']
        # window in SIM time (perception runs on sim time); wall cap covers RTF down to MIN_RTF
        t_sim0, t_wall0 = self.now(), time.monotonic()
        win = c['place_verify_timeout_s']
        best, last_log = None, 0.0
        while self.now() - t_sim0 < win and time.monotonic() - t_wall0 < win / MIN_RTF:
            time.sleep(0.5)
            if time.monotonic() - last_log >= 2.0:      # evidence for a failed confirmation
                last_log = time.monotonic()
                same = [f'{o.id}:{o.object_type}({o.type_confidence:.2f}) n={o.n_observations} '
                        f'seen {self.now() - _sec(o.last_seen):.1f}s ago in_view={o.in_view} '
                        f'at ({o.position.x:.2f},{o.position.y:.2f},{o.position.z:.2f})'
                        for o in self.objects.values() if o.color == held['color']]
                self.get_logger().info(f'verify placement t+{self.now() - t_sim0:.1f}s sim: '
                                       f'{held["color"]} tracks: {same or "none"}')
            for o in self.objects.values():
                if o.color != held['color'] or o.object_type != held['type']:
                    continue
                if _sec(o.last_seen) < t_release + 1.0 or o.n_observations < 3:
                    continue
                on_surface = (abs(o.position.x - s.center.x) <= s.size.x / 2 and
                              abs(o.position.y - s.center.y) <= s.size.y / 2)
                upright = abs(o.position.z - (s.center.z + h / 2)) < 0.04
                near = math.hypot(o.position.x - target_map[0], o.position.y - target_map[1])
                if on_surface and upright and near <= c['place_tolerance']:
                    return (o.position.x, o.position.y, o.position.z)
                best = (o.id, on_surface, upright, near)
        raise Fail('PLACE_UNVERIFIED', f'placement not confirmed by perception within '
                                       f'{self.now() - t_sim0:.1f} s sim / '
                                       f'{time.monotonic() - t_wall0:.1f} s wall (best candidate {best})')


def main():
    rclpy.init()
    node = GraspServer()
    ex = MultiThreadedExecutor(num_threads=6)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
