"""Navigation client: approach a perceived target with a safe standoff for the arm.

  /navigation/approach  mm_interfaces/ApproachTarget (action)
      kind object/surface: target resolved from LIVE perception by id (or a given point);
      candidate poses on a circle (radius = standoff) facing the target are checked against the
      global costmap with the real footprint, preferring an approach across the nearest edge of the
      supporting surface; the planner must find a path (ComputePathToPose) before the robot moves.
      kind pose: navigate directly to the pose.
  /navigation/survey    std_srvs/Trigger: visit configured viewpoints and spin 360 deg at each
                        (builds the perception memory; collision-checked by Nav2).

Two-stage approach (M3 fix): Nav2 drives to a PRE-APPROACH pose `pre_approach_offset` behind the
final pose (outside the collision monitor's slow zone), then the final straight segment is driven
slowly with Nav2's DriveOnHeading behaviour (always collision-checked against the local costmap).
Reason (measured): ending a full Nav2 approach ~7 cm from a surface left the surface edge inside the
collision monitor's stop zone; a stop zone blocks all motion, so the robot deadlocked.

Alignment (kind 'align', M4): the planar arm needs the object in its plane (robot y = 0). A slow
visual servo strafes the mecanum base on FRESH perception of the object; commands go to cmd_vel_nav
(through the velocity smoother AND the collision monitor), and every step is first checked against
the global costmap with the real footprint. Bounded distance and time.

Safety: no motion if localization is not OK at start; the Nav2 goal is cancelled (robot stops) if
localization becomes LOST; no route -> NO_ROUTE without moving; Nav2 failure after its recoveries ->
NAV_FAILED (robot stopped). Collision checking stays on in every Nav2 component.
"""
import math
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Quaternion, Twist
from mm_interfaces.action import ApproachTarget
from mm_interfaces.srv import SurveyViewpoint
from mm_interfaces.msg import DetectedObjectArray, DetectedSurfaceArray, LocalizationStatus
from nav2_msgs.action import ComputePathToPose, DriveOnHeading, NavigateToPose, Spin
from nav2_msgs.msg import Costmap
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger
import tf2_ros

from navigation.geometry import (Grid, footprint_collides, free_place_spots,
                                 preferred_heading_from_surface, select_approach)


def quat(yaw):
    return Quaternion(z=math.sin(yaw / 2), w=math.cos(yaw / 2))


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def path_length(path):
    p = np.array([[s.pose.position.x, s.pose.position.y] for s in path.poses])
    return float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum()) if len(p) > 1 else 0.0


class NavigationClient(Node):
    def __init__(self):
        super().__init__('navigation_client')
        p = self.declare_parameter
        self.frame = p('global_frame', 'map').value
        self.base = p('robot_frame', 'base_footprint').value
        self.standoff = p('standoff', 0.80).value
        self.step_deg = p('candidate_step_deg', 15.0).value
        self.max_plan_tries = p('max_plan_tries', 6).value
        self.edge_inset = p('surface_edge_inset', 0.15).value
        self.spot_cfg = {k: p(f'place_spot.{k}', v).value for k, v in {
            'place_radius': 0.035, 'object_gap': 0.03, 'finger_half_span': 0.074,
            'finger_gap': 0.02, 'lateral_margin': 0.05, 'inset': 0.15, 'step': 0.05,
            'end_margin': 0.15}.items()}
        self.pre_offset = p('pre_approach_offset', 0.30).value
        self.final_speed = p('final_approach_speed', 0.08).value
        self.final_allowance = p('final_approach_time_s', 40.0).value
        # pre-approach settling (M6 T6): close in position but MPPI not converging on the heading
        self.settle_xy = p('pre_approach_settle_xy', 0.10).value
        self.settle_yaw = p('pre_approach_settle_yaw', 0.6).value
        self.settle_time = p('pre_approach_settle_time_s', 6.0).value
        self.align_tol = p('align_tolerance', 0.008).value
        self.align_max = p('align_max_shift', 0.15).value
        self.align_speed = p('align_speed', 0.04).value
        self.align_timeout = p('align_timeout_s', 60.0).value
        self.align_obs_age = p('align_max_obs_age_s', 1.0).value
        self.align_x = p('align_target_x', 0.88).value            # object distance ahead (m)
        self.align_x_tol = p('align_x_tolerance', 0.015).value
        fp = list(p('footprint', [0.55, 0.40, 0.55, -0.40, -0.485, -0.40, -0.485, 0.40]).value)
        self.footprint = np.array(fp).reshape(-1, 2)
        self.max_target_age = p('max_target_age_s', 120.0).value
        self.nav_timeout = p('nav_timeout_s', 300.0).value
        vp = list(p('survey_viewpoints', [0.0, 0.0, 0.0]).value)
        self.viewpoints = [vp[i:i + 3] for i in range(0, len(vp), 3)]
        sv = list(p('search_viewpoints', vp).value)       # "Search the room" (multi-viewpoint)
        self.search_viewpoints = [sv[i:i + 3] for i in range(0, len(sv), 3)]
        self.search_order = list(range(len(self.search_viewpoints)))
        self.survey_cancel = threading.Event()
        self.require_loc = list(p('start_localization_states', ['OK']).value)

        cb = ReentrantCallbackGroup()
        self.costmap = None
        self.objects, self.surfaces = {}, {}
        self.loc = None
        self.create_subscription(Costmap, '/global_costmap/costmap_raw', self.on_costmap, 1,
                                 callback_group=cb)
        self.create_subscription(DetectedObjectArray, '/perception/objects',
                                 lambda m: setattr(self, 'objects', {o.id: o for o in m.objects}),
                                 10, callback_group=cb)
        self.create_subscription(DetectedSurfaceArray, '/perception/surfaces',
                                 lambda m: setattr(self, 'surfaces', {s.id: s for s in m.surfaces}),
                                 10, callback_group=cb)
        self.create_subscription(LocalizationStatus, '/localization/status',
                                 lambda m: setattr(self, 'loc', m), 10, callback_group=cb)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=cb)
        self.plan = ActionClient(self, ComputePathToPose, 'compute_path_to_pose', callback_group=cb)
        self.spin = ActionClient(self, Spin, 'spin', callback_group=cb)
        self.drive = ActionClient(self, DriveOnHeading, 'drive_on_heading', callback_group=cb)
        self.cmd_nav = self.create_publisher(Twist, 'cmd_vel_nav', 10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.busy = threading.Lock()
        ActionServer(self, ApproachTarget, '/navigation/approach', self.execute,
                     goal_callback=self.on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
                     callback_group=cb)
        self.create_service(Trigger, '/navigation/survey', self.on_survey, callback_group=cb)
        self.create_service(SurveyViewpoint, '/navigation/search_viewpoint', self.on_search_viewpoint,
                            callback_group=cb)
        self.create_service(Trigger, '/navigation/cancel_survey', self.on_cancel_survey,
                            callback_group=cb)
        self.get_logger().info(f'navigation_client ready (standoff {self.standoff} m, '
                               f'{len(self.viewpoints)} survey viewpoints)')

    # ------------------------------------------------------------------ inputs
    def on_costmap(self, m):
        md = m.metadata
        data = np.array(m.data, np.uint8).reshape(md.size_y, md.size_x)
        self.costmap = Grid(data, md.resolution, md.origin.position.x, md.origin.position.y)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(self.frame, self.base, rclpy.time.Time())
        except tf2_ros.TransformException:
            return None
        return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)

    def loc_state(self):
        if self.loc is None:
            return 'UNKNOWN'
        age = self.now() - (self.loc.header.stamp.sec + self.loc.header.stamp.nanosec * 1e-9)
        return self.loc.state if age < 3.0 else 'UNKNOWN'

    # ------------------------------------------------------------------ helpers
    def _wait(self, fut, timeout, cancel_check=None):
        done = threading.Event()
        fut.add_done_callback(lambda _: done.set())
        end = time.monotonic() + timeout
        while not done.wait(0.1):
            if cancel_check and cancel_check():
                return None
            if time.monotonic() > end:
                return None
        return fut.result()

    def pose_msg(self, x, y, yaw):
        ps = PoseStamped()
        ps.header.frame_id = self.frame
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y = float(x), float(y)
        ps.pose.orientation = quat(yaw)
        return ps

    def compute_path(self, pose):
        if not self.plan.wait_for_server(timeout_sec=5.0):
            return None
        g = ComputePathToPose.Goal(goal=pose, use_start=False)
        h = self._wait(self.plan.send_goal_async(g), 10.0)
        if h is None or not h.accepted:
            return None
        r = self._wait(h.get_result_async(), 30.0)
        if r is None or r.status != 4 or not r.result.path.poses:   # 4 = SUCCEEDED
            return None
        return r.result.path

    def navigate(self, pose, goal_handle=None, feedback_cls=None, settle=False):
        """Returns (code, message, recoveries). Cancels Nav2 if localization is LOST or the
        caller cancels. settle=True (pre-approach only): once the robot is within settle_xy and
        settle_yaw of the goal for settle_time (sim) without Nav2 finishing, cancel and return
        'SETTLED' so the heading is finished by a collision-checked Spin."""
        if not self.nav.wait_for_server(timeout_sec=10.0):
            return 'NAV_FAILED', 'navigate_to_pose not available', 0
        state = {'rec': 0, 'dist': float('nan')}

        def fb(msg):
            state['rec'] = msg.feedback.number_of_recoveries
            state['dist'] = msg.feedback.distance_remaining
        h = self._wait(self.nav.send_goal_async(NavigateToPose.Goal(pose=pose), feedback_callback=fb),
                       10.0)
        if h is None or not h.accepted:
            return 'NAV_FAILED', 'Nav2 rejected the goal', 0
        res_fut = h.get_result_async()
        start = time.monotonic()
        near_since = None
        gx, gy, gyaw = pose.pose.position.x, pose.pose.position.y, yaw_of(pose.pose.orientation)
        while not res_fut.done():
            time.sleep(0.1)
            if settle:
                rp = self.robot_pose()
                if rp and math.hypot(rp[0] - gx, rp[1] - gy) <= self.settle_xy and abs(math.atan2(
                        math.sin(gyaw - rp[2]), math.cos(gyaw - rp[2]))) <= self.settle_yaw:
                    near_since = near_since if near_since is not None else self.now()
                    if self.now() - near_since >= self.settle_time and not res_fut.done():
                        self._wait(h.cancel_goal_async(), 5.0)
                        return 'SETTLED', 'position reached, heading not converged', state['rec']
                else:
                    near_since = None
            loc = self.loc_state()
            if self.survey_cancel.is_set() and goal_handle is None:
                self._wait(h.cancel_goal_async(), 5.0)
                return 'CANCELED', 'survey cancelled', state['rec']
            if goal_handle is not None:
                f = ApproachTarget.Feedback(phase='RECOVERING' if state['rec'] else 'NAVIGATING',
                                            distance_remaining=float(state['dist']),
                                            recoveries=int(state['rec']), localization=loc)
                goal_handle.publish_feedback(f)
                if goal_handle.is_cancel_requested:
                    self._wait(h.cancel_goal_async(), 5.0)
                    return 'CANCELED', 'cancelled by the caller', state['rec']
            if loc == 'LOST':
                self._wait(h.cancel_goal_async(), 5.0)
                self.get_logger().error('localization LOST: navigation cancelled, robot stopped')
                return 'LOCALIZATION_LOST', ('Localization is unreliable; the robot stopped. '
                                             f'({self.loc.reason})'), state['rec']
            if time.monotonic() - start > self.nav_timeout:
                self._wait(h.cancel_goal_async(), 5.0)
                return 'NAV_FAILED', 'navigation timed out', state['rec']
        r = res_fut.result()
        if r.status == 4:
            return 'NONE', 'goal reached', state['rec']
        # explicit planner rejection while navigating (route blocked by newly sensed obstacles):
        # 204 GOAL_OUTSIDE_MAP, 206 GOAL_OCCUPIED, 208 NO_VALID_PATH (ComputePathToPose codes)
        if getattr(r.result, 'error_code', 0) in (204, 206, 208):
            return 'NO_ROUTE', (f'No safe path: the route became blocked (planner code '
                                f'{r.result.error_code}); the robot stopped after {state["rec"]} '
                                f'recoveries.'), state['rec']
        err = getattr(r.result, 'error_msg', '') or f'status {r.status}, code {r.result.error_code}'
        return 'NAV_FAILED', f'Nav2 could not reach the goal after {state["rec"]} recoveries ({err})', \
            state['rec']

    def finish_heading(self, target_yaw):
        """Turn in place to target_yaw with Nav2's Spin behaviour (collision-checked)."""
        rp = self.robot_pose()
        if rp is None:
            return 'NAV_FAILED', 'no robot pose for the heading correction'
        err = math.atan2(math.sin(target_yaw - rp[2]), math.cos(target_yaw - rp[2]))
        if abs(err) < 0.03:
            return 'NONE', 'heading already within 0.03 rad'
        if not self.spin.wait_for_server(timeout_sec=5.0):
            return 'NAV_FAILED', 'spin behaviour not available'
        g = Spin.Goal(target_yaw=float(err))
        g.time_allowance.sec = 40
        h = self._wait(self.spin.send_goal_async(g), 10.0)
        r = self._wait(h.get_result_async(), 150.0) if h and h.accepted else None
        if r is None or r.status != 4:
            why = r.result.error_msg if r is not None else 'no result'
            return 'NAV_FAILED', f'heading correction (spin {err:+.2f} rad) failed: {why}'
        self.get_logger().info(f'pre-approach heading finished by a {err:+.2f} rad spin')
        return 'NONE', f'heading corrected by spin {err:+.2f} rad'

    def final_approach(self, final, gh):
        """Drive straight (current heading) to the final pose with DriveOnHeading."""
        rp = self.robot_pose()
        if rp is None:
            return 'NAV_FAILED', 'no robot pose for the final approach'
        fx, fy = final.pose.position.x, final.pose.position.y
        dist = (fx - rp[0]) * math.cos(rp[2]) + (fy - rp[1]) * math.sin(rp[2])
        if dist < 0.01:
            return 'NONE', 'already at the final pose'
        if dist > self.pre_offset + 0.15:
            return 'NAV_FAILED', f'final approach of {dist:.2f} m is longer than expected'
        if not self.drive.wait_for_server(timeout_sec=5.0):
            return 'NAV_FAILED', 'drive_on_heading not available'
        g = DriveOnHeading.Goal(speed=float(self.final_speed))
        g.target.x = float(dist)
        g.time_allowance.sec = int(self.final_allowance)
        gh.publish_feedback(ApproachTarget.Feedback(phase='FINAL_APPROACH',
                                                    distance_remaining=float(dist),
                                                    localization=self.loc_state()))
        h = self._wait(self.drive.send_goal_async(g), 10.0)
        if h is None or not h.accepted:
            return 'NAV_FAILED', 'final approach rejected'
        r = self._wait(h.get_result_async(), self.final_allowance * 3 + 10,
                       cancel_check=lambda: self.loc_state() == 'LOST' or gh.is_cancel_requested)
        if r is None:
            if h is not None:
                self._wait(h.cancel_goal_async(), 5.0)
            if self.loc_state() == 'LOST':
                return 'LOCALIZATION_LOST', 'Localization is unreliable; the robot stopped.'
            return ('CANCELED', 'cancelled by the caller') if gh.is_cancel_requested else \
                ('NAV_FAILED', 'final approach timed out')
        if r.status != 4:
            return 'NAV_FAILED', (f'final approach stopped: {r.result.error_msg or r.result.error_code}'
                                  f' (collision checking is on)')
        return 'NONE', f'final approach {dist:.2f} m done'

    def resolve_target(self, goal):
        """(target_xy, preferred_heading or None, description) from live perception or the goal."""
        tid, kind = goal.target_id, goal.target_kind
        if tid:
            src = self.objects if kind == 'object' else self.surfaces
            t = src.get(tid)
            if t is None:
                return None, None, f'target {tid} is not in current perception'
            age = self.now() - (t.last_seen.sec + t.last_seen.nanosec * 1e-9)
            if age > self.max_target_age:
                return None, None, f'target {tid} is stale ({age:.0f} s)'
            pt = t.position if kind == 'object' else t.center
            xy = (pt.x, pt.y)
        else:
            xy = (goal.target.point.x, goal.target.point.y)
        pref = None
        if kind == 'object':
            # supporting surface: the one whose observed extent contains the target
            for s in self.surfaces.values():
                if abs(xy[0] - s.center.x) <= s.size.x / 2 + 0.05 and \
                        abs(xy[1] - s.center.y) <= s.size.y / 2 + 0.05:
                    pref = preferred_heading_from_surface(xy, (s.center.x, s.center.y),
                                                          (s.size.x, s.size.y))
                    break
        return xy, pref, f'{kind} {tid or ""} at ({xy[0]:.2f}, {xy[1]:.2f})'

    def surface_targets(self, tid):
        """Placement targets on a surface: FREE spots `inset` inside each edge (clearance for the
        object and the open gripper from every perceived object on the surface), midpoint first
        then sliding along the edge; edges ordered by distance from the robot to their outside.
        Returns [(xy, heading)]; [] if the surface has no free spot."""
        s = self.surfaces[tid]
        cx, cy, hx, hy = s.center.x, s.center.y, s.size.x / 2, s.size.y / 2
        others = [(o.position.x, o.position.y, 0.035) for o in self.objects.values()
                  if abs(o.position.x - cx) <= hx + 0.02 and abs(o.position.y - cy) <= hy + 0.02
                  and 0.0 < o.position.z - s.center.z < 0.20]       # standing on it (not held)
        spots = free_place_spots((cx, cy), (s.size.x, s.size.y), others, self.spot_cfg)
        outside = {'-x': (cx - hx - 1, cy), '+x': (cx + hx + 1, cy),
                   '-y': (cx, cy - hy - 1), '+y': (cx, cy + hy + 1)}
        rp = self.robot_pose() or (cx, cy, 0.0)
        dist = {e: math.hypot(p[0] - rp[0], p[1] - rp[1]) for e, p in outside.items()}
        spots.sort(key=lambda sp: (dist[sp[3]], abs(sp[4])))
        self.get_logger().info(f'surface {tid}: {len(spots)} free place spots '
                               f'({len(others)} objects on it)')
        return [((x, y), h) for x, y, h, _e, _o in spots]

    # ------------------------------------------------------------------ approach action
    def on_goal(self, _):
        return GoalResponse.REJECT if self.busy.locked() else GoalResponse.ACCEPT

    def execute(self, gh):
        with self.busy:
            return self._execute(gh)

    def _finish(self, gh, ok, code, msg, approach=None, length=0.0, rec=0):
        res = ApproachTarget.Result(success=ok, error_code=code, message=msg,
                                    path_length=float(length), recoveries=int(rec))
        if approach is not None:
            res.approach_pose = approach
        rp = self.robot_pose()
        if rp:
            res.final_pose = self.pose_msg(*rp)
        if ok:
            gh.succeed()
        elif code == 'CANCELED' and gh.is_cancel_requested:
            gh.canceled()
        else:
            gh.abort()
        self.get_logger().info(f'approach -> {code}: {msg}')
        return res

    def object_in_base(self, tid):
        o = self.objects.get(tid)
        if o is None:
            return None, 'not in perception'
        age = self.now() - (o.last_seen.sec + o.last_seen.nanosec * 1e-9)
        if age > self.align_obs_age:
            return None, f'observation {age:.1f} s old'
        try:
            t = self.tf_buffer.lookup_transform(self.base, self.frame, rclpy.time.Time())
        except tf2_ros.TransformException as e:
            return None, f'TF: {e}'
        q, tr = t.transform.rotation, t.transform.translation
        yaw = yaw_of(q)
        x = tr.x + math.cos(yaw) * o.position.x - math.sin(yaw) * o.position.y
        y = tr.y + math.sin(yaw) * o.position.x + math.cos(yaw) * o.position.y
        return (x, y), ''

    def align(self, gh, tid):
        """Servo the base until the object is in the arm plane (|y| <= align_tol) and at the
        middle of the grasp reach band (x = align_target_x +- align_x_tolerance)."""
        start = self.robot_pose()
        t0 = time.monotonic()
        last_ok = time.monotonic()
        try:
            while time.monotonic() - t0 < self.align_timeout:
                if gh.is_cancel_requested:
                    return 'CANCELED', 'cancelled by the caller'
                if self.loc_state() == 'LOST':
                    return 'LOCALIZATION_LOST', 'Localization is unreliable; the robot stopped.'
                xy, why = self.object_in_base(tid)
                if xy is None:
                    self.cmd_nav.publish(Twist())
                    if time.monotonic() - last_ok > 5.0:
                        return 'NO_TARGET', f'object lost during alignment ({why})'
                    time.sleep(0.1)
                    continue
                last_ok = time.monotonic()
                err = xy[1]
                ex = xy[0] - self.align_x
                gh.publish_feedback(ApproachTarget.Feedback(
                    phase='ALIGNING', distance_remaining=float(math.hypot(err, ex)),
                    localization=self.loc_state()))
                if abs(err) <= self.align_tol and abs(ex) <= self.align_x_tol:
                    self.cmd_nav.publish(Twist())
                    time.sleep(0.5)
                    xy2, _ = self.object_in_base(tid)        # confirm after stopping
                    if xy2 is not None and abs(xy2[1]) <= self.align_tol * 1.5 and \
                            abs(xy2[0] - self.align_x) <= self.align_x_tol * 1.5:
                        return 'NONE', f'aligned: object at y {xy2[1]:+.4f} m, x {xy2[0]:.3f} m'
                    continue
                rp = self.robot_pose()
                if rp and start and math.hypot(rp[0] - start[0], rp[1] - start[1]) > self.align_max:
                    self.cmd_nav.publish(Twist())
                    return 'NAV_FAILED', f'alignment needs more than {self.align_max} m'
                sy = math.copysign(min(0.05, abs(err)), err) if abs(err) > self.align_tol else 0.0
                sx = math.copysign(min(0.05, abs(ex)), ex) if abs(ex) > self.align_x_tol else 0.0
                if rp and footprint_collides(self.costmap, self.footprint,
                                             rp[0] + math.cos(rp[2]) * sx - math.sin(rp[2]) * sy,
                                             rp[1] + math.sin(rp[2]) * sx + math.cos(rp[2]) * sy,
                                             rp[2]):
                    self.cmd_nav.publish(Twist())
                    return 'NAV_FAILED', 'alignment move would collide (costmap)'
                v = Twist()
                if sy:
                    v.linear.y = math.copysign(max(0.01, min(self.align_speed, 1.5 * abs(err))), err)
                if sx:
                    v.linear.x = math.copysign(max(0.01, min(self.align_speed, 1.5 * abs(ex))), ex)
                self.cmd_nav.publish(v)
                time.sleep(0.1)
            return 'NAV_FAILED', 'alignment timed out'
        finally:
            self.cmd_nav.publish(Twist())

    def _execute(self, gh):
        goal = gh.request
        fb = ApproachTarget.Feedback(localization=self.loc_state())
        loc = self.loc_state()
        if loc not in self.require_loc:
            return self._finish(gh, False, 'LOCALIZATION_LOST',
                                f'Localization is {loc}; not moving.')
        if goal.target_kind == 'align':
            code, msg = self.align(gh, goal.target_id)
            return self._finish(gh, code == 'NONE', code, msg)
        if goal.target_kind == 'pose':
            pose = goal.pose
            pose.header.frame_id = pose.header.frame_id or self.frame
            fb.phase = 'PLANNING'
            gh.publish_feedback(fb)
            path = self.compute_path(pose)
            if path is None:
                return self._finish(gh, False, 'NO_ROUTE', 'No safe path to the goal; not moving.',
                                    pose)
            code, msg, rec = self.navigate(pose, gh)
            return self._finish(gh, code == 'NONE', code, msg, pose, path_length(path), rec)

        fb.phase = 'RESOLVING'
        gh.publish_feedback(fb)
        xy, pref, desc = self.resolve_target(goal)
        if xy is None:
            return self._finish(gh, False, 'NO_TARGET', desc)
        if self.costmap is None:
            return self._finish(gh, False, 'NO_APPROACH_POSE', 'no global costmap yet')
        fb.phase = 'SELECTING_POSE'
        gh.publish_feedback(fb)
        standoff = goal.standoff or self.standoff
        if goal.target_kind == 'surface' and goal.target_id:
            cands = []
            for t_xy, heading in self.surface_targets(goal.target_id):
                cands += select_approach(self.costmap, self.footprint, t_xy, standoff,
                                         self.step_deg, heading, max_dev=0.0)
        else:
            cands = select_approach(self.costmap, self.footprint, xy, standoff, self.step_deg, pref)
        if not cands and goal.target_kind == 'surface' and goal.target_id:
            return self._finish(gh, False, 'NO_APPROACH_POSE',
                                f'No free space with a collision-free approach on {desc}; not moving.')
        if not cands:
            return self._finish(gh, False, 'NO_APPROACH_POSE',
                                f'No collision-free approach pose around {desc}; not moving.')
        fb.phase = 'PLANNING'
        gh.publish_feedback(fb)
        best, tried = None, 0
        for x, y, a, dev, cost in cands:
            # pre-approach pose: same heading, `pre_offset` further back; must also be free
            px, py = x - self.pre_offset * math.cos(a), y - self.pre_offset * math.sin(a)
            if footprint_collides(self.costmap, self.footprint, px, py, a):
                continue
            if tried >= self.max_plan_tries:
                break
            tried += 1
            pre = self.pose_msg(px, py, a)
            path = self.compute_path(pre)
            if path is not None:
                best = (self.pose_msg(x, y, a), pre, path, dev)
                break
        if best is None:
            return self._finish(gh, False, 'NO_ROUTE',
                                f'No safe route to any approach pose of {desc}; not moving.')
        pose, pre, path, dev = best
        self.get_logger().info(
            f'approach {desc}: final ({pose.pose.position.x:.2f}, {pose.pose.position.y:.2f}, '
            f'{math.degrees(yaw_of(pose.pose.orientation)):.0f} deg), pre-approach '
            f'{self.pre_offset:.2f} m back, deviation from preferred {math.degrees(dev):.0f} deg, '
            f'path {path_length(path):.2f} m')
        code, msg, rec = self.navigate(pre, gh, settle=True)
        if code == 'SETTLED':
            code, msg = self.finish_heading(yaw_of(pre.pose.orientation))
        if code != 'NONE':
            return self._finish(gh, False, code, f'pre-approach: {msg}', pose, path_length(path), rec)
        code, msg = self.final_approach(pose, gh)
        return self._finish(gh, code == 'NONE', code, msg, pose, path_length(path), rec)

    # ------------------------------------------------------------------ survey
    def _visit(self, i, x, y, yaw):
        """Drive to a viewpoint and spin 360 deg (perception memory). Returns (ok, message)."""
        code, msg, _ = self.navigate(self.pose_msg(x, y, yaw))
        if code != 'NONE':
            return False, f'viewpoint {i}: {code} {msg}'
        if not self.spin.wait_for_server(timeout_sec=5.0):
            return False, 'spin behaviour not available'
        g = Spin.Goal(target_yaw=2 * math.pi)
        g.time_allowance.sec = 90
        h = self._wait(self.spin.send_goal_async(g), 10.0)
        if not h or not h.accepted:
            return False, f'viewpoint {i}: spin rejected'
        fut, t0 = h.get_result_async(), time.monotonic()
        while not fut.done() and time.monotonic() - t0 < 120.0:
            time.sleep(0.1)
            if self.survey_cancel.is_set() or self.loc_state() == 'LOST':
                self._wait(h.cancel_goal_async(), 5.0)
                return False, (f'viewpoint {i}: survey cancelled' if self.survey_cancel.is_set()
                               else f'viewpoint {i}: localization LOST, robot stopped')
        r = fut.result() if fut.done() else None
        if r is None or r.status != 4:
            return False, f'viewpoint {i}: spin failed'
        return True, f'viewpoint {i} done'

    def on_cancel_survey(self, req, res):
        self.survey_cancel.set()
        res.success, res.message = True, 'survey cancel requested'
        return res

    def on_search_viewpoint(self, req, res):
        res.count = len(self.search_viewpoints)
        if not self.busy.acquire(blocking=False):
            res.success, res.message = False, 'busy'
            return res
        try:
            if req.index == 0:
                self.survey_cancel.clear()
                rp = self.robot_pose()
                if rp is not None:       # nearest viewpoint first, then the nearest remaining
                    order, cur, left = [], (rp[0], rp[1]), list(range(len(self.search_viewpoints)))
                    while left:
                        j = min(left, key=lambda k: math.hypot(self.search_viewpoints[k][0] - cur[0],
                                                               self.search_viewpoints[k][1] - cur[1]))
                        order.append(j)
                        left.remove(j)
                        cur = self.search_viewpoints[j][:2]
                    self.search_order = order
                self.get_logger().info(f'search order: {[self.search_viewpoints[j] for j in self.search_order]}')
            if not 0 <= req.index < len(self.search_order):
                res.success, res.message = False, 'no such viewpoint'
                return res
            if self.survey_cancel.is_set():
                res.success, res.message = False, 'survey cancelled'
                return res
            if self.loc_state() not in self.require_loc:
                res.success, res.message = False, f'localization {self.loc_state()}; not moving'
                return res
            x, y, yaw = self.search_viewpoints[self.search_order[req.index]]
            ok, msg = self._visit(req.index, x, y, yaw)
            res.success, res.message = ok, f'{msg} at ({x:.1f}, {y:.1f})'
            return res
        finally:
            self.busy.release()

    def on_survey(self, req, res):
        if not self.busy.acquire(blocking=False):
            res.success, res.message = False, 'busy'
            return res
        try:
            self.survey_cancel.clear()
            if self.loc_state() not in self.require_loc:
                res.success, res.message = False, f'localization {self.loc_state()}; not moving'
                return res
            for i, (x, y, yaw) in enumerate(self.viewpoints):
                ok, msg = self._visit(i, x, y, yaw)
                if not ok:
                    res.success, res.message = False, msg
                    return res
            res.success, res.message = True, f'survey done ({len(self.viewpoints)} viewpoints)'
            return res
        finally:
            self.busy.release()


def main():
    rclpy.init()
    node = NavigationClient()
    ex = MultiThreadedExecutor(num_threads=6)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
