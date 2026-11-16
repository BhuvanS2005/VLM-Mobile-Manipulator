#!/usr/bin/env python3
"""M3 simulation tests 5, 6, 7 + no-route + unreliable localization, headless.

Prerequisite: saved map (scripts/build_map.py) and
    ros2 launch launch/bringup.launch.py nav:=localization          (robot at the layout start)
Run:
    python3 tests/simulation/test_m3_navigation.py [--only T5 T6 T7 NOROUTE KIDNAP]
Every test starts from its own pose (gz set_pose + AMCL re-initialised + costmaps cleared), so a
failure cannot cascade into the next test.

Ground truth for CHECKING only: a direct gz-transport subscription to /world/lab/dynamic_pose/info
(the ros_gz TFMessage conversion drops entity names), plus the
known shapes from config/world/lab_layout.yaml and the obstacles this test spawns. Clearance =
min 2D distance between the robot's real footprint (x -0.475..0.540, y +-0.390) and any obstacle.
Test-side environment changes: gz create/remove/set_pose services and the cart's velocity topic.
"""
import json
import math
import os
import subprocess
import sys
import threading
import time

import numpy as np
import rclpy
import requests
import yaml
from geometry_msgs.msg import PoseStamped
from mm_interfaces.action import ApproachTarget
from mm_interfaces.msg import DetectedObjectArray, DetectedSurfaceArray, LocalizationStatus, TaskState
from nav2_msgs.msg import CollisionMonitorState
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_srvs.srv import Trigger
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.srv import ClearEntireCostmap
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
API = 'http://127.0.0.1:8000'
ROBOT = 'industrial_mobile_manipulator'
FOOTPRINT = np.array([[0.540, 0.390], [0.540, -0.390], [-0.475, -0.390], [-0.475, 0.390]])
FURN = {'table': (1.2, 0.6), 'placement_area': (0.8, 0.6), 'shelf': (0.9, 0.4)}


# ------------------------------------------------------------------ geometry for checking
def rect(cx, cy, w, h, yaw=0.0):
    c, s = math.cos(yaw), math.sin(yaw)
    pts = np.array([[w / 2, h / 2], [w / 2, -h / 2], [-w / 2, -h / 2], [-w / 2, h / 2]])
    return pts @ np.array([[c, s], [-s, c]]) + [cx, cy]


def seg_dist(p, a, b):
    ab = b - a
    t = np.clip(((p - a) @ ab) / max(ab @ ab, 1e-12), 0, 1)
    return np.linalg.norm(p - (a + np.outer(t, ab) if p.ndim > 1 else a + t * ab), axis=-1)


def inside(poly, pts):
    """Points strictly inside a convex polygon (any vertex order)."""
    cr = []
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        cr.append((b[0] - a[0]) * (pts[:, 1] - a[1]) - (b[1] - a[1]) * (pts[:, 0] - a[0]))
    cr = np.array(cr)
    return (cr > 0).all(axis=0) | (cr < 0).all(axis=0)


def poly_dist(P, Q):
    """Min distance between two convex polygons (0 if they overlap)."""
    if inside(P, Q).any() or inside(Q, P).any():
        return 0.0
    d = np.inf
    for A, B in ((P, Q), (Q, P)):
        for i in range(len(B)):
            d = min(d, seg_dist(A, B[i], B[(i + 1) % len(B)]).min())
    return float(d)


def robot_poly(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return FOOTPRINT @ np.array([[c, s], [-s, c]]) + [x, y]


def circle_poly(cx, cy, r, n=16):
    a = np.linspace(0, 2 * np.pi, n, endpoint=False)
    return np.column_stack([cx + r * np.cos(a), cy + r * np.sin(a)])


def static_obstacles(layout):
    obs = {}
    hx, hy = layout['world']['room']['size_x'] / 2, layout['world']['room']['size_y'] / 2
    T = layout['world']['room'].get('wall_thickness', 0.1)
    obs['wall_n'] = rect(0, hy, 2 * hx, T)
    obs['wall_s'] = rect(0, -hy, 2 * hx, T)
    obs['wall_e'] = rect(hx, 0, T, 2 * hy)
    obs['wall_w'] = rect(-hx, 0, T, 2 * hy)
    for f in layout['furniture']:
        w, h = FURN[f['type']]
        obs[f['name']] = rect(f['x'], f['y'], w, h, f.get('yaw', 0.0))
    for o in layout['obstacles']:
        if o.get('moving'):
            continue
        obs[o['name']] = rect(o['x'], o['y'], o['size'][0], o['size'][1], o.get('yaw', 0.0)) \
            if o['type'] == 'box' else circle_poly(o['x'], o['y'], o['radius'])
    return obs


# ------------------------------------------------------------------ gz helpers (test side)
def gz(service, reqtype, req, reptype='gz.msgs.Boolean'):
    out = subprocess.run(['gz', 'service', '-s', service, '--reqtype', reqtype, '--reptype', reptype,
                          '--timeout', '5000', '--req', req], capture_output=True, text=True,
                         timeout=20).stdout
    return 'true' in out


def spawn_box(name, x, y, sx, sy, sz):
    sdf = (f'<sdf version="1.9"><model name="{name}"><static>true</static><pose>{x} {y} 0 0 0 0</pose>'
           f'<link name="l"><collision name="c"><pose>0 0 {sz / 2} 0 0 0</pose><geometry><box><size>'
           f'{sx} {sy} {sz}</size></box></geometry></collision><visual name="v"><pose>0 0 {sz / 2} 0 0 0'
           f'</pose><geometry><box><size>{sx} {sy} {sz}</size></box></geometry><material><ambient>'
           f'0.9 0.5 0.1 1</ambient><diffuse>0.9 0.5 0.1 1</diffuse></material></visual></link>'
           f'</model></sdf>').replace('"', '\\"')
    return gz('/world/lab/create', 'gz.msgs.EntityFactory', f'sdf: "{sdf}"')


def remove(name):
    return gz('/world/lab/remove', 'gz.msgs.Entity', f'name: "{name}" type: MODEL')


def set_pose(name, x, y, yaw):
    return gz('/world/lab/set_pose', 'gz.msgs.Pose',
              f'name: "{name}", position: {{x: {x}, y: {y}, z: 0.02}}, orientation: '
              f'{{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}')


def cart_velocity(vx, vy):
    subprocess.run(['gz', 'topic', '-t', '/model/cart_1/cmd_vel', '-m', 'gz.msgs.Twist', '-p',
                    f'linear: {{x: {vx}, y: {vy}}}'], capture_output=True, timeout=10)


# ------------------------------------------------------------------ probe node
class Probe(Node):
    def __init__(self, layout):
        super().__init__('m3_nav_probe', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.static = static_obstacles(layout)
        self.extra = {}                       # spawned test obstacles: name -> polygon
        self.gt, self.cart = None, None
        self.lock = threading.Lock()
        self.track = []                       # (t, x, y, yaw, clearance, nearest)
        self.cm_events = []
        self.loc = None
        self.objects, self.surfaces, self.states = {}, {}, []
        self.gz = GzNode()
        self.gz.subscribe(Pose_V, '/world/lab/dynamic_pose/info', self.on_gt)
        self.create_subscription(CollisionMonitorState, '/collision_monitor_state',
                                 lambda m: self.cm_events.append(
                                     (self.now(), m.action_type, m.polygon_name)), 10)
        self.create_subscription(LocalizationStatus, '/localization/status',
                                 lambda m: setattr(self, 'loc', m), 10)
        self.create_subscription(DetectedObjectArray, '/perception/objects',
                                 lambda m: setattr(self, 'objects', {o.id: o for o in m.objects}), 10)
        self.create_subscription(DetectedSurfaceArray, '/perception/surfaces',
                                 lambda m: setattr(self, 'surfaces', {s.id: s for s in m.surfaces}), 10)
        self.create_subscription(TaskState, '/task/state', lambda m: self.states.append(m),
                                 QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.approach = ActionClient(self, ApproachTarget, '/navigation/approach')
        self.survey = self.create_client(Trigger, '/navigation/survey')
        self.initpose = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        self.clear = [self.create_client(ClearEntireCostmap, s) for s in (
            '/global_costmap/clear_entirely_global_costmap',
            '/local_costmap/clear_entirely_local_costmap')]

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_gt(self, m):          # gz-transport thread
        for t in m.pose:
            name = t.name
            if name not in (ROBOT, 'cart_1'):
                continue
            q = t.orientation
            pose = (t.position.x, t.position.y,
                    math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
            if name == ROBOT:
                self.gt = pose
            elif name == 'cart_1':
                self.cart = pose
        if self.gt is None:
            return
        rp = robot_poly(*self.gt)
        obs = dict(self.static)
        obs.update(self.extra)
        if self.cart:
            obs['cart_1'] = rect(self.cart[0], self.cart[1], 0.6, 0.4, self.cart[2])
        dists = {k: poly_dist(rp, v) for k, v in obs.items()}
        k = min(dists, key=dists.get)
        with self.lock:
            if not self.track or self.now() - self.track[-1][0] > 0.2:
                self.track.append((self.now(), *self.gt, dists[k], k))

    def spin_for(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def dwell(self, sim_sec):
        end = self.now() + sim_sec
        while self.now() < end:
            self.spin_for(0.1)

    def wait_future(self, fut, timeout, during=None):
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            self.spin_for(0.1)
            if during:
                during()
        return fut.result() if fut.done() else None

    def run_approach(self, timeout=900, during=None, **goal_kw):
        g = ApproachTarget.Goal(**goal_kw)
        if not self.approach.wait_for_server(timeout_sec=30):
            return None
        h = self.wait_future(self.approach.send_goal_async(g), 20)
        if h is None or not h.accepted:
            return None
        r = self.wait_future(h.get_result_async(), timeout, during)
        return r.result if r else None

    def reset_robot(self, x, y, yaw, timeout=60.0):
        """Test setup: teleport, re-initialise AMCL at the true pose, clear costmaps, wait for
        localization OK. Returns True when localization is OK at the new pose."""
        set_pose(ROBOT, x, y, yaw)
        self.dwell(1.0)
        m = PoseWithCovarianceStamped()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = x, y
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        m.pose.covariance[0] = m.pose.covariance[7] = 0.01
        m.pose.covariance[35] = 0.005
        self.initpose.publish(m)
        self.dwell(2.0)
        for c in self.clear:
            if c.wait_for_service(timeout_sec=5.0):
                self.wait_future(c.call_async(ClearEntireCostmap.Request()), 10)
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.spin_for(0.3)
            if self.loc and self.loc.state == 'OK' and self.gt and \
                    math.hypot(self.gt[0] - x, self.gt[1] - y) < 0.05:
                self.dwell(2.0)             # let the costmaps refill from the sensors
                return True
        return False

    def segment(self, t0):
        with self.lock:
            return [s for s in self.track if s[0] >= t0]


def summary(seg):
    if not seg:
        return {'samples': 0}
    xy = np.array([[s[1], s[2]] for s in seg])
    cl = min(seg, key=lambda s: s[4])
    return {'samples': len(seg), 'driven_m': round(float(np.linalg.norm(np.diff(xy, axis=0), axis=1).sum()), 2),
            'min_clearance_m': round(cl[4], 3), 'nearest': cl[5],
            'sim_time_s': round(seg[-1][0] - seg[0][0], 1)}


def main():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument('--only', nargs='*', default=['T5', 'T6', 'T7', 'NOROUTE', 'KIDNAP'])
    run = set(ap.parse_args().only)
    with open(os.path.join(ROOT, 'config', 'world', 'lab_layout.yaml')) as fh:
        layout = yaml.safe_load(fh)
    rclpy.init()
    p = Probe(layout)
    results = []

    def record(name, ok, detail):
        results.append({'name': name, 'pass': bool(ok), 'detail': detail})
        print(f'{"PASS" if ok else "FAIL"}  {name}: {detail}', flush=True)

    try:
        t0 = time.monotonic()
        while time.monotonic() - t0 < 180:
            p.spin_for(0.5)
            if p.gt and p.loc and p.loc.state == 'OK' and p.approach.server_is_ready():
                break
        else:
            print(f'not ready: gt={p.gt} loc={p.loc.state if p.loc else None}')
            return 1
        print(f'ready: robot GT {np.round(p.gt, 3).tolist()}, localization {p.loc.state} '
              f'(match {p.loc.match_ratio:.2f})', flush=True)

        if 'T5' in run:
            # ---------------- Test 5: autonomous navigation from a distant start
            ts = p.now()
            start = p.gt
            r = p.wait_future(p.survey.call_async(Trigger.Request()), 900)
            seg = summary(p.segment(ts))
            record('T5a survey from the distant start (viewpoint + 360 spin)',
                   r is not None and r.success and seg['min_clearance_m'] > 0.0,
                   f'start GT ({start[0]:.2f}, {start[1]:.2f}); {r.message if r else "timeout"}; {seg}')
            p.spin_for(2.0)
            resp = requests.post(f'{API}/api/command', timeout=15, json={
                'text': 'Pick up the red bottle and put it in the placement area'}).json()
            tid, end, st = resp.get('task_id'), time.monotonic() + 180, None
            while time.monotonic() < end:
                p.spin_for(0.3)
                mine = [s for s in p.states if s.task_id == tid]
                if mine and mine[-1].state in ('TASK_VALID', 'TASK_INVALID', 'WAITING_FOR_USER', 'FAILED'):
                    st = mine[-1]
                    break
            record('T5b task verified from perception memory after the survey',
                   st is not None and st.state == 'TASK_VALID' and st.object_id.startswith('red'),
                   f'state {st.state if st else None}; object {st.object_id if st else None}; '
                   f'destination {st.destination_id if st else None}')
            obj_id = st.object_id if st and st.state == 'TASK_VALID' else ''
            dest_id = st.destination_id if st and st.state == 'TASK_VALID' else ''
            ts = p.now()
            res = p.run_approach(target_kind='object', target_id=obj_id) if obj_id else None
            p.spin_for(1.5)
            seg = summary(p.segment(ts))
            bottle = next(o for o in layout['objects'] if o['name'] == 'red_bottle')
            table = next(f for f in layout['furniture'] if f['name'] == bottle['surface'])
            bx, by = table['x'] + bottle['dx'], table['y'] + bottle['dy']
            x, y, yaw = p.gt
            dx, dy = bx - x, by - y
            fwd = dx * math.cos(yaw) + dy * math.sin(yaw)
            lat = -dx * math.sin(yaw) + dy * math.cos(yaw)
            record('T5c approach to the verified red bottle (standoff for the arm)',
                   res is not None and res.success and 0.75 <= fwd <= 0.95 and abs(lat) <= 0.08
                   and seg['min_clearance_m'] > 0.0,
                   f'{res.error_code if res else None} "{res.message if res else ""}"; bottle in robot '
                   f'frame: ahead {fwd:.3f} m (target 0.85), lateral {lat:+.3f} m; recoveries '
                   f'{res.recoveries if res else None}; {seg}')

        if 'T6' in run:
            # ---------------- Test 6: static obstacles between robot and target (not in the map)
            # setup: survey (gives the placement-area track), then start at the table_1 side
            p.reset_robot(3.2, -0.2, -math.pi / 2)
            p.wait_future(p.survey.call_async(Trigger.Request()), 600)
            pas = [sf for sf in p.surfaces.values() if sf.surface_type == 'placement_area']
            dest_id = pas[0].id if pas else ''
            ok_start = p.reset_robot(2.8, -1.3, -math.pi / 2)
            if not ok_start:
                record('T6 setup', False, 'reset to the start pose failed')
            # barrier between the start and the placement area, clear of both poses
            barrier = {'t6_box_a': (3.45, -1.85), 't6_box_b': (3.45, -1.25), 't6_box_c': (3.45, -0.65)}
            for name, (bx_, by_) in barrier.items():
                spawn_box(name, bx_, by_, 0.3, 0.6, 0.8)
                p.extra[name] = rect(bx_, by_, 0.3, 0.6)
            p.dwell(3.0)
            ts = p.now()
            pa = p.surfaces.get(dest_id)
            res = p.run_approach(target_kind='surface', target_id=dest_id) if dest_id and ok_start else None
            p.spin_for(1.5)
            seg = summary(p.segment(ts))
            trk = p.segment(ts)
            crossed = [s for s in trk if 3.2 < s[1] < 3.7]
            detour = max((s[2] for s in crossed), default=float('nan'))
            record('T6 static obstacles not in the map: safe route around them',
                   res is not None and res.success and seg['min_clearance_m'] > 0.0
                   and detour > -0.35,
                   f'{res.error_code if res else None} "{res.message if res else ""}"; barrier x 3.3-3.6, '
                   f'y -2.15..-0.35; robot crossed x 3.2-3.7 at max y {detour:.2f}; final GT '
                   f'({p.gt[0]:.2f}, {p.gt[1]:.2f}, {math.degrees(p.gt[2]):.0f} deg); front-to-area-edge gap '
                   f'{poly_dist(robot_poly(*p.gt), p.static["placement_area"]):.3f} m; placement area '
                   f'track {pa.id if pa else None}; {seg}')
            for name in barrier:
                remove(name)
                p.extra.pop(name, None)

        goal = PoseStamped()
        goal.header.frame_id = 'map'
        if 'T7' in run:
            # ---------------- Test 7: moving obstacle during navigation
            set_pose('cart_1', 1.0, 1.6, 0.0)          # park the cart north of the expected route
            if not p.reset_robot(4.0, -0.4, math.pi):
                record('T7 setup', False, 'reset to the start pose failed')
            p.dwell(2.0)
            goal = PoseStamped()
            goal.header.frame_id = 'map'
            goal.pose.position.x, goal.pose.position.y = -3.0, 0.3
            goal.pose.orientation.z, goal.pose.orientation.w = 1.0, 0.0     # yaw = pi
            state = {'phase': 'wait', 't': None}
            ts = p.now()

            def drive_cart():
                if p.gt is None or p.cart is None:
                    return
                if state['phase'] == 'wait' and p.gt[0] < 2.6:
                    cart_velocity(0.0, -0.35)          # cross the route southwards
                    state.update(phase='moving', t=p.now())
                elif state['phase'] == 'moving' and (p.now() - state['t'] > 5.0 or p.cart[1] < 0.0):
                    cart_velocity(0.0, 0.0)
                    state['phase'] = 'stopped'
            n_cm0 = len(p.cm_events)
            res = p.run_approach(target_kind='pose', pose=goal, during=drive_cart)
            cart_velocity(0.0, 0.0)
            p.spin_for(1.5)
            seg = summary(p.segment(ts))
            cm = p.cm_events[n_cm0:]
            acts = sorted({(a, n) for _, a, n in cm if a != 0})
            near_cart = min((s[4] for s in p.segment(ts) if s[5] == 'cart_1'), default=float('nan'))
            record('T7 moving obstacle during navigation: slow/stop/replan, no collision',
                   res is not None and res.success and seg['min_clearance_m'] > 0.0
                   and state['phase'] != 'wait',
                   f'{res.error_code if res else None} "{res.message if res else ""}"; cart phase '
                   f'{state["phase"]}, final cart GT {np.round(p.cart, 2).tolist() if p.cart else None}; '
                   f'collision-monitor actions {acts} ({len(cm)} msgs); min clearance to cart '
                   f'{near_cart:.3f} m; recoveries {res.recoveries if res else None}; {seg}')

        if 'NOROUTE' in run:
            # ---------------- extra: no route -> stop without moving
            # start with good localization (>= 0.10 m from every obstacle), THEN add the enclosure
            if not p.reset_robot(-3.5, 0.0, 0.0):
                record('extra: goal enclosed by obstacles -> no route', False, 'setup: reset failed')
            box = {'nr_n': (-3.0, 3.1, 1.6, 0.2), 'nr_s': (-3.0, 1.7, 1.6, 0.2),
                   'nr_e': (-2.3, 2.4, 0.2, 1.6), 'nr_w': (-3.7, 2.4, 0.2, 1.6)}
            for name, (cx, cy, sx, sy) in box.items():
                spawn_box(name, cx, cy, sx, sy, 0.5)   # 0.5 m: the mast 3D lidar sees all 4 sides
                p.extra[name] = rect(cx, cy, sx, sy)
            p.dwell(4.0)                             # 3D lidar / scan mark the enclosure
            before = p.gt
            goal.pose.position.x, goal.pose.position.y = -3.0, 2.4
            ts = p.now()
            res = p.run_approach(target_kind='pose', pose=goal, timeout=600)
            p.spin_for(1.5)
            after = p.gt
            moved = math.hypot(after[0] - before[0], after[1] - before[1])
            seg = summary(p.segment(ts))
            record('extra: goal enclosed by obstacles -> no route, robot stays safe',
                   res is not None and not res.success and res.error_code == 'NO_ROUTE'   # planner rejection only
                   and moved < 0.02 and seg.get('min_clearance_m', 1) > 0.0,
                   f'{res.error_code if res else None} "{res.message if res else ""}"; robot moved '
                   f'{moved:.2f} m; {seg}')
            for name in box:
                remove(name)
                p.extra.pop(name, None)

        if 'KIDNAP' in run:
            # ---------------- extra: unreliable localization (kidnapped robot) -> stop
            if not p.reset_robot(-4.5, -2.0, 0.0):      # layout start pose (known free)
                record('extra: localization unreliable -> stop', False, 'setup: reset failed')
            goal.pose.position.x, goal.pose.position.y = 2.0, 2.0
            goal.pose.orientation.z, goal.pose.orientation.w = 0.0, 1.0
            kid = {'done': False, 't': None, 'pose_after': None}

            def kidnap():
                if not kid['done'] and p.segment(ts) and summary(p.segment(ts))['driven_m'] > 1.0:
                    x, y, yaw = p.gt
                    set_pose(ROBOT, x, y - 1.2, yaw + 0.6)
                    kid.update(done=True, t=p.now())
            ts = p.now()
            res = p.run_approach(target_kind='pose', pose=goal, during=kidnap, timeout=600)
            p.dwell(3.0)
            a = p.gt
            p.dwell(3.0)
            b = p.gt
            still = math.hypot(b[0] - a[0], b[1] - a[1]) < 0.02 and abs(b[2] - a[2]) < 0.02
            record('extra: localization becomes unreliable -> navigation stops',
                   res is not None and not res.success and res.error_code == 'LOCALIZATION_LOST'
                   and kid['done'] and still,
                   f'{res.error_code if res else None} "{res.message if res else ""}"; kidnapped='
                   f'{kid["done"]}; robot still afterwards={still}; last localization '
                   f'{p.loc.state if p.loc else None} match {p.loc.match_ratio if p.loc else -1:.2f}')
    finally:
        cart_velocity(0.0, 0.0)
        n_ok = sum(r['pass'] for r in results)
        print(f'\n{n_ok}/{len(results)} passed', flush=True)
        with open(os.path.join(ROOT, 'logs', 'm3_navigation.json'), 'w') as fh:
            json.dump(results, fh, indent=1)
        # stop gz-transport callbacks before tearing down Python objects (avoids the pybind11
        # GIL abort seen at interpreter exit in the previous run)
        try:
            p.gz.unsubscribe('/world/lab/dynamic_pose/info')
        except Exception:
            pass
        del p.gz
        p.destroy_node()
        rclpy.shutdown()
    return 0 if results and all(r['pass'] for r in results) else 1


if __name__ == '__main__':
    sys.exit(main())
