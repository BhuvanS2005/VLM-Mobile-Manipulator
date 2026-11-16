#!/usr/bin/env python3
"""M6 failure-handling tests against the full system started by ./start_major_project.sh
(robot at the layout start). Ground truth (gz-transport) is used only for checking.

  midroute  navigation failure: a goal is sent, and once the robot has driven 1 m an enclosure
            (0.5 m walls, sensed by the 3D lidar) is spawned around the goal -> Nav2 replanning fails
            -> the client must report NO_ROUTE (planner rejection, not a timeout), robot stopped,
            no collision. (The NO_ROUTE mapping of a mid-drive blockage was added in M3, never tested.)
  sensor    sensor loss during a task: survey + command through the backend; while NAVIGATING the
            perception process is killed (simulated crash) -> the executor safety supervisor must stop
            the task (SAFETY_STOP), the robot must stop and no success may be reported.
Run:  python3 tests/simulation/test_m6_failures.py [--steps midroute sensor]
"""
import argparse
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time

import rclpy
import requests
from geometry_msgs.msg import PoseStamped
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from mm_interfaces.action import ApproachTarget
from mm_interfaces.msg import Notification, TaskState
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_srvs.srv import Trigger

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
API = 'http://127.0.0.1:8000'
ROBOT = 'industrial_mobile_manipulator'


def spawn_box(name, x, y, sx, sy, sz):
    sdf = (f'<sdf version="1.9"><model name="{name}"><static>true</static><pose>{x} {y} 0 0 0 0</pose>'
           f'<link name="l"><collision name="c"><pose>0 0 {sz / 2} 0 0 0</pose><geometry><box><size>'
           f'{sx} {sy} {sz}</size></box></geometry></collision><visual name="v"><pose>0 0 {sz / 2} 0 0 0'
           f'</pose><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></visual></link>'
           f'</model></sdf>').replace('"', '\\"')
    out = subprocess.run(['gz', 'service', '-s', '/world/lab/create', '--reqtype', 'gz.msgs.EntityFactory',
                          '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', f'sdf: "{sdf}"'],
                         capture_output=True, text=True, timeout=20).stdout
    return 'true' in out


def project_pid(fragment):
    """PID of a process started by this project (env marker) whose command line contains fragment."""
    for d in os.listdir('/proc'):
        if not d.isdigit():
            continue
        try:
            with open(f'/proc/{d}/cmdline', 'rb') as fh:
                cmd = fh.read().replace(b'\0', b' ').decode()
            with open(f'/proc/{d}/environ', 'rb') as fh:
                env = fh.read()
        except OSError:
            continue
        if fragment in cmd and b'MAJOR_PROJECT_SESSION=1' in env and 'ros2 run' not in cmd:
            return int(d)
    return None


class Probe(Node):
    def __init__(self):
        super().__init__('m6_probe', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.lock = threading.Lock()
        self.gt = None
        self.track = []
        self.gz = GzNode()
        self.gz.subscribe(Pose_V, '/world/lab/dynamic_pose/info', self.on_gt)
        latched = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.states, self.notes = [], []
        self.create_subscription(TaskState, '/task/state', lambda m: self.states.append(m), latched)
        self.create_subscription(Notification, '/task/notification', lambda m: self.notes.append(m),
                                 latched)
        self.approach = ActionClient(self, ApproachTarget, '/navigation/approach')
        self.survey = self.create_client(Trigger, '/navigation/survey')

    def on_gt(self, m):
        for p in m.pose:
            if p.name == ROBOT:
                with self.lock:
                    self.gt = (p.position.x, p.position.y)
                    self.track.append((time.monotonic(), p.position.x, p.position.y))
                    del self.track[:-5000]

    def pos(self):
        with self.lock:
            return self.gt

    def spin_for(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def driven_since(self, t0):
        with self.lock:
            pts = [(x, y) for t, x, y in self.track if t >= t0]
        return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))

    def still(self, sec=4.0):
        a = self.pos()
        self.spin_for(sec)
        b = self.pos()
        return math.hypot(b[0] - a[0], b[1] - a[1])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--steps', nargs='*', default=['midroute', 'sensor'])
    args = ap.parse_args()
    rclpy.init()
    p = Probe()
    results = []

    def record(name, ok, detail):
        results.append({'name': name, 'pass': bool(ok), 'detail': detail})
        print(f'{"PASS" if ok else "FAIL"}  {name}: {detail}', flush=True)

    try:
        t0 = time.monotonic()
        while (p.pos() is None or not p.approach.server_is_ready()) and time.monotonic() - t0 < 60:
            p.spin_for(0.5)
        if 'midroute' in args.steps:
            goal = PoseStamped()
            goal.header.frame_id = 'map'
            goal.pose.position.x, goal.pose.position.y = -3.0, 2.4
            goal.pose.orientation.w = 1.0
            p.approach.wait_for_server(timeout_sec=30)
            fut = p.approach.send_goal_async(ApproachTarget.Goal(target_kind='pose', pose=goal))
            end = time.monotonic() + 20
            while not fut.done() and time.monotonic() < end:
                p.spin_for(0.1)
            res_fut = fut.result().get_result_async()
            t_start, spawned = time.monotonic(), False
            end = time.monotonic() + 900
            while not res_fut.done() and time.monotonic() < end:
                p.spin_for(0.2)
                if not spawned and p.driven_since(t_start) > 1.0:
                    spawned = all(spawn_box(n, cx, cy, sx, sy, 0.5) for n, (cx, cy, sx, sy) in {
                        'm6_n': (-3.0, 3.1, 1.6, 0.2), 'm6_s': (-3.0, 1.7, 1.6, 0.2),
                        'm6_e': (-2.3, 2.4, 0.2, 1.6), 'm6_w': (-3.7, 2.4, 0.2, 1.6)}.items())
                    pos_at_spawn = p.pos()
            r = res_fut.result().result if res_fut.done() else None
            moved_after = p.still(4.0)
            record('M6a navigation failure: route blocked mid-drive -> NO_ROUTE, robot stopped',
                   spawned and r is not None and not r.success and r.error_code == 'NO_ROUTE'
                   and moved_after < 0.01,
                   f'enclosure spawned after 1 m at ({pos_at_spawn[0]:.2f}, {pos_at_spawn[1]:.2f})='
                   f'{spawned}; result {r.error_code if r else None}: {r.message if r else "timeout"}; '
                   f'recoveries {r.recoveries if r else None}; final GT ({p.pos()[0]:.2f}, '
                   f'{p.pos()[1]:.2f}); moved in 4 s afterwards {moved_after * 1000:.1f} mm')

        if 'sensor' in args.steps:
            p.survey.wait_for_service(timeout_sec=30)
            f = p.survey.call_async(Trigger.Request())
            end = time.monotonic() + 900
            while not f.done() and time.monotonic() < end:
                p.spin_for(0.5)
            n0 = len(p.states)
            tid = requests.post(f'{API}/api/command', timeout=15, json={
                'text': 'Pick up the red bottle and put it in the placement area'}).json().get('task_id')
            killed, pid = False, None
            end = time.monotonic() + 1200
            final = None
            while time.monotonic() < end:
                p.spin_for(0.3)
                mine = [s for s in p.states[n0:] if s.task_id == tid]
                if not killed and mine and mine[-1].state == 'NAVIGATING':
                    p.spin_for(3.0)
                    pid = project_pid('perception/object_perception')
                    if pid:
                        os.kill(pid, signal.SIGKILL)          # simulated perception crash
                        killed = True
                if mine and mine[-1].state in ('COMPLETED', 'FAILED', 'CANCELLED', 'TASK_INVALID',
                                               'WAITING_FOR_USER'):
                    final = mine[-1]
                    break
            moved_after = p.still(4.0)
            notes = [f'{n.code}: {n.text}' for n in p.notes if n.task_id == tid][-2:]
            record('M6b sensor loss mid-task (perception killed) -> SAFETY_STOP, robot stopped',
                   killed and final is not None and final.state == 'FAILED'
                   and any(n.code == 'SAFETY_STOP' for n in p.notes if n.task_id == tid)
                   and moved_after < 0.01,
                   f'perception pid {pid} killed while NAVIGATING={killed}; final '
                   f'{final.state if final else None}: {final.message if final else ""}; '
                   f'notifications {notes}; moved in 4 s afterwards {moved_after * 1000:.1f} mm')
    finally:
        print(f'\n{sum(r["pass"] for r in results)}/{len(results)} passed', flush=True)
        with open(os.path.join(ROOT, 'logs', 'm6_failures.json'), 'w') as fh:
            json.dump(results, fh, indent=1)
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
