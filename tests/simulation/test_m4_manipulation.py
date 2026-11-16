#!/usr/bin/env python3
"""M4 simulation test 8 (grasp and place a reachable object), headless, real Gazebo contacts.

Steps (select with --steps):
  pick   robot spawned in front of table_1 (bringup x:=2.8 y:=-1.60 yaw:=-1.5708): align + pick the
         red bottle through the real actions; checks the bottle is lifted WITH the gripper (GT).
  miss   (same spawn as pick) the bottle is removed by gz while the arm moves to the pre-grasp:
         the gripper closes on nothing -> grasp failure must be detected, the arm recovered, retries
         bounded, and no success reported.
  e2e    (bringup x:=3.2 y:=-0.2 yaw:=-1.5708) survey, then full command through the backend/executor: "Pick up the red bottle and put it in the
         placement area" -> COMPLETED only if placement is verified; GT checks the bottle stands
         upright on the placement area.
Ground truth (gz-transport dynamic poses) is used for CHECKING only.
"""
import argparse
import json
import math
import os
import sys
import threading
import time

import rclpy
import requests
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from mm_interfaces.action import ApproachTarget, Pick
from mm_interfaces.msg import DetectedObjectArray, Notification, TaskState
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
API = 'http://127.0.0.1:8000'
TERMINAL = {'COMPLETED', 'FAILED', 'CANCELLED', 'TASK_INVALID', 'WAITING_FOR_USER'}
PLACEMENT = (5.2, -0.4, 0.6, 0.8)          # centre x, y, size x, size y (layout, yaw 90 deg)


def tilt(q):
    """Angle of the body z axis from vertical (rad)."""
    x, y, z, w = q
    zz = 1 - 2 * (x * x + y * y)
    return math.acos(max(-1.0, min(1.0, zz)))


class Probe(Node):
    def __init__(self):
        super().__init__('m4_probe', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.lock = threading.Lock()
        self.gt = {}
        self.gz = GzNode()
        self.gz.subscribe(Pose_V, '/world/lab/dynamic_pose/info', self.on_gt)
        self.objects, self.joints, self.states, self.notes = {}, {}, [], []
        self.create_subscription(DetectedObjectArray, '/perception/objects',
                                 lambda m: setattr(self, 'objects', {o.id: o for o in m.objects}), 10)
        self.create_subscription(JointState, '/joint_states',
                                 lambda m: self.joints.update(zip(m.name, m.position)), 10)
        latched = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(TaskState, '/task/state', lambda m: self.states.append(m), latched)
        self.create_subscription(Notification, '/task/notification', lambda m: self.notes.append(m),
                                 latched)
        self.approach = ActionClient(self, ApproachTarget, '/navigation/approach')
        self.pick = ActionClient(self, Pick, '/manipulation/pick')
        self.survey = self.create_client(Trigger, '/navigation/survey')

    def on_gt(self, m):
        with self.lock:
            for p in m.pose:
                self.gt[p.name] = (p.position.x, p.position.y, p.position.z,
                                   (p.orientation.x, p.orientation.y, p.orientation.z,
                                    p.orientation.w))

    def get(self, name):
        with self.lock:
            return self.gt.get(name)

    def spin_for(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def run(self, client, goal, timeout):
        client.wait_for_server(timeout_sec=30)
        f = client.send_goal_async(goal)
        end = time.monotonic() + 20
        while not f.done() and time.monotonic() < end:
            self.spin_for(0.1)
        h = f.result()
        if h is None or not h.accepted:
            return None
        r = h.get_result_async()
        end = time.monotonic() + timeout
        while not r.done() and time.monotonic() < end:
            self.spin_for(0.2)
        return r.result().result if r.done() else None


def bottle_track(p):
    t = [o for o in p.objects.values() if o.color == 'red' and o.object_type == 'bottle']
    return t[0] if len(t) == 1 else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--steps', nargs='*', default=['pick'])
    args = ap.parse_args()
    rclpy.init()
    p = Probe()
    results = []

    def record(name, ok, detail):
        results.append({'name': name, 'pass': bool(ok), 'detail': detail})
        print(f'{"PASS" if ok else "FAIL"}  {name}: {detail}', flush=True)

    try:
        t0 = time.monotonic()
        while time.monotonic() - t0 < 120:
            p.spin_for(0.5)
            if p.get('red_bottle') and bottle_track(p) and \
                    abs(p.joints.get('arm_forearm_joint', 0) - 0.35) < 0.05:
                break
        else:
            print('not ready (GT / red bottle track / observe pose)')
            return 1
        b0 = p.get('red_bottle')
        print(f'ready: red bottle GT ({b0[0]:.3f}, {b0[1]:.3f}, {b0[2]:.3f})', flush=True)

        if 'pick' in args.steps:
            tr = bottle_track(p)
            r = p.run(p.approach, ApproachTarget.Goal(target_kind='align', target_id=tr.id), 120)
            record('align bottle into the arm plane', r is not None and r.success,
                   f'{r.error_code if r else None}: {r.message if r else "timeout"}')
            tr = bottle_track(p) or tr
            t_start = time.monotonic()
            r = p.run(p.pick, Pick.Goal(object_id=tr.id, max_retries=-1), 600)
            p.spin_for(2.0)
            b = p.get('red_bottle')
            g = [p.joints.get(j, 0) for j in ('gripper_left_finger_joint',
                                               'gripper_right_finger_joint')]
            lifted = b[2] - b0[2]
            record('T8a pick: bottle grasped and lifted by real contact',
                   r is not None and r.success and lifted > 0.08 and tilt(b[3]) < math.radians(20),
                   f'{r.error_code if r else None}: {r.message if r else "timeout"}; attempts '
                   f'{r.attempts if r else None}; bottle GT z {b0[2]:.3f} -> {b[2]:.3f} '
                   f'(+{lifted:.3f} m), tilt {math.degrees(tilt(b[3])):.1f} deg; fingers '
                   f'{g[0]:.4f}/{g[1]:.4f}; {time.monotonic() - t_start:.0f} s wall')

        if 'miss' in args.steps:
            import subprocess
            tr = bottle_track(p)
            p.run(p.approach, ApproachTarget.Goal(target_kind='align', target_id=tr.id), 120)
            tr = bottle_track(p) or tr
            phases = []
            p.pick.wait_for_server(timeout_sec=30)
            f = p.pick.send_goal_async(Pick.Goal(object_id=tr.id, max_retries=-1),
                                       feedback_callback=lambda m: phases.append(m.feedback.phase))
            removed = False
            end = time.monotonic() + 20
            while not f.done() and time.monotonic() < end:
                p.spin_for(0.1)
            h = f.result()
            rf = h.get_result_async()
            end = time.monotonic() + 900
            while not rf.done() and time.monotonic() < end:
                p.spin_for(0.1)
                if not removed and 'PRE_GRASP' in phases:
                    out = subprocess.run(['gz', 'service', '-s', '/world/lab/remove', '--reqtype',
                                          'gz.msgs.Entity', '--reptype', 'gz.msgs.Boolean',
                                          '--timeout', '5000', '--req',
                                          'name: "red_bottle" type: MODEL'],
                                         capture_output=True, text=True).stdout
                    removed = 'true' in out
            r = rf.result().result if rf.done() else None
            p.spin_for(2.0)
            g = [p.joints.get(j, 0) for j in ('gripper_left_finger_joint',
                                               'gripper_right_finger_joint')]
            at_observe = abs(p.joints.get('arm_forearm_joint', 0) - 0.35) < 0.05
            seen = [x for i, x in enumerate(phases) if i == 0 or x != phases[i - 1]]
            record('T8b grasp on nothing: failure detected, arm recovered, bounded retries',
                   removed and r is not None and not r.success and r.attempts <= 3
                   and at_observe and min(g) > 0.03,
                   f'bottle removed during PRE_GRASP={removed}; result '
                   f'{r.error_code if r else None}: {r.message if r else "timeout"}; attempts '
                   f'{r.attempts if r else None}; phases {seen}; arm back at observe={at_observe}; '
                   f'gripper open {g[0]:.3f}/{g[1]:.3f}')

        if 'e2e' in args.steps:
            # perception memory first (bringup started at the survey viewpoint)
            p.survey.wait_for_service(timeout_sec=30)
            f = p.survey.call_async(Trigger.Request())
            end = time.monotonic() + 600
            while not f.done() and time.monotonic() < end:
                p.spin_for(0.5)
            print(f'survey: {f.result().message if f.done() else "timeout"}', flush=True)
            n0 = len(p.states)
            resp = requests.post(f'{API}/api/command', timeout=15, json={
                'text': 'Pick up the red bottle and put it in the placement area'}).json()
            tid = resp.get('task_id')
            end, final = time.monotonic() + 3000, None
            while time.monotonic() < end:
                p.spin_for(0.5)
                mine = [s for s in p.states[n0:] if s.task_id == tid]
                if mine and mine[-1].state in TERMINAL:
                    final = mine[-1]
                    break
            p.spin_for(3.0)
            seq = [s.state for s in p.states[n0:] if s.task_id == tid]
            seq = [s for i, s in enumerate(seq) if i == 0 or s != seq[i - 1]]
            b = p.get('red_bottle')
            cx, cy, sx, sy = PLACEMENT
            on_area = abs(b[0] - cx) <= sx / 2 and abs(b[1] - cy) <= sy / 2
            upright = tilt(b[3]) < math.radians(10)
            at_height = abs(b[2] - 0.40) < 0.02
            notes = [f'{n.code}: {n.text}' for n in p.notes if n.task_id == tid][-3:]
            record('T8 end-to-end grasp + transport + place (COMPLETED only after verification)',
                   final is not None and final.state == 'COMPLETED' and on_area and upright
                   and at_height,
                   f'final {final.state if final else None}; states {seq}; bottle GT ({b[0]:.3f}, '
                   f'{b[1]:.3f}, {b[2]:.3f}) tilt {math.degrees(tilt(b[3])):.1f} deg, on placement '
                   f'area={on_area}; notifications {notes}')
    finally:
        print(f'\n{sum(r["pass"] for r in results)}/{len(results)} passed', flush=True)
        with open(os.path.join(ROOT, 'logs', 'm4_manipulation.json'), 'w') as fh:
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
