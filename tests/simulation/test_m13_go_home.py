#!/usr/bin/env python3
"""M13: "go back to the start" from the placement area (the trip that wedged at table_1's corner).

Prerequisite: ./start_major_project.sh. Setup (test side): Nav2 drives the robot to the placement-area
approach pose (4.17, -0.39, 0) - where the user's return trip started. Then the command goes through the
website API; ground truth (gz-transport) checks the final position.
"""
import json
import math
import sys
import threading
import time
import urllib.request

import rclpy
from geometry_msgs.msg import PoseStamped
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Path
from rclpy.action import ActionClient

URL = 'http://127.0.0.1:8000'
START = (-4.5, -2.0)
GAP = (1.75, 2.45, -2.25, -1.2)        # x0, x1, y0, y1 between crate_2 and table_1


def post(path, data):
    req = urllib.request.Request(URL + path, data=json.dumps(data).encode(), method='POST',
                                 headers={'Content-Type': 'application/json'})
    with urllib.request.urlopen(req, timeout=30) as r:
        return json.load(r)


def status():
    with urllib.request.urlopen(URL + '/api/status', timeout=30) as r:
        return json.load(r).get('state') or {}


def main():
    rclpy.init()
    n = rclpy.create_node('m13_go_home')
    gt, lock = {}, threading.Lock()

    def cb(m):
        for p in m.pose:
            if p.name == 'industrial_mobile_manipulator':
                with lock:
                    gt['r'] = (p.position.x, p.position.y)
    gz = GzNode()
    gz.subscribe(Pose_V, '/world/lab/dynamic_pose/info', cb)
    plans = []
    n.create_subscription(Path, '/plan', lambda m: plans.append(
        [(q.pose.position.x, q.pose.position.y) for q in m.poses]), 10)
    ok = True

    def record(name, cond, detail):
        nonlocal ok
        ok &= bool(cond)
        print(f'{"PASS" if cond else "FAIL"}  {name}: {detail}', flush=True)

    # setup: to the placement-area approach pose (where the wedged trip began)
    ac = ActionClient(n, NavigateToPose, 'navigate_to_pose')
    ac.wait_for_server(timeout_sec=30)
    g = NavigateToPose.Goal()
    g.pose = PoseStamped()
    g.pose.header.frame_id = 'map'
    g.pose.pose.position.x, g.pose.pose.position.y, g.pose.pose.orientation.w = 4.17, -0.39, 1.0
    f = ac.send_goal_async(g)
    rclpy.spin_until_future_complete(n, f, timeout_sec=20)
    rf = f.result().get_result_async()
    rclpy.spin_until_future_complete(n, rf, timeout_sec=600)
    with lock:
        r0 = gt.get('r')
    record('setup: robot at the placement-area approach pose',
           rf.done() and rf.result().status == 4 and r0 and math.hypot(r0[0] - 4.17, r0[1] + 0.39) < 0.3,
           f'GT {tuple(round(v, 2) for v in r0) if r0 else None}')
    plans.clear()

    t0 = time.monotonic()
    r = post('/api/command', {'text': 'go back to the start'})
    tid, st = r.get('task_id'), {}
    while time.monotonic() - t0 < 900:
        rclpy.spin_once(n, timeout_sec=0.5)
        st = status()
        if st.get('task_id') == tid and st.get('state') in ('COMPLETED', 'FAILED', 'TASK_INVALID', 'CANCELLED'):
            break
    time.sleep(2)
    with lock:
        r1 = gt.get('r')
    err = math.hypot(r1[0] - START[0], r1[1] - START[1])
    first = plans[0] if plans else []
    through_gap = any(GAP[0] <= x <= GAP[1] and GAP[2] <= y <= GAP[3] for x, y in first)
    step = max(1, len(first) // 8)
    record('"go back to the start" from the placement area: COMPLETED, GT within 0.25 m of the start',
           st.get('state') == 'COMPLETED' and err <= 0.25,
           f'state {st.get("state")} "{st.get("message")}" after {time.monotonic() - t0:.0f} s; GT '
           f'({r1[0]:.2f}, {r1[1]:.2f}), {err:.2f} m from the start; first plan through the crate_2/'
           f'table_1 gap={through_gap}: {[(round(x, 1), round(y, 1)) for x, y in first[::step]]}')
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
