#!/usr/bin/env python3
"""Build and save the lab map with SLAM Toolbox + Nav2 (run against `bringup.launch.py nav:=mapping`).

Spins in place, drives to a few mapping waypoints with Nav2 (collision-checked, unknown space allowed),
spinning at each, then saves maps/lab.{yaml,pgm} (map_saver) and maps/lab_posegraph (SLAM Toolbox).

SLAM Toolbox starts its map frame at the robot's start pose. Waypoints are given in WORLD coordinates
and converted; the saved map's origin is then shifted by the start pose so that map == world frame
(start yaw must be 0 for this pure translation).

    python3 scripts/build_map.py [--waypoints x,y x,y ...]
"""
import argparse
import math
import os
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose, Spin
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from slam_toolbox.srv import SerializePoseGraph

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
DEFAULT_WAYPOINTS = ['-2.0,-2.6', '-1.2,0.3', '1.2,-2.0', '2.6,-0.4', '2.4,1.3', '-2.0,2.4']


def wait(node, fut, timeout):
    end = time.monotonic() + timeout
    while not fut.done() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    return fut.result() if fut.done() else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--waypoints', nargs='*', default=DEFAULT_WAYPOINTS)
    ap.add_argument('--out', default=os.path.join(ROOT, 'maps', 'lab'))
    ap.add_argument('--start', default=None, help='x,y of the start pose (default: layout)')
    args = ap.parse_args()
    import yaml
    if args.start:
        sx, sy = map(float, args.start.split(','))
        syaw = 0.0
    else:
        with open(os.path.join(ROOT, 'config', 'world', 'lab_layout.yaml')) as fh:
            st = yaml.safe_load(fh)['robot_start']
        sx, sy, syaw = st['x'], st['y'], st.get('yaw', 0.0)
    if abs(syaw) > 1e-6:
        print('start yaw must be 0 for the map-origin shift')
        return 1
    rclpy.init()
    n = Node('build_map', parameter_overrides=[Parameter('use_sim_time', value=True)])
    nav, spin = ActionClient(n, NavigateToPose, 'navigate_to_pose'), ActionClient(n, Spin, 'spin')
    if not nav.wait_for_server(timeout_sec=120) or not spin.wait_for_server(timeout_sec=30):
        print('Nav2 not available')
        return 1

    def do_spin():
        g = Spin.Goal(target_yaw=2 * math.pi)
        g.time_allowance.sec = 120
        h = wait(n, spin.send_goal_async(g), 10)
        r = wait(n, h.get_result_async(), 150) if h and h.accepted else None
        print(f'  spin: {"ok" if r and r.status == 4 else "FAILED"}', flush=True)

    do_spin()
    for wp in args.waypoints:
        x, y = map(float, wp.split(','))
        ps = PoseStamped()      # world -> SLAM map frame (origin at the start pose)
        ps.header.frame_id = 'map'
        ps.pose.position.x, ps.pose.position.y = x - sx, y - sy
        ps.pose.orientation.w = 1.0
        t0 = time.monotonic()
        h = wait(n, nav.send_goal_async(NavigateToPose.Goal(pose=ps)), 10)
        r = wait(n, h.get_result_async(), 300) if h and h.accepted else None
        ok = r is not None and r.status == 4
        print(f'waypoint ({x}, {y}): {"reached" if ok else "FAILED"} in {time.monotonic() - t0:.0f} s',
              flush=True)
        if ok:
            do_spin()

    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    res = subprocess.run(['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', args.out,
                          '--ros-args', '-p', 'use_sim_time:=true', '-p', 'save_map_timeout:=10.0'],
                         capture_output=True, text=True, timeout=60)
    print('map_saver:', 'ok' if os.path.exists(args.out + '.yaml') else res.stderr[-400:])
    if os.path.exists(args.out + '.yaml'):
        with open(args.out + '.yaml') as fh:
            meta = yaml.safe_load(fh)
        ox, oy, oyaw = meta['origin']
        meta['origin'] = [round(ox + sx, 4), round(oy + sy, 4), oyaw]
        with open(args.out + '.yaml', 'w') as fh:
            yaml.safe_dump(meta, fh, default_flow_style=None)
        print(f'map origin shifted by start pose ({sx}, {sy}): {meta["origin"]} (map frame == world)')
    cli = n.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')
    if cli.wait_for_service(timeout_sec=10):
        r = wait(n, cli.call_async(SerializePoseGraph.Request(filename=args.out + '_posegraph')), 30)
        print('posegraph:', 'ok' if r is not None else 'FAILED')
    n.destroy_node()
    rclpy.shutdown()
    return 0 if os.path.exists(args.out + '.yaml') else 1


if __name__ == '__main__':
    sys.exit(main())
