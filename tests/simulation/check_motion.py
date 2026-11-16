#!/usr/bin/env python3
"""Live base + arm + gripper motion check against the running simulation.

Base: drives forward, strafes and rotates through /cmd_vel. Displacement is measured with the
Gazebo ground-truth model pose (`gz model -p`, test-only) and compared with /odom.
Arm/gripper: sends FollowJointTrajectory goals inside the URDF limits, checks /joint_states reach
them, and checks that a goal beyond the limits is not executed beyond the limits.

    source scripts/env.sh && python3 tests/simulation/check_motion.py
"""
import math
import re
import subprocess
import sys
import time

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

ROBOT = 'industrial_mobile_manipulator'
ARM = ['arm_shoulder_joint', 'arm_upper_joint', 'arm_forearm_joint', 'arm_wrist_joint']
ARM_LIMITS = [(-1.2, 1.2), (-1.5, 1.5), (-1.8, 1.8), (-1.5, 1.5)]
GRIPPER = ['gripper_left_finger_joint', 'gripper_right_finger_joint']


def ground_truth():
    out = subprocess.run(['gz', 'model', '-m', ROBOT, '-p'], capture_output=True, text=True,
                         timeout=15).stdout
    nums = re.findall(r'\[([-\d.e ]+)\]', out.split('Pose')[1])
    x, y, z = map(float, nums[0].split())
    _, _, yaw = map(float, nums[1].split())
    return x, y, yaw


def reset_pose(x=-4.5, y=-2.0):
    """Test setup only: put the robot back at the layout start pose (open floor) via gz set_pose."""
    req = (f'name: "{ROBOT}", position: {{x: {x}, y: {y}, z: 0.02}}, '
           f'orientation: {{x: 0, y: 0, z: 0, w: 1}}')
    out = subprocess.run(['gz', 'service', '-s', '/world/lab/set_pose', '--reqtype', 'gz.msgs.Pose',
                          '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', req],
                         capture_output=True, text=True, timeout=15).stdout
    return 'true' in out


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Tester(Node):
    def __init__(self):
        super().__init__('m1_motion_check')
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.joints = {}
        self.odom = None
        self.sim_t = None   # sim time from /odom header stamps (30 Hz; /clock at ~1 kHz backlogs)
        self.create_subscription(JointState, '/joint_states', self._js, 10)
        self.create_subscription(Odometry, '/odom', self._odom, 10)
        self.arm = ActionClient(self, FollowJointTrajectory,
                                '/arm_controller/follow_joint_trajectory')
        self.grip = ActionClient(self, FollowJointTrajectory,
                                 '/gripper_controller/follow_joint_trajectory')

    def _odom(self, m):
        self.odom = m
        self.sim_t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def _js(self, m):
        self.joints.update(dict(zip(m.name, m.position)))

    def spin_for(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def drive(self, vx, vy, wz, sec):
        """Publish the command for `sec` seconds of SIM time (independent of real-time factor)."""
        t = Twist()
        t.linear.x, t.linear.y, t.angular.z = float(vx), float(vy), float(wz)
        self.sim_t = None   # drop a stale stamp (e.g. after a blocking `gz model` call)
        while self.sim_t is None:
            self.spin_for(0.05)
        self.spin_for(0.3)  # drain queued messages so sim_t is current
        end = self.sim_t + sec
        while self.sim_t < end:
            self.cmd.publish(t)
            self.spin_for(0.05)
        self.cmd.publish(Twist())
        self.spin_for(1.5)

    def trajectory(self, client, names, target, sec):
        if not client.wait_for_server(timeout_sec=10):
            return 'no server'
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = names
        goal.trajectory.points = [JointTrajectoryPoint(
            positions=target, time_from_start=Duration(sec=int(sec)))]
        fut = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10)
        handle = fut.result()
        if handle is None or not handle.accepted:
            return 'rejected'
        res = handle.get_result_async()
        rclpy.spin_until_future_complete(self, res, timeout_sec=sec + 15)
        if res.result() is None:
            return 'timeout'
        return f'error_code={res.result().result.error_code}'


def main():
    rclpy.init()
    n = Tester()
    if not reset_pose():
        print('could not reset robot pose via /world/lab/set_pose')
        return 1
    n.spin_for(2.0)
    results = []

    def record(name, ok, detail):
        results.append(ok)
        print(f'{name:34} {"PASS" if ok else "FAIL"}  {detail}')

    # ---- base: commanded 0.2 m/s or 0.4 rad/s for 4 s of sim time -> expect ~0.8 m / ~1.6 rad
    for name, (vx, vy, wz), axis in [('base forward  vx=0.2', (0.2, 0, 0), 'x'),
                                     ('base strafe   vy=0.2', (0, 0.2, 0), 'y'),
                                     ('base rotate   wz=0.4', (0, 0, 0.4), 'yaw')]:
        x0, y0, th0 = ground_truth()
        o0 = n.odom.pose.pose.position if n.odom else None
        q0 = n.odom.pose.pose.orientation
        n.drive(vx, vy, wz, 4.0)
        x1, y1, th1 = ground_truth()
        dxw, dyw = x1 - x0, y1 - y0
        # displacement in the robot frame at start
        fwd = dxw * math.cos(th0) + dyw * math.sin(th0)
        lat = -dxw * math.sin(th0) + dyw * math.cos(th0)
        dth = wrap(th1 - th0)
        o1 = n.odom.pose.pose.position if n.odom else None
        odom_d = math.hypot(o1.x - o0.x, o1.y - o0.y) if o0 and o1 else float('nan')
        q1 = n.odom.pose.pose.orientation
        odom_yaw = wrap(2 * math.atan2(q1.z, q1.w) - 2 * math.atan2(q0.z, q0.w))
        if axis == 'x':
            ok = 0.6 < fwd < 1.0 and abs(lat) < 0.1 and abs(dth) < 0.1
        elif axis == 'y':
            ok = 0.6 < lat < 1.0 and abs(fwd) < 0.1 and abs(dth) < 0.1
        else:
            ok = 1.2 < dth < 2.0 and math.hypot(dxw, dyw) < 0.1
        record(name, ok, f'ground truth: fwd={fwd:+.3f} m lat={lat:+.3f} m dyaw={dth:+.3f} rad;'
                         f' odom dist={odom_d:.3f} m dyaw={odom_yaw:+.3f} rad')

    # ---- arm within limits
    target = [0.4, 0.5, -0.6, 0.3]
    r = n.trajectory(n.arm, ARM, target, 4)
    n.spin_for(1.0)
    err = max(abs(n.joints.get(j, 99) - t) for j, t in zip(ARM, target))
    record('arm goal within limits', 'error_code=0' in r and err < 0.05,
           f'{r}, max joint error {err:.3f} rad')
    r = n.trajectory(n.arm, ARM, [0.0, 0.0, 0.0, 0.0], 4)
    n.spin_for(1.0)
    err = max(abs(n.joints.get(j, 99)) for j in ARM)
    record('arm back to zero', 'error_code=0' in r and err < 0.05, f'{r}, max error {err:.3f}')

    # ---- arm beyond limits (shoulder 1.6 > 1.2): must not end beyond the limit
    r = n.trajectory(n.arm, ARM, [1.6, 0.0, 0.0, 0.0], 4)
    n.spin_for(1.0)
    q = n.joints.get('arm_shoulder_joint', 99)
    record('arm goal beyond limit not executed', q <= ARM_LIMITS[0][1] + 0.02,
           f'{r}, shoulder ended at {q:.3f} rad (limit 1.2)')
    n.trajectory(n.arm, ARM, [0.0, 0.0, 0.0, 0.0], 4)

    # ---- gripper open / close
    for name, tgt in [('gripper open 0.04', [0.04, 0.04]), ('gripper close 0.0', [0.0, 0.0])]:
        r = n.trajectory(n.grip, GRIPPER, tgt, 2)
        n.spin_for(1.0)
        err = max(abs(n.joints.get(j, 99) - t) for j, t in zip(GRIPPER, tgt))
        record(name, err < 0.005, f'{r}, max error {err:.4f} m')

    n.destroy_node()
    rclpy.shutdown()
    print(f'{sum(results)}/{len(results)} passed')
    return 0 if all(results) else 1


if __name__ == '__main__':
    sys.exit(main())
