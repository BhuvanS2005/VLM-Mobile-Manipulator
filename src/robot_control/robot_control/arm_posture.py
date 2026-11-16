"""Move the arm to a named posture (default: startup_pose) after checking it against the URDF
joint limits from /robot_description, then verify it via /joint_states and exit.

    ros2 run robot_control arm_posture --ros-args --params-file config/controllers/arm_poses.yaml
    ros2 run robot_control arm_posture --ros-args ... -p pose:=zero
"""
import sys
import time
import xml.etree.ElementTree as ET

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint

ARM = ['arm_shoulder_joint', 'arm_upper_joint', 'arm_forearm_joint', 'arm_wrist_joint']


def limits_from_urdf(xml):
    root = ET.fromstring(xml)
    out = {}
    for j in root.findall('joint'):
        lim = j.find('limit')
        if lim is not None and j.get('type') in ('revolute', 'prismatic'):
            out[j.get('name')] = (float(lim.get('lower')), float(lim.get('upper')))
    return out


def check_pose(pose, limits, margin=0.01):
    """Return list of violations (empty = OK)."""
    bad = []
    for name, q in zip(ARM, pose):
        lo, hi = limits[name]
        if not lo + margin <= q <= hi - margin:
            bad.append(f'{name}={q} outside [{lo}, {hi}]')
    return bad


class ArmPosture(Node):
    def __init__(self):
        super().__init__('arm_posture')
        self.pose_name = self.declare_parameter('pose', '').value or \
            self.declare_parameter('startup_pose', 'observe').value
        for name in self.declare_parameter('poses', ['observe', 'zero']).value:
            self.declare_parameter(name, [0.0, 0.0, 0.0, 0.0])
        self.move_time = self.declare_parameter('move_time_s', 4.0).value
        self.urdf = None
        self.joints = {}
        self.create_subscription(String, '/robot_description',
                                 lambda m: setattr(self, 'urdf', m.data),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(JointState, '/joint_states',
                                 lambda m: self.joints.update(zip(m.name, m.position)), 10)
        self.client = ActionClient(self, FollowJointTrajectory,
                                   '/arm_controller/follow_joint_trajectory')

    def wait(self, cond, timeout):
        # wall clock: sim time is 0 until the first /clock message and then jumps
        end = time.monotonic() + timeout
        while not cond():
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.monotonic() > end:
                return False
        return True

    def check_path(self, pose, samples=41, wait_s=20.0):
        """Validate the straight joint-space path with MoveIt (/check_state_validity) if it is
        running; returns a description of the first colliding sample, or '' if clear/unavailable."""
        from moveit_msgs.msg import RobotState
        from moveit_msgs.srv import GetStateValidity
        cli = self.create_client(GetStateValidity, '/check_state_validity')
        if not cli.wait_for_service(timeout_sec=wait_s):
            self.get_logger().warn('MoveIt not running: path not re-validated online (the '
                                   'configured poses were validated offline, logs/m4_observe_search.txt)')
            return ''
        self.wait(lambda: all(j in self.joints for j in ARM), 10.0)
        start = [self.joints.get(j, 0.0) for j in ARM]
        for t in [i / (samples - 1) for i in range(samples)]:
            q = [a + t * (b - a) for a, b in zip(start, pose)]
            js = JointState(name=ARM, position=[float(v) for v in q])
            fut = cli.call_async(GetStateValidity.Request(
                robot_state=RobotState(joint_state=js, is_diff=True), group_name='arm'))
            rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
            r = fut.result()
            if r is not None and not r.valid:
                c = r.contacts[0] if r.contacts else None
                return f't={t:.2f}' + (f' {c.contact_body_1}<->{c.contact_body_2}' if c else '')
        return ''

    def run(self):
        log = self.get_logger()
        pose = list(self.get_parameter(self.pose_name).value)
        if not self.wait(lambda: self.urdf is not None, 30.0):
            log.error('no /robot_description')
            return 1
        bad = check_pose(pose, limits_from_urdf(self.urdf))
        if bad:
            log.error(f'pose "{self.pose_name}" rejected: {bad}')
            return 2
        bad = self.check_path(pose)
        if bad:
            log.error(f'pose "{self.pose_name}": straight joint path collides ({bad}); not moving')
            return 6
        if not self.client.wait_for_server(timeout_sec=60.0):
            log.error('arm_controller action server not available')
            return 3
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ARM
        goal.trajectory.points = [JointTrajectoryPoint(
            positions=[float(q) for q in pose],
            time_from_start=Duration(sec=int(self.move_time),
                                     nanosec=int((self.move_time % 1) * 1e9)))]
        # the action server exists before the controller is active: retry rejected goals
        for attempt in range(60):
            fut = self.client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
            if fut.result() is not None and fut.result().accepted:
                break
            self.wait(lambda: False, 1.0)
        else:
            log.error('goal rejected (arm_controller not active)')
            return 4
        res = fut.result().get_result_async()
        rclpy.spin_until_future_complete(self, res, timeout_sec=self.move_time * 4 + 10)
        self.wait(lambda: False, 0.5)
        err = max(abs(self.joints.get(j, 99.0) - q) for j, q in zip(ARM, pose))
        if err > 0.05:
            log.error(f'pose "{self.pose_name}" not reached (max error {err:.3f} rad)')
            return 5
        log.info(f'arm at pose "{self.pose_name}" {pose} (max error {err:.3f} rad)')
        return 0


def main():
    rclpy.init()
    node = ArmPosture()
    code = node.run()
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(code)
