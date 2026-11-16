"""MoveIt 2 move_group (planning + collision checking + execution on the ros2_control controllers)
and the grasp server. Configuration lives in config/moveit and config/manipulation.

The arm is a 4-DOF planar arm: move_group plans in JOINT space (goals come from the analytic planar
IK in manipulation/kinematics.py), so no IK plugin is configured (generic 6-D IK does not apply).
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..'))
MOVEIT = os.path.join(ROOT, 'config', 'moveit')


def _yaml(name):
    with open(os.path.join(MOVEIT, name)) as fh:
        return yaml.safe_load(fh)


def generate_launch_description():
    xacro_file = os.path.join(get_package_share_directory('robot_description'), 'urdf',
                              'industrial_mobile_manipulator.urdf.xacro')
    controllers = os.path.join(ROOT, 'config', 'controllers', 'ros2_controllers.yaml')
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' controllers_config:=', controllers]), value_type=str)
    with open(os.path.join(MOVEIT, 'industrial_mobile_manipulator.srdf')) as fh:
        srdf = fh.read()
    common = {
        'robot_description': robot_description,
        'robot_description_semantic': srdf,
        'robot_description_planning': _yaml('joint_limits.yaml'),
        'robot_description_kinematics': {},
        'use_sim_time': True,
    }
    move_group_params = {
        **common,
        'planning_pipelines': ['ompl'],
        'default_planning_pipeline': 'ompl',
        'ompl': _yaml('ompl_planning.yaml'),
        **_yaml('moveit_controllers.yaml'),
        'moveit_manage_controllers': False,
        'publish_planning_scene': True,
        'publish_geometry_updates': True,
        'publish_state_updates': True,
        'publish_transforms_updates': True,
        'monitor_dynamics': False,
        'capabilities': '',
    }
    return LaunchDescription([
        Node(package='moveit_ros_move_group', executable='move_group', output='screen',
             parameters=[move_group_params]),
        Node(package='manipulation', executable='grasp_server', output='screen',
             parameters=[common, os.path.join(ROOT, 'config', 'manipulation', 'manipulation.yaml'),
                         os.path.join(ROOT, 'config', 'place_spot.yaml')]),
    ])
