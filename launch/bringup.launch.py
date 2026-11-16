"""Full bringup: simulation + arm observation posture + perception + language + verification +
task executor + web backend + navigation (nav:=localization|mapping|none).

    source scripts/env.sh && ros2 launch launch/bringup.launch.py [x:= y:= yaw:= gui:=true nav:=...]
With nav != none the start pose must be given (x/y/yaw, default = layout robot_start) because
AMCL starts from it; the static map->odom transform is then disabled.
"""
import os

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..'))


def cfg(*p):
    return os.path.join(ROOT, 'config', *p)


def _navigation(context):
    mode = LaunchConfiguration('nav').perform(context)
    if mode == 'none':
        return []
    with open(LaunchConfiguration('layout').perform(context)) as fh:
        start = yaml.safe_load(fh)['robot_start']
    pose = {k: LaunchConfiguration(k).perform(context) or str(start.get(k, 0.0))
            for k in ('x', 'y', 'yaw')}
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ROOT, 'launch', 'navigation.launch.py')),
        launch_arguments={'mode': mode, 'map': LaunchConfiguration('map').perform(context),
                          **pose}.items())]


def generate_launch_description():
    args = ['gui', 'x', 'y', 'yaw', 'layout']
    defaults = {'gui': 'false', 'x': '', 'y': '', 'yaw': '', 'layout': cfg('world', 'lab_layout.yaml')}
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ROOT, 'launch', 'sim.launch.py')),
        launch_arguments={**{a: LaunchConfiguration(a) for a in args},
                          'map_to_odom': PythonExpression(
                              ["'true' if '", LaunchConfiguration('nav'), "' == 'none' else 'false'"])
                          }.items())

    def node(pkg, exe, params=None, **kw):
        p = [{'use_sim_time': True}] + ([params] if params else [])
        return Node(package=pkg, executable=exe, output='screen', parameters=p, **kw)

    return LaunchDescription(
        [DeclareLaunchArgument(a, default_value=defaults[a]) for a in args] + [
            DeclareLaunchArgument('nav', default_value='none',
                                  description='none | mapping | localization'),
            DeclareLaunchArgument('map', default_value=os.path.join(ROOT, 'maps', 'lab.yaml')),
            DeclareLaunchArgument('manip', default_value='true', description='MoveIt + grasp server'),
            DeclareLaunchArgument('execute', default_value='true',
                                  description='false: executor stops at TASK_VALID (M2 tests)'),
            sim,
            OpaqueFunction(function=_navigation),
            node('robot_control', 'arm_posture', cfg('controllers', 'arm_poses.yaml')),
            node('perception', 'object_perception', cfg('perception', 'perception.yaml')),
            node('language_understanding', 'command_parser', cfg('language', 'language.yaml')),
            Node(package='task_verification', executable='task_verifier', output='screen',
                 parameters=[{'use_sim_time': True}, cfg('verification', 'verification.yaml'),
                             cfg('place_spot.yaml')]),
            node('task_planning', 'task_executor',
                 {'execute': PythonExpression(["'", LaunchConfiguration('execute'), "' == 'true'"])}),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(ROOT, 'launch', 'manipulation.launch.py')),
                condition=IfCondition(LaunchConfiguration('manip'))),
            node('user_interface', 'web_bridge'),
        ])
