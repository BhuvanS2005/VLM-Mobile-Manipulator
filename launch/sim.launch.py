"""M1 simulation bringup: Gazebo (headless by default) + lab world + robot + bridges + controllers.

    source scripts/env.sh && ros2 launch launch/sim.launch.py [gui:=true]

The world SDF is regenerated from config/world/lab_layout.yaml at every launch.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..'))
ROBOT_NAME = 'industrial_mobile_manipulator'


def _generate_world(context):
    from gazebo_environment.world_generator import generate, load_layout
    layout_path = LaunchConfiguration('layout').perform(context)
    out = os.path.join(ROOT, 'worlds', 'lab_world.sdf')
    layout = load_layout(layout_path)
    with open(out, 'w') as fh:
        fh.write(generate(layout, layout_name=os.path.relpath(layout_path, ROOT)))
    start = dict(layout['robot_start'])
    for key in ('x', 'y', 'yaw'):   # optional overrides: ros2 launch ... x:=3.0 y:=-1.4 yaw:=-1.57
        override = LaunchConfiguration(key).perform(context)
        if override:
            start[key] = float(override)
    context.launch_configurations['world_file'] = out
    context.launch_configurations['spawn_x'] = str(start['x'])
    context.launch_configurations['spawn_y'] = str(start['y'])
    context.launch_configurations['spawn_yaw'] = str(start.get('yaw', 0.0))
    # TEMPORARY (until SLAM/localization in the navigation milestone): map -> odom is the spawn
    # pose, i.e. the known initial pose. The mecanum odometry is accurate (see docs/testing/results.md).
    tf = Node(package='tf2_ros', executable='static_transform_publisher', name='map_to_odom',
              arguments=['--x', str(start['x']), '--y', str(start['y']), '--z', '0',
                         '--yaw', str(start.get('yaw', 0.0)), '--frame-id', 'map',
                         '--child-frame-id', 'odom'],
              parameters=[{'use_sim_time': True}])
    return [tf] if LaunchConfiguration('map_to_odom').perform(context) == 'true' else []


def generate_launch_description():
    gui = LaunchConfiguration('gui')
    xacro_file = os.path.join(get_package_share_directory('robot_description'), 'urdf',
                              'industrial_mobile_manipulator.urdf.xacro')
    controllers = os.path.join(ROOT, 'config', 'controllers', 'ros2_controllers.yaml')
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' controllers_config:=', controllers]), value_type=str)

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': PythonExpression([
                "'-r -v 2 ' + ('' if '", gui, "' == 'true' else '-s --headless-rendering ') + '",
                LaunchConfiguration('world_file'), "'"]),
            'on_exit_shutdown': 'true',
        }.items())

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
               output='screen')

    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-name', ROBOT_NAME, '-topic', 'robot_description',
                            '-x', LaunchConfiguration('spawn_x'),
                            '-y', LaunchConfiguration('spawn_y'), '-z', '0.02',
                            '-Y', LaunchConfiguration('spawn_yaw')])

    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', name='ros_gz_bridge',
                  output='screen',
                  parameters=[{'config_file': os.path.join(ROOT, 'config', 'bridge',
                                                           'ros_gz_bridge.yaml'),
                               'use_sim_time': True}])

    # 1 kHz gz clock -> 100 Hz /clock (C++; it is the clock source, so no sim time itself)
    clock = Node(package='clock_throttle', executable='clock_throttle', name='clock_throttle',
                 parameters=[{'period_s': 0.01, 'use_sim_time': False}])

    # odom -> base_footprint from an EKF (wheel speeds + IMU gyro); the MecanumDrive plugin's own
    # transform is bridged to /wheel_odom/tf only (its heading drifts with wheel slip, M12)
    ekf = Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
               output='screen',
               parameters=[os.path.join(ROOT, 'config', 'localization', 'ekf.yaml'),
                           {'use_sim_time': True}])

    def spawner(name):
        return Node(package='controller_manager', executable='spawner', output='screen',
                    arguments=[name, '--controller-manager', '/controller_manager',
                               '--controller-manager-timeout', '60'])

    jsb = spawner('joint_state_broadcaster')
    arm_gripper = [spawner('arm_controller'), spawner('gripper_controller')]

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false', description='Start the Gazebo GUI'),
        DeclareLaunchArgument('x', default_value='', description='Spawn x override'),
        DeclareLaunchArgument('y', default_value='', description='Spawn y override'),
        DeclareLaunchArgument('yaw', default_value='', description='Spawn yaw override'),
        DeclareLaunchArgument('map_to_odom', default_value='true',
                              description='Publish static map->odom at the spawn pose (no SLAM)'),
        DeclareLaunchArgument('layout',
                              default_value=os.path.join(ROOT, 'config', 'world',
                                                         'lab_layout.yaml')),
        OpaqueFunction(function=_generate_world),
        gz_sim, rsp, bridge, clock, ekf, spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=arm_gripper)),
    ])
