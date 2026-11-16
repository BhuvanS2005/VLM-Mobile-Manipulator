"""Navigation stack: SLAM Toolbox (mode:=mapping) or map_server + AMCL (mode:=localization),
Nav2 (planner, MPPI controller, behaviours, BT navigator, velocity smoother, collision monitor),
obstacle clouds, localization monitor and the approach navigation client.

cmd_vel chain: controller/behaviours -> cmd_vel_nav -> velocity_smoother -> cmd_vel_smoothed
               -> collision_monitor -> cmd_vel (bridge to Gazebo)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..'))
NAV2 = os.path.join(ROOT, 'config', 'nav2', 'nav2_params.yaml')
NAVCFG = os.path.join(ROOT, 'config', 'navigation', 'navigation.yaml')
NAV_NODES = ['controller_server', 'smoother_server', 'planner_server', 'behavior_server',
             'velocity_smoother', 'collision_monitor', 'bt_navigator', 'waypoint_follower']


def _setup(context):
    mode = LaunchConfiguration('mode').perform(context)
    sim = {'use_sim_time': True}
    actions = []
    if mode == 'mapping':
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')),
            launch_arguments={'slam_params_file': os.path.join(ROOT, 'config', 'slam',
                                                               'slam_mapping.yaml'),
                              'use_sim_time': 'true'}.items()))
    elif mode == 'localization':
        x, y, yaw = (float(LaunchConfiguration(k).perform(context) or 0.0) for k in ('x', 'y', 'yaw'))
        actions += [
            Node(package='nav2_map_server', executable='map_server', name='map_server',
                 output='screen', parameters=[NAV2, sim, {
                     'yaml_filename': LaunchConfiguration('map').perform(context)}]),
            Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
                 parameters=[NAV2, sim, {'initial_pose.x': x, 'initial_pose.y': y,
                                         'initial_pose.z': 0.0, 'initial_pose.yaw': yaw}]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_localization', output='screen',
                 parameters=[sim, {'autostart': True, 'node_names': ['map_server', 'amcl']}]),
        ]
    else:
        raise RuntimeError(f'mode must be mapping or localization, got {mode!r}')

    nav = [
        Node(package='nav2_controller', executable='controller_server', output='screen',
             parameters=[NAV2, sim], remappings=[('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_smoother', executable='smoother_server', name='smoother_server',
             output='screen', parameters=[NAV2, sim]),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             output='screen', parameters=[NAV2, sim]),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server',
             output='screen', parameters=[NAV2, sim], remappings=[('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother',
             name='velocity_smoother', output='screen', parameters=[NAV2, sim],
             remappings=[('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_collision_monitor', executable='collision_monitor',
             name='collision_monitor', output='screen', parameters=[NAV2, sim]),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             output='screen', parameters=[NAV2, sim]),
        Node(package='nav2_waypoint_follower', executable='waypoint_follower',
             name='waypoint_follower', output='screen', parameters=[NAV2, sim]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[sim, {'autostart': True, 'node_names': NAV_NODES, 'bond_timeout': 10.0}]),
        Node(package='navigation', executable='obstacle_cloud', output='screen',
             parameters=[NAVCFG, sim]),
        Node(package='navigation', executable='localization_monitor', output='screen',
             parameters=[NAVCFG, sim]),
        Node(package='navigation', executable='navigation_client', output='screen',
             parameters=[NAVCFG, os.path.join(ROOT, 'config', 'place_spot.yaml'), sim]),
    ]
    return actions + nav


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='localization'),
        DeclareLaunchArgument('map', default_value=os.path.join(ROOT, 'maps', 'lab.yaml')),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        OpaqueFunction(function=_setup),
    ])
