import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    nav_share = get_package_share_directory('amr_navigation')
    hunav_bridge_share = get_package_share_directory('amr_hunav_bridge')

    headless = LaunchConfiguration('headless').perform(context).lower() == 'true'
    agents_yaml = os.path.join(hunav_bridge_share, 'config', 'hospital_l1_agents.yaml')
    metrics_yaml = os.path.join(hunav_bridge_share, 'config', 'hunav_metrics.yaml')

    nav_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav_share, 'launch', 'rmf_hotel_nav.launch.py')
        ),
        launch_arguments={
            'mode': LaunchConfiguration('mode'),
            'robot_ns': LaunchConfiguration('robot_ns'),
            'lidar_mode': LaunchConfiguration('lidar_mode'),
            'headless': LaunchConfiguration('headless'),
            'launch_foxglove': LaunchConfiguration('launch_foxglove'),
            'launch_relocalization': 'false',
            'launch_safety': LaunchConfiguration('launch_safety'),
            'init_x': LaunchConfiguration('init_x'),
            'init_y': LaunchConfiguration('init_y'),
            'init_yaw': LaunchConfiguration('init_yaw'),
        }.items(),
    )

    hunav_loader = Node(
        package='hunav_agent_manager',
        executable='hunav_loader',
        name='hunav_loader',
        output='screen',
        parameters=[agents_yaml, {'use_sim_time': True}],
    )

    hunav_agent_manager = Node(
        package='hunav_agent_manager',
        executable='hunav_agent_manager',
        name='hunav_agent_manager',
        output='screen',
        respawn=True,
        respawn_delay=2.0,
        parameters=[{
            'use_sim_time': True,
            'publish_tf': False,
            'publish_sfm_forces': True,
        }],
    )

    hunav_gz_bridge = Node(
        package='amr_hunav_bridge',
        executable='hunav_gz_bridge_node',
        name='hunav_gz_bridge_node',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'robot_ns': LaunchConfiguration('robot_ns'),
            'world_name': 'sim_world',
            'update_rate_hz': 20.0,
            'spawn_humans': True,
            'wait_for_gui_ready': not headless,
            'agents_yaml_path': agents_yaml,
        }],
    )

    hunav_evaluator = Node(
        package='hunav_evaluator',
        executable='hunav_evaluator_node',
        name='hunav_evaluator_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('launch_evaluator')),
        parameters=[metrics_yaml, {'use_sim_time': True}],
    )

    return [
        nav_sim,
        hunav_loader,
        TimerAction(period=3.0, actions=[hunav_agent_manager]),
        hunav_gz_bridge,
        hunav_evaluator,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='ours'),
        DeclareLaunchArgument('robot_ns', default_value='amr_1'),
        DeclareLaunchArgument('lidar_mode', default_value='2d'),
        DeclareLaunchArgument('headless', default_value='true'),
        DeclareLaunchArgument('launch_foxglove', default_value='false'),
        DeclareLaunchArgument('launch_safety', default_value='true'),
        DeclareLaunchArgument('launch_evaluator', default_value='true'),
        DeclareLaunchArgument('init_x', default_value='22.50'),
        DeclareLaunchArgument('init_y', default_value='-29.80'),
        DeclareLaunchArgument('init_yaw', default_value='-1.5708'),
        OpaqueFunction(function=_launch_setup),
    ])
