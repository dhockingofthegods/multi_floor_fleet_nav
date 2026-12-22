import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    world_share = get_package_share_directory('amr_sim_world')
    nav_share = get_package_share_directory('amr_navigation')
    reloc_share = get_package_share_directory('amr_relocalization')
    safety_share = get_package_share_directory('amr_safety_blackbox')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(world_share, 'launch', 'rmf_hotel.launch.py')
        ),
        launch_arguments={
            'robot_ns': LaunchConfiguration('robot_ns'),
            'lidar_mode': LaunchConfiguration('lidar_mode'),
            'headless': LaunchConfiguration('headless'),
            'launch_foxglove': LaunchConfiguration('launch_foxglove'),
            'publish_odom_tf': 'false',
            'use_fault_proxy': LaunchConfiguration('launch_safety'),
            'spawn_x': LaunchConfiguration('init_x'),
            'spawn_y': LaunchConfiguration('init_y'),
            'spawn_z': '0.12',
            'spawn_yaw': LaunchConfiguration('init_yaw'),
        }.items(),
    )

    nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav_share, 'launch', 'navigation.launch.py')
        ),
        launch_arguments={
            'mode': LaunchConfiguration('mode'),
            'robot_ns': LaunchConfiguration('robot_ns'),
            'use_sim_time': 'true',
            'map_yaml': LaunchConfiguration('map_yaml'),
            'init_x': LaunchConfiguration('init_x'),
            'init_y': LaunchConfiguration('init_y'),
            'init_yaw': LaunchConfiguration('init_yaw'),
            'current_floor': '1',
        }.items(),
    )

    reloc = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(reloc_share, 'launch', 'relocalization.launch.py')
        ),
        condition=IfCondition(LaunchConfiguration('launch_relocalization')),
        launch_arguments={
            'robot_ns': LaunchConfiguration('robot_ns'),
            'use_sim_time': 'true',
            'start_floor': '1',
        }.items(),
    )

    safety = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(safety_share, 'launch', 'safety_blackbox.launch.py')
        ),
        condition=IfCondition(LaunchConfiguration('launch_safety')),
        launch_arguments={
            'robot_ns': LaunchConfiguration('robot_ns'),
            'use_sim_time': 'true',
            'use_fault_proxy': LaunchConfiguration('launch_safety'),
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='ours'),
        DeclareLaunchArgument('robot_ns', default_value='amr_1'),
        DeclareLaunchArgument('lidar_mode', default_value='2d'),
        DeclareLaunchArgument('headless', default_value='true'),
        DeclareLaunchArgument('launch_foxglove', default_value='false'),
        DeclareLaunchArgument('launch_relocalization', default_value='true'),
        DeclareLaunchArgument('launch_safety', default_value='true'),
        DeclareLaunchArgument('map_yaml', default_value='rmf_hotel_L1.yaml'),
        DeclareLaunchArgument('init_x', default_value='19.77'),
        DeclareLaunchArgument('init_y', default_value='-21.80'),
        DeclareLaunchArgument('init_yaw', default_value='1.5708'),
        sim,
        nav,
        reloc,
        safety,
    ])
