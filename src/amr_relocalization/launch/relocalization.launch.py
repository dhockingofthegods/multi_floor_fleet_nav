import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory('amr_relocalization')
    cfg_yaml = os.path.join(pkg_share, 'config', 'relocalization.yaml')

    ns = LaunchConfiguration('robot_ns').perform(context).strip('/')
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    start_floor = int(LaunchConfiguration('start_floor').perform(context))
    start_floor_z = (start_floor - 1) * 8.0

    baro_node = Node(
        package='amr_relocalization',
        executable='baro_altitude_node.py',
        name='baro_altitude_node',
        output='screen',
        parameters=[
            cfg_yaml,
            {
                'use_sim_time': use_sim_time,
                'robot_ns': ns,
                'start_floor_z': start_floor_z,
            },
        ],
    )

    verify_server = Node(
        package='amr_relocalization',
        executable='floor_verification_server.py',
        name='floor_verification_server',
        output='screen',
        parameters=[
            cfg_yaml,
            {
                'use_sim_time': use_sim_time,
                'robot_ns': ns,
                'start_floor': start_floor,
            },
        ],
    )

    return [baro_node, verify_server]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_ns', default_value='amr_1'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('start_floor', default_value='1'),
        OpaqueFunction(function=_launch_setup),
    ])
