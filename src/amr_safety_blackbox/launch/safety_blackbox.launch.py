import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory('amr_safety_blackbox')
    cfg = os.path.join(pkg_share, 'config', 'safety_blackbox.yaml')

    ns = LaunchConfiguration('robot_ns').perform(context).strip('/')
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    output_dir = LaunchConfiguration('blackbox_output_dir').perform(context)

    guardian = Node(
        package='amr_safety_blackbox',
        executable='safety_guardian_node',
        name='safety_guardian_node',
        output='screen',
        parameters=[cfg, {'use_sim_time': use_sim_time, 'robot_ns': ns}],
    )

    blackbox = Node(
        package='amr_safety_blackbox',
        executable='mcap_blackbox_node',
        name='mcap_blackbox_node',
        output='screen',
        parameters=[cfg, {'use_sim_time': use_sim_time, 'robot_ns': ns, 'output_dir': output_dir}],
    )

    injector = Node(
        package='amr_safety_blackbox',
        executable='fault_injector_node',
        name='fault_injector_node',
        output='screen',
        parameters=[cfg, {'use_sim_time': use_sim_time, 'robot_ns': ns}],
    )

    return [blackbox, guardian, injector]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_ns', default_value='amr_1'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'blackbox_output_dir',
            default_value='/ws/src/amr_benchmarks/results/blackbox',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
