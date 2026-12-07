import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory('amr_localization')

    ns = LaunchConfiguration('robot_ns').perform(context).strip('/')
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    map_yaml = LaunchConfiguration('map_yaml').perform(context)
    if not os.path.isabs(map_yaml):
        map_yaml = os.path.join(pkg_share, 'maps', map_yaml)

    init_x = float(LaunchConfiguration('init_x').perform(context))
    init_y = float(LaunchConfiguration('init_y').perform(context))
    init_yaw = float(LaunchConfiguration('init_yaw').perform(context))
    current_floor = int(LaunchConfiguration('current_floor').perform(context))
    use_filtered_scan = (
        LaunchConfiguration('use_filtered_scan').perform(context).lower() == 'true'
    )

    ekf_yaml = os.path.join(pkg_share, 'config', 'ekf.yaml')
    amcl_yaml = os.path.join(pkg_share, 'config', 'amcl.yaml')

    odom_frame = f'{ns}/odom'
    base_frame = f'{ns}/base_footprint'
    lidar_frame = f'{ns}/lidar_link'
    scan_topic = f'/{ns}/scan_filtered' if use_filtered_scan else f'/{ns}/scan'

    glass_filter = Node(
        package='amr_localization',
        executable='glass_fusion_filter_node',
        name='glass_fusion_filter_node',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'robot_ns': ns,
            'base_frame': base_frame,
            'lidar_frame': lidar_frame,
        }],
    )

    degeneracy_monitor = Node(
        package='amr_localization',
        executable='degeneracy_monitor_node',
        name='degeneracy_monitor_node',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'robot_ns': ns,
            'global_frame': 'map',
            'base_frame': base_frame,
            'current_floor': current_floor,
        }],
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            ekf_yaml,
            {
                'use_sim_time': use_sim_time,
                'odom_frame': odom_frame,
                'base_link_frame': base_frame,
                'world_frame': odom_frame,
                'odom0': f'/{ns}/odom',
                'imu0': f'/{ns}/imu/data',
            },
        ],
        remappings=[
            ('odometry/filtered', f'/{ns}/odometry/filtered'),
        ],
    )

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'yaml_filename': map_yaml,
        }],
    )

    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[
            amcl_yaml,
            {
                'use_sim_time': use_sim_time,
                'base_frame_id': base_frame,
                'odom_frame_id': odom_frame,
                'global_frame_id': 'map',
                'scan_topic': scan_topic,
                'set_initial_pose': True,
                'initial_pose.x': init_x,
                'initial_pose.y': init_y,
                'initial_pose.z': 0.0,
                'initial_pose.yaw': init_yaw,
            },
        ],
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': True,
            'node_names': ['map_server', 'amcl'],
        }],
    )

    return [
        glass_filter,
        degeneracy_monitor,
        ekf_node,
        map_server,
        amcl,
        lifecycle_manager,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_ns', default_value='amr_1'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('map_yaml', default_value='rmf_hotel_L1.yaml'),
        DeclareLaunchArgument('init_x', default_value='19.77'),
        DeclareLaunchArgument('init_y', default_value='-21.80'),
        DeclareLaunchArgument('init_yaw', default_value='1.5708'),
        DeclareLaunchArgument('current_floor', default_value='1'),
        DeclareLaunchArgument('use_filtered_scan', default_value='true'),
        OpaqueFunction(function=_launch_setup),
    ])
