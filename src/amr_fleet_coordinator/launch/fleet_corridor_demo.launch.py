import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    desc_share = get_package_share_directory('amr_description')
    world_share = get_package_share_directory('amr_sim_world')
    fleet_share = get_package_share_directory('amr_fleet_coordinator')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    headless = LaunchConfiguration('headless').perform(context).lower() == 'true'
    world_file = os.path.join(world_share, 'worlds', 'hospital_3floor.sdf')
    topo_yaml = os.path.join(fleet_share, 'config', 'fleet_topology.yaml')

    gz_args = f'-r -s --headless-rendering {world_file}' if headless else f'-r {world_file}'
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': gz_args}.items(),
    )

    robots = [
        {'ns': 'amr_1', 'x': '-27.5', 'y': '0.0', 'z': '0.12', 'yaw': '0.0'},
        {'ns': 'amr_2', 'x': '-8.5', 'y': '0.0', 'z': '0.12', 'yaw': '3.14159'},
    ]

    bridge_args = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']
    actions = [gz_sim]

    for r in robots:
        ns = r['ns']
        desc = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(desc_share, 'launch', 'description.launch.py')
            ),
            launch_arguments={
                'robot_ns': ns,
                'use_sim': 'true',
                'use_sim_time': 'true',
                'lidar_mode': '2d',
                'drive_plugin': 'gz_diff_drive',
            }.items(),
        )
        spawn = Node(
            package='ros_gz_sim',
            executable='create',
            name=f'spawn_{ns}',
            output='screen',
            arguments=[
                '-topic', f'/{ns}/robot_description',
                '-name', ns,
                '-x', r['x'],
                '-y', r['y'],
                '-z', r['z'],
                '-Y', r['yaw'],
            ],
        )
        actions.extend([desc, spawn])

        bridge_args.extend([
            f'/{ns}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            f'/{ns}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            f'/{ns}/ground_truth/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            f'/{ns}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
        ])

    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='fleet_gz_bridge',
        output='screen',
        arguments=bridge_args,
        parameters=[{'use_sim_time': True}],
    )

    coordinator = Node(
        package='amr_fleet_coordinator',
        executable='fleet_coordinator_node',
        name='fleet_coordinator_node',
        output='screen',
        parameters=[topo_yaml, {'use_sim_time': True}],
    )

    actions.extend([gz_bridge, coordinator])
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='true'),
        OpaqueFunction(function=_launch_setup),
    ])
