import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    ns = LaunchConfiguration('robot_ns').perform(context).strip('/')
    lidar_mode = LaunchConfiguration('lidar_mode').perform(context).strip()
    headless = LaunchConfiguration('headless').perform(context).lower() == 'true'
    launch_foxglove = LaunchConfiguration('launch_foxglove')

    pkg_share = get_package_share_directory('amr_description')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')
    world_file = os.path.join(pkg_share, 'worlds', 'glass_smoke_test.sdf')
    ctrl_yaml = os.path.join(pkg_share, 'config', 'diff_drive_controllers.yaml')

    gz_args = f'-r -s --headless-rendering {world_file}' if headless else f'-r {world_file}'

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': gz_args}.items(),
    )

    description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'description.launch.py')
        ),
        launch_arguments={
            'robot_ns': ns,
            'use_sim': 'true',
            'use_sim_time': 'true',
            'lidar_mode': lidar_mode,
            'controllers_yaml': ctrl_yaml,
        }.items(),
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-topic', f'/{ns}/robot_description',
            '-name', ns,
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.12',
        ],
    )

    bridge_args = [
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        f'/{ns}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
        f'/{ns}/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU',
        f'/{ns}/barometer/pressure@sensor_msgs/msg/FluidPressure[gz.msgs.FluidPressure',
        f'/{ns}/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
        f'/{ns}/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
        f'/{ns}/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
    ] + [
        f'/{ns}/ultrasonic/scan_{i}@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'
        for i in range(5)
    ]

    if lidar_mode == '3d':
        bridge_args.append(
            f'/{ns}/scan/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked'
        )

    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name=f'{ns}_gz_bridge',
        output='screen',
        arguments=bridge_args,
        parameters=[{'use_sim_time': True}],
    )

    ultrasonic_converter = Node(
        package='amr_description',
        executable='ultrasonic_range_converter.py',
        namespace=ns,
        name='ultrasonic_range_converter',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    jsb_spawner = Node(
        package='controller_manager',
        executable='spawner',
        output='screen',
        arguments=[
            'joint_state_broadcaster',
            '-c', f'/{ns}/controller_manager',
            '--controller-manager-timeout', '30',
        ],
    )

    diff_drive_spawner = Node(
        package='controller_manager',
        executable='spawner',
        output='screen',
        arguments=[
            'diff_drive_controller',
            '-c', f'/{ns}/controller_manager',
            '--controller-manager-timeout', '30',
        ],
    )

    foxglove = Node(
        package='foxglove_bridge',
        executable='foxglove_bridge',
        name='foxglove_bridge',
        output='screen',
        condition=IfCondition(launch_foxglove),
        parameters=[{
            'port': 8765,
            'use_sim_time': True,
        }],
    )

    return [
        gz_sim,
        description_launch,
        spawn_robot,
        gz_bridge,
        ultrasonic_converter,
        jsb_spawner,
        diff_drive_spawner,
        foxglove,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_ns', default_value='amr_1'),
        DeclareLaunchArgument('lidar_mode', default_value='2d'),
        DeclareLaunchArgument('headless', default_value='true'),
        DeclareLaunchArgument('launch_foxglove', default_value='false'),
        OpaqueFunction(function=_launch_setup),
    ])
