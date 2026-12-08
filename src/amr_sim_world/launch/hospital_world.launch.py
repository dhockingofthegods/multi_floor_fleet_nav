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
    drive_plugin = LaunchConfiguration('drive_plugin').perform(context).strip()
    headless = LaunchConfiguration('headless').perform(context).lower() == 'true'
    publish_odom_tf = LaunchConfiguration('publish_odom_tf').perform(context).lower() == 'true'
    launch_foxglove = LaunchConfiguration('launch_foxglove')
    spawn_x = LaunchConfiguration('spawn_x').perform(context)
    spawn_y = LaunchConfiguration('spawn_y').perform(context)
    spawn_yaw = LaunchConfiguration('spawn_yaw').perform(context)

    desc_share = get_package_share_directory('amr_description')
    world_share = get_package_share_directory('amr_sim_world')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    world_file = os.path.join(world_share, 'worlds', 'hospital_3floor.sdf')
    ctrl_yaml = os.path.join(desc_share, 'config', 'diff_drive_controllers.yaml')

    gz_args = f'-r -s --headless-rendering {world_file}' if headless else f'-r {world_file}'

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': gz_args}.items(),
    )

    description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(desc_share, 'launch', 'description.launch.py')
        ),
        launch_arguments={
            'robot_ns': ns,
            'use_sim': 'true',
            'use_sim_time': 'true',
            'lidar_mode': lidar_mode,
            'drive_plugin': drive_plugin,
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
            '-x', spawn_x,
            '-y', spawn_y,
            '-z', '0.12',
            '-Y', spawn_yaw,
        ],
    )

    bridge_args = [
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        '/elevator/lift/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double',
        '/elevator/door/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double',
        '/elevator/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
        f'/{ns}/ground_truth/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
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

    if drive_plugin == 'gz_diff_drive':
        bridge_args.extend([
            f'/{ns}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            f'/{ns}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            f'/{ns}/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
        ])
        if publish_odom_tf:
            bridge_args.append(f'/{ns}/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V')

    if lidar_mode == '3d':
        bridge_args.append(
            f'/{ns}/scan/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked'
        )

    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='hospital_gz_bridge',
        output='screen',
        arguments=bridge_args,
        remappings=[
            (f'/{ns}/tf', '/tf'),
        ],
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

    elevator_controller = Node(
        package='amr_sim_world',
        executable='elevator_controller_node.py',
        name='elevator_controller_node',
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

    actions = [
        gz_sim,
        description_launch,
        spawn_robot,
        gz_bridge,
        ultrasonic_converter,
        elevator_controller,
    ]
    if drive_plugin == 'ros2_control':
        actions.extend([jsb_spawner, diff_drive_spawner])
    actions.append(foxglove)
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_ns', default_value='amr_1'),
        DeclareLaunchArgument('lidar_mode', default_value='2d'),
        DeclareLaunchArgument('drive_plugin', default_value='ros2_control'),
        DeclareLaunchArgument('headless', default_value='true'),
        DeclareLaunchArgument('publish_odom_tf', default_value='true'),
        DeclareLaunchArgument('launch_foxglove', default_value='false'),
        DeclareLaunchArgument('spawn_x', default_value='0.0'),
        DeclareLaunchArgument('spawn_y', default_value='4.2'),
        DeclareLaunchArgument('spawn_yaw', default_value='1.5708'),
        OpaqueFunction(function=_launch_setup),
    ])
