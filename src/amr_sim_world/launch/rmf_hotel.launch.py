import os
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    ns = LaunchConfiguration('robot_ns').perform(context).strip('/')
    lidar_mode = LaunchConfiguration('lidar_mode').perform(context).strip()
    headless = LaunchConfiguration('headless').perform(context).lower() == 'true'
    follow_robot = LaunchConfiguration('follow_robot').perform(context).lower() == 'true'
    publish_odom_tf = LaunchConfiguration('publish_odom_tf').perform(context).lower() == 'true'
    use_fault_proxy = LaunchConfiguration('use_fault_proxy').perform(context).lower() == 'true'
    launch_foxglove = LaunchConfiguration('launch_foxglove')
    spawn_x = LaunchConfiguration('spawn_x').perform(context)
    spawn_y = LaunchConfiguration('spawn_y').perform(context)
    spawn_z = LaunchConfiguration('spawn_z').perform(context)
    spawn_yaw = LaunchConfiguration('spawn_yaw').perform(context)

    desc_share = get_package_share_directory('amr_description')
    world_share = get_package_share_directory('amr_sim_world')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    world_file = os.path.join(world_share, 'worlds', 'rmf_hotel.world')

    set_plugin_path = SetEnvironmentVariable(
        name='GZ_SIM_SYSTEM_PLUGIN_PATH',
        value=':'.join(filter(None, [
            os.path.join(get_package_prefix('amr_sim_world'), 'lib'),
            '/opt/ros/jazzy/lib',
            '/opt/ros/jazzy/lib/rmf_building_sim_gz_plugins',
            os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', ''),
        ])),
    )
    set_gui_plugin_path = SetEnvironmentVariable(
        name='GZ_GUI_PLUGIN_PATH',
        value=':'.join(filter(None, [
            '/opt/ros/jazzy/lib/rmf_building_sim_gz_plugins',
            '/opt/ros/jazzy/lib',
            os.environ.get('GZ_GUI_PLUGIN_PATH', ''),
        ])),
    )
    set_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=':'.join(filter(None, [
            os.path.join(world_share, 'worlds', 'rmf_hotel_models'),
            '/ws/src/amr_sim_world/worlds/rmf_hotel_models',
            '/root/.gz/fuel/models',
            '/opt/ros/jazzy/share/rmf_demos_assets/models',
            os.environ.get('GZ_SIM_RESOURCE_PATH', ''),
        ])),
    )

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
            'drive_plugin': 'gz_diff_drive',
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
            '-z', spawn_z,
            '-Y', spawn_yaw,
        ],
    )

    bridge_args = [
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        f'/{ns}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
        f'/{ns}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        f'/{ns}/ground_truth/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        f'/{ns}/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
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

    if publish_odom_tf:
        bridge_args.append(f'/{ns}/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V')

    if lidar_mode == '3d':
        bridge_args.append(
            f'/{ns}/scan/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked'
        )

    bridge_remappings = [
        (f'/{ns}/tf', '/tf'),
    ]
    if use_fault_proxy:
        bridge_remappings.extend([
            (f'/{ns}/scan', f'/{ns}/scan_raw'),
            (f'/{ns}/odom', f'/{ns}/odom_raw'),
        ])

    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='rmf_hotel_gz_bridge',
        output='screen',
        arguments=bridge_args,
        remappings=bridge_remappings,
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

    floor_tfs = [
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name=f'tf_world_{fname}',
            arguments=['--x', '0', '--y', '0', '--z', str(fz), '--frame-id', 'world', '--child-frame-id', fname],
            parameters=[{'use_sim_time': True}],
        )
        for fname, fz in [('L1', 0.0), ('L2', 8.0), ('L3', 16.0)]
    ]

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
        set_plugin_path,
        set_gui_plugin_path,
        set_resource_path,
        gz_sim,
        description_launch,
        gz_bridge,
        ultrasonic_converter,
        *floor_tfs,
        foxglove,
    ]

    if headless:
        actions.append(spawn_robot)
    else:
        gate_script = (
            'echo "[gui_gate] Waiting for Gazebo GUI scene to finish loading..."; '
            'for i in $(seq 1 40); do '
            '  SVCS=$(gz service -l 2>/dev/null || true); '
            '  if echo "$SVCS" | grep -qx "/gui/move_to" && echo "$SVCS" | grep -qx "/gui/follow"; then '
            '    break; '
            '  fi; '
            '  sleep 0.5; '
            'done; '
            'timeout 25 gz topic -e -t /gui/camera/pose -n 1 >/dev/null 2>&1 || true; '
            'sleep 3; '
            'echo "[gui_gate] Gazebo GUI ready -> spawning robot"'
        )
        gui_ready_gate = ExecuteProcess(
            cmd=['bash', '-c', gate_script],
            output='screen',
        )
        actions.append(gui_ready_gate)
        actions.append(
            RegisterEventHandler(
                OnProcessExit(
                    target_action=gui_ready_gate,
                    on_exit=[spawn_robot],
                )
            )
        )

        if follow_robot:
            follow_script = (
                f'sleep 2; '
                f'gz service -s /gui/follow --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 3000 --req "data: \\"{ns}\\"" >/dev/null 2>&1 || true; '
                f'gz service -s /gui/follow/offset --reqtype gz.msgs.Vector3d --reptype gz.msgs.Boolean --timeout 3000 --req "x: -2.5, y: 0.0, z: 2.8" >/dev/null 2>&1 || true; '
                f'echo "[auto_follow] Camera tracking attached to {ns}"'
            )
            follow_cmd = ExecuteProcess(
                cmd=['bash', '-c', follow_script],
                output='screen',
            )
            actions.append(
                RegisterEventHandler(
                    OnProcessExit(
                        target_action=spawn_robot,
                        on_exit=[follow_cmd],
                    )
                )
            )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_ns', default_value='amr_1'),
        DeclareLaunchArgument('lidar_mode', default_value='2d'),
        DeclareLaunchArgument('headless', default_value='true'),
        DeclareLaunchArgument('follow_robot', default_value='true'),
        DeclareLaunchArgument('publish_odom_tf', default_value='true'),
        DeclareLaunchArgument('use_fault_proxy', default_value='false'),
        DeclareLaunchArgument('launch_foxglove', default_value='false'),
        DeclareLaunchArgument('spawn_x', default_value='19.77'),
        DeclareLaunchArgument('spawn_y', default_value='-21.80'),
        DeclareLaunchArgument('spawn_z', default_value='0.12'),
        DeclareLaunchArgument('spawn_yaw', default_value='1.5708'),
        OpaqueFunction(function=_launch_setup),
    ])
