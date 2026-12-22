import os
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    headless = LaunchConfiguration('headless').perform(context).lower() == 'true'
    lidar_mode = LaunchConfiguration('lidar_mode').perform(context).strip()
    launch_qt = LaunchConfiguration('launch_qt')
    launch_foxglove = LaunchConfiguration('launch_foxglove')
    launch_crowd = LaunchConfiguration('launch_crowd').perform(context).lower() == 'true'

    desc_share = get_package_share_directory('amr_description')
    world_share = get_package_share_directory('amr_sim_world')
    nav_share = get_package_share_directory('amr_navigation')
    reloc_share = get_package_share_directory('amr_relocalization')
    safety_share = get_package_share_directory('amr_safety_blackbox')
    fleet_share = get_package_share_directory('amr_fleet_coordinator')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    world_file = os.path.join(world_share, 'worlds', 'rmf_hotel.world')
    topo_yaml = os.path.join(fleet_share, 'config', 'hospital_fms_stations.yaml')
    with open(topo_yaml, 'r', encoding='utf-8') as f:
        topo = yaml.safe_load(f)
    robots = topo['robots']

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

    bridge_args = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']
    bridge_remappings = []
    actions = [set_plugin_path, set_gui_plugin_path, set_resource_path, gz_sim]
    spawn_nodes = []

    for r in robots:
        ns = r['id']
        fl = int(r['start_floor'])
        rx, ry, rz, ryaw = str(r['x']), str(r['y']), str(r['z']), str(r['yaw'])

        desc = IncludeLaunchDescription(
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
        spawn = Node(
            package='ros_gz_sim',
            executable='create',
            name=f'spawn_{ns}',
            output='screen',
            arguments=[
                '-topic', f'/{ns}/robot_description',
                '-name', ns,
                '-x', rx,
                '-y', ry,
                '-z', rz,
                '-Y', ryaw,
            ],
        )
        spawn_nodes.append(spawn)

        bridge_args.extend([
            f'/{ns}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            f'/{ns}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            f'/{ns}/ground_truth/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            f'/{ns}/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            f'/{ns}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            f'/{ns}/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU',
            f'/{ns}/barometer/pressure@sensor_msgs/msg/FluidPressure[gz.msgs.FluidPressure',
            f'/{ns}/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
            f'/{ns}/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ] + [
            f'/{ns}/ultrasonic/scan_{i}@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'
            for i in range(5)
        ])
        bridge_remappings.extend([
            (f'/{ns}/scan', f'/{ns}/scan_raw'),
            (f'/{ns}/odom', f'/{ns}/odom_raw'),
        ])

        us_conv = Node(
            package='amr_description',
            executable='ultrasonic_range_converter.py',
            namespace=ns,
            name='ultrasonic_range_converter',
            output='screen',
            parameters=[{'use_sim_time': True}],
        )

        nav = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav_share, 'launch', 'navigation.launch.py')
            ),
            launch_arguments={
                'mode': 'ours',
                'robot_ns': ns,
                'use_namespace': 'true',
                'use_sim_time': 'true',
                'map_yaml': f'rmf_hotel_L{fl}.yaml',
                'init_x': rx,
                'init_y': ry,
                'init_yaw': ryaw,
                'current_floor': str(fl),
            }.items(),
        )

        reloc = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(reloc_share, 'launch', 'relocalization.launch.py')
            ),
            launch_arguments={
                'robot_ns': ns,
                'use_namespace': 'true',
                'use_sim_time': 'true',
                'start_floor': str(fl),
            }.items(),
        )

        safety = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(safety_share, 'launch', 'safety_blackbox.launch.py')
            ),
            launch_arguments={
                'robot_ns': ns,
                'use_namespace': 'true',
                'use_sim_time': 'true',
                'use_fault_proxy': 'true',
            }.items(),
        )

        agent = Node(
            package='amr_fleet_coordinator',
            executable='fms_robot_agent.py',
            name=f'fms_agent_{ns}',
            output='screen',
            arguments=['--robot-ns', ns, '--config-yaml', topo_yaml],
        )

        actions.extend([desc, us_conv, nav, reloc, safety, agent])

    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='fms_gz_bridge',
        output='screen',
        arguments=bridge_args,
        remappings=bridge_remappings,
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

    dispatcher = Node(
        package='amr_fleet_coordinator',
        executable='fleet_dispatcher_node',
        name='fleet_dispatcher_node',
        output='screen',
        parameters=[{'use_sim_time': True, 'config_yaml': topo_yaml}],
    )

    qt_ui = Node(
        package='amr_fms_qt',
        executable='fms_qt_app',
        name='fms_qt_app',
        output='screen',
        condition=IfCondition(launch_qt),
        parameters=[{'use_sim_time': True}],
    )

    foxglove = Node(
        package='foxglove_bridge',
        executable='foxglove_bridge',
        name='foxglove_bridge',
        output='screen',
        condition=IfCondition(launch_foxglove),
        parameters=[{'port': 8765, 'use_sim_time': True}],
    )

    actions.extend([gz_bridge, *floor_tfs, dispatcher, qt_ui, foxglove])

    if launch_crowd:
        hunav_bridge_share = get_package_share_directory('amr_hunav_bridge')
        loc_share = get_package_share_directory('amr_localization')
        agents_yaml = os.path.join(hunav_bridge_share, 'config', 'hospital_fms_l1_agents.yaml')
        l1_map_yaml = os.path.join(loc_share, 'maps', 'rmf_hotel_L1.yaml')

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
                'robot_ns': robots[0]['id'],
                'robot_namespaces': [r['id'] for r in robots],
                'world_name': 'sim_world',
                'floor_z': 0.0,
                'floor_z_tolerance': 2.0,
                'update_rate_hz': 20.0,
                'spawn_humans': True,
                'wait_for_gui_ready': not headless,
                'agents_yaml_path': agents_yaml,
                'map_yaml_path': l1_map_yaml,
            }],
        )
        actions.extend([
            hunav_loader,
            TimerAction(period=4.0, actions=[hunav_agent_manager]),
            hunav_gz_bridge,
        ])

    if headless:
        actions.extend(spawn_nodes)
    else:
        gate_script = (
            'echo "[gui_gate] Waiting for Gazebo GUI scene..."; '
            'for i in $(seq 1 40); do '
            '  SVCS=$(gz service -l 2>/dev/null || true); '
            '  if echo "$SVCS" | grep -qx "/gui/move_to" && echo "$SVCS" | grep -qx "/gui/follow"; then '
            '    break; '
            '  fi; '
            '  sleep 0.5; '
            'done; '
            'timeout 25 gz topic -e -t /gui/camera/pose -n 1 >/dev/null 2>&1 || true; '
            'sleep 3; '
            'echo "[gui_gate] Gazebo GUI ready -> spawning amr_1 (L1) & amr_2 (L2)"'
        )
        gui_ready_gate = ExecuteProcess(cmd=['bash', '-c', gate_script], output='screen')
        actions.append(gui_ready_gate)
        actions.append(
            RegisterEventHandler(
                OnProcessExit(target_action=gui_ready_gate, on_exit=spawn_nodes)
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='true'),
        DeclareLaunchArgument('lidar_mode', default_value='2d'),
        DeclareLaunchArgument('launch_qt', default_value='false'),
        DeclareLaunchArgument('launch_foxglove', default_value='false'),
        DeclareLaunchArgument('launch_crowd', default_value='false'),
        OpaqueFunction(function=_launch_setup),
    ])
