import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    nav_share = get_package_share_directory('amr_navigation')
    loc_share = get_package_share_directory('amr_localization')

    mode = LaunchConfiguration('mode').perform(context).strip().lower()
    ns = LaunchConfiguration('robot_ns').perform(context).strip('/')
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    map_yaml = LaunchConfiguration('map_yaml').perform(context)
    init_x = LaunchConfiguration('init_x').perform(context)
    init_y = LaunchConfiguration('init_y').perform(context)
    init_yaw = LaunchConfiguration('init_yaw').perform(context)
    current_floor = LaunchConfiguration('current_floor').perform(context)

    mode_map = {
        'ours': 'nav2_params.yaml',
        'baseline': 'nav2_baseline_params.yaml',
        'baseline_range': 'nav2_baseline_range_params.yaml',
    }
    if mode not in mode_map:
        raise RuntimeError(f"Unsupported mode '{mode}', expected one of {list(mode_map.keys())}")

    params_file = os.path.join(nav_share, 'config', mode_map[mode])
    twist_mux_yaml = os.path.join(nav_share, 'config', 'twist_mux.yaml')
    use_filtered = 'true' if mode == 'ours' else 'false'

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(loc_share, 'launch', 'localization.launch.py')
        ),
        launch_arguments={
            'robot_ns': ns,
            'use_sim_time': 'true' if use_sim_time else 'false',
            'map_yaml': map_yaml,
            'init_x': init_x,
            'init_y': init_y,
            'init_yaw': init_yaw,
            'current_floor': current_floor,
            'use_filtered_scan': use_filtered,
        }.items(),
    )

    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
        remappings=[('cmd_vel', 'cmd_vel_nav')],
    )

    smoother_server = Node(
        package='nav2_smoother',
        executable='smoother_server',
        name='smoother_server',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
    )

    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
    )

    behavior_server = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
        remappings=[('cmd_vel', 'cmd_vel_nav')],
    )

    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
    )

    velocity_smoother = Node(
        package='nav2_velocity_smoother',
        executable='velocity_smoother',
        name='velocity_smoother',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
        remappings=[('cmd_vel', 'cmd_vel_nav')],
    )

    collision_monitor = Node(
        package='nav2_collision_monitor',
        executable='collision_monitor',
        name='collision_monitor',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
    )

    twist_mux = Node(
        package='twist_mux',
        executable='twist_mux',
        name='twist_mux',
        output='screen',
        parameters=[twist_mux_yaml, {'use_sim_time': use_sim_time}],
        remappings=[('cmd_vel_out', f'/{ns}/cmd_vel')],
    )

    lifecycle_nodes = [
        'controller_server',
        'smoother_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
        'velocity_smoother',
        'collision_monitor',
    ]

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': True,
            'node_names': lifecycle_nodes,
        }],
    )

    return [
        localization,
        controller_server,
        smoother_server,
        planner_server,
        behavior_server,
        bt_navigator,
        velocity_smoother,
        collision_monitor,
        twist_mux,
        lifecycle_manager,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='ours'),
        DeclareLaunchArgument('robot_ns', default_value='amr_1'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('map_yaml', default_value='rmf_hotel_L1.yaml'),
        DeclareLaunchArgument('init_x', default_value='19.77'),
        DeclareLaunchArgument('init_y', default_value='-21.80'),
        DeclareLaunchArgument('init_yaw', default_value='1.5708'),
        DeclareLaunchArgument('current_floor', default_value='1'),
        OpaqueFunction(function=_launch_setup),
    ])
