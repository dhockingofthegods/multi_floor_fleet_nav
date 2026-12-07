from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    robot_ns = LaunchConfiguration('robot_ns')
    use_sim = LaunchConfiguration('use_sim')
    use_sim_time = LaunchConfiguration('use_sim_time')
    lidar_mode = LaunchConfiguration('lidar_mode')
    drive_plugin = LaunchConfiguration('drive_plugin')
    controllers_yaml = LaunchConfiguration('controllers_yaml')

    pkg_share = FindPackageShare('amr_description')
    xacro_file = PathJoinSubstitution([pkg_share, 'urdf', 'amr.urdf.xacro'])

    robot_description_content = Command([
        FindExecutable(name='xacro'), ' ',
        xacro_file,
        ' robot_ns:=', robot_ns,
        ' use_sim:=', use_sim,
        ' lidar_mode:=', lidar_mode,
        ' drive_plugin:=', drive_plugin,
        ' controllers_yaml:=', controllers_yaml,
    ])
    robot_description = ParameterValue(robot_description_content, value_type=str)

    rsp_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=robot_ns,
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': use_sim_time,
            'frame_prefix': [robot_ns, '/'],
        }],
        remappings=[
            ('tf', '/tf'),
            ('tf_static', '/tf_static'),
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument('robot_ns', default_value='amr_1'),
        DeclareLaunchArgument('use_sim', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('lidar_mode', default_value='2d'),
        DeclareLaunchArgument('drive_plugin', default_value='ros2_control'),
        DeclareLaunchArgument(
            'controllers_yaml',
            default_value=PathJoinSubstitution([pkg_share, 'config', 'diff_drive_controllers.yaml']),
        ),
        rsp_node,
    ])
