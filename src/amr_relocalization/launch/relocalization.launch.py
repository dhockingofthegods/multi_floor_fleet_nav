import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _replace_ns(obj, ns):
    if isinstance(obj, dict):
        return {k: _replace_ns(v, ns) for k, v in obj.items()}
    if isinstance(obj, list):
        return [_replace_ns(x, ns) for x in obj]
    if isinstance(obj, str):
        return obj.replace('amr_1', ns)
    return obj


def _make_namespaced_yaml(src_yaml: str, ns: str, use_namespace: bool) -> str:
    if not use_namespace and ns == 'amr_1':
        return src_yaml
    with open(src_yaml, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f)
    data = _replace_ns(data, ns)
    if use_namespace:
        data = {ns: data}
    out_path = f'/tmp/amr_reloc_{ns}_{os.path.basename(src_yaml)}'
    with open(out_path, 'w', encoding='utf-8') as f:
        yaml.safe_dump(data, f, sort_keys=False)
    return out_path


def _launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory('amr_relocalization')

    ns = LaunchConfiguration('robot_ns').perform(context).strip('/')
    use_namespace = LaunchConfiguration('use_namespace').perform(context).lower() == 'true'
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    start_floor = int(LaunchConfiguration('start_floor').perform(context))
    start_floor_z = (start_floor - 1) * 8.0

    cfg_yaml = _make_namespaced_yaml(
        os.path.join(pkg_share, 'config', 'relocalization.yaml'), ns, use_namespace
    )
    node_ns = ns if use_namespace else ''

    baro_node = Node(
        package='amr_relocalization',
        executable='baro_altitude_node.py',
        name='baro_altitude_node',
        namespace=node_ns,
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
        namespace=node_ns,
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
        DeclareLaunchArgument('use_namespace', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('start_floor', default_value='1'),
        OpaqueFunction(function=_launch_setup),
    ])
