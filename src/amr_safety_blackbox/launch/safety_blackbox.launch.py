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
    out_path = f'/tmp/amr_safety_{ns}_{os.path.basename(src_yaml)}'
    with open(out_path, 'w', encoding='utf-8') as f:
        yaml.safe_dump(data, f, sort_keys=False)
    return out_path


def _launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory('amr_safety_blackbox')

    ns = LaunchConfiguration('robot_ns').perform(context).strip('/')
    use_namespace = LaunchConfiguration('use_namespace').perform(context).lower() == 'true'
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    use_fault_proxy = LaunchConfiguration('use_fault_proxy').perform(context).lower() == 'true'
    output_dir = LaunchConfiguration('blackbox_output_dir').perform(context)

    cfg = _make_namespaced_yaml(
        os.path.join(pkg_share, 'config', 'safety_blackbox.yaml'), ns, use_namespace
    )
    node_ns = ns if use_namespace else ''
    amcl_pose_topic = f'/{ns}/amcl_pose' if use_namespace else '/amcl_pose'
    initialpose_topic = f'/{ns}/initialpose' if use_namespace else '/initialpose'

    guardian = Node(
        package='amr_safety_blackbox',
        executable='safety_guardian_node',
        name='safety_guardian_node',
        namespace=node_ns,
        output='screen',
        parameters=[cfg, {'use_sim_time': use_sim_time, 'robot_ns': ns}],
    )

    blackbox = Node(
        package='amr_safety_blackbox',
        executable='mcap_blackbox_node',
        name='mcap_blackbox_node',
        namespace=node_ns,
        output='screen',
        parameters=[cfg, {'use_sim_time': use_sim_time, 'robot_ns': ns, 'output_dir': output_dir}],
    )

    injector = Node(
        package='amr_safety_blackbox',
        executable='fault_injector_node',
        name='fault_injector_node',
        namespace=node_ns,
        output='screen',
        parameters=[
            cfg,
            {
                'use_sim_time': use_sim_time,
                'robot_ns': ns,
                'use_fault_proxy': use_fault_proxy,
                'amcl_pose_topic': amcl_pose_topic,
                'initialpose_topic': initialpose_topic,
            },
        ],
    )

    return [blackbox, guardian, injector]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_ns', default_value='amr_1'),
        DeclareLaunchArgument('use_namespace', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('use_fault_proxy', default_value='true'),
        DeclareLaunchArgument(
            'blackbox_output_dir',
            default_value='/ws/src/amr_benchmarks/results/blackbox',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
