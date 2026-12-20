"""Start MAVROS and its SRTM terrain server for terminal-controlled flights."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def start(context):
    namespace = LaunchConfiguration('mavros_namespace').perform(context).strip('/')
    fcu_url = LaunchConfiguration('fcu_url').perform(context)
    if not namespace or not fcu_url:
        raise ValueError('mavros_namespace and fcu_url must not be empty')

    prefix = '/' + namespace
    terrain = ['ros2', 'run', 'mavros_extras', 'terrain_server',
               '--ros-args', '-p', 'auto_download:=true']
    for suffix in ('request', 'data', 'check'):
        terrain.extend(['-r', f'mavros/terrain/{suffix}:={prefix}/terrain/{suffix}'])

    return [
        ExecuteProcess(cmd=['ros2', 'launch', 'mavros', 'apm.launch',
                            'namespace:=' + namespace, 'fcu_url:=' + fcu_url], output='screen'),
        ExecuteProcess(cmd=terrain, output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mavros_namespace', default_value='mavros'),
        DeclareLaunchArgument('fcu_url'),
        OpaqueFunction(function=start),
    ])
