"""Enable HomePosition and select BODY_NED only for the GUIDED velocity mode."""

from pathlib import Path
from tempfile import TemporaryDirectory

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def configure(context):
    config = Path(get_package_share_directory('usv_bringup')) / 'config/mavros_config.yaml'
    params = yaml.safe_load(config.read_text())
    base = params['/**']['ros__parameters']
    base['fcu_url'] = LaunchConfiguration('fcu_url').perform(context)
    gcs = LaunchConfiguration('gcs_url').perform(context)
    base['gcs_url'] = '' if gcs == "''" else gcs
    if 'home_position' not in base['plugin_allowlist']:
        base['plugin_allowlist'].append('home_position')
    if LaunchConfiguration('use_mppi').perform(context) == 'true':
        params['/mavros/setpoint_velocity'] = {'ros__parameters': {'mav_frame': 'BODY_NED'}}
    temp = TemporaryDirectory(prefix='boat_mavros_')
    path = Path(temp.name) / 'config.yaml'
    path.write_text(yaml.safe_dump(params))
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda _: temp.cleanup())])),
        Node(package='mavros', executable='mavros_node', parameters=[str(path)], output='screen',
             sigterm_timeout='10'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('fcu_url'),
        DeclareLaunchArgument('gcs_url', default_value=''),
        DeclareLaunchArgument('use_mppi', default_value='false'),
        OpaqueFunction(function=configure),
    ])
