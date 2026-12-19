"""Start the path/profile handoff for a shared camera_init pose estimate.

Both controllers receive /path/reference. Only the legacy MPC requires a speed
profile. This launch starts the path validator without starting a controller.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = [
        DeclareLaunchArgument('require_obstacle_cloud', default_value='false'),
        DeclareLaunchArgument('json_missions', default_value='false'),
        DeclareLaunchArgument(
            'expected_frame', default_value='camera_init',
            description='Frame shared by localization and MPC; a /plan in any '
                        'other frame is refused rather than silently tracked '
                        'as if the numbers meant the same thing'),
        DeclareLaunchArgument(
            'publish_profile', default_value='true',
            description='Emit /path/reference_profile; required by external-planner MPC'),
        DeclareLaunchArgument(
            'cruise_speed_mps', default_value='1.0',
            description='Straight-line target speed (m/s) capping the profile'),
        DeclareLaunchArgument(
            'max_lateral_accel_mps2', default_value='1.0',
            description='Cornering limit; sets v = sqrt(a_lat / |kappa|)'),
        DeclareLaunchArgument(
            'max_accel_mps2', default_value='0.5',
            description='Forward-pass acceleration limit'),
        DeclareLaunchArgument(
            'max_decel_mps2', default_value='0.5',
            description='Backward-pass braking limit'),
    ]

    bridge = Node(
        package='usv_navigation',
        executable='path_to_mpc_bridge',
        name='path_to_mpc_bridge',
        output='screen',
        parameters=[{
            'input_topic': '/plan',
            'require_obstacle_cloud': ParameterValue(
                LaunchConfiguration('require_obstacle_cloud'), value_type=bool),
            'json_missions': ParameterValue(LaunchConfiguration('json_missions'), value_type=bool),
            'output_topic': '/path/reference',
            'profile_topic': '/path/reference_profile',
            'expected_frame': LaunchConfiguration('expected_frame'),
            'strict_frame_check': True,
            'publish_profile': ParameterValue(
                LaunchConfiguration('publish_profile'), value_type=bool),
            'cruise_speed_mps': ParameterValue(
                LaunchConfiguration('cruise_speed_mps'), value_type=float),
            'max_lateral_accel_mps2': ParameterValue(
                LaunchConfiguration('max_lateral_accel_mps2'), value_type=float),
            'max_accel_mps2': ParameterValue(
                LaunchConfiguration('max_accel_mps2'), value_type=float),
            'max_decel_mps2': ParameterValue(
                LaunchConfiguration('max_decel_mps2'), value_type=float),
        }],
    )

    return LaunchDescription([*args, bridge])
