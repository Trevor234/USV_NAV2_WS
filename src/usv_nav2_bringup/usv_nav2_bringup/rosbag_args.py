"""Shared rosbag launch arguments for bringup entry points."""

from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


STORAGE_IDS = ('mcap', 'sqlite3')
STORAGE_PRESETS = ('zstd_fast', 'fastwrite', 'zstd_small', 'none')


def declare_rosbag_arguments(
    config_file,
    default_prefix,
    *,
    include_enable=True,
    include_standalone_extras=False,
):
    """Declare the rosbag options shared by bringup and recorder launches."""
    config_file = str(config_file)
    arguments = []
    if include_enable:
        arguments.append(
            DeclareLaunchArgument(
                'enable_rosbag', default_value='false', choices=['false', 'true']
            )
        )
    if include_standalone_extras:
        arguments.append(
            DeclareLaunchArgument('rosbag_config_file', default_value=config_file)
        )
    arguments.extend([
        DeclareLaunchArgument('rosbag_dir', default_value=''),
        DeclareLaunchArgument('rosbag_prefix', default_value=default_prefix),
        DeclareLaunchArgument('rosbag_name', default_value=''),
    ])
    if include_standalone_extras:
        arguments.append(
            DeclareLaunchArgument('rosbag_node_name', default_value='')
        )
    arguments.extend([
        DeclareLaunchArgument('rosbag_profile', default_value='full',
                              choices=['full', 'light', 'all']),
        DeclareLaunchArgument(
            'rosbag_storage', default_value='', choices=['', *STORAGE_IDS],
            description='Empty uses rosbag_record.yaml (shipped default mcap)',
        ),
        DeclareLaunchArgument(
            'rosbag_preset', default_value='', choices=['', *STORAGE_PRESETS],
            description='Empty uses rosbag_record.yaml (shipped default zstd_fast)',
        ),
        DeclareLaunchArgument(
            'rosbag_max_size_mb', default_value='',
            description='Empty uses rosbag_record.yaml (shipped default 1024 MiB)',
        ),
        DeclareLaunchArgument(
            'rosbag_max_duration_s', default_value='',
            description='Empty uses rosbag_record.yaml (shipped default 300 s)',
        ),
        DeclareLaunchArgument(
            'rosbag_min_free_gb', default_value='',
            description='Empty uses rosbag_record.yaml (shipped default 2.0 GiB)',
        ),
        DeclareLaunchArgument(
            'rosbag_start_paused', default_value='false', choices=['false', 'true']
        ),
    ])
    if include_standalone_extras:
        arguments.extend([
            DeclareLaunchArgument('rosbag_qos_overrides', default_value=''),
            DeclareLaunchArgument('rosbag_custom_data', default_value=''),
        ])
    else:
        arguments.append(
            DeclareLaunchArgument('rosbag_config_file', default_value=config_file)
        )
    return arguments


def forward_rosbag_arguments(arguments, *, include_enable=True):
    """Forward declared rosbag arguments as launch configurations."""
    return {
        argument.name: LaunchConfiguration(argument.name)
        for argument in arguments
        if include_enable or argument.name != 'enable_rosbag'
    }
