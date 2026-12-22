from csv import Error as CsvError, reader
from datetime import datetime
from math import isfinite
from os.path import lexists
from pathlib import Path
import shutil

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


MIB = 1024 ** 2
GIB = 1024 ** 3
MAX_ROS_INTEGER = 2 ** 63 - 1
STORAGE_IDS = ('mcap', 'sqlite3')
STORAGE_PRESETS = ('zstd_fast', 'fastwrite', 'zstd_small', 'none')


def validate_name(argument, value):
    if (not value or value == '.' or any(part in value for part in ('/', '\\', '..'))
            or any(ord(char) < 32 or ord(char) == 127 for char in value)):
        raise ValueError(f'{argument} must be a single directory name without path traversal')


def nonnegative_int(argument, value, maximum):
    try:
        number = int(value)
    except ValueError as error:
        raise ValueError(f'{argument} must be a non-negative integer') from error
    if not 0 <= number <= maximum:
        raise ValueError(f'{argument} must be an integer between 0 and {maximum}')
    return number


def parse_custom_data(value, profile_name):
    try:
        [fields] = reader([value], skipinitialspace=True, strict=True)
    except CsvError as error:
        raise ValueError('rosbag_custom_data must be a comma-separated list of key=value entries') from error
    entries = []
    profile_entry = f'rosbag_profile={profile_name}'
    for entry in fields:
        if not entry.strip():
            continue
        key, separator, data = entry.partition('=')
        if not separator or not key.strip():
            raise ValueError('rosbag_custom_data entries must use a non-empty key in key=value')
        key = key.strip()
        if key == 'rosbag_profile':
            profile_entry = f'{key}={data}'
        else:
            entries.append(f'{key}={data}')
    entries.append(profile_entry)
    return entries


def configure(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    config_file = Path(arg('rosbag_config_file')).expanduser()
    config = yaml.safe_load(config_file.read_text(encoding='utf-8'))
    defaults = config['defaults']

    def setting(argument, key):
        return arg(argument) or str(defaults[key])

    profile_name = arg('rosbag_profile')
    profile = config['profiles'][profile_name]
    all_topics = profile['all_topics']
    include_patterns = [pattern for group in profile['include_groups']
                        for pattern in config['topic_groups'][group]]
    exclude_patterns = config['always_exclude'] + profile['extra_exclude']

    prefix = arg('rosbag_prefix')
    validate_name('rosbag_prefix', prefix)
    bag_name = arg('rosbag_name') or f'{prefix}_{datetime.now():%Y%m%d_%H%M%S}'
    validate_name('rosbag_name', bag_name)
    storage = setting('rosbag_storage', 'storage_id')
    if storage not in STORAGE_IDS:
        raise ValueError(f'rosbag_storage must be one of {", ".join(STORAGE_IDS)}')
    preset = setting('rosbag_preset', 'storage_preset_profile')
    if preset not in STORAGE_PRESETS:
        raise ValueError(f'rosbag_preset must be one of {", ".join(STORAGE_PRESETS)}')
    size_mb = nonnegative_int(
        'rosbag_max_size_mb', setting('rosbag_max_size_mb', 'max_bagfile_size_mb'),
        MAX_ROS_INTEGER // MIB)
    duration = nonnegative_int(
        'rosbag_max_duration_s', setting('rosbag_max_duration_s', 'max_bagfile_duration_s'),
        MAX_ROS_INTEGER)
    try:
        min_free = float(setting('rosbag_min_free_gb', 'min_free_gb'))
    except ValueError as error:
        raise ValueError('rosbag_min_free_gb must be a finite non-negative number') from error
    if not isfinite(min_free) or min_free < 0:
        raise ValueError('rosbag_min_free_gb must be a finite non-negative number')
    custom_data = parse_custom_data(arg('rosbag_custom_data'), profile_name)
    qos_overrides = arg('rosbag_qos_overrides')
    if qos_overrides:
        qos_path = Path(qos_overrides).expanduser().absolute()
        try:
            if not qos_path.is_file():
                raise OSError('not a regular file')
            with qos_path.open('rb'):
                pass
        except OSError as error:
            raise ValueError(f'rosbag_qos_overrides must be a readable file: {qos_path}') from error

    polling_sec, polling_ms = divmod(defaults['topic_polling_interval_ms'], 1000)
    bag_dir = Path(arg('rosbag_dir') or defaults['default_dir']).expanduser().absolute()
    try:
        existing = bag_dir
        while not existing.exists() and existing != existing.parent:
            existing = existing.parent
        free_gb = shutil.disk_usage(existing).free / GIB
        if free_gb < min_free:
            return [LogInfo(msg=f'[rosbag] WARNING: skipping recording to {bag_dir}: '
                                f'{free_gb:.2f} GiB free, need {min_free:g} GiB')]
        bag_dir.mkdir(parents=True, exist_ok=True)
    except OSError as error:
        return [LogInfo(msg=f'[rosbag] WARNING: skipping recording to {bag_dir}: {error}')]

    # The recorder creates the session directory itself.
    uri = bag_dir / bag_name
    suffix = 0
    while lexists(uri):
        suffix += 1
        uri = bag_dir / f'{bag_name}_{suffix}'

    parameters = {
        'use_sim_time': arg('use_sim_time') == 'true',
        'storage.uri': str(uri),
        'storage.storage_id': storage,
        'storage.storage_preset_profile': preset if storage == 'mcap' and preset != 'none' else '',
        'storage.max_bagfile_size': size_mb * MIB,
        'storage.max_bagfile_duration': duration,
        'storage.max_cache_size': defaults['max_cache_size_bytes'],
        'storage.snapshot_mode': False,
        'storage.custom_data': ParameterValue(custom_data, value_type=list[str]),
        'record.all_topics': all_topics,
        'record.all_services': False,
        'record.is_discovery_disabled': False,
        'record.topic_polling_interval.sec': polling_sec,
        'record.topic_polling_interval.nsec': polling_ms * 1_000_000,
        'record.regex': '' if all_topics else '|'.join(include_patterns),
        'record.exclude_regex': '|'.join(exclude_patterns),
        'record.include_hidden_topics': False,
        'record.include_unpublished_topics': False,
        'record.ignore_leaf_topics': False,
        'record.disable_keyboard_controls': True,
        'record.start_paused': arg('rosbag_start_paused') == 'true',
    }
    if qos_overrides:
        parameters['record.qos_profile_overrides_path'] = str(qos_path)

    size_limit = f'{size_mb} MiB' if size_mb else 'off'
    time_limit = f'{duration} s' if duration else 'off'
    return [
        LogInfo(msg=f'[rosbag] Recording to {uri} (profile={profile_name}, storage_id={storage}, '
                    f'split size={size_limit}, split duration={time_limit})'),
        Node(package='rosbag2_transport', executable='recorder',
             name=setting('rosbag_node_name', 'node_name'),
             output='screen', parameters=[parameters]),
    ]


def generate_launch_description():
    config = Path(get_package_share_directory('usv_nav2_bringup')) / 'config'
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('rosbag_config_file', default_value=str(config / 'rosbag_record.yaml')),
        DeclareLaunchArgument('rosbag_dir', default_value=''),
        DeclareLaunchArgument('rosbag_prefix', default_value='usv_nav2'),
        DeclareLaunchArgument('rosbag_name', default_value=''),
        DeclareLaunchArgument('rosbag_node_name', default_value=''),
        DeclareLaunchArgument('rosbag_profile', default_value='full', choices=['full', 'light', 'all']),
        DeclareLaunchArgument('rosbag_storage', default_value='', choices=['', *STORAGE_IDS],
                              description='Empty uses rosbag_record.yaml (shipped default mcap)'),
        DeclareLaunchArgument('rosbag_preset', default_value='',
                              choices=['', *STORAGE_PRESETS],
                              description='Empty uses rosbag_record.yaml (shipped default zstd_fast)'),
        DeclareLaunchArgument('rosbag_max_size_mb', default_value='',
                              description='Empty uses rosbag_record.yaml (shipped default 1024 MiB)'),
        DeclareLaunchArgument('rosbag_max_duration_s', default_value='',
                              description='Empty uses rosbag_record.yaml (shipped default 300 s)'),
        DeclareLaunchArgument('rosbag_min_free_gb', default_value='',
                              description='Empty uses rosbag_record.yaml (shipped default 2.0 GiB)'),
        DeclareLaunchArgument('rosbag_start_paused', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('rosbag_qos_overrides', default_value=''),
        DeclareLaunchArgument('rosbag_custom_data', default_value=''),
        OpaqueFunction(function=configure),
    ])
