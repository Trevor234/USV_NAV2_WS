"""Compose optional controllers with the real boat's own frames and dimensions."""

from pathlib import Path

import yaml


def read_yaml(path):
    return yaml.safe_load(Path(path).read_text(encoding='utf-8'))


def mppi_parameters(nav, filter_file, config=None):
    """Use the same global/local costmaps, L1 mask and height band as real navigation."""
    if config is None:
        from ament_index_python.packages import get_package_share_directory
        config = Path(get_package_share_directory('usv_nav2_bringup')) / 'config'
    else:
        config = Path(config)
    local = read_yaml(nav)
    mask = read_yaml(filter_file)['obstacle_filter']['ros__parameters']
    peer = read_yaml(config / 'nav2/base.yaml')
    limits = read_yaml(config / 'nav2/profiles/real_safe.yaml')
    motion = read_yaml(config / 'usv_vehicle_params.yaml')['kinematic_limits']
    water = read_yaml(config / 'hardware/lidar_unitree_l1.yaml')['water_cloud_filter_node']['ros__parameters']
    for axis in 'xy':
        for side in ('min', 'max'):
            water[f'hull_{side}_{axis}'] = mask[f'self_{axis}_{side}']
    water.update(input_topic=mask['raw_input_topic'], z_min=mask['raw_z_min'],
                 z_max=mask['raw_z_max'], pointwise_tilt_compensation=True,
                 allow_latest_tf=False)
    params = {k: local[k] for k in ('local_costmap', 'global_costmap', 'planner_server')}
    # The GUIDED velocity bridge is forward-only. Never request a reverse cusp.
    planner = params['planner_server']['ros__parameters']['GridBased']
    planner.update(motion_model_for_search='DUBIN', tolerance=0.25)
    footprint = yaml.safe_load(params['local_costmap']['local_costmap']['ros__parameters']['footprint'])
    for name in ('controller_server', 'velocity_smoother', 'collision_monitor'):
        params[name] = peer[name]
    controller = params['controller_server']['ros__parameters']
    controller.update(odom_topic='/odometry/filtered', controller_plugins=['FollowPath'],
                      goal_checker_plugins=['general_goal_checker'])
    for key in ('FollowPathSafe', 'FollowPathCPU', 'hold_goal_checker'):
        controller.pop(key)
    controller['general_goal_checker'].update(xy_goal_tolerance=0.35, yaw_goal_tolerance=0.3)
    plugin = controller['FollowPath']
    plugin.update(limits['controller_server']['ros__parameters']['FollowPath'])
    plugin.update(half_length=max(abs(x) for x, _ in footprint),
                  half_beam=max(abs(y) for _, y in footprint),
                  tau_u=motion['tau_u'], tau_r=motion['tau_r'], vx_min=0.0,
                  allow_speed_limit_override=False)
    smoother = params['velocity_smoother']['ros__parameters']
    smoother.update(limits['velocity_smoother']['ros__parameters'])
    smoother.update(odom_topic='/odometry/filtered', allow_speed_limit_override=False)
    monitor = params['collision_monitor']['ros__parameters']
    local_frame = params['local_costmap']['local_costmap']['ros__parameters'].get('global_frame', 'map')
    monitor.update(odom_frame_id=local_frame, cmd_vel_in_topic='/usv/rolling/smoothed',
                   cmd_vel_out_topic='/usv/rolling/checked')
    return params, water
