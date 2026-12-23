"""Compose static shore and dynamic forecast layers onto Nav2 costmaps."""

from copy import deepcopy


SHORE_TOPIC = '/usv/shore_map'
FORECAST_MAP_TOPIC = '/usv/dynamic_obstacle_map_fresh'
GLOBAL_FRAME = 'map'
RESOLUTION = 0.5


def enable_shore_layer(params, global_frame=GLOBAL_FRAME, resolution=None):
    """Compose a static shore mask first, then live observations, then inflation."""
    grid = params['global_costmap']['global_costmap']['ros__parameters']
    # Jazzy StaticLayer in a rolling window uses raw max when use_maximum
    # is set. That would retain NO_INFORMATION (255) over LETHAL (254).
    expected_res = grid['resolution'] if resolution is None else resolution
    plugins = list(grid.get('plugins', []))
    obstacle_layer = grid.get('obstacle_layer', {})
    if (grid.get('global_frame') != global_frame
            or not grid.get('rolling_window')
            or not (isinstance(expected_res, (int, float)) and expected_res > 0.0)
            or grid.get('resolution') != expected_res
            or plugins not in (
                ['obstacle_layer', 'inflation_layer'],
                ['obstacle_layer', 'forecast_layer', 'inflation_layer'],
            )
            or obstacle_layer.get('combination_method', 1) != 1):
        raise ValueError('incompatible global costmap for the static shore layer')
    grid['track_unknown_space'] = True
    grid['obstacle_layer']['combination_method'] = 1
    grid['plugins'].insert(0, 'shore_layer')
    grid['use_maximum'] = False
    grid['shore_layer'] = {
        'plugin': 'nav2_costmap_2d::StaticLayer',
        'enabled': True,
        'map_topic': SHORE_TOPIC,
        'map_subscribe_transient_local': True,
        'subscribe_to_updates': False,
        'footprint_clearing_enabled': False,
    }


def enable_forecast_layer(params, map_topic=FORECAST_MAP_TOPIC):
    """Add a zero-STVL dynamic forecast layer to local and global costmaps.

    Uses Nav2's built-in PluginContainerLayer (combination_method: 1 = Max)
    wrapping a StaticLayer on the decaying OccupancyGrid published by
    ``fresh_forecast``. NO_INFORMATION (-1) cells leave shore and measured
    obstacles untouched, while active forecast cells (100) mark lethal space
    and clear deterministically on decay.
    """
    layer_cfg = {
        'plugin': 'nav2_costmap_2d::PluginContainerLayer',
        'enabled': True,
        'combination_method': 1,
        'plugins': ['dynamic_map'],
        'dynamic_map': {
            'plugin': 'nav2_costmap_2d::StaticLayer',
            'enabled': True,
            'map_topic': map_topic,
            'map_subscribe_transient_local': False,
            'subscribe_to_updates': False,
            'footprint_clearing_enabled': False,
        },
    }
    for name in ('local_costmap', 'global_costmap'):
        if name not in params:
            continue
        grid = params[name][name]['ros__parameters']
        plugins = list(grid.get('plugins', []))
        if 'forecast_layer' not in plugins:
            if 'inflation_layer' in plugins:
                plugins.insert(plugins.index('inflation_layer'), 'forecast_layer')
            else:
                plugins.append('forecast_layer')
            grid['plugins'] = plugins
        # Shared lists produce YAML aliases, which the ROS parameter parser rejects.
        grid['forecast_layer'] = deepcopy(layer_cfg)
