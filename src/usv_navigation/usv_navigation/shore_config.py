"""Add the chart to the real global costmap without altering the local costmap."""

SHORE_TOPIC = '/usv/shore_map'
RESOLUTION = 0.5


def enable_shore_layer(params):
    """Compose a static mask first, then live observations, then inflation."""
    grid = params['global_costmap']['global_costmap']['ros__parameters']
    # Jazzy StaticLayer in a rolling window uses raw max when use_maximum
    # is set. That would retain NO_INFORMATION (255) over LETHAL (254).
    if (grid['global_frame'] != 'camera_init' or not grid['rolling_window']
            or not grid['track_unknown_space'] or grid['resolution'] != RESOLUTION
            or grid['plugins'] not in (['obstacle_layer', 'inflation_layer'],
                                       ['obstacle_layer', 'forecast_layer', 'inflation_layer'])
            or grid['obstacle_layer']['combination_method'] != 1):
        raise ValueError('incompatible global costmap for the static shore layer')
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
