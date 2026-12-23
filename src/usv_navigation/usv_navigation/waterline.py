"""Convert boat-relative waterline settings for the real vessel's level scans."""

import math


# Nav2 tests Z *after* transforming to map/odom. EKF altitude is unrelated to
# obstacle height above water. Only use these guards on prefiltered observations
# and synthetic 2-D forecasts, never on raw sensor inputs.
WORLD_Z_GUARD = {'min_obstacle_height': -1000.0, 'max_obstacle_height': 1000.0}
GUARD_SCAN_TOPIC = '/perception/guard_scan'


def obstacle_memory_s(vehicle):
    """Read the single real-boat memory interval used by Nav2 and the scan guard."""
    guard = vehicle.get('obstacle_guard')
    value = guard.get('memory_s') if isinstance(guard, dict) else None
    if type(value) not in (int, float) or not 0.2 <= value <= 3.0:
        raise ValueError('obstacle_guard.memory_s must be a finite number in [0.2, 3.0] seconds')
    return float(value)


def height_band(vehicle, mount):
    """Return waterline, lower and upper Z in base_stabilized (metres)."""
    config = vehicle.get('waterline')
    if not isinstance(config, dict) or type(config.get('calibrated')) is not bool:
        raise ValueError('waterline.calibrated must be a boolean')
    values = [config.get(k) for k in ('height_above_bottom_m', 'min_height_m', 'max_height_m')]
    if not all(type(v) in (float, int) and math.isfinite(v) for v in values):
        raise ValueError('waterline heights must be finite numbers in metres')
    draft, low, high = values
    # The mount YAML stores xacro arguments as strings. The boat datum is
    # fixed, so changing the LiDAR XYZ or RPY never changes these thresholds.
    bottom = float(mount['boat_bottom_z'])
    if not math.isfinite(bottom) or not 0 < draft < -bottom:
        raise ValueError('waterline.height_above_bottom_m must place water between bottom and base_link')
    if not 0 <= low < high:
        raise ValueError('waterline requires 0 <= min_height_m < max_height_m')
    z = bottom + draft
    return z, z + low, z + high


def configure_obstacle_layer(layer, *, memory_s=0.0):
    """Use the waterline-filtered cloud for marking and its virtual scan for clearing."""
    for name, topic in (('scan', '/perception/scan'), ('cloud', '/perception/obstacles_cloud')):
        if layer[name]['topic'] != topic:
            raise ValueError(f'Waterline profile requires prefiltered input {topic}')
        layer[name].update(WORLD_Z_GUARD)
    layer.update(WORLD_Z_GUARD)
    # With inf_is_valid, Nav2 projects empty bins just inside scan.range_max.
    # These endpoints clear old observations but must never mark a ring of obstacles.
    # Nav2 raytraces first, then marks cached clouds in map/odom. Replaying old
    # clearing rays would erase obstacles that are hidden from the latest scan.
    layer['scan'].update(marking=False, clearing=True, observation_persistence=0.0)
    layer['cloud'].update(marking=True, clearing=False, observation_persistence=memory_s)
