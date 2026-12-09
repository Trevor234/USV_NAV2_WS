"""Select ordered local goals without discarding the full mission."""

import copy
import math


def horizon_goals(start, route, radius):
    """Keep the route prefix inside a circle, then add its first exit point.

    The circle is centred on the current boat position. Later legs that re-enter
    it are deliberately excluded: waypoint order must be preserved. The added
    point is a temporary planning goal, never a completed mission waypoint.
    A non-positive radius preserves the legacy whole-route planning behaviour.
    """
    if radius <= 0.0:
        return copy.deepcopy(route), False
    cx, cy = start.pose.position.x, start.pose.position.y
    previous = start
    selected = []
    for target in route:
        point = target.pose.position
        if math.hypot(point.x - cx, point.y - cy) <= radius:
            selected.append(copy.deepcopy(target))
            previous = target
            continue
        px, py = previous.pose.position.x, previous.pose.position.y
        dx, dy = point.x - px, point.y - py
        a = dx * dx + dy * dy
        b = 2.0 * ((px - cx) * dx + (py - cy) * dy)
        c = (px - cx)**2 + (py - cy)**2 - radius**2
        fraction = min(1.0, max(0.0, (-b + math.sqrt(max(
            0.0, b * b - 4.0 * a * c))) / (2.0 * a)))
        if fraction > 1e-6:
            proxy = copy.deepcopy(target)
            proxy.pose.position.x = px + fraction * dx
            proxy.pose.position.y = py + fraction * dy
            proxy.pose.position.z = previous.pose.position.z + fraction * (
                point.z - previous.pose.position.z)
            yaw = math.atan2(dy, dx)
            proxy.pose.orientation.x = proxy.pose.orientation.y = 0.0
            proxy.pose.orientation.z = math.sin(yaw / 2.0)
            proxy.pose.orientation.w = math.cos(yaw / 2.0)
            selected.append(proxy)
        return selected, True
    return selected, False
