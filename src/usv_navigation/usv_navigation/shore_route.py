"""Select rolling Nav2 goals using a larger, independent exclusion raster."""

import copy
import heapq
import math

import numpy as np

from .route_horizon import horizon_goals

_SEARCH_BATCH = 5000
_CLEARANCE_M = 1.5
# Deployed footprint in usv_nav2_bringup/config/usv_vehicle_params.yaml (metres).
_DEFAULT_HULL_RADIUS_M = math.hypot(0.605, 0.31)


def _search(blocked, start, goal):
    """Yield between batches of weighted A* and never cut blocked corners."""
    width, height = len(blocked[0]), len(blocked)
    gx, gy = goal
    costs = {start: 0}
    parent = {start: None}
    queue = [(0, 0, start)]
    # The graph supplies guidance, not the final trajectory. Prefer progress
    # towards the destination over finding a shortest coarse path.
    popped = 0
    while queue:
        if popped == _SEARCH_BATCH:
            popped = 0
            yield None
        popped += 1
        _, cost, cell = heapq.heappop(queue)
        if cost != costs[cell]:
            continue
        costs[cell] = -1  # Closed; a positive edge cannot reopen this cell.
        if cell == goal:
            # Retain only changes of direction for line-of-sight smoothing.
            turns = [goal]
            direction = None
            while parent[cell] is not None:
                prev = parent[cell]
                step = cell[0] - prev[0], cell[1] - prev[1]
                if direction is not None and step != direction:
                    turns.append(cell)
                direction = step
                cell = prev
            if start != goal:
                turns.append(start)
            yield turns[::-1]
            return
        x, y = cell
        for dx, dy in ((0, 1), (1, 0), (0, -1), (-1, 0),
                       (1, 1), (1, -1), (-1, 1), (-1, -1)):
            nx, ny = x + dx, y + dy
            if not (0 <= nx < width and 0 <= ny < height) or blocked[ny][nx]:
                continue
            diagonal = dx != 0 and dy != 0
            if diagonal and (blocked[y][nx] or blocked[ny][x]):
                continue
            candidate = cost + (14 if diagonal else 10)
            neighbor = nx, ny
            if candidate >= costs.get(neighbor, math.inf):
                continue
            costs[neighbor], parent[neighbor] = candidate, cell
            ax, ay = abs(gx - nx), abs(gy - ny)
            priority = candidate + 12 * max(ax, ay) + 5 * min(ax, ay)
            heapq.heappush(queue, (priority, candidate, neighbor))


class ShoreRoute:
    """Static guidance in the same metric frame as the boat and its mission.

    Rows increase north from the lower left. A one is forbidden. Unmarked
    cells and the exterior remain subject to Nav2's live obstacle checks.
    Rebuild the object on a map change so cached guides cannot outlive it.
    """

    def __init__(self, origin_x, origin_y, resolution, mask, hull_radius_m=_DEFAULT_HULL_RADIUS_M):
        mask = np.asarray(mask)
        if (not all(map(math.isfinite, (origin_x, origin_y, resolution))) or
                resolution <= 0 or not math.isfinite(hull_radius_m) or hull_radius_m <= 0 or
                mask.ndim != 2 or not 0 < mask.size <= 4_000_000 or
                not np.all((mask == 0) | (mask == 1))):
            raise ValueError('invalid shore exclusion grid')
        self._x, self._y, self._res = origin_x, origin_y, resolution
        self._height, self._width = mask.shape
        # Column prefix counts let us test all cells intersected by even a
        # long, sparsely sampled path segment without allocating a full image.
        self._counts = np.zeros((self._height + 1, self._width), dtype=np.int32)
        np.cumsum(mask, axis=0, dtype=np.int32, out=self._counts[1:])
        # Max-pool to 2–4 m at 0.5 m input resolution. Inflate by one coarse
        # cell, retaining thin shorelines and clearance on both sides.
        step = max(math.ceil(2.0 / resolution), math.ceil(math.sqrt(mask.size / 65536)))
        self._step = step
        padded = np.pad(mask, ((0, -self._height % step), (0, -self._width % step)))
        pooled = padded.reshape(padded.shape[0] // step, step, -1, step).max(axis=(1, 3))
        h, w = pooled.shape
        border = np.pad(pooled, 1)
        for i in range(3):
            for j in range(3):
                np.maximum(pooled, border[i:i + h, j:j + w], out=pooled)
        self._grid = pooled.tolist()
        self._clearance = _CLEARANCE_M / resolution
        self._hull_clearance = hull_radius_m / resolution
        self._key = self._turns = self._pending = None

    def _point(self, pose):
        p = pose.pose.position
        x, y = (p.x - self._x) / self._res, (p.y - self._y) / self._res
        if not math.isfinite(x) or not math.isfinite(y):
            raise ValueError('non-finite shore route coordinate')
        return x, y

    def _blocked(self, a, b, margin=0.0):
        """Test a closed segment against closed cell squares, including tangencies."""
        (x0, y0), (x1, y1) = (a, b) if a[0] <= b[0] else (b, a)
        pad = margin + 1e-9
        left = max(0, math.floor(x0 - pad))
        right = min(self._width - 1, math.floor(x1 + pad))
        low = max(0, math.floor(min(y0, y1) - pad))
        high = min(self._height - 1, math.floor(max(y0, y1) + pad))
        if left > right or low > high:
            return False
        if right - left <= 3 or x0 == x1 or y0 == y1:
            occupied = bool((self._counts[high + 1, left:right + 1] !=
                             self._counts[low, left:right + 1]).any())
            if not occupied or x0 == x1 or y0 == y1:
                return occupied
        # For each intersected column, find the segment's exact y interval
        # between entering and leaving that column. No sampling gaps.
        cols = np.arange(left, right + 1)
        slope = (y1 - y0) / (x1 - x0)
        enter = y0 + (np.maximum(x0, cols - pad) - x0) * slope
        leave = y0 + (np.minimum(x1, cols + 1 + pad) - x0) * slope
        lo = np.floor(np.minimum(enter, leave) - pad).clip(0, self._height).astype(int)
        hi = (np.floor(np.maximum(enter, leave) + pad) + 1).clip(0, self._height).astype(int)
        return bool((self._counts[hi, cols] != self._counts[lo, cols]).any())

    def validate_path(self, path):
        """Reject exclusion contact with a conservative swept hull envelope.

        Expanding cell squares by the hull's circumscribed radius is at
        least as conservative as sweeping that disk, for any hull heading.
        The exterior and unmarked cells retain their existing semantics.
        """
        last = None
        for pose in path.poses:
            point = self._point(pose)
            if self._blocked(last if last is not None else point, point, self._hull_clearance):
                raise ValueError('Nav2 path intersects shore exclusion')
            last = point

    def _center(self, cell):
        return (cell[0] + 0.5) * self._step, (cell[1] + 0.5) * self._step

    def _anchor(self, point):
        # Distant endpoints outside the raster connect via its clear border.
        h, w = len(self._grid), len(self._grid[0])
        x = min(w - 1, max(0, math.floor(point[0] / self._step)))
        y = min(h - 1, max(0, math.floor(point[1] / self._step)))
        candidates = [(i, j) for j in range(max(0, y - 3), min(h, y + 4))
                      for i in range(max(0, x - 3), min(w, x + 4)) if not self._grid[j][i]]
        for cell in sorted(candidates, key=lambda c: math.dist(point, self._center(c))):
            if not self._blocked(point, self._center(cell)):
                return cell
        raise ValueError('no accessible shore guide cell near route endpoint')

    def _reuse(self, key):
        # A moving boat crosses coarse cells often. Retain its chosen side
        # of a long obstruction if a clear link to the next turns still exists.
        if (not self._turns or self._key[1] != key[1] or
                math.dist(self._key[0], key[0]) > 2):
            return False
        for i in range(min(8, len(self._turns) - 1), 0, -1):
            if not self._blocked(self._center(key[0]), self._center(self._turns[i]),
                                 self._clearance):
                self._turns = [key[0]] + self._turns[i:]
                return True
        return False

    def _guide(self, start, goal):
        key = self._anchor(start), self._anchor(goal)
        if self._key != key:
            if not self._reuse(key):
                self._pending = _search(self._grid, *key)
            self._key = key
        if self._pending is not None:
            self._turns = next(self._pending, [])
            if self._turns is None:
                raise ValueError('shore guide search in progress')
            self._pending = None
        if not self._turns:
            raise ValueError('no route around shore exclusion on coarse grid')

        # Pull the guide taut, but preserve at least 1.5 m around the mask.
        # Endpoints already inside this margin use the checked anchor links.
        corners = [self._center(cell) for cell in self._turns] + [goal]
        anchor, previous = start, corners[0]
        for end in corners[1:]:
            if self._blocked(anchor, end, self._clearance):
                yield previous
                anchor = previous
            previous = end
        yield goal

    def goals(self, start, route, radius):
        """Replace only the far leg's temporary goal. Keep actual waypoints intact."""
        boat = self._point(start)
        if self._blocked(boat, boat):
            raise ValueError('boat inside shore exclusion')
        points = [self._point(pose) for pose in route]
        for index, point in enumerate(points):
            if self._blocked(point, point):
                raise ValueError(f'waypoint {index} inside shore exclusion')
        limit = radius / self._res
        for index, point in enumerate(points):
            if radius <= 0 or math.dist(boat, point) <= limit:
                continue
            previous = points[index - 1] if index else boat
            if not self._blocked(previous, point, self._clearance):
                break
            # The guide is never submitted as extra mission waypoints. Let
            # Smac plan through the actual prefix to one tangent-aligned proxy.
            guided = list(route[:index])
            for x, y in self._guide(previous, point):
                proxy = copy.deepcopy(route[index])
                proxy.pose.position.x = self._x + x * self._res
                proxy.pose.position.y = self._y + y * self._res
                # An exact boundary vertex is kept as-is by horizon_goals.
                yaw = math.atan2(y - previous[1], x - previous[0])
                q = proxy.pose.orientation
                q.x = q.y = 0.0
                q.z, q.w = math.sin(yaw / 2), math.cos(yaw / 2)
                guided.append(proxy)
                previous = x, y
                if math.dist(boat, (x, y)) > limit:
                    break
            goals, partial = horizon_goals(start, guided, radius)
            del goals[index:-1]
            return goals, partial
        return horizon_goals(start, route, radius)
