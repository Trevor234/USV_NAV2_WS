"""Validate WGS84 shoreline and exclusion features and rasterize in camera_init."""

from dataclasses import dataclass
import json
import math
from pathlib import Path

import cv2
import numpy as np

from .geodesy import lat_lon_to_utm


_MAX_BYTES = 4 * 1024 * 1024
_MAX_CELLS = 4_000_000
_MAX_PAIRS = 4_000_000
_TYPES = ('LineString', 'Polygon', 'MultiLineString', 'MultiPolygon')


def _number(value, name):
    if type(value) in (int, float) and -math.inf < value < math.inf:
        try:
            return float(value)
        except OverflowError:
            pass
    raise ValueError(f'{name} must be a finite number')


def _array(items, minimum=1):
    if not isinstance(items, list) or len(items) < minimum:
        raise ValueError(f'expected an array with at least {minimum} entries')
    return items


def _object(obj, types):
    if not isinstance(obj, dict) or obj.get('type') not in types:
        raise ValueError(f'expected GeoJSON type in {types}')
    if 'crs' in obj:
        crs = obj['crs']
        if (not isinstance(crs, dict) or crs.get('type') != 'name' or
                not isinstance(crs.get('properties'), dict) or
                crs['properties'].get('name') not in (
                    'EPSG:4326', 'OGC:CRS84', 'urn:ogc:def:crs:EPSG::4326',
                    'urn:ogc:def:crs:OGC:1.3:CRS84')):
            raise ValueError('chart requires WGS84 longitude/latitude coordinates')
    return obj


def _project(points, polygon, zones):
    points = _array(points, 4 if polygon else 2)
    projected = []
    for point in points:
        if not isinstance(point, list) or len(point) not in (2, 3):
            raise ValueError('expected a [longitude, latitude] or [longitude, latitude, z] point')
        lon, lat, *_ = [_number(v, 'coordinate') for v in point]
        if not -80. <= lat <= 84.:
            raise ValueError('latitude outside UTM coverage')
        east, north, zone, northern = lat_lon_to_utm(lat, lon)
        zones.add((zone, northern))
        if len(zones) > 1:
            raise ValueError('chart crosses a UTM zone or hemisphere')
        if projected and projected[-1] == (east, north):
            raise ValueError('zero-length segment')
        projected.append((east, north))
    if polygon:
        if points[0] != points[-1]:
            raise ValueError('unclosed polygon ring')
        # Projection curvature can give a zero-width WGS84 ring a tiny area.
        if all(_side(points[0], points[1], p) == 0. for p in points[2:-1]):
            raise ValueError('collinear polygon ring')
    return np.asarray(projected, dtype=np.float64)


def _side(a, b, p):
    return (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])


def _validate_polygon(rings):
    # Bound worst-case work for densely nested or overlapping edge ranges.
    pairs = len(rings)**2
    if pairs > _MAX_PAIRS:
        raise ValueError('too many polygon holes for topology checks')
    # Keep UTM magnitudes out of OpenCV's float32 containment tests.
    contours = [np.float32(ring - rings[0][0]) for ring in rings]
    edges, vertices = [], set()
    for i, ring in enumerate(rings):
        if cv2.contourArea(contours[i]) <= 0.:
            raise ValueError('zero-area polygon ring')
        if i:
            p = tuple(map(float, contours[i][0]))
            for j, contour in enumerate(contours):
                if i != j and cv2.pointPolygonTest(contour, p, False) != (1 if j == 0 else -1):
                    raise ValueError('polygon hole outside shell or inside another hole')
        coords = list(map(tuple, ring.tolist()))
        for a, b in zip(coords, coords[1:]):
            if a in vertices:
                raise ValueError('polygon rings share or repeat a vertex')
            vertices.add(a)
            edges.append((min(a[0], b[0]), max(a[0], b[0]), a, b))

    # Sweep by easting. Shared endpoints can only be adjacent edges since
    # repeated vertices were rejected. Reject self-crossings and touching holes.
    active = []
    for left, right, a, b in sorted(edges):
        active = [item for item in active if item[0] >= left]
        pairs += len(active)
        if pairs > _MAX_PAIRS:
            raise ValueError('too many overlapping edges for polygon topology checks')
        for _, c, d in active:
            if (a in (c, d) or b in (c, d) or min(a[1], b[1]) > max(c[1], d[1]) or
                    min(c[1], d[1]) > max(a[1], b[1])):
                continue
            if (_side(a, b, c) * _side(a, b, d) <= 0. and
                    _side(c, d, a) * _side(c, d, b) <= 0.):
                raise ValueError('intersecting polygon edges')
        active.append((right, a, b))


def _parse_feature(feature, zones):
    feature = _object(feature, ('Feature',))
    props = feature.get('properties')
    if props is not None and not isinstance(props, dict):
        raise ValueError('properties must be an object or null')
    buffer_m = _number((props or {}).get('buffer_m', 0.), 'buffer_m')
    if buffer_m < 0.:
        raise ValueError('buffer_m cannot be negative')
    geometry = _object(feature.get('geometry'), _TYPES)
    kind, coords = geometry['type'], _array(geometry.get('coordinates'))
    polygon = kind.endswith('Polygon')
    for part in coords if kind.startswith('Multi') else [coords]:
        rings = tuple(_project(p, polygon, zones) for p in (_array(part) if polygon else [part]))
        if polygon:
            _validate_polygon(rings)
        yield polygon, rings, buffer_m


@dataclass(frozen=True)
class Chart:
    """A complete, validated chart in a single UTM zone and hemisphere."""

    zone: int
    northern: bool
    feature_count: int
    _parts: tuple

    def rasterize(self, tx, ty, yaw, resolution=0.5):
        """Return lower-left grid origin and a binary [y, x] mask for R(yaw) * UTM + t."""
        tx, ty = _number(tx, 'tx'), _number(ty, 'ty')
        yaw, res = _number(yaw, 'yaw'), _number(resolution, 'resolution')
        if res <= 0.:
            raise ValueError('resolution must be positive')
        c, s = math.cos(yaw), math.sin(yaw)
        rotation = np.array([[c, -s], [s, c]])
        projected = []
        lower, upper = np.full(2, np.inf), np.full(2, -np.inf)
        for polygon, rings, buffer_m in self._parts:
            with np.errstate(over='ignore'):
                pixels = [np.floor((r @ rotation.T + (tx, ty)) / res) for r in rings]
            # Reject unrepresentable coordinates before any integer conversion.
            if any(not np.all(np.abs(p) < 2**52) for p in pixels):
                raise ValueError('invalid transform or grid scale')
            if buffer_m / res > math.sqrt(_MAX_CELLS) or 12. / res > math.sqrt(_MAX_CELLS):
                raise ValueError('chart exceeds the 4000000 cell limit')
            radius = math.ceil(buffer_m / res)
            points = np.concatenate(pixels)
            lo, hi = points.min(axis=0) - radius, points.max(axis=0) + radius
            lower, upper = np.minimum(lower, lo), np.maximum(upper, hi)
            projected.append((polygon, pixels, radius, lo, hi))

        padding = math.ceil(12. / res)
        lower -= padding
        width, height = map(int, upper + padding + 1 - lower)
        if width * height > _MAX_CELLS:
            raise ValueError(f'chart grid {width} x {height} exceeds the 4000000 cell limit')
        x0, y0 = float(lower[0]) * res, float(lower[1]) * res
        if not all(map(math.isfinite, (x0, y0, width * res, height * res))):
            raise ValueError('unrepresentable metric grid bounds')
        mask = np.zeros((height, width), dtype=np.uint8)
        for polygon, pixels, radius, lo, hi in projected:
            x, y = map(int, lo - lower)
            w, h = map(int, hi + 1 - lo)
            # Independent layers prevent a polygon hole or buffer from changing
            # any other feature. Keep even diagonal shorelines 4-connected.
            layer = np.zeros((h, w), dtype=np.uint8)
            contours = [np.int32(p - lo) for p in pixels]
            if polygon:
                cv2.fillPoly(layer, contours, 1, lineType=cv2.LINE_4)
            else:
                cv2.polylines(layer, contours, False, 1, lineType=cv2.LINE_4)
            if radius:
                distance = cv2.distanceTransform(1 - layer, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
                layer[distance <= radius] = 1
            mask[y:y + h, x:x + w] |= layer
        return x0, y0, mask


def load_chart(path):
    """Load all GeoJSON features or raise ValueError before publishing a partial chart."""
    try:
        with Path(path).open('rb') as stream:
            data = stream.read(_MAX_BYTES + 1)
        if len(data) > _MAX_BYTES:
            raise ValueError('chart file exceeds 4 MiB')
        root = _object(json.loads(data), ('FeatureCollection',))
        features = _array(root.get('features'))
    except (OSError, TypeError, RecursionError, ValueError) as exc:
        raise ValueError(f'cannot load chart {path}: {exc}') from exc
    zones, parts = set(), []
    for index, feature in enumerate(features):
        try:
            parts.extend(_parse_feature(feature, zones))
        except ValueError as exc:
            raise ValueError(f'feature {index}: {exc}') from exc
    zone, northern = zones.pop()
    return Chart(zone, northern, len(features), tuple(parts))
