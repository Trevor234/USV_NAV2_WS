"""Pure GeoJSON and grid tests using synthetic points near a UTM central meridian."""

import json
import math

import cv2
import numpy as np
import pytest

from usv_navigation.geodesy import lat_lon_to_utm, utm_to_lat_lon
from usv_navigation.shore_geometry import load_chart


E, N, ZONE, NORTH = lat_lon_to_utm(30., 117.)


def coords(*xy):
    return [list(reversed(utm_to_lat_lon(E + x, N + y, ZONE, NORTH))) for x, y in xy]


def box(a, b):
    return coords((a, a), (b, a), (b, b), (a, b), (a, a))


def feature(kind, points, buffer_m=0.):
    return {'type': 'Feature', 'properties': {'buffer_m': buffer_m},
            'geometry': {'type': kind, 'coordinates': points}}


def chart(tmp_path, *features, **kwargs):
    file = tmp_path / 'shore.geojson'
    file.write_text(json.dumps(dict(type='FeatureCollection', features=features, **kwargs)))
    return load_chart(file)


def render(chart):
    # Align synthetic coordinates with cell centres, away from rounding ties.
    x0, y0, mask = chart.rasterize(-E + 0.25, -N + 0.25, 0.)
    return lambda x, y: mask[round((y - y0) * 2), round((x - x0) * 2)]


def test_rotated_utm_line_is_continuous_and_padded(tmp_path):
    shore = feature('LineString', coords((1., 2.), (10., 9.)))
    del shore['properties']
    obj = chart(tmp_path, shore)
    assert (obj.zone, obj.northern, obj.feature_count) == (ZONE, NORTH, 1)
    x0, y0, mask = obj.rasterize(N + 0.125, -E + 0.125, math.pi / 2, resolution=0.25)
    assert mask.dtype == np.uint8 and mask.ndim == 2 and mask.flags.c_contiguous
    assert set(np.unique(mask)) == {0, 1}
    assert x0 % 0.25 == y0 % 0.25 == 0.
    for x, y in [(-2., 1.), (-9., 10.)]:
        assert mask[round((y - y0) * 4), round((x - x0) * 4)] == 1
    rows, cols = np.nonzero(mask)
    assert min(rows.min(), cols.min(), mask.shape[0] - 1 - rows.max(),
               mask.shape[1] - 1 - cols.max()) * 0.25 >= 12.
    assert cv2.connectedComponents(mask, connectivity=4)[0] == 2


def test_hole_does_not_erase_a_different_feature(tmp_path):
    polygon = feature('Polygon', [box(-8., 8.), box(-5., 5.)])
    lines = feature('MultiLineString', [
        coords((-3., 0.), (3., 0.)), coords((10., 0.), (10., 2.))])
    obj = chart(tmp_path, lines, polygon)
    assert obj.feature_count == 2
    occupied = render(obj)
    assert occupied(0, 0) and occupied(7, 0) and occupied(10, 1)
    assert not occupied(2, 2)
    reverse = chart(tmp_path, polygon, lines)
    assert np.array_equal(obj.rasterize(-E, -N, 0.)[2], reverse.rasterize(-E, -N, 0.)[2])


def test_multipolygon_and_extra_metric_buffer_are_isolated(tmp_path):
    islands = feature('MultiPolygon', [[box(-10., -8.)], [box(5., 10.), box(6., 9.)]], 1.)
    line = feature('LineString', coords((-3., 0.), (2., 0.)))
    occupied = render(chart(tmp_path, islands, line))
    assert occupied(-9., -9.) and occupied(5., 5.) and occupied(4., 5.)
    assert not occupied(-11., -11.)  # Outside the Euclidean corner radius.
    assert occupied(7., 7.) and not occupied(7.5, 7.5)
    assert occupied(0., 0.) and not occupied(0., 0.5)


def test_positive_subcell_buffer_rounds_outward(tmp_path):
    line = feature('LineString', coords((-2., 0.), (2., 0.)), 0.1)
    occupied = render(chart(tmp_path, line))
    assert occupied(0., 0.5) and not occupied(0., 1.)


def test_southern_chart_accepts_wgs84_and_elevation(tmp_path):
    line = feature('LineString', [[117., -30., 12.], [117., -30.0001, 13.]])
    obj = chart(tmp_path, line, crs={'type': 'name', 'properties': {'name': 'EPSG:4326'}})
    assert not obj.northern and obj.zone == ZONE


@pytest.mark.parametrize('kind, geometry', [
    ('Point', [117., 30.]), ('LineString', []), ('LineString', [[117., 30.]]),
    ('LineString', [[117., 30.], [117., 30.]]),
    ('LineString', [[117., 30.], [118.]]),
    ('LineString', [[117., 30.], [30., 117.]]),
    ('LineString', [[117., 30.], [181., 30.]]),
    ('LineString', [[117., 30.], [117., 85.]]),
    ('LineString', [[117., 30.], [math.nan, 30.]]),
    ('LineString', [[117., 30.], [117., 30.1, math.inf]]),
    ('LineString', [[117., 30.], [117., True]]),
    ('LineString', [[117., 30.], ['117.', 31.]]),
    ('MultiLineString', [coords((1, 2), (3, 4)), []]),
    ('Polygon', []), ('Polygon', [box(0, 4)[:-1]]),
    ('Polygon', [[[117., 30.], [117.001, 30.], [117.002, 30.], [117., 30.]]]),
    ('Polygon', [coords((0, 0), (4, 4), (0, 4), (6, 0), (0, 0))]),
    ('Polygon', [box(0, 10), box(8, 15)]),
    ('Polygon', [box(0, 10), box(12, 15)]),
    ('Polygon', [box(0, 10), box(2, 8), box(3, 5)]),
    ('MultiPolygon', [[box(0, 4)], []]),
])
def test_invalid_feature_rejects_whole_chart(tmp_path, kind, geometry):
    good = feature('LineString', coords((0., 0.), (1., 1.)))
    with pytest.raises(ValueError, match='feature 1'):
        chart(tmp_path, good, feature(kind, geometry))


@pytest.mark.parametrize('lon, lat', [(121., 30.), (117., -30.)])
def test_zone_or_hemisphere_mismatch_across_features(tmp_path, lon, lat):
    with pytest.raises(ValueError, match='zone or hemisphere'):
        chart(tmp_path, feature('Polygon', [box(0., 1.)]),
              feature('LineString', [[lon, lat], [lon, lat + .01]]))


@pytest.mark.parametrize('buffer_m', [-1., '2', None, True, math.inf])
def test_invalid_buffer(tmp_path, buffer_m):
    with pytest.raises(ValueError, match='buffer_m'):
        chart(tmp_path, feature('Polygon', [box(1., 3.)], buffer_m))


@pytest.mark.parametrize('text', ['{', '[]', '{}', '{"type":"FeatureCollection","features":[]}',
                                  '{"type":"FeatureCollection","features":[null]}'])
def test_invalid_document(tmp_path, text):
    file = tmp_path / 'invalid.geojson'
    file.write_text(text)
    with pytest.raises(ValueError):
        load_chart(file)


def test_projected_crs_missing_or_large_file(tmp_path):
    with pytest.raises(ValueError, match='WGS84'):
        chart(tmp_path, feature('Polygon', [box(0., 4.)]),
              crs={'type': 'name', 'properties': {'name': 'EPSG:3857'}})
    file = tmp_path / 'oversize.geojson'
    with pytest.raises(ValueError):
        load_chart(file)
    with file.open('wb') as stream:
        stream.truncate(4 * 1024 * 1024 + 1)
    with pytest.raises(ValueError, match='4 MiB'):
        load_chart(file)


@pytest.mark.parametrize('transform', [(0., 0., math.inf), (math.nan, 0., 0.),
                                       (0., 0., 0., 0.), (0., 0., 0., -1.),
                                       (0., 0., 0., 1e-5), (0., 0., 0., 1e308)])
def test_invalid_transform_or_resolution(tmp_path, transform):
    obj = chart(tmp_path, feature('Polygon', [box(0., 1.)]))
    with pytest.raises(ValueError):
        obj.rasterize(*transform)


def test_huge_grid_fails_before_allocating_mask(tmp_path):
    obj = chart(tmp_path, feature('LineString', coords((-500., -500.), (500., 500.))))
    with pytest.raises(ValueError, match='4000000'):
        obj.rasterize(-E, -N, 0.)
