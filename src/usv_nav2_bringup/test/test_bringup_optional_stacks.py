"""Verify optional mapping, shore_map, and dynamic_tracker wiring in usv_nav2_bringup."""

import importlib.util
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.utilities import perform_substitutions
from launch_ros.actions import Node as LaunchNode
from launch_ros.utilities import evaluate_parameters
import pytest
import yaml


BRINGUP_SHARE = Path(get_package_share_directory('usv_nav2_bringup'))
SAMPLE_SHORE = (
    Path(get_package_share_directory('usv_navigation')) / 'config' / 'shore_example.geojson'
)


def _load_launch(path):
    spec = importlib.util.spec_from_file_location(path.stem, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _eval_real_orin(overrides):
    module = _load_launch(BRINGUP_SHARE / 'launch' / 'real_orin.launch.py')
    ld = module.generate_launch_description()
    ctx = LaunchContext()
    opaque = None
    for entity in ld.entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.execute(ctx)
        elif isinstance(entity, OpaqueFunction):
            opaque = entity
    for k, v in overrides.items():
        ctx.launch_configurations[k] = v
    return opaque.execute(ctx), ctx


def _include_names(actions, ctx):
    names = set()
    for action in actions:
        if isinstance(action, IncludeLaunchDescription):
            action.launch_description_source.get_launch_description(ctx)
            names.add(Path(action.launch_description_source.location).name)
    return names


def test_real_orin_defaults_disable_optional_stacks():
    actions, ctx = _eval_real_orin({})
    node_execs = [a._Node__node_executable for a in actions if isinstance(a, LaunchNode)]
    inc_names = _include_names(actions, ctx)
    assert 'shore_map_node' not in node_execs
    assert 'dynamic_obstacle_tracker' not in node_execs
    assert 'fresh_forecast' not in node_execs
    assert 'obstacle_filter' not in node_execs
    assert 'mapping.launch.py' not in inc_names
    assert 'rviz2' not in node_execs
    assert 'navsat_only.launch.py' not in inc_names
    bridge = next(
        a for a in actions
        if isinstance(a, LaunchNode) and a._Node__node_executable == 'odom_tf_bridge_node'
    )
    params = evaluate_parameters(ctx, bridge._Node__parameters)[0]
    assert params['publish_gated_gps_fix'] is False


@pytest.mark.parametrize('mapping,rviz,expected', [
    ('true', 'false', {}),
    ('false', 'true', {'rviz_nav2': 'real_usv.rviz'}),
    ('true', 'true', {'rviz_nav2': 'real_usv.rviz', 'rviz_point_lio': 'point_lio.rviz'}),
])
def test_orin_viewers_follow_enabled_stacks(mapping, rviz, expected):
    actions, ctx = _eval_real_orin({'enable_mapping': mapping, 'enable_rviz': rviz})
    viewers = [a for a in actions
               if isinstance(a, LaunchNode) and a._Node__node_executable == 'rviz2']
    assert len(viewers) == len(expected)
    assert {v._Node__node_name for v in viewers} == set(expected)
    for viewer in viewers:
        flag, filename = [perform_substitutions(ctx, arg) for arg in viewer.cmd[1:3]]
        assert flag == '-d'
        assert Path(filename) == BRINGUP_SHARE / 'config' / expected[viewer._Node__node_name]
        manager = yaml.safe_load(Path(filename).read_text())['Visualization Manager']
        topics = {d['Topic']['Value'] for d in manager['Displays']
                  if d.get('Enabled') and 'Topic' in d}
        if viewer._Node__node_name == 'rviz_point_lio':
            assert manager['Global Options']['Fixed Frame'] == 'lio_init'
            assert {'/cloud_registered', '/path', '/aft_mapped_to_init'} <= topics
        else:
            assert manager['Global Options']['Fixed Frame'] == 'map'
            assert {'/global_costmap/costmap', '/local_costmap/costmap'} <= topics


def test_real_orin_shore_map_requires_path():
    with pytest.raises(ValueError, match='shore_map'):
        _eval_real_orin({'enable_shore_map': 'true', 'shore_map': ''})


def test_real_orin_enables_mapping_shore_and_dynamic_tracker():
    actions, ctx = _eval_real_orin({
        'enable_mapping': 'true',
        'enable_shore_map': 'true',
        'shore_map': str(SAMPLE_SHORE),
        'enable_dynamic_tracker': 'true',
    })
    node_execs = {a._Node__node_executable for a in actions if isinstance(a, LaunchNode)}
    inc_names = _include_names(actions, ctx)
    assert 'mapping.launch.py' in inc_names
    assert 'navsat_only.launch.py' in inc_names
    assert {'shore_map_node', 'obstacle_filter', 'dynamic_obstacle_tracker', 'fresh_forecast'} <= node_execs
    bridge = next(
        a for a in actions
        if isinstance(a, LaunchNode) and a._Node__node_executable == 'odom_tf_bridge_node'
    )
    params = evaluate_parameters(ctx, bridge._Node__parameters)[0]
    assert params['publish_gated_gps_fix'] is True


@pytest.mark.parametrize('waterline', ['true', 'false'])
def test_nav2_stack_composes_shore_and_zero_stvl_forecast_layers(waterline):
    module = _load_launch(BRINGUP_SHARE / 'launch' / 'nav2_stack.launch.py')
    ld = module.generate_launch_description()
    ctx = LaunchContext()
    opaque = None
    for entity in ld.entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.execute(ctx)
        elif isinstance(entity, OpaqueFunction):
            opaque = entity
    ctx.launch_configurations['enable_shore_map'] = 'true'
    ctx.launch_configurations['enable_dynamic_tracker'] = 'true'
    ctx.launch_configurations['waterline_filtered'] = waterline
    actions = opaque.execute(ctx)
    planner = next(
        a for a in actions
        if isinstance(a, LaunchNode) and a._Node__node_name == 'planner_server'
    )
    generated = Path(planner._Node__parameters[0].evaluate(ctx))
    source = generated.read_text(encoding='utf-8')
    # PyYAML reads aliases, but rcl fails before launching any Nav2 server.
    assert not any(isinstance(token, yaml.tokens.AliasToken) for token in yaml.scan(source))
    params = yaml.safe_load(source)
    expected_scan = '/perception/guard_scan' if waterline == 'true' else '/perception/scan'
    assert params['collision_monitor']['ros__parameters']['scan']['topic'] == expected_scan
    global_cm = params['global_costmap']['global_costmap']['ros__parameters']
    local_cm = params['local_costmap']['local_costmap']['ros__parameters']
    for costmap in (global_cm, local_cm):
        layer = costmap['obstacle_layer']
        for gate in (layer, layer['scan'], layer['cloud']):
            if waterline == 'true':
                assert gate['min_obstacle_height'] < -10.
                assert gate['max_obstacle_height'] > 10.
            else:
                assert gate.get('min_obstacle_height', 0.) > -10.
                assert gate.get('max_obstacle_height', 2.) < 10.
    assert global_cm['plugins'] == ['shore_layer', 'obstacle_layer', 'forecast_layer', 'inflation_layer']
    assert global_cm['use_maximum'] is False
    assert global_cm['shore_layer']['plugin'] == 'nav2_costmap_2d::StaticLayer'
    assert global_cm['forecast_layer']['plugin'] == 'nav2_costmap_2d::PluginContainerLayer'
    assert local_cm['plugins'] == ['obstacle_layer', 'forecast_layer', 'inflation_layer']
    assert local_cm['forecast_layer']['dynamic_map']['map_topic'] == '/usv/dynamic_obstacle_map_fresh'
