"""Verify optional mapping, shore_map, and dynamic_tracker wiring in usv_nav2_bringup."""

import importlib.util
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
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
    assert 'navsat_only.launch.py' not in inc_names
    bridge = next(
        a for a in actions
        if isinstance(a, LaunchNode) and a._Node__node_executable == 'odom_tf_bridge_node'
    )
    params = evaluate_parameters(ctx, bridge._Node__parameters)[0]
    assert params['publish_gated_gps_fix'] is False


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


def test_nav2_stack_composes_shore_and_zero_stvl_forecast_layers():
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
    actions = opaque.execute(ctx)
    planner = next(
        a for a in actions
        if isinstance(a, LaunchNode) and a._Node__node_name == 'planner_server'
    )
    generated = Path(planner._Node__parameters[0].evaluate(ctx))
    params = yaml.safe_load(generated.read_text(encoding='utf-8'))
    global_cm = params['global_costmap']['global_costmap']['ros__parameters']
    local_cm = params['local_costmap']['local_costmap']['ros__parameters']
    assert global_cm['plugins'] == ['shore_layer', 'obstacle_layer', 'forecast_layer', 'inflation_layer']
    assert global_cm['use_maximum'] is False
    assert global_cm['shore_layer']['plugin'] == 'nav2_costmap_2d::StaticLayer'
    assert global_cm['forecast_layer']['plugin'] == 'nav2_costmap_2d::PluginContainerLayer'
    assert local_cm['plugins'] == ['obstacle_layer', 'forecast_layer', 'inflation_layer']
    assert local_cm['forecast_layer']['dynamic_map']['map_topic'] == '/usv/dynamic_obstacle_map_fresh'
