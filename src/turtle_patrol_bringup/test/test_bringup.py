"""Sanity checks for the bringup files: they catch typos before you launch."""

import importlib.util
from pathlib import Path

import yaml
from launch import LaunchDescription

from turtle_patrol.shapes import MAX_SIZE, SHAPES

PKG_DIR = Path(__file__).resolve().parents[1]
PARAMS_FILE = PKG_DIR / 'config' / 'patrol_params.yaml'
LAUNCH_FILE = PKG_DIR / 'launch' / 'patrol.launch.py'


def _params(node_name):
    with open(PARAMS_FILE) as f:
        return yaml.safe_load(f)[node_name]['ros__parameters']


def test_yaml_has_both_nodes():
    with open(PARAMS_FILE) as f:
        data = yaml.safe_load(f)
    assert set(data) == {'trash_spawner', 'patrol_controller'}


def test_patrol_controller_params_are_valid():
    p = _params('patrol_controller')
    assert p['shape'] in SHAPES
    assert 0 < p['size'] <= MAX_SIZE
    for name in ('size', 'linear_gain', 'angular_gain', 'max_speed',
                 'catch_distance', 'waypoint_tolerance', 'control_rate'):
        # Must be floats: ROS 2 would reject an int for a double parameter.
        assert isinstance(p[name], float), f'{name} should be written as a float'
        assert p[name] > 0
    assert isinstance(p['chase_enabled'], bool)


def test_trash_spawner_params_are_valid():
    p = _params('trash_spawner')
    assert isinstance(p['max_trash'], int) and p['max_trash'] > 0
    assert isinstance(p['spawn_period'], float) and p['spawn_period'] > 0


def test_launch_file_loads():
    spec = importlib.util.spec_from_file_location('patrol_launch', LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    description = module.generate_launch_description()
    assert isinstance(description, LaunchDescription)
    arg_names = {a.name for a in description.get_launch_arguments()}
    assert arg_names == {'shape', 'chase_enabled'}
