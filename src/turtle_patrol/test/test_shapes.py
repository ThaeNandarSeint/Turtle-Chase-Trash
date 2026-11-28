"""Unit tests for turtle_patrol.shapes (run with `colcon test` or `pytest`)."""

import math

import pytest

from turtle_patrol.shapes import (
    MAX_SIZE, SHAPES, WINDOW_CENTER, generate_waypoints, is_valid_shape)

WORLD_SIZE = 11.088889


def _centroid(points):
    return (sum(p[0] for p in points) / len(points),
            sum(p[1] for p in points) / len(points))


@pytest.mark.parametrize('shape, expected_count', [
    ('square', 4), ('triangle', 3), ('circle', 24), ('star', 10)])
def test_waypoint_counts(shape, expected_count):
    assert len(generate_waypoints(shape, 2.0)) == expected_count


@pytest.mark.parametrize('shape', SHAPES)
def test_shapes_are_centered(shape):
    cx, cy = _centroid(generate_waypoints(shape, 3.0))
    assert cx == pytest.approx(WINDOW_CENTER[0], abs=1e-6)
    assert cy == pytest.approx(WINDOW_CENTER[1], abs=1e-6)


@pytest.mark.parametrize('shape', SHAPES)
def test_max_size_fits_in_window(shape):
    for x, y in generate_waypoints(shape, MAX_SIZE):
        assert 0.0 < x < WORLD_SIZE
        assert 0.0 < y < WORLD_SIZE


def test_square_corners():
    pts = generate_waypoints('square', 1.0, center=(0.0, 0.0))
    assert pts == [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]


@pytest.mark.parametrize('shape', ['triangle', 'circle'])
def test_polygon_points_on_radius(shape):
    for x, y in generate_waypoints(shape, 2.5, center=(0.0, 0.0)):
        assert math.hypot(x, y) == pytest.approx(2.5)


def test_star_alternates_outer_and_inner():
    pts = generate_waypoints('star', 4.0, center=(0.0, 0.0))
    radii = [math.hypot(x, y) for x, y in pts]
    assert radii[0::2] == pytest.approx([4.0] * 5)
    assert radii[1::2] == pytest.approx([4.0 * 0.382] * 5)
    # First point is the top tip.
    assert pts[0] == pytest.approx((0.0, 4.0))


def test_custom_center():
    pts = generate_waypoints('square', 1.0, center=(2.0, 3.0))
    assert _centroid(pts) == pytest.approx((2.0, 3.0))


def test_is_valid_shape():
    assert is_valid_shape('star')
    assert not is_valid_shape('hexagon')
    assert not is_valid_shape('')


def test_unknown_shape_raises():
    with pytest.raises(ValueError, match='Unknown shape'):
        generate_waypoints('hexagon', 1.0)


@pytest.mark.parametrize('size', [0.0, -1.0])
def test_non_positive_size_raises(size):
    with pytest.raises(ValueError, match='size'):
        generate_waypoints('square', size)
