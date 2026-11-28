"""Waypoint generation for patrol shapes.

Pure Python with no ROS imports, so it can be unit tested with plain pytest
and reused anywhere. A "waypoint" is just an (x, y) tuple; the patrol
controller drives to each one in order and loops back to the start.
"""

import math

# Centre of the turtlesim window (it is 11.088889 units wide and tall).
WINDOW_CENTER = (5.544445, 5.544445)

SHAPES = ('square', 'triangle', 'circle', 'star')

# Largest size that keeps every shape inside the window with a little margin.
MAX_SIZE = 5.0


def is_valid_shape(shape):
    """Return True if `shape` is one we know how to draw."""
    return shape in SHAPES


def _regular_polygon(n, radius, center, start_angle=math.pi / 2):
    """Return n points evenly spaced on a circle (first one at start_angle)."""
    cx, cy = center
    return [
        (cx + radius * math.cos(start_angle + 2 * math.pi * i / n),
         cy + radius * math.sin(start_angle + 2 * math.pi * i / n))
        for i in range(n)
    ]


def generate_waypoints(shape, size, center=WINDOW_CENTER, circle_points=24):
    """Return the list of (x, y) waypoints for `shape`.

    Args:
        shape: one of SHAPES.
        size: half the side length for a square, otherwise the radius of the
            circle the shape's corners sit on. Must be > 0.
        center: (x, y) the shape is centred on.
        circle_points: how many straight segments approximate the circle.

    Raises:
        ValueError: for an unknown shape or a non-positive size.
    """
    if not is_valid_shape(shape):
        raise ValueError(f'Unknown shape "{shape}". Valid shapes: {", ".join(SHAPES)}')
    if size <= 0:
        raise ValueError(f'size must be > 0, got {size}')

    cx, cy = center
    if shape == 'square':
        # Counter-clockwise, starting at the bottom-left corner.
        return [
            (cx - size, cy - size),
            (cx + size, cy - size),
            (cx + size, cy + size),
            (cx - size, cy + size),
        ]
    if shape == 'triangle':
        return _regular_polygon(3, size, center)
    if shape == 'circle':
        return _regular_polygon(circle_points, size, center, start_angle=0.0)

    # Star: 10 points alternating between outer tips and inner corners.
    # 0.382 is the inner/outer radius ratio of a classic regular 5-point star.
    inner = size * 0.382
    points = []
    for i in range(10):
        radius = size if i % 2 == 0 else inner
        angle = math.pi / 2 + i * math.pi / 5  # 36 degrees between points
        points.append((cx + radius * math.cos(angle), cy + radius * math.sin(angle)))
    return points
