"""Small control/geometry helpers: angle wrapping, distance, a P-controller.

Pure Python with no ROS imports, so it is easy to unit test.
"""

import math


def normalize_angle(angle):
    """Wrap an angle in radians into the range (-pi, pi].

    Example: 3*pi/2 (270 degrees left) becomes -pi/2 (90 degrees right),
    so the turtle always turns the short way round.
    """
    angle = math.fmod(angle, 2 * math.pi)
    if angle > math.pi:
        angle -= 2 * math.pi
    elif angle <= -math.pi:
        angle += 2 * math.pi
    return angle


def distance(x1, y1, x2, y2):
    """Euclidean distance between (x1, y1) and (x2, y2)."""
    return math.hypot(x2 - x1, y2 - y1)


def clamp(value, low, high):
    """Limit `value` to the range [low, high]."""
    return max(low, min(high, value))


def p_control(x, y, theta, target_x, target_y,
              linear_gain, angular_gain, max_speed, min_speed=0.0):
    """Proportional controller that drives a unicycle robot to a point.

    A P-controller makes each command proportional to its error:
      * angular velocity = angular_gain * heading error
      * linear velocity  = linear_gain * distance
    The speed is kept between min_speed and max_speed. A pure P-controller
    crawls as the error shrinks, so a small min_speed stops it slowing to
    almost nothing near every waypoint. Speed is then multiplied by
    cos(heading error), so the turtle slows down while turning and won't
    drive forward when the target is behind it. That keeps the corners sharp.

    Returns:
        (linear, angular): linear in [0, max_speed], angular in rad/s,
        limited to +/- 2 * max_speed.
    """
    dist = distance(x, y, target_x, target_y)
    desired_heading = math.atan2(target_y - y, target_x - x)
    heading_error = normalize_angle(desired_heading - theta)

    speed = clamp(linear_gain * dist, min(min_speed, max_speed), max_speed)
    linear = speed * max(0.0, math.cos(heading_error))

    max_turn = 2.0 * max_speed
    angular = clamp(angular_gain * heading_error, -max_turn, max_turn)
    return linear, angular


def nearest(x, y, items):
    """Return the item closest to (x, y), or None if `items` is empty.

    Each item must have `.x` and `.y` attributes (e.g. a TrashSpot message).
    """
    if not items:
        return None
    return min(items, key=lambda item: distance(x, y, item.x, item.y))
