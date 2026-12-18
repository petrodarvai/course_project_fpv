import math

import pytest

from fpv_coursework.core.geometry import (
    Point2D,
    absolute_route,
    absolute_target,
    closest_point_on_segment,
    count_turns,
    heading_change,
    normalize_angle,
    path_length,
    waypoint_error,
    yaw_from_quaternion,
)


def test_absolute_target_subtracts_offsets():
    # Formulas (3)-(4): x = x0 - dx, y = y0 - dy (the minus sign matters).
    target = absolute_target(Point2D(1.0, 2.0), Point2D(4.6, -0.4))
    assert target.x == pytest.approx(-3.6)
    assert target.y == pytest.approx(2.4)


def test_route_r07_from_origin():
    offsets = [Point2D(4.6, -0.4), Point2D(7.0, -1.1), Point2D(8.2, 0.2),
               Point2D(6.4, 1.4), Point2D(4.6, 0.5)]
    targets = absolute_route(Point2D(0.0, 0.0), offsets)
    expected = [(-4.6, 0.4), (-7.0, 1.1), (-8.2, -0.2), (-6.4, -1.4), (-4.6, -0.5)]
    for point, (x, y) in zip(targets, expected):
        assert point.x == pytest.approx(x)
        assert point.y == pytest.approx(y)


def test_waypoint_error_formula_8():
    assert waypoint_error(Point2D(3.0, 4.0), Point2D(0.0, 0.0)) == pytest.approx(5.0)
    assert waypoint_error(Point2D(1.0, 1.0), Point2D(1.0, 1.0)) == 0.0


def test_point_arithmetic():
    a, b = Point2D(1.0, 2.0), Point2D(3.0, 5.0)
    assert (b - a) == Point2D(2.0, 3.0)
    assert (a + b) == Point2D(4.0, 7.0)
    assert a.scaled(2.0) == Point2D(2.0, 4.0)
    assert Point2D(3.0, 4.0).norm() == pytest.approx(5.0)
    assert a.as_tuple() == (1.0, 2.0)


def test_path_length_and_turns():
    points = [Point2D(0, 0), Point2D(1, 0), Point2D(2, 0), Point2D(2, 1)]
    assert path_length(points) == pytest.approx(3.0)
    assert count_turns(points) == 1
    assert count_turns(points[:2]) == 0


def test_heading_change():
    assert heading_change(Point2D(0, 0), Point2D(1, 0), Point2D(1, 1)) == pytest.approx(math.pi / 2)
    assert heading_change(Point2D(0, 0), Point2D(0, 0), Point2D(1, 1)) == 0.0


def test_closest_point_on_segment_clamps():
    point, t = closest_point_on_segment(Point2D(5, 1), Point2D(0, 0), Point2D(2, 0))
    assert t == 1.0 and point == Point2D(2.0, 0.0)
    point, t = closest_point_on_segment(Point2D(1, 1), Point2D(0, 0), Point2D(2, 0))
    assert t == pytest.approx(0.5) and point.x == pytest.approx(1.0)
    point, t = closest_point_on_segment(Point2D(1, 1), Point2D(0, 0), Point2D(0, 0))
    assert t == 0.0


def test_angles():
    assert normalize_angle(3 * math.pi) == pytest.approx(-math.pi)
    assert yaw_from_quaternion(0, 0, math.sin(0.25), math.cos(0.25)) == pytest.approx(0.5)
