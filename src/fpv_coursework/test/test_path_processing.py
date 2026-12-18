import pytest

from conftest import make_grid
from fpv_coursework.core.geometry import Point2D
from fpv_coursework.core.grid_map import CostGrid
from fpv_coursework.core.path_processing import (
    cells_to_points,
    count_transitions,
    make_line_of_sight,
    segment_hits_occupied,
    path_is_clear,
    remove_collinear,
    smooth,
    smoothing_pass,
)


def test_count_transitions():
    cells = [(0, 0), (0, 1), (1, 2), (2, 3), (2, 4)]
    assert count_transitions(cells) == (2, 2)
    assert count_transitions([(0, 0)]) == (0, 0)


def test_cells_to_points_keeps_exact_ends():
    costs = CostGrid.from_map(make_grid(["...."]), 0.0)
    start, goal = Point2D(0.1, 0.2), Point2D(3.7, 0.6)
    points = cells_to_points([(0, 0), (0, 1), (0, 2), (0, 3)], costs, start, goal)
    assert points[0] == start and points[-1] == goal
    assert points[1] == Point2D(1.5, 0.5)
    assert cells_to_points([(0, 0)], costs, start, goal) == [start, goal]
    assert cells_to_points([], costs, start, goal) == []


def test_remove_collinear():
    points = [Point2D(0, 0), Point2D(1, 0), Point2D(2, 0), Point2D(2, 1), Point2D(2, 2)]
    assert remove_collinear(points) == [Point2D(0, 0), Point2D(2, 0), Point2D(2, 2)]
    assert remove_collinear(points[:2]) == points[:2]


def test_line_of_sight_detects_obstacle():
    grid = make_grid([
        ".....",
        "..#..",
        ".....",
    ])
    los = make_line_of_sight(CostGrid.from_map(grid, 0.0))
    assert not los(Point2D(0.5, 1.5), Point2D(4.5, 1.5))
    assert los(Point2D(0.5, 0.5), Point2D(4.5, 0.5))


def test_line_of_sight_is_strict_inside_inflated_zone():
    grid = make_grid([
        "......",
        ".#....",
        "......",
    ])
    costs = CostGrid.from_map(grid, 1.0)  # (1,2) and around blocked
    los = make_line_of_sight(costs)
    inside = Point2D(2.5, 1.5)
    assert not costs.is_point_traversable(inside)
    # a segment that starts in the margin is never a valid shortcut: leaving
    # the zone is a separate exit segment built by the route planner
    assert not los(inside, Point2D(5.5, 1.5))
    assert not los(Point2D(5.5, 1.5), inside)


def test_segment_hits_occupied_ignores_margin():
    grid = make_grid([
        "......",
        ".#....",
        "......",
    ])
    assert segment_hits_occupied(grid, Point2D(0.5, 1.5), Point2D(3.5, 1.5))
    assert not segment_hits_occupied(grid, Point2D(2.5, 1.5), Point2D(5.5, 1.5))


def make_staircase():
    return [Point2D(0.5, 0.5), Point2D(1.5, 0.5), Point2D(1.5, 1.5),
            Point2D(2.5, 1.5), Point2D(2.5, 2.5), Point2D(3.5, 2.5)]


def test_smoothing_modes_on_open_grid():
    grid = make_grid(["...." for _ in range(4)])
    los = make_line_of_sight(CostGrid.from_map(grid, 0.0))
    staircase = make_staircase()
    none = smooth(staircase, los, "none")
    assert none.points == staircase and none.iterations == 0
    single = smooth(staircase, los, "single")
    assert single.iterations == 1
    assert single.points == [staircase[0], staircase[-1]]
    full = smooth(staircase, los, "until_converged")
    assert full.points == [staircase[0], staircase[-1]]
    assert full.iterations == 2  # second pass confirms nothing changes
    with pytest.raises(ValueError):
        smooth(staircase, los, "magic")


def test_smoothing_respects_obstacles_and_converges():
    grid = make_grid([
        "......",
        "......",
        "..##..",
        "......",
        "......",
    ])
    los = make_line_of_sight(CostGrid.from_map(grid, 0.0))
    path = [Point2D(0.5, 2.5), Point2D(1.5, 3.5), Point2D(2.5, 3.5),
            Point2D(3.5, 3.5), Point2D(4.5, 3.5), Point2D(5.5, 2.5)]
    result = smooth(path, los, "until_converged")
    assert path_is_clear(result.points, los)
    assert len(result.points) < len(path)
    assert smoothing_pass(path[:2], los) == path[:2]
