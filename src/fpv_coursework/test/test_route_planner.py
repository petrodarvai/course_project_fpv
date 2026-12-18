import math

import pytest

from conftest import make_grid
from fpv_coursework.core.geometry import Point2D, path_length
from fpv_coursework.core.grid_map import GridMap
from fpv_coursework.core.planning import create_planner
from fpv_coursework.core.route_planner import RoutePlanner, path_clearance


def room(resolution=0.1):
    """10 x 6 m room with a wall stub in the middle, 0.1 m cells."""
    width, height = int(10 / resolution), int(6 / resolution)
    data = [0] * (width * height)
    for row in range(height):
        for col in range(width):
            border = row in (0, height - 1) or col in (0, width - 1)
            stub = abs(col * resolution - 5.0) < 0.1 and row * resolution < 4.0
            if border or stub:
                data[row * width + col] = 100
    return GridMap(width, height, resolution, 0.0, 0.0, data)


def planner(margin=0.5, mode="until_converged", code="D"):
    return RoutePlanner(create_planner(code), margin, mode)


def test_plan_goes_around_wall_with_margin():
    grid = room()
    plan = planner().plan(grid, Point2D(2.0, 1.5), Point2D(8.0, 1.5))
    assert plan.success, plan.reason
    assert plan.points[0] == Point2D(2.0, 1.5)
    assert plan.points[-1] == Point2D(8.0, 1.5)
    # must pass above the stub (y > 4.0) keeping the margin
    assert max(p.y for p in plan.points) > 4.0
    assert plan.min_clearance >= 0.5 - 1e-6
    assert plan.length == pytest.approx(path_length(plan.points))
    assert plan.raw_length >= plan.length - 1e-9
    assert plan.expanded_cells > 0
    assert plan.orthogonal_steps + plan.diagonal_steps == len(plan.raw_points) - 1
    assert plan.turns >= 1
    assert plan.planning_time_ms >= plan.search_time_ms
    summary = plan.summary()
    assert summary["success"] and summary["points"][0] == [2.0, 1.5]


def test_bigger_margin_gives_longer_or_equal_path():
    grid = room()
    small = planner(0.4).plan(grid, Point2D(2.0, 1.5), Point2D(8.0, 1.5))
    large = planner(0.8).plan(grid, Point2D(2.0, 1.5), Point2D(8.0, 1.5))
    assert small.success and large.success
    assert large.length >= small.length - 1e-6
    assert large.min_clearance >= 0.8 - 1e-6


def test_margin_can_close_a_passage():
    grid = room()
    # gap between stub end (y=4.0) and top wall (y=5.9) is about 1.9 m wide
    blocked = planner(1.0).plan(grid, Point2D(2.0, 1.5), Point2D(8.0, 1.5))
    assert not blocked.success and blocked.reason == "no_path"


def test_smoothing_modes_change_turns():
    grid = room()
    plans = {m: planner(0.5, m).plan(grid, Point2D(2.0, 1.5), Point2D(8.0, 1.5))
             for m in ("none", "single", "until_converged")}
    assert all(p.success for p in plans.values())
    assert plans["until_converged"].length <= plans["none"].length + 1e-9
    assert len(plans["until_converged"].points) <= len(plans["single"].points)
    assert len(plans["single"].points) <= len(plans["none"].points)


def test_goal_and_start_failures():
    grid = room()
    rp = planner()
    assert rp.plan(grid, Point2D(2, 1.5), Point2D(5.0, 1.0)).reason == "goal_blocked"
    assert rp.plan(grid, Point2D(-5, 1.5), Point2D(8, 1.5)).reason == "start_outside_map"
    assert rp.plan(grid, Point2D(2, 1.5), Point2D(80, 1.5)).reason == "goal_outside_map"


def test_start_inside_inflated_zone_escapes():
    grid = room()
    rp = planner(0.5)
    start = Point2D(4.7, 2.0)  # 0.3 m from the stub, inside the margin
    plan = rp.plan(grid, start, Point2D(2.0, 1.5))
    assert plan.success and plan.start_escaped
    assert plan.points[0] == start


def test_start_fully_enclosed_fails():
    grid = make_grid(["#####", "#...#", "#####"], resolution=1.0)
    rp = RoutePlanner(create_planner("D"), 1.0, escape_radius=0.5)
    assert rp.plan(grid, Point2D(2.5, 1.5), Point2D(1.5, 1.5)).reason in ("goal_blocked", "start_blocked")
    rp2 = RoutePlanner(create_planner("D"), 0.0, escape_radius=0.5)
    closed = make_grid(["#####", "#.#.#", "#####"], resolution=1.0)
    assert rp2.plan(closed, Point2D(1.5, 1.5), Point2D(3.5, 1.5)).reason == "no_path"


def test_is_blocked_detects_new_obstacle():
    grid = room()
    rp = planner(0.5)
    plan = rp.plan(grid, Point2D(1.0, 1.0), Point2D(4.0, 1.0))
    assert plan.success
    clear_costs = rp.cost_grid(grid)
    assert not rp.is_blocked(clear_costs, plan.points[0], plan.points[1:])
    blocked_grid = grid.with_points_occupied([Point2D(2.5, 1.0)])
    assert rp.is_blocked(rp.cost_grid(blocked_grid), plan.points[0], plan.points[1:])
    assert not rp.is_blocked(clear_costs, plan.points[0], [])


def test_path_clearance():
    grid = make_grid([".....", "....#"], resolution=1.0)
    clearance = path_clearance(grid, [Point2D(0.5, 0.5), Point2D(2.5, 0.5)])
    assert clearance == pytest.approx(math.hypot(2, 1) - 0.5)
    assert path_clearance(make_grid([".."]), [Point2D(0, 0)]) == math.inf


def box_room(resolution=0.05):
    """8 x 4 m room with a 0.4 x 0.4 m box at (4.0, 2.0) - the T4 situation."""
    width, height = int(8 / resolution), int(4 / resolution)
    data = [0] * (width * height)
    for row in range(height):
        for col in range(width):
            x, y = (col + 0.5) * resolution, (row + 0.5) * resolution
            border = row in (0, height - 1) or col in (0, width - 1)
            box = abs(x - 4.0) < 0.2 and abs(y - 2.0) < 0.2
            if border or box:
                data[row * width + col] = 100
    return GridMap(width, height, resolution, 0.0, 0.0, data)


def test_escaped_path_keeps_margin_after_exit_segment():
    """Regression: the drone is inside the margin next to the box (the zone
    grew while LiDAR mapped the box). The smoothed part of the path must not
    cut through the margin; only the short exit segment may be inside it."""
    grid = box_room()
    margin = 0.7
    rp = RoutePlanner(create_planner("D"), margin, "until_converged", escape_radius=1.0)
    start = Point2D(4.5, 2.6)   # 0.5 m from the box corner, inside the margin
    goal = Point2D(1.0, 1.9)    # beyond the box
    plan = rp.plan(grid, start, goal)
    assert plan.success and plan.start_escaped
    assert plan.points[0] == start
    exit_point = plan.points[1]
    assert math.dist(start.as_tuple(), exit_point.as_tuple()) <= 1.0
    # everything after the exit point keeps the margin (up to one cell)
    assert path_clearance(grid, plan.points[1:]) >= margin - grid.resolution
    # and the exit segment moves away from the box, not towards it
    box = Point2D(4.0, 2.0)
    assert math.dist(exit_point.as_tuple(), box.as_tuple()) > math.dist(start.as_tuple(), box.as_tuple())


def test_exit_through_wall_is_refused():
    grid = make_grid(["#######", "#..#..#", "#######"], resolution=1.0)
    rp = RoutePlanner(create_planner("D"), 0.0, escape_radius=3.0)
    # start cell itself is a wall cell; the nearest free cell is behind it
    assert rp.plan(grid, Point2D(3.5, 1.5), Point2D(5.5, 1.5)).reason == "start_blocked"


def test_is_blocked_tolerates_only_short_exit_from_zone():
    grid = box_room()
    rp = RoutePlanner(create_planner("D"), 0.7, escape_radius=0.5)
    costs = rp.cost_grid(grid)
    inside = Point2D(4.5, 2.6)
    # leaving the zone straight up to a free point: not blocked
    assert not rp.is_blocked(costs, inside, [Point2D(4.95, 2.9)])
    # sliding along inside the zone towards the goal: blocked
    assert rp.is_blocked(costs, inside, [Point2D(3.3, 2.6), Point2D(1.0, 1.9)])
