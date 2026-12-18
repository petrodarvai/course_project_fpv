import math

import numpy as np
import pytest

from conftest import make_grid
from fpv_coursework.core.geometry import Point2D
from fpv_coursework.core.grid_map import CostGrid, GridMap, dilate


def test_world_to_cell_uses_floor_formulas_5_6():
    grid = GridMap(10, 10, 0.5, -2.0, -1.0, [0] * 100)
    # col = floor((x - ox) / res), row = floor((y - oy) / res)
    assert grid.world_to_cell(Point2D(-2.0, -1.0)) == (0, 0)
    assert grid.world_to_cell(Point2D(-1.51, -0.51)) == (0, 0)
    assert grid.world_to_cell(Point2D(-1.5, -0.5)) == (1, 1)
    assert grid.world_to_cell(Point2D(0.24, 1.26)) == (4, 4)
    # negative side uses floor, not truncation
    assert grid.world_to_cell(Point2D(-2.1, -1.1)) == (-1, -1)


def test_cell_to_world_is_cell_centre_and_round_trips():
    grid = GridMap(10, 10, 0.5, -2.0, -1.0, [0] * 100)
    centre = grid.cell_to_world((2, 3))
    assert centre == Point2D(-2.0 + 3.5 * 0.5, -1.0 + 2.5 * 0.5)
    assert grid.world_to_cell(centre) == (2, 3)


def test_invalid_maps_are_rejected():
    with pytest.raises(ValueError):
        GridMap(0, 1, 1.0, 0, 0, [])
    with pytest.raises(ValueError):
        GridMap(1, 1, 0.0, 0, 0, [0])
    with pytest.raises(ValueError):
        GridMap(2, 2, 1.0, 0, 0, [0, 0, 0])


def test_classification_and_bounds():
    grid = make_grid([".#?"])
    assert grid.is_occupied((0, 1))
    assert not grid.is_occupied((0, 0))
    assert not grid.is_occupied((5, 5))
    assert grid.unknown_mask().tolist() == [[False, False, True]]
    assert grid.in_bounds((0, 2)) and not grid.in_bounds((1, 0))


def test_with_points_occupied_overlays_and_ignores_outside():
    grid = make_grid(["...", "..."])
    overlay = grid.with_points_occupied([Point2D(1.5, 1.5), Point2D(50, 50)])
    assert overlay.is_occupied((1, 1))
    assert not grid.is_occupied((1, 1))  # original untouched


def test_distance_to_nearest_occupied():
    grid = make_grid(["....#"])
    assert grid.distance_to_nearest_occupied(Point2D(0.5, 0.5)) == pytest.approx(3.5)
    assert make_grid([".."]).distance_to_nearest_occupied(Point2D(0, 0)) == math.inf


def test_dilate_disk_shape():
    mask = np.zeros((7, 7), dtype=bool)
    mask[3, 3] = True
    result = dilate(mask, 2.5)
    assert result[3, 1] and result[1, 3] and result[2, 2] and result[1, 2]
    assert not result[1, 1]  # distance sqrt(8) = 2.83 > 2.5
    assert result.sum() == 21
    assert dilate(mask, 0.0).sum() == 1


def test_dilate_large_radius_on_small_map():
    mask = np.zeros((2, 2), dtype=bool)
    mask[0, 0] = True
    assert dilate(mask, 10.0).all()


def test_cost_grid_inflation_keeps_margin():
    # One occupied cell in the middle of a 0.1 m grid, margin 0.3 m.
    rows = ["." * 21 for _ in range(21)]
    rows[10] = "." * 10 + "#" + "." * 10
    grid = make_grid(rows, resolution=0.1)
    costs = CostGrid.from_map(grid, safety_margin=0.3)
    # Every free cell must be at least the margin from the obstacle surface.
    for row in range(21):
        for col in range(21):
            if costs.is_traversable((row, col)):
                centre_distance = math.hypot(row - 10, col - 10) * 0.1
                assert centre_distance - 0.05 >= 0.3 - 1e-9
    assert not costs.is_traversable((10, 13))  # 0.3 m from the centre
    assert costs.is_traversable((10, 14))


def test_cost_grid_factors_and_validation():
    grid = make_grid([".?#"])
    costs = CostGrid.from_map(grid, safety_margin=0.0, unknown_cost=3.0)
    assert costs.flat_cost_factor() == [1.0, 3.0, 1.0]
    assert costs.flat_traversable() == [True, True, False]
    assert costs.height == 1 and costs.width == 3
    with pytest.raises(ValueError):
        CostGrid.from_map(grid, safety_margin=-1.0)
    with pytest.raises(ValueError):
        CostGrid.from_map(grid, safety_margin=0.1, unknown_cost=0.5)


def test_overlay_inflation_matches_full_inflation():
    rows = ["." * 30 for _ in range(20)]
    rows[3] = "#" * 30
    grid = make_grid(rows, resolution=0.1)
    base = CostGrid.from_map(grid, safety_margin=0.35)
    points = [Point2D(1.55, 1.25), Point2D(2.05, 1.45), Point2D(99.0, 99.0)]
    fast = base.with_obstacle_points(points)
    full = CostGrid.from_map(grid.with_points_occupied(points), safety_margin=0.35)
    assert (fast.blocked == full.blocked).all()
    assert fast.grid.is_occupied(grid.world_to_cell(points[0]))
    assert (base.with_obstacle_points([]).blocked == base.blocked).all()


def test_overlay_ignores_hits_next_to_known_walls():
    rows = ["." * 30 for _ in range(20)]
    rows[3] = "#" * 30
    grid = make_grid(rows, resolution=0.1)
    base = CostGrid.from_map(grid, safety_margin=0.35)
    near_wall = Point2D(1.55, 0.45)  # one cell above the wall row
    far = Point2D(1.55, 1.55)
    result = base.with_obstacle_points([near_wall, far], ignore_near_occupied=0.15)
    assert not result.grid.is_occupied(grid.world_to_cell(near_wall))
    assert result.grid.is_occupied(grid.world_to_cell(far))
    assert (result.blocked == CostGrid.from_map(
        grid.with_points_occupied([far]), 0.35).blocked).all()


def test_transform2d_round_trip():
    from fpv_coursework.core.transform2d import Transform2D

    t = Transform2D(1.0, 2.0, math.pi / 2)
    p = t.apply(Point2D(1.0, 0.0))
    assert p.x == pytest.approx(1.0) and p.y == pytest.approx(3.0)
    back = t.inverse().apply(p)
    assert back.x == pytest.approx(1.0) and back.y == pytest.approx(0.0, abs=1e-12)
    both = t.compose(Transform2D(1.0, 0.0, math.pi / 2))
    q = both.apply(Point2D(0.0, 0.0))
    assert q.x == pytest.approx(1.0) and q.y == pytest.approx(3.0)
    assert both.yaw == pytest.approx(math.pi)


def test_nearest_traversable():
    grid = make_grid([
        ".....",
        ".....",
        "..#..",
        ".....",
        ".....",
    ])
    costs = CostGrid.from_map(grid, safety_margin=1.0)  # blocks a 3x3 block
    assert not costs.is_traversable((2, 2))
    free = costs.nearest_traversable((2, 2), 3)
    assert free is not None and costs.is_traversable(free)
    assert costs.nearest_traversable((0, 0), 3) == (0, 0)
    all_blocked = CostGrid.from_map(make_grid(["#"]), 0.0)
    assert all_blocked.nearest_traversable((0, 0), 2) is None
