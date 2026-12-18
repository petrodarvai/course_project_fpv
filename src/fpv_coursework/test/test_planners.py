import math

import pytest

from conftest import make_grid
from fpv_coursework.core.grid_map import CostGrid
from fpv_coursework.core.planning import ALGORITHMS, create_planner
from fpv_coursework.core.planning.graph_search import GraphSearchPlanner
from fpv_coursework.core.planning.heuristics import (
    diagonal,
    euclidean,
    get_heuristic,
    manhattan,
    zero,
)
from fpv_coursework.core.planning.neighborhood import is_diagonal, moves_for


def costs_for(rows, margin=0.0, unknown_cost=2.0):
    return CostGrid.from_map(make_grid(rows), margin, unknown_cost)


OPEN = ["." * 10 for _ in range(10)]


def test_heuristics_values():
    assert zero(0, 0, 3, 4) == 0.0
    assert manhattan(0, 0, 3, 4) == 7.0
    assert diagonal(0, 0, 3, 4) == pytest.approx(4 + (math.sqrt(2) - 1) * 3)
    assert euclidean(0, 0, 3, 4) == pytest.approx(5.0)
    assert get_heuristic("Octile") is diagonal
    with pytest.raises(ValueError):
        get_heuristic("bogus")


def test_neighbourhoods():
    assert len(moves_for(4)) == 4
    moves = moves_for(8)
    assert len(moves) == 8
    for d_row, d_col, cost in moves:
        expected = math.sqrt(2) if is_diagonal(d_row, d_col) else 1.0
        assert cost == pytest.approx(expected)
    with pytest.raises(ValueError):
        moves_for(6)


def test_algorithm_table_matches_appendix_c():
    dijkstra = create_planner("D")
    assert dijkstra.name == "Dijkstra" and dijkstra.connectivity == 8
    assert dijkstra.weight == 0.0 and dijkstra.heuristic is zero
    a_star = create_planner("a")
    assert a_star.connectivity == 4 and a_star.heuristic is manhattan
    weighted = create_planner("C")
    assert weighted.weight == 1.5 and weighted.heuristic is diagonal
    assert set(ALGORITHMS) == {"A", "B", "C", "D"}
    assert "Dijkstra" in dijkstra.describe()
    with pytest.raises(ValueError):
        create_planner("Z")
    with pytest.raises(ValueError):
        GraphSearchPlanner("bad", 8, zero, weight=-1.0)


def test_dijkstra_diagonal_cost_is_sqrt2():
    result = create_planner("D").search(costs_for(OPEN), (0, 0), (5, 5))
    assert result.success
    assert result.cost == pytest.approx(5 * math.sqrt(2))
    assert len(result.cells) == 6


def test_four_connected_uses_only_orthogonal_steps():
    result = create_planner("A").search(costs_for(OPEN), (0, 0), (3, 4))
    assert result.success and result.cost == pytest.approx(7.0)
    for (r0, c0), (r1, c1) in zip(result.cells, result.cells[1:]):
        assert abs(r1 - r0) + abs(c1 - c0) == 1


def test_all_algorithms_find_optimal_or_bounded_cost():
    rows = [
        "..........",
        "..######..",
        "..#....#..",
        "..#.##.#..",
        "......#...",
        "..........",
    ]
    costs = costs_for(rows)
    optimal = create_planner("D").search(costs, (0, 0), (3, 4)).cost
    assert create_planner("B").search(costs, (0, 0), (3, 4)).cost == pytest.approx(optimal)
    weighted = create_planner("C").search(costs, (0, 0), (3, 4)).cost
    assert optimal <= weighted <= 1.5 * optimal + 1e-9


def test_heuristic_reduces_expansions():
    costs = costs_for(["." * 40 for _ in range(40)])
    dijkstra = create_planner("D").search(costs, (0, 0), (39, 39))
    a_star = create_planner("B").search(costs, (0, 0), (39, 39))
    assert a_star.expanded < dijkstra.expanded
    assert a_star.cost == pytest.approx(dijkstra.cost)


def test_no_corner_cutting():
    rows = [
        ".#",
        "#.",
    ]
    result = create_planner("D").search(costs_for(rows), (0, 0), (1, 1))
    assert not result.success and result.reason == "no_path"
    rows = [
        "..",
        "#.",
    ]
    # diagonal (0,0)->(1,1) passes the corner of (1,0): forbidden,
    # so the path goes through (0,1).
    result = create_planner("D").search(costs_for(rows), (0, 0), (1, 1))
    assert result.success and result.cells == [(0, 0), (0, 1), (1, 1)]


def test_unknown_cells_are_more_expensive():
    rows = [
        ".....",
        ".???.",
        ".....",
    ]
    result = create_planner("D").search(costs_for(rows, unknown_cost=5.0), (1, 0), (1, 4))
    assert result.success
    assert all(cell[0] != 1 or cell[1] in (0, 4) for cell in result.cells)


def test_failure_reasons():
    planner = create_planner("D")
    costs = costs_for(["...", ".#.", "..."])
    assert planner.search(costs, (-1, 0), (2, 2)).reason == "start_outside_map"
    assert planner.search(costs, (0, 0), (9, 9)).reason == "goal_outside_map"
    assert planner.search(costs, (1, 1), (2, 2)).reason == "start_blocked"
    assert planner.search(costs, (0, 0), (1, 1)).reason == "goal_blocked"
    walled = costs_for([".#.", ".#.", ".#."])
    result = planner.search(walled, (0, 0), (0, 2))
    assert not result.success and result.reason == "no_path" and result.expanded == 3


def test_start_equals_goal():
    result = create_planner("D").search(costs_for(OPEN), (2, 2), (2, 2))
    assert result.success and result.cells == [(2, 2)] and result.cost == 0.0
    assert result.time_ms >= 0.0
