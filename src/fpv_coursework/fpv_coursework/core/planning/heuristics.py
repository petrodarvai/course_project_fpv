"""Heuristic functions h(n) in cell units (section 8.2, appendix C)."""
from __future__ import annotations

import math
from typing import Callable, Dict

Heuristic = Callable[[int, int, int, int], float]

SQRT2 = math.sqrt(2.0)


def zero(row: int, col: int, goal_row: int, goal_col: int) -> float:
    """Dijkstra: no heuristic, h(n) = 0."""
    return 0.0


def manhattan(row: int, col: int, goal_row: int, goal_col: int) -> float:
    """4-connected grid: h = |dx| + |dy|."""
    return float(abs(row - goal_row) + abs(col - goal_col))


def diagonal(row: int, col: int, goal_row: int, goal_col: int) -> float:
    """8-connected grid with costs 1 and sqrt(2) (octile distance):
    h = (dx + dy) + (sqrt(2) - 2) * min(dx, dy)."""
    dx = abs(col - goal_col)
    dy = abs(row - goal_row)
    return (dx + dy) + (SQRT2 - 2.0) * min(dx, dy)


def euclidean(row: int, col: int, goal_row: int, goal_col: int) -> float:
    return math.hypot(row - goal_row, col - goal_col)


HEURISTICS: Dict[str, Heuristic] = {
    "zero": zero,
    "none": zero,
    "manhattan": manhattan,
    "diagonal": diagonal,
    "octile": diagonal,
    "euclidean": euclidean,
}


def get_heuristic(name: str) -> Heuristic:
    try:
        return HEURISTICS[name.lower()]
    except KeyError as error:
        raise ValueError(f"Unknown heuristic: {name}") from error
