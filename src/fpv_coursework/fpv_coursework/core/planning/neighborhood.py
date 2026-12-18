"""Grid neighbourhood models: 4- and 8-connectivity (section 8.2).

The cost of a horizontal or vertical step is 1 and of a diagonal step is
sqrt(2). A diagonal step is forbidden when it would cut the corner of an
obstacle, i.e. when either of the two orthogonal cells it passes between is
not traversable.
"""
from __future__ import annotations

import math
from typing import List, Tuple

Move = Tuple[int, int, float]  # (d_row, d_col, cost)

ORTHOGONAL: List[Move] = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0)]
DIAGONAL: List[Move] = [
    (1, 1, math.sqrt(2.0)),
    (1, -1, math.sqrt(2.0)),
    (-1, 1, math.sqrt(2.0)),
    (-1, -1, math.sqrt(2.0)),
]


def moves_for(connectivity: int) -> List[Move]:
    if connectivity == 4:
        return list(ORTHOGONAL)
    if connectivity == 8:
        return ORTHOGONAL + DIAGONAL
    raise ValueError(f"Connectivity must be 4 or 8, got {connectivity}")


def is_diagonal(d_row: int, d_col: int) -> bool:
    return d_row != 0 and d_col != 0
