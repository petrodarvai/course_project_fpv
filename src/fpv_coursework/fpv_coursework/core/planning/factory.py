"""Creation of planners from the algorithm table (appendix C).

| Code | Algorithm   | Heuristic | Neighbours | Weight |
|------|-------------|-----------|------------|--------|
| A    | A*          | Manhattan | 4          | 1.0    |
| B    | A*          | diagonal  | 8          | 1.0    |
| C    | Weighted A* | diagonal  | 8          | 1.5    |
| D    | Dijkstra    | none      | 8          | 0      |

Variant 7 uses algorithm D. Changing the ``algorithm`` parameter is enough
to switch the planner; nothing else in the system depends on the choice.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Optional

from .graph_search import GraphSearchPlanner
from .heuristics import get_heuristic


@dataclass(frozen=True)
class AlgorithmSpec:
    name: str
    heuristic: str
    connectivity: int
    weight: float


ALGORITHMS: Dict[str, AlgorithmSpec] = {
    "A": AlgorithmSpec("A*", "manhattan", 4, 1.0),
    "B": AlgorithmSpec("A*", "diagonal", 8, 1.0),
    "C": AlgorithmSpec("Weighted A*", "diagonal", 8, 1.5),
    "D": AlgorithmSpec("Dijkstra", "zero", 8, 0.0),
}


def create_planner(
    code: str,
    connectivity: Optional[int] = None,
    heuristic: Optional[str] = None,
    weight: Optional[float] = None,
) -> GraphSearchPlanner:
    """Planner for an algorithm code; optional arguments override the table."""
    key = code.strip().upper()
    if key not in ALGORITHMS:
        raise ValueError(f"Unknown algorithm code '{code}', expected one of {sorted(ALGORITHMS)}")
    spec = ALGORITHMS[key]
    return GraphSearchPlanner(
        name=spec.name,
        connectivity=connectivity if connectivity is not None else spec.connectivity,
        heuristic=get_heuristic(heuristic if heuristic is not None else spec.heuristic),
        weight=weight if weight is not None else spec.weight,
    )
