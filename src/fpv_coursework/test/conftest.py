"""Shared helpers for the unit tests (no ROS or simulator required)."""
import os
import sys

import pytest

PACKAGE_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if PACKAGE_ROOT not in sys.path:
    sys.path.insert(0, PACKAGE_ROOT)

from fpv_coursework.core.grid_map import GridMap  # noqa: E402


def make_grid(rows, resolution=1.0, origin=(0.0, 0.0)):
    """Build a GridMap from strings: '#' occupied, '?' unknown, '.' free.

    The first string is row 0 (smallest y), so the picture is upside down
    compared to the world, which is fine for tests.
    """
    height = len(rows)
    width = len(rows[0])
    data = []
    for line in rows:
        assert len(line) == width
        for char in line:
            data.append({"#": 100, "?": -1, ".": 0}[char])
    return GridMap(width, height, resolution, origin[0], origin[1], data)


@pytest.fixture
def config_dir():
    return os.path.join(PACKAGE_ROOT, "config")
