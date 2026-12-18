import os

import pytest

from fpv_coursework.core.config_loader import (
    load_route,
    load_routes,
    load_scenario,
    parse_routes,
    parse_scenario,
    validate_variant_parameters,
)
from fpv_coursework.core.geometry import Point2D


def test_routes_file_contains_table_9(config_dir):
    routes = load_routes(os.path.join(config_dir, "routes.yaml"))
    assert len(routes) == 14
    assert routes["R07"] == [Point2D(4.6, -0.4), Point2D(7.0, -1.1), Point2D(8.2, 0.2),
                             Point2D(6.4, 1.4), Point2D(4.6, 0.5)]
    assert load_route(os.path.join(config_dir, "routes.yaml"), "R01")[0] == Point2D(4.6, 0.8)
    with pytest.raises(ValueError):
        load_route(os.path.join(config_dir, "routes.yaml"), "R99")


def test_scenarios_load(config_dir):
    base = os.path.join(config_dir, "scenarios")
    assert load_scenario(os.path.join(base, "t2_no_obstacle.yaml")).obstacles == []
    static = load_scenario(os.path.join(base, "t3_static.yaml"))
    assert static.obstacles[0].trigger.type == "before_takeoff"
    dynamic = load_scenario(os.path.join(base, "t4_dynamic.yaml"))
    # T4: the static obstacle of T3 plus one that appears in flight
    standing, appearing = dynamic.obstacles
    assert standing == static.obstacles[0]
    assert (appearing.x, appearing.y) != (standing.x, standing.y)
    trigger = appearing.trigger
    assert trigger.type == "progress" and trigger.waypoint == 1 and trigger.min_travel == 1.0


def test_bad_routes_rejected():
    with pytest.raises(ValueError):
        parse_routes({})
    with pytest.raises(ValueError):
        parse_routes({"routes": {"X": []}})
    with pytest.raises(ValueError):
        parse_routes({"routes": {"X": [[1, 2, 3]]}})


def test_bad_scenarios_rejected():
    with pytest.raises(ValueError):
        parse_scenario({"obstacles": [{"x": 0, "y": 0, "trigger": {"type": "later"}}]})
    with pytest.raises(ValueError):
        parse_scenario({"obstacles": [{"x": 0, "y": 0, "trigger": {"type": "progress", "waypoint": 0}}]})
    with pytest.raises(ValueError):
        parse_scenario({"obstacles": [{"x": 0, "y": 0, "size": [0, 1, 1]}]})
    default = parse_scenario({"obstacles": [{"x": 1, "y": 2}]})
    assert default.obstacles[0].name == "obstacle_1"
    assert default.obstacles[0].trigger.type == "before_takeoff"


def test_variant_parameter_limits():
    validate_variant_parameters(0.8, 0.6, 0.2)
    with pytest.raises(ValueError):
        validate_variant_parameters(0.2, 0.6, 0.2)
    with pytest.raises(ValueError):
        validate_variant_parameters(0.8, 1.2, 0.2)
    with pytest.raises(ValueError):
        validate_variant_parameters(0.8, 0.6, 0.0)


def test_read_yaml_requires_mapping(tmp_path):
    bad = tmp_path / "bad.yaml"
    bad.write_text("- 1\n- 2\n", encoding="utf-8")
    with pytest.raises(ValueError):
        load_routes(bad)
