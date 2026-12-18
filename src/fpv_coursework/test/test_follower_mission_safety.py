import math

import pytest

from fpv_coursework.core.geometry import Point2D
from fpv_coursework.core.lidar import Scan, min_valid_range, scan_to_points, sector_clearance
from fpv_coursework.core.metrics import MissionMetrics
from fpv_coursework.core.mission_manager import MissionManager
from fpv_coursework.core.path_follower import FollowerConfig, PathFollower
from fpv_coursework.core.safety_monitor import ObstacleLevel, SafetyConfig, SafetyMonitor

R07 = [Point2D(4.6, -0.4), Point2D(7.0, -1.1), Point2D(8.2, 0.2),
       Point2D(6.4, 1.4), Point2D(4.6, 0.5)]


# --------------------------------------------------------------- follower
def make_follower(**overrides):
    return PathFollower(FollowerConfig(**overrides))


def test_follower_speed_never_exceeds_limit_and_slows_down():
    follower = make_follower(max_speed=0.6)
    follower.set_path([Point2D(0, 0), Point2D(5, 0)])
    far = follower.compute(Point2D(0, 0))
    assert far.speed == pytest.approx(0.6)
    assert math.hypot(far.vx, far.vy) <= 0.6 + 1e-9
    assert far.vx > 0 and abs(far.vy) < 1e-9
    near = follower.compute(Point2D(4.6, 0))
    assert near.speed < far.speed  # FR-7: slower near the waypoint
    assert near.speed == pytest.approx(0.8 * 0.4)


def test_follower_reached_within_tolerance():
    follower = make_follower(tolerance=0.2)
    follower.set_path([Point2D(0, 0), Point2D(1, 0)])
    result = follower.compute(Point2D(0.85, 0.05))
    assert result.reached and result.vx == 0.0 and result.vy == 0.0
    assert not follower.compute(Point2D(0.7, 0.0)).reached


def test_follower_follows_corner_and_slows_before_turn():
    follower = make_follower(max_speed=0.6)
    follower.set_path([Point2D(0, 0), Point2D(3, 0), Point2D(3, 3)])
    before_turn = follower.compute(Point2D(2.6, 0))
    assert before_turn.speed < 0.6
    after = follower.compute(Point2D(3.0, 0.4))
    assert after.vy > 0  # now heading along the second segment
    assert follower.remaining_points() == [Point2D(3, 3)]


def test_follower_corrects_cross_track_error():
    follower = make_follower()
    follower.set_path([Point2D(0, 0), Point2D(5, 0)])
    command = follower.compute(Point2D(1.0, 0.5))
    assert command.vy < 0  # pulled back to the path


def test_follower_without_path_and_validation():
    follower = make_follower()
    idle = follower.compute(Point2D(0, 0))
    assert idle.speed == 0.0 and not idle.reached and not follower.has_path
    assert follower.goal is None
    with pytest.raises(ValueError):
        follower.set_path([])
    with pytest.raises(ValueError):
        make_follower(min_speed=1.0, max_speed=0.5)
    with pytest.raises(ValueError):
        make_follower(lookahead=0.0)
    follower.set_path([Point2D(1, 1)])
    assert follower.compute(Point2D(0, 0)).vx > 0
    follower.clear()
    assert not follower.has_path


# --------------------------------------------------------------- mission
def test_mission_manager_r07_sequence():
    mission = MissionManager(R07, tolerance=0.2)
    assert not mission.initialized and mission.current_target is None
    targets = mission.initialize(Point2D(0.0, 0.0), now=10.0)
    assert targets[0] == Point2D(-4.6, 0.4)
    assert mission.current_target == Point2D(-4.6, 0.4)
    assert mission.is_reached(Point2D(-4.5, 0.4))
    assert not mission.is_reached(Point2D(-4.3, 0.4))
    record = mission.record_and_advance(Point2D(-4.5, 0.4), now=25.0)
    assert record.error == pytest.approx(0.1)
    assert record.leg_duration == pytest.approx(15.0)
    assert record.as_dict()["index"] == 1
    assert mission.current_target == Point2D(-7.0, 1.1)
    assert mission.leg_elapsed(30.0) == pytest.approx(5.0)
    for target in targets[1:]:
        mission.record_and_advance(target, now=40.0)
    assert mission.is_complete and mission.current_target is None
    with pytest.raises(RuntimeError):
        mission.record_and_advance(Point2D(0, 0), now=50.0)
    with pytest.raises(RuntimeError):
        mission.error_to_current(Point2D(0, 0))


def test_mission_manager_requires_four_points():
    with pytest.raises(ValueError):
        MissionManager(R07[:3], 0.2)
    with pytest.raises(ValueError):
        MissionManager(R07, 0.0)


# --------------------------------------------------------------- lidar & safety
def make_scan(values, range_max=10.0):
    count = len(values)
    return Scan(values, -math.pi, 2 * math.pi / count, 0.08, range_max)


def test_lidar_helpers():
    scan = make_scan([5.0, float("inf"), 0.05, 2.0])  # beams at -pi, -pi/2, 0, pi/2
    assert min_valid_range(scan) == 2.0  # 0.05 is below range_min, inf invalid
    assert sector_clearance(scan, math.pi / 2, 0.1) == 2.0
    assert sector_clearance(scan, 0.0, 0.1) == math.inf
    points = scan_to_points(scan, Point2D(1.0, 1.0), 0.0, max_range=3.0)
    assert len(points) == 1
    assert points[0].x == pytest.approx(1.0) and points[0].y == pytest.approx(3.0)
    assert min_valid_range(make_scan([float("nan")])) == math.inf


def test_safety_obstacle_levels():
    monitor = SafetyMonitor(SafetyConfig(stop_distance=0.6, critical_distance=0.3))
    beams = [3.0] * 36
    beams[18] = 0.5  # straight ahead (angle 0)
    scan = make_scan(beams)
    assert monitor.obstacle_level(scan, 0.0, yaw=0.0) == ObstacleLevel.STOP
    # moving backwards: obstacle behind the direction of motion
    assert monitor.obstacle_level(scan, math.pi, yaw=0.0) == ObstacleLevel.CLEAR
    # yaw is taken into account: world direction pi/2 with yaw pi/2 = scan 0
    assert monitor.obstacle_level(scan, math.pi / 2, yaw=math.pi / 2) == ObstacleLevel.STOP
    assert monitor.obstacle_level(scan, None, yaw=0.0) == ObstacleLevel.CLEAR
    beams[5] = 0.2
    assert monitor.obstacle_level(make_scan(beams), None, 0.0) == ObstacleLevel.CRITICAL


def test_safety_staleness_and_timeouts():
    monitor = SafetyMonitor(SafetyConfig(odometry_timeout=1.0, scan_timeout=0.5))
    assert monitor.flight_data_stale(0.0) == ["odometry", "scan"]
    monitor.mark("odometry", 10.0)
    monitor.mark("scan", 10.0)
    assert monitor.flight_data_stale(10.4) == []
    assert monitor.flight_data_stale(10.7) == ["scan"]
    assert monitor.timed_out(0.0, 61.0, 60.0)
    assert not monitor.timed_out(None, 100.0, 1.0)


def test_safety_config_validation():
    with pytest.raises(ValueError):
        SafetyConfig(stop_distance=0.3, critical_distance=0.5).validate()
    with pytest.raises(ValueError):
        SafetyConfig(leg_timeout=0.0).validate()


# --------------------------------------------------------------- metrics
def test_metrics_summary():
    metrics = MissionMetrics()
    for x in (0.0, 0.005, 1.0, 2.0):
        metrics.add_position(Point2D(x, 0.0))
    assert metrics.travelled == pytest.approx(2.0)
    metrics.add_lidar(1.5)
    metrics.add_lidar(float("inf"))
    metrics.add_lidar(0.9)
    plan = {"success": True, "length_m": 3.0, "planning_time_ms": 10.0,
            "expanded_cells": 100, "orthogonal_steps": 5, "diagonal_steps": 2,
            "turns": 1, "min_clearance_m": 0.8}
    metrics.add_plan(plan, leg=0, replan=False, reason="new_goal")
    metrics.add_plan(dict(plan, length_m=4.0), leg=0, replan=True, reason="blocked")
    metrics.add_plan({"success": False, "expanded_cells": 7}, leg=1, replan=False, reason="new_goal")
    mission = MissionManager(R07, 0.2)
    mission.initialize(Point2D(0, 0), 0.0)
    metrics.waypoints.append(mission.record_and_advance(Point2D(-4.5, 0.4), 5.0))
    metrics.takeoff_started_at, metrics.landed_at = 1.0, 31.0
    summary = metrics.summary()
    assert summary["planned_length_m"] == 3.0
    assert summary["flown_route_length_m"] == 4.0
    assert summary["replans"] == 1
    assert summary["expanded_cells"] == 100
    assert summary["expanded_cells_all"] == 207
    assert summary["mission_time_s"] == 30.0
    assert summary["min_lidar_m"] == 0.9
    assert summary["waypoint_error_max_m"] == pytest.approx(0.1)
    assert summary["planning_time_ms_mean"] == 10.0


def test_metrics_empty_summary():
    summary = MissionMetrics().summary()
    assert summary["mission_time_s"] is None
    assert summary["min_lidar_m"] is None
    assert summary["waypoint_error_mean_m"] is None
    assert summary["planning_time_ms_mean"] is None
