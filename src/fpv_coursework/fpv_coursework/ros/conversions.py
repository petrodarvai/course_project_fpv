"""Conversions between ROS messages and the ROS-independent core types."""
from __future__ import annotations

import json
from typing import List, Optional, Sequence, Tuple

import numpy as np

from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from ..core.geometry import Point2D, yaw_from_quaternion
from ..core.grid_map import CostGrid, GridMap
from ..core.lidar import Scan
from ..core.transform2d import Transform2D


def grid_from_msg(message: OccupancyGrid, occupied_threshold: int) -> GridMap:
    info = message.info
    return GridMap(
        info.width,
        info.height,
        info.resolution,
        info.origin.position.x,
        info.origin.position.y,
        message.data,
        occupied_threshold,
    )


def scan_from_msg(message: LaserScan) -> Scan:
    return Scan(
        ranges=list(message.ranges),
        angle_min=message.angle_min,
        angle_increment=message.angle_increment,
        range_min=message.range_min,
        range_max=message.range_max,
    )


def position_from_odometry(message: Odometry) -> Point2D:
    p = message.pose.pose.position
    return Point2D(p.x, p.y)


def yaw_from_odometry(message: Odometry) -> float:
    q = message.pose.pose.orientation
    return yaw_from_quaternion(q.x, q.y, q.z, q.w)


def transform2d_from_msg(message: TransformStamped) -> Transform2D:
    t = message.transform.translation
    q = message.transform.rotation
    return Transform2D(t.x, t.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))


def path_msg(points: Sequence[Point2D], frame_id: str, stamp, z: float = 0.0) -> Path:
    message = Path()
    message.header.frame_id = frame_id
    message.header.stamp = stamp
    for point in points:
        pose = PoseStamped()
        pose.header = message.header
        pose.pose.position.x = float(point.x)
        pose.pose.position.y = float(point.y)
        pose.pose.position.z = float(z)
        pose.pose.orientation.w = 1.0
        message.poses.append(pose)
    return message


def path_msg_3d(points: Sequence[Tuple[float, float, float]], frame_id: str, stamp) -> Path:
    message = Path()
    message.header.frame_id = frame_id
    message.header.stamp = stamp
    for x, y, z in points:
        pose = PoseStamped()
        pose.header = message.header
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = float(x), float(y), float(z)
        pose.pose.orientation.w = 1.0
        message.poses.append(pose)
    return message


def pose_from_odometry(message: Odometry) -> PoseStamped:
    """Odometry pose as PoseStamped; /odometry is already ENU, no NED conversion."""
    pose = PoseStamped()
    pose.header = message.header
    pose.pose = message.pose.pose
    return pose


def costmap_msg(costs: CostGrid, frame_id: str, stamp) -> OccupancyGrid:
    """C-space view: 100 inside the inflated zone, -1 unknown, 0 free."""
    grid = costs.grid
    message = OccupancyGrid()
    message.header.frame_id = frame_id
    message.header.stamp = stamp
    message.info.resolution = float(grid.resolution)
    message.info.width = grid.width
    message.info.height = grid.height
    message.info.origin.position.x = float(grid.origin_x)
    message.info.origin.position.y = float(grid.origin_y)
    message.info.origin.orientation.w = 1.0
    values = np.zeros((grid.height, grid.width), dtype=np.int8)
    values[costs.unknown] = -1
    values[costs.blocked] = 100
    message.data = values.ravel().tolist()
    return message


def json_msg(content: dict) -> String:
    return String(data=json.dumps(content, ensure_ascii=False))


def parse_json_msg(message: String) -> Optional[dict]:
    try:
        content = json.loads(message.data)
    except (TypeError, ValueError):
        return None
    return content if isinstance(content, dict) else None


def points_from_lists(values: List[List[float]]) -> List[Point2D]:
    return [Point2D(float(x), float(y)) for x, y in values]
