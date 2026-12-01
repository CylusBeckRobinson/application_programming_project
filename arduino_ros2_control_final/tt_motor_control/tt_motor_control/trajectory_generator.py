"""Helpers for generating simple synchronized joint trajectories."""

from typing import Iterable, List, Sequence, Tuple
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration


def seconds_to_duration(seconds: float) -> Duration:
    if seconds < 0.0:
        raise ValueError("Trajectory time cannot be negative")
    whole = int(seconds)
    nanoseconds = int(round((seconds - whole) * 1_000_000_000))
    if nanoseconds >= 1_000_000_000:
        whole += 1
        nanoseconds -= 1_000_000_000
    result = Duration()
    result.sec = whole
    result.nanosec = nanoseconds
    return result


def make_points(
    waypoints: Iterable[Tuple[float, float, float]]
) -> List[JointTrajectoryPoint]:
    """
    Convert (time_from_start_s, motor1_rad, motor2_rad) tuples to ROS points.
    Times must be strictly increasing and the first time must be > 0.
    """
    points: List[JointTrajectoryPoint] = []
    previous_time = 0.0
    for time_s, motor1, motor2 in waypoints:
        if time_s <= previous_time:
            raise ValueError("Waypoint times must be strictly increasing and > 0")
        point = JointTrajectoryPoint()
        point.positions = [float(motor1), float(motor2)]
        point.time_from_start = seconds_to_duration(float(time_s))
        points.append(point)
        previous_time = time_s
    if not points:
        raise ValueError("At least one waypoint is required")
    return points
