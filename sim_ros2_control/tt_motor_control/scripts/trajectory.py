#!/usr/bin/env python3
"""
Send one synchronized two-joint trajectory to ros2_control.

Edit WAYPOINTS below, then run:
  ros2 run tt_motor_control trajectory.py
Don't forget to save this file after editing!!

Each row is (time_from_start_seconds, motor1_position_rad, motor2_position_rad).
Times are measured from the beginning of the trajectory (t>0) and must increase.
"""

import math
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

ACTION_NAME = "/joint_trajectory_controller/follow_joint_trajectory"
JOINT_NAMES = ["motor1_joint", "motor2_joint"]
POSITION_LIMITS = { "motor1_joint": (-0.45, 2.25),
                   "motor2_joint": (0.0, 2.40) } # The position limits are in radians


def sinusoidal_waypoints_gen():
    """
    Creates points from a sinusoidal wave input
    """

    duration = 30.0
    interval = 0.5

    # Joint limits
    joint1_min, joint1_max = -0.45, 2.25
    joint2_min, joint2_max = 0.0, 2.40

    # Midpoints and amplitudes
    joint1_mid = (joint1_max + joint1_min) / 2.0
    joint1_amp = (joint1_max - joint1_min) / 2.0

    joint2_mid = (joint2_max + joint2_min) / 2.0
    joint2_amp = (joint2_max - joint2_min) / 2.0

    # Starting phases: both joints begin at zero
    phase1_start = math.asin((0.0 - joint1_mid) / joint1_amp)
    phase2_start = -math.pi / 2.0

    waypoints = []
    steps = int(duration / interval)

    for i in range(steps + 1):

        # Trajectory timestamp must be > 0
        time_s = (i + 1) * interval

        # Elapsed time
        elapsed = i * interval

        phase = 2.0 * math.pi * elapsed / duration

        motor1 = joint1_mid + joint1_amp * math.sin(
            phase1_start + phase
        )

        motor2 = joint2_mid + joint2_amp * math.sin(
            phase2_start + phase
        )

        waypoints.append((time_s, motor1, motor2))

    return waypoints



# !! This is where the main trajectory portion starts 

WAYPOINT_SET_1 = sinusoidal_waypoints_gen()
WAYPOINT_SET_2 = [(2.0, -0.45, 0.0),
                  (4.0, -0.2, 0.0),
                  (6.0, 0.0, 0.0),
                  (8.0, 0.5, 0.0),
                  (10.0, 1.0, 0.0),
                  (12.0, 1.5, 0.0),
                  (14.0, 2.0, 0.0),
                  (16.0, 2.25, 0.0),
                  (18.0, 2.25, 0.5),
                  (20.0, 2.25, 1.0),
                  (22.0, 2.25, 1.5),
                  (24.0, 2.25, 2.0),
                  (26.0, 2.25, 2.2),
                  (28.0, 2.25, 2.4),
                  (30.0, 1.5, 1.5),
                  (38.0, 0.0, 0.0),]
WAYPOINT_SET_3 = [(2.0, 0.0, 0.0),
                  (6.0, 1.0, 1.0),
                  (10.0, -0.45, 0.0),
                  (16.0, 2.25, 2.4),
                  (25.0, -0.45, 0.0),]

TRAJECTORY_SEQUENCE = [("Waypoint Set 1", WAYPOINT_SET_1),
                       ("Waypoint Set 2", WAYPOINT_SET_2),
                       ("Waypoint Set 3", WAYPOINT_SET_3),]


def build_trajectory(waypoints):
    if not waypoints:
        raise ValueError("There is an empty waypoint set.")

    trajectory = JointTrajectory()
    trajectory.joint_names = JOINT_NAMES
    previous_time = 0.0

    for time_s, motor1, motor2 in waypoints:
        values = (time_s, motor1, motor2)

        if not all(math.isfinite(float(v)) for v in values):
            raise ValueError(f"Non-finite waypoint: {values}")

        if time_s <= previous_time:
            raise ValueError("Waypoint times must be positive and increasing.")

        for joint, position in zip(JOINT_NAMES, (motor1, motor2)):
            lower, upper = POSITION_LIMITS[joint]

            if not lower <= position <= upper:
                raise ValueError(
                    f"{joint} target {position:.3f} rad exceeds "
                    f"limits [{lower:.3f}, {upper:.3f}] rad.")

        point = JointTrajectoryPoint()
        point.positions = [float(motor1), float(motor2)]

        whole_seconds = int(time_s)
        point.time_from_start.sec = whole_seconds
        point.time_from_start.nanosec = int(
            round((time_s - whole_seconds) * 1e9)
        )

        if point.time_from_start.nanosec >= 1_000_000_000:
            point.time_from_start.sec += 1
            point.time_from_start.nanosec -= 1_000_000_000

        trajectory.points.append(point)
        previous_time = time_s

    return trajectory


class TrajectoryRunner(Node):

    def __init__(self):
        super().__init__("tt_motor_trajectory")
        self.client = ActionClient(self, FollowJointTrajectory, ACTION_NAME)

    def run_trajectory(self, name, waypoints):
        self.get_logger().info(f"Starting {name}")

        trajectory = build_trajectory(waypoints)

        # Wait for controller
        if not self.client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError("Trajectory controller was not found.")

        # Use a fresh timestamp for every trajectory
        trajectory.header.stamp = self.get_clock().now().to_msg()

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = trajectory

        self.get_logger().info(
            f"Sending {len(trajectory.points)} points for {name}")

        send_future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)

        goal_handle = send_future.result()

        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError(f"{name} was rejected by the controller.")

        self.get_logger().info(
            f"{name} accepted. Waiting for completion...")

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)

        response = result_future.result()

        if response is None:
            raise RuntimeError(f"No result returned for {name}.")

        result = response.result

        if result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            raise RuntimeError(
                f"{name} failed (error {result.error_code}): "
                f"{result.error_string}"
                f"{result.error_string}")

        self.get_logger().info(f"{name} completed successfully.")


def main():
    rclpy.init()
    node = TrajectoryRunner()
    try:
        for name, waypoints in TRAJECTORY_SEQUENCE:
            node.run_trajectory(name, waypoints)
        node.get_logger().info("All trajectories completed successfully.")
    except Exception as exc:
        node.get_logger().error(str(exc))
        raise
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
