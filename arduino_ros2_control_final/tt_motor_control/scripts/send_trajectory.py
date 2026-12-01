#!/usr/bin/env python3
"""Send a two-joint trajectory to joint_trajectory_controller.
Basically, tells motors what positions to move to and how quickly
to move between positions
"""

import argparse
import math
import rclpy

from rclpy.action import ActionClient
from rclpy.node import Node
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory
from tt_motor_control.motion_sequences import HOME_TO_SWEEP, SMALL_TEST
from tt_motor_control.safety import validate_positions
from tt_motor_control.trajectory_generator import make_points


class TrajectorySender(Node):
    def __init__(self):
        super().__init__("tt_motor_trajectory_sender")
        self.client = ActionClient(
            self,
            FollowJointTrajectory,
            "/joint_trajectory_controller/follow_joint_trajectory",
        )

    def send(self, waypoints):
        for _, p1, p2 in waypoints:
            validate_positions(p1, p2)

        self.get_logger().info("Waiting for joint trajectory controller...")
        if not self.client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError("Trajectory action server not available")

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = JointTrajectory()
        goal.trajectory.joint_names = ["motor1_joint", "motor2_joint"]
        goal.trajectory.points = make_points(waypoints)

        self.get_logger().info("Sending trajectory...")
        future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        goal_handle = future.result()

        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError("Trajectory goal was rejected")

        self.get_logger().info("Trajectory accepted; waiting for completion...")
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result()

        if result is None:
            raise RuntimeError("No trajectory result received")

        error_code = result.result.error_code
        if error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            raise RuntimeError(
                f"Trajectory failed with controller error code {error_code}: "
                f"{result.result.error_string}"
            )
        self.get_logger().info("Trajectory completed successfully.")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--sequence", choices=["small_test", "sweep"], default="small_test"
    )
    args = parser.parse_args()

    rclpy.init()
    node = TrajectorySender()
    try:
        sequence = SMALL_TEST if args.sequence == "small_test" else HOME_TO_SWEEP
        node.send(sequence)
    except Exception as exc:
        node.get_logger().error(str(exc))
        raise
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
