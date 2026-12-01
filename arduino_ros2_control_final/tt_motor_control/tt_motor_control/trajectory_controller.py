import rclpy

from rclpy.node import Node
from rclpy.action import ActionClient

from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint


JOINT_NAMES = ["motor1_joint", "motor2_joint"]

# Conservative software limits for the example.
# Adjust these to match your actual mechanism and URDF.
MIN_POSITION = -1.4
MAX_POSITION = 1.4


class TrajectoryCommander(Node):

    def __init__(self):
        super().__init__("trajectory_commander")

        self.client = ActionClient(
            self,
            FollowJointTrajectory,
            "/joint_trajectory_controller/follow_joint_trajectory"
        )

        self.get_logger().info("Waiting for trajectory controller...")

        if not self.client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError("Trajectory controller not available.")

        self.get_logger().info("Trajectory controller connected.")

    def send_positions(self, waypoints):
        """
        waypoints format:
        [
            (motor1_position, motor2_position, duration),
            ...
        ]

        Duration is the time in seconds from the previous waypoint.
        """

        goal = FollowJointTrajectory.Goal()

        goal.trajectory.joint_names = JOINT_NAMES

        elapsed_time = 0.0

        for motor1, motor2, duration in waypoints:

            if duration <= 0:
                raise ValueError("Waypoint durations must be positive.")

            if not (MIN_POSITION <= motor1 <= MAX_POSITION):
                raise ValueError("Motor 1 position exceeds software limits.")

            if not (MIN_POSITION <= motor2 <= MAX_POSITION):
                raise ValueError("Motor 2 position exceeds software limits.")

            elapsed_time += duration

            point = JointTrajectoryPoint()

            point.positions = [float(motor1), float(motor2)]

            point.time_from_start.sec = int(elapsed_time)

            point.time_from_start.nanosec = int(
                (elapsed_time % 1.0) * 1_000_000_000
            )

            goal.trajectory.points.append(point)

        goal.trajectory.header.stamp = self.get_clock().now().to_msg()

        self.get_logger().info("Sending trajectory...")

        goal_future = self.client.send_goal_async(goal)

        rclpy.spin_until_future_complete(self, goal_future)

        goal_handle = goal_future.result()

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("Trajectory rejected.")
            return

        self.get_logger().info("Trajectory accepted.")

        result_future = goal_handle.get_result_async()

        rclpy.spin_until_future_complete(self, result_future)

        response = result_future.result()

        if response is None:
            self.get_logger().error("No trajectory result received.")
            return

        result = response.result

        if result.error_code == 0:
            self.get_logger().info("Trajectory completed successfully.")
        else:
            self.get_logger().error(
                f"Trajectory failed: {result.error_string}"
            )


def run_trajectory(waypoints):

    rclpy.init()

    commander = None

    try:
        commander = TrajectoryCommander()
        commander.send_positions(waypoints)

    except Exception as error:
        print(f"Trajectory error: {error}")

    finally:
        if commander is not None:
            commander.destroy_node()

        rclpy.shutdown()