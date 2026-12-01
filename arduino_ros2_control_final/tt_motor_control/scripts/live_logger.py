#!/usr/bin/env python3
"""Live plot and CSV logger for the TT Motor Control /joint_states topic."""

import argparse
import csv
from collections import deque
from datetime import datetime, timezone
import os
from pathlib import Path
import threading
import time

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


class MotorLiveLogger(Node):
    def __init__(self, csv_path: Path, joint1: str, joint2: str, history: int):
        super().__init__("tt_motor_live_logger")
        self.joint_names = (joint1, joint2)
        self.started_monotonic = time.monotonic()
        self.previous_sample_time = None
        self.previous_monotonic = None
        self.previous_velocities = {joint1: None, joint2: None}
        self.lock = threading.Lock()
        self.samples = deque(maxlen=history)
        self.sample_count = 0

        csv_path.parent.mkdir(parents=True, exist_ok=True)
        self.csv_file = csv_path.open("w", newline="", encoding="utf-8")
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            "timestamp_utc", "elapsed_s",
            "joint1_name", "joint1_position_rad", "joint1_velocity_rad_s",
            "joint1_acceleration_rad_s2", "joint1_effort",
            "joint2_name", "joint2_position_rad", "joint2_velocity_rad_s",
            "joint2_acceleration_rad_s2", "joint2_effort",
        ])
        self.csv_file.flush()

        self.subscription = self.create_subscription(
            JointState, "/joint_states", self.joint_state_callback,
            qos_profile_sensor_data,
        )
        self.get_logger().info("Listening on /joint_states")
        self.get_logger().info(f"Saving CSV data to: {csv_path.resolve()}")
        self.get_logger().info(f"Logging joints: {joint1}, {joint2}")

    @staticmethod
    def _message_time(msg: JointState):
        stamp = msg.header.stamp
        value = float(stamp.sec) + float(stamp.nanosec) * 1e-9
        return value if value > 0.0 else None

    @staticmethod
    def _get_value(values, index):
        return float(values[index]) if index < len(values) else None

    def joint_state_callback(self, msg: JointState):
        indexes = {name: i for i, name in enumerate(msg.name)}
        if not all(name in indexes for name in self.joint_names):
            return

        now_mono = time.monotonic()
        message_time = self._message_time(msg)
        if message_time is not None and self.previous_sample_time is not None:
            dt = message_time - self.previous_sample_time
        elif self.previous_monotonic is not None:
            dt = now_mono - self.previous_monotonic
        else:
            dt = None

        elapsed = now_mono - self.started_monotonic
        values = []
        for name in self.joint_names:
            index = indexes[name]
            position = self._get_value(msg.position, index)
            velocity = self._get_value(msg.velocity, index)
            effort = self._get_value(msg.effort, index)
            previous_velocity = self.previous_velocities[name]

            acceleration = None
            if velocity is not None and previous_velocity is not None and dt is not None and dt > 1e-6:
                acceleration = (velocity - previous_velocity) / dt

            if velocity is not None:
                self.previous_velocities[name] = velocity
            values.extend([position, velocity, acceleration, effort])

        if message_time is not None:
            self.previous_sample_time = message_time
        self.previous_monotonic = now_mono

        timestamp = datetime.now(timezone.utc).isoformat(timespec="milliseconds")
        row = [timestamp, f"{elapsed:.6f}", self.joint_names[0]]
        row.extend("" if v is None else f"{v:.9g}" for v in values[:4])
        row.append(self.joint_names[1])
        row.extend("" if v is None else f"{v:.9g}" for v in values[4:])

        # CSV writes happen in the ROS callback; flush each row so data is retained
        # even if the process is interrupted unexpectedly.
        self.csv_writer.writerow(row)
        self.csv_file.flush()
        self.sample_count += 1

        # Plotting data tuple: elapsed, p1, p2, v1, v2, a1, a2.
        plot_sample = (
            elapsed, values[0], values[4], values[1], values[5], values[2], values[6]
        )
        with self.lock:
            self.samples.append(plot_sample)

    def get_plot_samples(self):
        with self.lock:
            return list(self.samples)

    def close_csv(self):
        if not self.csv_file.closed:
            self.csv_file.flush()
            self.csv_file.close()


def main():
    parser = argparse.ArgumentParser(
        description="Live plot and CSV logger for two TT motors."
    )
    parser.add_argument(
        "--output", default=None,
        help="CSV output path (default: logs/motor_log_YYYYMMDD_HHMMSS.csv)",
    )
    parser.add_argument("--joint1", default="motor1_joint", help="First joint name")
    parser.add_argument("--joint2", default="motor2_joint", help="Second joint name")
    parser.add_argument("--history", type=int, default=2000,
                        help="Number of recent samples retained in the live plot")
    args, ros_args = parser.parse_known_args()

    if args.history < 10:
        parser.error("--history must be at least 10")

    if args.output:
        csv_path = Path(args.output).expanduser()
    else:
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        csv_path = Path("logs") / f"motor_log_{stamp}.csv"

    rclpy.init(args=ros_args)
    node = MotorLiveLogger(csv_path, args.joint1, args.joint2, args.history)
    ros_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    ros_thread.start()

    plt.style.use("default")
    figure, axes = plt.subplots(3, 1, figsize=(11, 9), sharex=True)
    figure.suptitle("TT Motor Live Monitoring — joint_states")
    axes[0].set_ylabel("Position (rad)")
    axes[1].set_ylabel("Velocity (rad/s)")
    axes[2].set_ylabel("Acceleration (rad/s²)")
    axes[2].set_xlabel("Elapsed time (s)")
    for axis in axes:
        axis.grid(True, alpha=0.3)

    line_p1, = axes[0].plot([], [], label=args.joint1)
    line_p2, = axes[0].plot([], [], label=args.joint2)
    line_v1, = axes[1].plot([], [], label=args.joint1)
    line_v2, = axes[1].plot([], [], label=args.joint2)
    line_a1, = axes[2].plot([], [], label=args.joint1)
    line_a2, = axes[2].plot([], [], label=args.joint2)
    for axis in axes:
        axis.legend(loc="upper right")

    def update(_frame):
        data = node.get_plot_samples()
        if not data:
            return line_p1, line_p2, line_v1, line_v2, line_a1, line_a2

        x = [sample[0] for sample in data]
        series = [
            [sample[1] for sample in data], [sample[2] for sample in data],
            [sample[3] for sample in data], [sample[4] for sample in data],
            [sample[5] for sample in data], [sample[6] for sample in data],
        ]
        lines = [line_p1, line_p2, line_v1, line_v2, line_a1, line_a2]
        for line, y in zip(lines, series):
            line.set_data(x, [float("nan") if value is None else value for value in y])

        right = max(x[-1], 1.0)
        left = max(0.0, right - 30.0) if right > 30.0 else 0.0
        for axis in axes:
            axis.set_xlim(left, right + 0.5)
            axis.relim()
            axis.autoscale_view(scalex=False, scaley=True)
        return tuple(lines)

    animation = FuncAnimation(figure, update, interval=100, blit=False, cache_frame_data=False)
    try:
        plt.tight_layout()
        plt.show()
    except KeyboardInterrupt:
        pass
    finally:
        animation.event_source.stop()
        node.get_logger().info(f"Logging completed. Saved {node.sample_count} samples.")
        node.close_csv()
        if rclpy.ok():
            rclpy.shutdown()
        ros_thread.join(timeout=2.0)
        node.destroy_node()


if __name__ == "__main__":
    main()
