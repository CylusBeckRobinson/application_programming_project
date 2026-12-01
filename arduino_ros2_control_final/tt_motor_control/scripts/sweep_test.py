#!/usr/bin/env python3
from tt_motor_control.trajectory_controller import run_trajectory


def sweep_test():

    positions = [
        (0.0, 0.0),
        (0.3, 0.3),
        (0.6, 0.6),
        (0.9, 0.9),
        (1.2, 1.2),
        (0.9, 0.9),
        (0.6, 0.6),
        (0.3, 0.3),
        (0.0, 0.0),
        (-0.3, -0.3),
        (-0.6, -0.6),
        (-0.9, -0.9),
        (-1.2, -1.2),
        (-0.9, -0.9),
        (-0.6, -0.6),
        (-0.3, -0.3),
        (0.0, 0.0),
    ]

    waypoints = [
        (motor1, motor2, 2.0)
        for motor1, motor2 in positions
    ]

    run_trajectory(waypoints)


if __name__ == "__main__":
    sweep_test()