#!/usr/bin/env python3
# Send the motors back to starting positions

from tt_motor_control.trajectory_controller import run_trajectory


def home():

    waypoints = [
        (0.0, 0.0, 4.0)
    ]

    run_trajectory(waypoints)


if __name__ == "__main__":
    home()