#!/usr/bin/env python3
from tt_motor_control.trajectory_controller import run_trajectory


def alternating_test():

    repetitions = 5

    position_a = (0.5, 0.5)
    position_b = (-0.5, -0.5)

    waypoints = []

    for _ in range(repetitions):

        waypoints.append((
            position_a[0],
            position_a[1],
            2.0
        ))

        waypoints.append((
            position_b[0],
            position_b[1],
            2.0
        ))

    run_trajectory(waypoints)


if __name__ == "__main__":
    alternating_test()