#!/usr/bin/env python3
import math

from tt_motor_control.trajectory_controller import run_trajectory


def sinusoidal_test():

    amplitude = 0.5       # radians
    frequency = 0.5      # Hz
    cycles = 5

    points_per_cycle = 40

    total_time = cycles / frequency

    number_of_points = cycles * points_per_cycle

    dt = total_time / number_of_points

    waypoints = []

    for i in range(1, number_of_points + 1):

        t = i * dt

        position = amplitude * math.sin(
            2.0 * math.pi * frequency * t
        )

        waypoints.append((
            position,
            position,
            dt
        ))

    run_trajectory(waypoints)


if __name__ == "__main__":
    sinusoidal_test()