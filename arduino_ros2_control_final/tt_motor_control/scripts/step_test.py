#!/usr/bin/env python3
from tt_motor_control.trajectory_controller import run_trajectory


def step_test():

    waypoints = [

        # Begin at zero
        (0.0, 0.0, 0.2),

        # Step to new positions
        (0.6, 0.6, 1.0),

        # Hold position
        (0.6, 0.6, 3.0),

        # Return to zero
        (0.0, 0.0, 1.0),

        # Hold at zero
        (0.0, 0.0, 2.0),

    ]

    run_trajectory(waypoints)


if __name__ == "__main__":
    step_test()