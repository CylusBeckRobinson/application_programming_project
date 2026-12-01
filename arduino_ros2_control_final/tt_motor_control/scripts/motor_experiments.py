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
        (0.0, 0.0),
    ]

    return [
        (m1, m2, 2.0)
        for m1, m2 in positions
    ]


def step_test():

    return [
        (0.0, 0.0, 0.2),
        (0.6, 0.6, 1.0),
        (0.6, 0.6, 3.0),
        (0.0, 0.0, 1.0),
    ]


def alternating_test():

    return [
        (0.5, 0.5, 2.0),
        (-0.5, -0.5, 2.0),
        (0.5, 0.5, 2.0),
        (-0.5, -0.5, 2.0),
        (0.0, 0.0, 2.0),
    ]


def main():

    print("\n===== MOTOR EXPERIMENTS =====")

    print("1. Sweep test")
    print("2. Step response")
    print("3. Alternating positions")
    print("4. Home position")
    print("0. Exit")

    choice = input("\nSelect experiment: ")

    if choice == "1":
        waypoints = sweep_test()

    elif choice == "2":
        waypoints = step_test()

    elif choice == "3":
        waypoints = alternating_test()

    elif choice == "4":
        waypoints = [(0.0, 0.0, 2.0)]

    elif choice == "0":
        return

    else:
        print("Invalid selection.")
        return

    run_trajectory(waypoints)


if __name__ == "__main__":
    main()