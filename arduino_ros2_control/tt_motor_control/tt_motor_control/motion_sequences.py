"""Example reusable motion sequences. Angles are in radians."""

import math

# (time_from_start_seconds, motor1_position_rad, motor2_position_rad)
home_sweep = [
    (2.0, math.radians(15), math.radians(10)),
    (4.0, math.radians(30), math.radians(20)),
    (6.0, math.radians(45), math.radians(30)),
    (8.0, math.radians(0), math.radians(0)),
]

small_test = [
    (2.0, math.radians(5), math.radians(-5)),
    (4.0, 0.0, 0.0),
]
