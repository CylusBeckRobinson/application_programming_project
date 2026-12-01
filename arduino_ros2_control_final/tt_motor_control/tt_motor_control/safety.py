"""Shared software safety checks for two-joint position trajectories."""

import math

# Must agree with the joint limits in urdf/robot.urdf.xacro and the C++ hardware params.
JOINT_LIMITS = {
    "motor1_joint": (-math.pi / 2.0, math.pi / 2.0),
    "motor2_joint": (-math.pi / 2.0, math.pi / 2.0),
}


def validate_positions(motor1_rad: float, motor2_rad: float) -> None:
    """Raise ValueError if either target is non-finite or outside its configured range."""
    values = {
        "motor1_joint": motor1_rad,
        "motor2_joint": motor2_rad,
    }
    for joint, value in values.items():
        if not math.isfinite(value):
            raise ValueError(f"{joint} target is not finite")
        lower, upper = JOINT_LIMITS[joint]
        if not lower <= value <= upper:
            raise ValueError(
                f"{joint} target {value:.4f} rad outside [{lower:.4f}, {upper:.4f}] rad"
            )
