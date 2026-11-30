# TT Motor Control (ROS 2 Kilted)

This package contains:
- A C++ `ros2_control` `SystemInterface` plugin.
- An Arduino Uno firmware sketch for two encoder TT motors through an L298N.
- A two-joint URDF/Xacro model.
- `joint_state_broadcaster` and `joint_trajectory_controller` configuration.
- A launch file and a Python trajectory action client.

## Important assumptions to verify

1. The encoder count scale is initially set to **576 counts per output-shaft revolution**. This is based on the supplied motor description and x4 quadrature decoding. Verify by rotating the output shaft exactly one revolution.
2. The example mechanical range is **-90 to +90 degrees**. Change it to match the actual mechanism before powering motors.
3. The Arduino sketch uses the pin assignment documented at its top. Confirm it matches your wiring.
4. The L298N is not a precision current controller and has a substantial voltage drop. Test with the wheels/linkage unloaded, low supply voltage, and a physical means to disconnect motor power.
5. The software limits are not a replacement for physical limit switches, guards, or an emergency stop.

## Build

Install the required ROS packages for your ROS 2 distribution (Kilted in this project), including:
`ros2_control`, `ros2_controllers`, `hardware_interface`, `controller_manager`, `xacro`, and `robot_state_publisher`.

From the workspace root:

```bash
source /opt/ros/kilted/setup.bash
cd ~/ros2_control_ws
colcon build --packages-select tt_motor_control
source install/setup.bash
```

## Flash Arduino

Open `arduino/tt_motor_firmware.ino` in the Arduino IDE, select Arduino Uno, verify the pin mapping and limits, then upload it.

Close the Arduino Serial Monitor before launching ROS 2 because only one process can normally own the serial port.

## Launch

```bash
ros2 launch tt_motor_control robot.launch.py
```

Optional port override:

```bash
ros2 launch tt_motor_control robot.launch.py serial_port:=/dev/ttyACM0
```

## Send a Python trajectory

In another sourced terminal:

```bash
ros2 run tt_motor_control send_trajectory.py --sequence small_test
```

Or:

```bash
ros2 run tt_motor_control send_trajectory.py --sequence sweep
```

## Inspect

```bash
ros2 control list_hardware_components
ros2 control list_controllers
ros2 topic echo /joint_states
ros2 action list
```

## Serial protocol

The C++ plugin sends:
- `P <target_count_motor1> <target_count_motor2>\n`
- `S\n`

The Arduino sends:
- `F,<position1>,<position2>,<velocity1_counts_s>,<velocity2_counts_s>\n`

The C++ plugin converts counts to radians and counts/s to rad/s.

## Safety and first test

- First test with the motors mechanically unloaded and the motor supply disconnected while checking ROS startup and encoder feedback.
- Verify encoder direction and count scale before closed-loop movement.
- Set `MIN_COUNT_*`, `MAX_COUNT_*` in the Arduino sketch to agree with the joint range in the Xacro.
- Confirm each motor's direction. If positive joint commands move the wrong way, reverse the motor wires or invert the encoder sign consistently.
- The initial PD gains are starting values only and must be tuned carefully.
- Add physical limit switches and a hardwired motor-power emergency stop for any mechanism that could injure someone or damage equipment.
