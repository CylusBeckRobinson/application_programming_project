# TT Motor Control (ROS 2 Kilted) — Arduino Nano + DRV8833

This package contains:
- A C++ `ros2_control` `SystemInterface` plugin.
- Arduino Nano (ATmega328P) firmware for two TT encoder motors through a DRV8833 dual H-bridge.
- A two-joint URDF/Xacro model and position limits.
- `joint_state_broadcaster` and `joint_trajectory_controller` configuration.
- Python trajectory/action tools and live CSV plotting.

> **Driver identification:** This version assumes the motor-driver IC/module is **DRV8833** (not “DRV3833”). Check the exact part marking on your board before wiring. The driver is a dual H-bridge: one bridge per brushed DC motor.

## Important assumptions to verify before powering motors

1. The encoder scale is initially set to **576 counts per output-shaft revolution**. Verify by rotating the output shaft exactly one revolution and comparing the reported count change. Gearbox and encoder variants can differ.
2. The example mechanical range is **-90 to +90 degrees**. Change it in the Xacro and the Arduino `MIN_COUNT_*` / `MAX_COUNT_*` constants to match the actual mechanism.
3. The firmware pin map below is for a classic **5 V Arduino Nano using the ATmega328P**. Nano Every and other Nano variants have different MCU pin-register behavior and are not covered by this sketch.
4. The DRV8833 VM operating range is **2.7–10.8 V**. Confirm the supply and the motor's stall current are within the exact breakout board's limits. Current capability varies by package and carrier-board thermal design. Do not assume every small DRV8833 breakout can continuously deliver the IC's headline peak current.
5. Current and motor-supply voltage are **not measured or published** by this firmware. The logger currently records joint position, velocity, differentiated acceleration, and any effort field published by `/joint_states`.
6. Software position limits are not a replacement for physical limit switches, guards, or a hardwired emergency stop.

## Wiring

### Arduino Nano to DRV8833 logic pins

| Function | Arduino Nano pin | DRV8833 pin |
|---|---:|---|
| Motor 1 direction/PWM input 1 | D9 (PWM) | AIN1 |
| Motor 1 direction input 2 | D8 | AIN2 |
| Motor 2 direction/PWM input 1 | D10 (PWM) | BIN1 |
| Motor 2 direction input 2 | D12 | BIN2 |
| Driver enable/sleep | D7 | nSLEEP |
| Encoder 1 channel A | D2 | Motor 1 encoder A |
| Encoder 1 channel B | D4 | Motor 1 encoder B |
| Encoder 2 channel A | D3 | Motor 2 encoder A |
| Encoder 2 channel B | D5 | Motor 2 encoder B |

The firmware uses the DRV8833 input pairs directly: it applies PWM to one input and holds the other low to select direction. At zero command both inputs are low (coast). It does **not** use L298N enable pins or separate motor-driver direction wiring.

### Motor power and grounds

- DRV8833 `AOUT1/AOUT2` -> the two terminals of TT motor 1.
- DRV8833 `BOUT1/BOUT2` -> the two terminals of TT motor 2.
- External motor supply positive -> `VM` on the DRV8833 carrier.
- External motor supply negative -> DRV8833 `GND`.
- Arduino `GND` -> the same common ground.
- Arduino logic is powered from USB; do not connect the motor supply to the Nano 5 V pin.
- Connect the motor encoder VCC to the encoder's supported logic supply (typically Nano 5 V for the supplied 5 V-compatible encoder), encoder GND to common ground, and A/B to the pins above.
- Do not connect motor terminals to Nano GPIO pins.
- Check your carrier board's own pin labels and schematic: breakout layouts are not standardized. Leave `nFAULT` and current-sense pins wired according to the carrier documentation; this firmware does not read them.

**Important nSLEEP note:** D7 drives `nSLEEP`. The sketch holds it low during startup and after a stop/watchdog timeout, and raises it before motion. Do not tie nSLEEP to the motor supply. The TI IC's nSLEEP input has a low-voltage clamp; follow the carrier's recommended wiring if you use a pull-up.

## Build

Install the required ROS packages for ROS 2 Kilted, including:
`ros2_control`, `ros2_controllers`, `hardware_interface`, `controller_manager`, `xacro`, and `robot_state_publisher`.

From the workspace root:

```bash
source /opt/ros/kilted/setup.bash
cd ~/ros2_control_ws
colcon build --packages-select tt_motor_control
source install/setup.bash
```

## Flash the Arduino Nano

1. Open `arduino/tt_motor_firmware.ino` in the Arduino IDE.
2. Select **Arduino Nano** and the correct processor/bootloader option for your Nano clone (for many classic clones this is `ATmega328P (Old Bootloader)`; use the option that matches your board).
3. Select the correct serial port and upload.
4. Close Arduino Serial Monitor before launching ROS 2 because only one process can normally own the serial port.

## Launch

```bash
ros2 launch tt_motor_control robot.launch.py
```

Override the serial port if your Nano appears as `/dev/ttyUSB0` rather than `/dev/ttyACM0`:

```bash
ros2 launch tt_motor_control robot.launch.py serial_port:=/dev/ttyUSB0
```

The package default remains `/dev/ttyUSB0`; the correct port depends on the Nano's USB-serial interface and host setup.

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

The C++ plugin and Arduino firmware retain the same serial protocol:
- ROS 2 sends `P <target_count_motor1> <target_count_motor2>\n`
- ROS 2 sends `S\n` to stop.
- Arduino sends `F,<position1>,<position2>,<velocity1_counts_s>,<velocity2_counts_s>\n`

The C++ plugin converts encoder counts and counts/s to radians and rad/s. The serial protocol and ROS 2 trajectory interface did not need to change for the new driver.

## Live plotting and CSV logging

The `live_logger.py` node subscribes to `/joint_states`, plots both joints' position, velocity, and calculated angular acceleration, and writes each received sample to a CSV file. Acceleration is estimated by differentiating consecutive velocity samples. The CSV also includes the `effort` field when the message provides it.

Install the plotting dependency if needed:

```bash
sudo apt update
sudo apt install python3-matplotlib
```

In a new terminal, source ROS and the workspace, then run:

```bash
source /opt/ros/kilted/setup.bash
source ~/ros2_control_ws/install/setup.bash
ros2 run tt_motor_control live_logger.py
```

By default, logs are saved in a `logs/` directory under the current working directory, with a date/time in the filename. You can choose a specific path:

```bash
ros2 run tt_motor_control live_logger.py --output ~/motor_logs/test_run.csv
```

If your URDF uses different joint names, specify them:

```bash
ros2 run tt_motor_control live_logger.py --joint1 motor1_joint --joint2 motor2_joint
```

Close the plot window or press Ctrl+C in the terminal to stop. The logger flushes each CSV row as it is received. Angular acceleration is a numerical estimate and may be noisy; filtering can be added if required. Current and voltage are not logged because the firmware does not measure or publish them.

## Safety and first test

- First test with the motors mechanically unloaded and the motor supply disconnected while checking ROS startup and encoder feedback.
- Then test with motor power connected but wheels/linkage unloaded, at a conservative supply voltage and low PWM.
- Verify encoder direction and count scale before closed-loop movement.
- Set `MIN_COUNT_*`, `MAX_COUNT_*` in the Arduino sketch to agree with the joint range in the Xacro.
- Confirm each motor's direction. If positive joint commands move the wrong way, reverse that motor's leads or invert its encoder sign consistently.
- The initial PD gains and minimum PWM are starting values only and must be tuned carefully.
- Check the DRV8833 carrier's continuous current and thermal limits against each motor's stall current. Add physical limit switches and a hardwired motor-power emergency stop for any mechanism that could injure someone or damage equipment.

## What changed in this hardware revision

- Replaced the L298N-style `ENA/IN1/IN2` and `ENB/IN3/IN4` pin model with the DRV8833 `AIN1/AIN2` and `BIN1/BIN2` input pairs.
- Added an Arduino-controlled `nSLEEP` line so the driver is asleep during startup and after stop/watchdog events.
- Kept the encoder pin-change interrupt scheme, serial message format, C++ ros2_control plugin, URDF, controller configuration, trajectory scripts, and live logger intact.
