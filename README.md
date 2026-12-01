Link to Presentation: https://docs.google.com/presentation/d/1CdJlIOiw46ZdqEkNWFyErDxgaOfHe7BlIRZRfvFlQBY/edit?slide=id.h4f9ed596d4485dc2_1_83#slide=id.h4f9ed596d4485dc2_1_83  

This project will allow the user to detect and determine were random jerk's in a robotic leg are from. This project is made up of a simple leg modeled off of the OSL robotic leg and the accompanying software. Below the the instructions for the software and the hardware. 

Software. 

For this project, you will also need to have Ubuntu and ROS2 installed and working on your laptop. Below is a link to the instructions to install Ubuntu and ROS2. 
Ubuntu: https://ubuntu.com/desktop/docs/en/latest/tutorial/install-ubuntu-desktop/ 

ROS2: https://docs.ros.org/en/lyrical/index.html 

This project requires a lot of different packages to run. Below This is what to paste for launching things.

# Terminal 1 (for robot)
# source /opt/ros/kilted/setup.bash
# source ~/ros2_control_ws/install/setup.bash

# ros2 launch tt_motor_control robot.launch.py

# Terminal 2 (for experiments)
# source /opt/ros/kilted/setup.bash
# source ~/ros2_control_ws/install/setup.bash
# ros2 run tt_motor_control motor_experiments.py



# Terminal 3 (for logger)
# source /opt/ros/kilted/setup.bash
# source ~/ros2_control_ws/install/setup.bash

# ros2 run tt_motor_control live_logger.py

Hardware. 

Electronic components - Bench power supply, Arduino Nano, Adafruit DRV8833 Motor Driver Breakout Board, 2 SazkJere TT Encoder Motors from Amazon. Assorted wires and prototype PCB.

Wiring diagram:
<img width="1758" height="1190" alt="image" src="https://github.com/user-attachments/assets/ec88ed84-f820-48e7-a884-fc9dbd3ce693" />

Non-electronic components - 
The links and wooden stand were made from a sheet of 1/4 inch plywood 12x24 inches.
Fasteners required: 4 M3x30mm screws, 4 M3 nuts, 2 M2x20mm screws and 2 M2 nuts (wire was used for our prototype instead of M2 screws because we could not find screws long enough).
