Link to Presentation: https://docs.google.com/presentation/d/1CdJlIOiw46ZdqEkNWFyErDxgaOfHe7BlIRZRfvFlQBY/edit?slide=id.h4f9ed596d4485dc2_1_83#slide=id.h4f9ed596d4485dc2_1_83  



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
