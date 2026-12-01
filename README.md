Link to Presentation: https://docs.google.com/presentation/d/1CdJlIOiw46ZdqEkNWFyErDxgaOfHe7BlIRZRfvFlQBY/edit?slide=id.h4f9ed596d4485dc2_1_83#slide=id.h4f9ed596d4485dc2_1_83 

This is what to paste for launching things.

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
