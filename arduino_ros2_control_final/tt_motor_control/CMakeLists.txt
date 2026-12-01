cmake_minimum_required(VERSION 3.16)
project(tt_motor_control)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

add_library(tt_motor_system SHARED
  src/tt_motor_system.cpp
)
target_compile_features(tt_motor_system PUBLIC cxx_std_17)
target_include_directories(tt_motor_system PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(tt_motor_system
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

pluginlib_export_plugin_description_file(
  hardware_interface tt_motor_control_hardware.xml
)

install(TARGETS tt_motor_system
  EXPORT export_tt_motor_system
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config urdf launch DESTINATION share/${PROJECT_NAME})
install(FILES tt_motor_control_hardware.xml DESTINATION share/${PROJECT_NAME})

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/send_trajectory.py
  scripts/live_logger.py
  scripts/motor_experiments.py
  scripts/sweep_test.py
  scripts/step_test.py
  scripts/sinusoidal_test.py
  scripts/alternating_test.py
  scripts/zero.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_libraries(tt_motor_system)
ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle)

ament_package()
