
#include "tt_motor_control/tt_motor_system.hpp"

#include <algorithm>
#include <cmath>
#include <string>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace tt_motor_control
{

using CallbackReturn = hardware_interface::CallbackReturn;
using ReturnType = hardware_interface::return_type;

CallbackReturn TTMotorSystem::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  const auto & hw = params.hardware_info.hardware_parameters;

  const auto read_parameter =
    [&hw](const std::string & key, double & value) {
      const auto it = hw.find(key);

      if (it != hw.end()) {
        value = std::stod(it->second);
      }
    };

  // Read the same limits defined in the URDF.
  read_parameter("motor1_min", min_position_1_);
  read_parameter("motor1_max", max_position_1_);

  read_parameter("motor2_min", min_position_2_);
  read_parameter("motor2_max", max_position_2_);

  // Read simulation parameters.
  read_parameter("natural_frequency", natural_frequency_);
  read_parameter("damping_ratio", damping_ratio_);
  read_parameter("max_velocity", max_velocity_);
  read_parameter("max_acceleration", max_acceleration_);

  // Validate joint limits.
  if (!std::isfinite(min_position_1_) ||
      !std::isfinite(max_position_1_) ||
      !std::isfinite(min_position_2_) ||
      !std::isfinite(max_position_2_) ||
      min_position_1_ >= max_position_1_ ||
      min_position_2_ >= max_position_2_) {

    RCLCPP_ERROR(
      rclcpp::get_logger("TTMotorSystem"),
      "Invalid joint position limits.");

    return CallbackReturn::ERROR;
  }

  // Validate simulation parameters.
  if (!std::isfinite(natural_frequency_) ||
      !std::isfinite(damping_ratio_) ||
      !std::isfinite(max_velocity_) ||
      !std::isfinite(max_acceleration_) ||
      natural_frequency_ <= 0.0 ||
      damping_ratio_ < 0.0 ||
      max_velocity_ <= 0.0 ||
      max_acceleration_ <= 0.0) {

    RCLCPP_ERROR(
      rclcpp::get_logger("TTMotorSystem"),
      "Invalid simulation dynamics parameters.");

    return CallbackReturn::ERROR;
  }

  // This simulation expects exactly two joints.
  if (params.hardware_info.joints.size() != 2) {
    RCLCPP_ERROR(
      rclcpp::get_logger("TTMotorSystem"),
      "Expected exactly two simulated joints.");

    return CallbackReturn::ERROR;
  }

  // Validate joint names and interfaces.
  const auto & joint1 = params.hardware_info.joints[0];
  const auto & joint2 = params.hardware_info.joints[1];

  if (joint1.name != "motor1_joint" ||
      joint2.name != "motor2_joint") {

    RCLCPP_ERROR(
      rclcpp::get_logger("TTMotorSystem"),
      "Expected joints motor1_joint followed by motor2_joint.");

    return CallbackReturn::ERROR;
  }

  for (const auto & joint : params.hardware_info.joints) {

    if (joint.command_interfaces.size() != 1 ||
        joint.command_interfaces[0].name != hardware_interface::HW_IF_POSITION) {

      RCLCPP_ERROR(
        rclcpp::get_logger("TTMotorSystem"),
        "Each joint must have one position command interface.");

      return CallbackReturn::ERROR;
    }

    if (joint.state_interfaces.size() != 2) {
      RCLCPP_ERROR(
        rclcpp::get_logger("TTMotorSystem"),
        "Each joint must have position and velocity state interfaces.");

      return CallbackReturn::ERROR;
    }
  }

  RCLCPP_INFO(
    rclcpp::get_logger("TTMotorSystem"),
    "Two-joint simulation initialized.");

  RCLCPP_INFO(
    rclcpp::get_logger("TTMotorSystem"),
    "Motor 1 limits: [%.2f, %.2f] rad",
    min_position_1_, max_position_1_);

  RCLCPP_INFO(
    rclcpp::get_logger("TTMotorSystem"),
    "Motor 2 limits: [%.2f, %.2f] rad",
    min_position_2_, max_position_2_);

  RCLCPP_INFO(
    rclcpp::get_logger("TTMotorSystem"),
    "Dynamics: wn=%.2f, zeta=%.2f, vmax=%.2f, amax=%.2f",
    natural_frequency_,
    damping_ratio_,
    max_velocity_,
    max_acceleration_);

  return CallbackReturn::SUCCESS;
}


CallbackReturn TTMotorSystem::on_configure(
  const rclcpp_lifecycle::State &)
{
  // Both initial positions are inside their permitted ranges.
  position_1_ = 0.0;
  position_2_ = 0.0;

  velocity_1_ = 0.0;
  velocity_2_ = 0.0;

  target_1_ = position_1_;
  target_2_ = position_2_;

  RCLCPP_INFO(
    rclcpp::get_logger("TTMotorSystem"),
    "Simulation configured. Initial positions: motor1=0.0, motor2=0.0 rad.");

  return CallbackReturn::SUCCESS;
}


CallbackReturn TTMotorSystem::on_activate(
  const rclcpp_lifecycle::State &)
{
  if (info_.joints.size() != 2) {
    return CallbackReturn::ERROR;
  }

  target_1_ = position_1_;
  target_2_ = position_2_;

  set_command(
    info_.joints[0].name + "/" + hardware_interface::HW_IF_POSITION,
    position_1_);

  set_command(
    info_.joints[1].name + "/" + hardware_interface::HW_IF_POSITION,
    position_2_);

  RCLCPP_INFO(
    rclcpp::get_logger("TTMotorSystem"),
    "Simulated motors activated.");

  return CallbackReturn::SUCCESS;
}


CallbackReturn TTMotorSystem::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  // Hold the current position when deactivated.
  target_1_ = position_1_;
  target_2_ = position_2_;

  velocity_1_ = 0.0;
  velocity_2_ = 0.0;

  RCLCPP_INFO(
    rclcpp::get_logger("TTMotorSystem"),
    "Simulated motors deactivated.");

  return CallbackReturn::SUCCESS;
}


ReturnType TTMotorSystem::read(
  const rclcpp::Time &,
  const rclcpp::Duration & period)
{
  const double dt = period.seconds();

  if (dt > 0.0 && std::isfinite(dt)) {

    // Update both simulated motors.
    simulate_motor(
      target_1_,
      dt,
      min_position_1_,
      max_position_1_,
      position_1_,
      velocity_1_);

    simulate_motor(
      target_2_,
      dt,
      min_position_2_,
      max_position_2_,
      position_2_,
      velocity_2_);
  }

  if (info_.joints.size() != 2) {
    return ReturnType::ERROR;
  }

  // Publish simulated position feedback.
  set_state(
    info_.joints[0].name + "/" + hardware_interface::HW_IF_POSITION,
    position_1_);

  set_state(
    info_.joints[0].name + "/" + hardware_interface::HW_IF_VELOCITY,
    velocity_1_);

  set_state(
    info_.joints[1].name + "/" + hardware_interface::HW_IF_POSITION,
    position_2_);

  set_state(
    info_.joints[1].name + "/" + hardware_interface::HW_IF_VELOCITY,
    velocity_2_);

  return ReturnType::OK;
}


ReturnType TTMotorSystem::write(
  const rclcpp::Time &,
  const rclcpp::Duration &)
{
  if (info_.joints.size() != 2) {
    return ReturnType::ERROR;
  }

  const double command_1 = get_command(
    info_.joints[0].name + "/" + hardware_interface::HW_IF_POSITION);

  const double command_2 = get_command(
    info_.joints[1].name + "/" + hardware_interface::HW_IF_POSITION);

  if (!std::isfinite(command_1) || !std::isfinite(command_2)) {
    RCLCPP_ERROR(
      rclcpp::get_logger("TTMotorSystem"),
      "Non-finite position command rejected.");

    return ReturnType::ERROR;
  }

  // Enforce each motor's own position limits.
  target_1_ = std::clamp(
    command_1,
    min_position_1_,
    max_position_1_);

  target_2_ = std::clamp(
    command_2,
    min_position_2_,
    max_position_2_);

  return ReturnType::OK;
}


void TTMotorSystem::simulate_motor(
  double target,
  double dt,
  double min_position,
  double max_position,
  double & position,
  double & velocity)
{
  // Damped second-order position response:
  //
  // x_ddot = wn^2 * (target - x) - 2*zeta*wn*x_dot

  const double wn2 = natural_frequency_ * natural_frequency_;

  double acceleration =
    wn2 * (target - position) -
    2.0 * damping_ratio_ * natural_frequency_ * velocity;

  acceleration = std::clamp(
    acceleration,
    -max_acceleration_,
    max_acceleration_);

  const double previous_position = position;

  // Integrate acceleration to obtain velocity.
  velocity += acceleration * dt;

  velocity = std::clamp(
    velocity,
    -max_velocity_,
    max_velocity_);

  // Integrate velocity to obtain position.
  position += velocity * dt;

  // Enforce hard position limits.
  if (position <= min_position) {
    position = min_position;
    velocity = 0.0;
  }

  if (position >= max_position) {
    position = max_position;
    velocity = 0.0;
  }

  // Prevent the simulated motor from overshooting its target.
  if ((target - previous_position) * (target - position) < 0.0) {
    position = target;
    velocity = 0.0;
  }

  // Final safety clamp.
  position = std::clamp(
    position,
    min_position,
    max_position);
}


}  // namespace tt_motor_control


PLUGINLIB_EXPORT_CLASS(
  tt_motor_control::TTMotorSystem,
  hardware_interface::SystemInterface)
