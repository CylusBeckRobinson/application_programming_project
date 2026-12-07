
#ifndef TT_MOTOR_CONTROL__TT_MOTOR_SYSTEM_HPP_
#define TT_MOTOR_CONTROL__TT_MOTOR_SYSTEM_HPP_

#include "hardware_interface/system_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace tt_motor_control
{

class TTMotorSystem final : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(TTMotorSystem)

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

private:
  void simulate_motor(
    double target,
    double dt,
    double min_position,
    double max_position,
    double & position,
    double & velocity);

  // Motor 1 limits: -0.45 to 2.25 rad
  double min_position_1_{-0.45};
  double max_position_1_{2.25};

  // Motor 2 limits: 0.00 to 2.40 rad
  double min_position_2_{0.0};
  double max_position_2_{2.40};

  // Simulated motor dynamics
  double natural_frequency_{5.0};
  double damping_ratio_{0.8};
  double max_velocity_{1.5};
  double max_acceleration_{8.0};

  // Simulated feedback states
  double position_1_{0.0};
  double position_2_{0.0};

  double velocity_1_{0.0};
  double velocity_2_{0.0};

  // Commanded target positions
  double target_1_{0.0};
  double target_2_{0.0};
};

}  // namespace tt_motor_control

#endif  // TT_MOTOR_CONTROL__TT_MOTOR_SYSTEM_HPP_
