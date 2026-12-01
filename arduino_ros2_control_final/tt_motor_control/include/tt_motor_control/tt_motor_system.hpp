#ifndef TT_MOTOR_CONTROL__TT_MOTOR_SYSTEM_HPP_
#define TT_MOTOR_CONTROL__TT_MOTOR_SYSTEM_HPP_

#include <chrono>
#include <string>
#include <vector>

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
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  bool open_serial();
  void close_serial();
  bool write_line(const std::string & line);
  void read_serial_lines();
  bool parse_feedback(const std::string & line);
  void stop_motors();

  int serial_fd_{-1};
  std::string serial_port_{"/dev/ttyUSB0"};
  int baud_rate_{115200};

  double counts_per_revolution_{576.0};
  double min_position_1_{-1.57079632679};
  double max_position_1_{1.57079632679};
  double min_position_2_{-1.57079632679};
  double max_position_2_{1.57079632679};

  double position_1_{0.0};
  double position_2_{0.0};
  double velocity_1_{0.0};
  double velocity_2_{0.0};

  double last_sent_target_1_{1.0e100};
  double last_sent_target_2_{1.0e100};

  std::string receive_buffer_;
  std::chrono::steady_clock::time_point last_command_time_{};
  bool have_feedback_{false};
};

}  // namespace tt_motor_control

#endif  // TT_MOTOR_CONTROL__TT_MOTOR_SYSTEM_HPP_
