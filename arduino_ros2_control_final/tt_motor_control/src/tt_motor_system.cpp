#include "tt_motor_control/tt_motor_system.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <sstream>
#include <string>
#include <termios.h>
#include <unistd.h>
#include <fcntl.h>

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

  // Store values from the <hardware><param .../></hardware> block in the URDF.
  const auto & hw_params = params.hardware_info.hardware_parameters;

  if (hw_params.count("serial_port")) {
    serial_port_ = hw_params.at("serial_port");
  }
  if (hw_params.count("baud_rate")) {
    baud_rate_ = std::stoi(hw_params.at("baud_rate"));
  }
  if (hw_params.count("counts_per_revolution")) {
    counts_per_revolution_ = std::stod(hw_params.at("counts_per_revolution"));
  }
  if (hw_params.count("motor1_min")) {
    min_position_1_ = std::stod(hw_params.at("motor1_min"));
  }
  if (hw_params.count("motor1_max")) {
    max_position_1_ = std::stod(hw_params.at("motor1_max"));
  }
  if (hw_params.count("motor2_min")) {
    min_position_2_ = std::stod(hw_params.at("motor2_min"));
  }
  if (hw_params.count("motor2_max")) {
    max_position_2_ = std::stod(hw_params.at("motor2_max"));
  }

  if (counts_per_revolution_ <= 0.0 || baud_rate_ <= 0 ||
      min_position_1_ >= max_position_1_ || min_position_2_ >= max_position_2_) {
    RCLCPP_ERROR(rclcpp::get_logger("TTMotorSystem"), "Invalid hardware parameters.");
    return CallbackReturn::ERROR;
  }

  if (params.hardware_info.joints.size() != 2) {
    RCLCPP_ERROR(rclcpp::get_logger("TTMotorSystem"),
      "This hardware interface expects exactly two joints.");
    return CallbackReturn::ERROR;
  }

  for (const auto & joint : params.hardware_info.joints) {
    if (joint.command_interfaces.size() != 1 ||
        joint.command_interfaces[0].name != hardware_interface::HW_IF_POSITION) {
      RCLCPP_ERROR(rclcpp::get_logger("TTMotorSystem"),
        "Each joint must export exactly one position command interface.");
      return CallbackReturn::ERROR;
    }
  }

  RCLCPP_INFO(rclcpp::get_logger("TTMotorSystem"),
    "Initialized. Port=%s baud=%d counts/rev=%.2f",
    serial_port_.c_str(), baud_rate_, counts_per_revolution_);
  return CallbackReturn::SUCCESS;
}

CallbackReturn TTMotorSystem::on_configure(const rclcpp_lifecycle::State &)
{
  if (!open_serial()) {
    RCLCPP_ERROR(rclcpp::get_logger("TTMotorSystem"),
      "Could not open serial device %s", serial_port_.c_str());
    return CallbackReturn::ERROR;
  }

  receive_buffer_.clear();
  have_feedback_ = false;
  last_sent_target_1_ = 1.0e100;
  last_sent_target_2_ = 1.0e100;
  RCLCPP_INFO(rclcpp::get_logger("TTMotorSystem"), "Serial connection configured.");
  return CallbackReturn::SUCCESS;
}


CallbackReturn TTMotorSystem::on_activate(const rclcpp_lifecycle::State &)
{
  if (serial_fd_ < 0) {
    return CallbackReturn::ERROR;
  }

  // Wait for valid encoder feedback from the Arduino Nano.
  for (int i = 0; i < 300 && !have_feedback_; ++i) {
    read_serial_lines();
    usleep(10000);
  }

  if (!have_feedback_) {
    RCLCPP_ERROR(rclcpp::get_logger("TTMotorSystem"),
      "No valid Nano feedback received. Check firmware, wiring, and serial settings.");
    return CallbackReturn::ERROR;
  }

  if (info_.joints.size() != 2) {
    RCLCPP_ERROR(rclcpp::get_logger("TTMotorSystem"),
      "Expected exactly two joints during activation.");
    return CallbackReturn::ERROR;
  }

  // Initialize position commands to the actual measured positions.
  // This prevents NaN commands during the first controller-manager write cycle.
  const auto & j1 = info_.joints[0].name;
  const auto & j2 = info_.joints[1].name;

  set_command(
    j1 + "/" + hardware_interface::HW_IF_POSITION,
    position_1_);

  set_command(
    j2 + "/" + hardware_interface::HW_IF_POSITION,
    position_2_);

  // Reset command transmission tracking.
  last_sent_target_1_ = 1.0e100;
  last_sent_target_2_ = 1.0e100;
  last_command_time_ = std::chrono::steady_clock::now();

  RCLCPP_INFO(rclcpp::get_logger("TTMotorSystem"),
    "Hardware activated. Initial positions: motor1=%.4f rad, motor2=%.4f rad",
    position_1_, position_2_);

  return CallbackReturn::SUCCESS;
}


CallbackReturn TTMotorSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  stop_motors();
  RCLCPP_INFO(rclcpp::get_logger("TTMotorSystem"), "Hardware deactivated.");
  return CallbackReturn::SUCCESS;
}

ReturnType TTMotorSystem::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (serial_fd_ < 0) {
    return ReturnType::ERROR;
  }

  read_serial_lines();

  const double p1 = position_1_;
  const double p2 = position_2_;
  const double v1 = velocity_1_;
  const double v2 = velocity_2_;

  // Kilted's default interface export uses the interface names declared in the URDF.
  // Joint state values are updated by their fully-qualified interface names.
  const auto & joints = info_.joints;
  if (joints.size() != 2) {
    return ReturnType::ERROR;
  }

  set_state(joints[0].name + "/" + hardware_interface::HW_IF_POSITION, p1);
  set_state(joints[0].name + "/" + hardware_interface::HW_IF_VELOCITY, v1);
  set_state(joints[1].name + "/" + hardware_interface::HW_IF_POSITION, p2);
  set_state(joints[1].name + "/" + hardware_interface::HW_IF_VELOCITY, v2);

  return ReturnType::OK;
}

ReturnType TTMotorSystem::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (serial_fd_ < 0 || info_.joints.size() != 2) {
    return ReturnType::ERROR;
  }

  const auto & j1 = info_.joints[0].name;
  const auto & j2 = info_.joints[1].name;

  double target_1 = get_command(j1 + "/" + hardware_interface::HW_IF_POSITION);
  double target_2 = get_command(j2 + "/" + hardware_interface::HW_IF_POSITION);

  if (!std::isfinite(target_1) || !std::isfinite(target_2)) {
    RCLCPP_ERROR(rclcpp::get_logger("TTMotorSystem"),
      "Non-finite position command rejected.");
    return ReturnType::ERROR;
  }

  // Software safety clamp. Set matching limits in the URDF and Arduino firmware.
  target_1 = std::clamp(target_1, min_position_1_, max_position_1_);
  target_2 = std::clamp(target_2, min_position_2_, max_position_2_);

  const double counts_per_rad = counts_per_revolution_ / (2.0 * M_PI);
  const long count_1 = std::lround(target_1 * counts_per_rad);
  const long count_2 = std::lround(target_2 * counts_per_rad);

  const auto now = std::chrono::steady_clock::now();
  const auto elapsed_ms =
    std::chrono::duration_cast<std::chrono::milliseconds>(now - last_command_time_).count();

  // Refresh at 10 Hz so the Arduino's serial watchdog remains satisfied.
  if (count_1 != static_cast<long>(last_sent_target_1_) ||
      count_2 != static_cast<long>(last_sent_target_2_) || elapsed_ms >= 100) {
    std::ostringstream command;
    command << "P " << count_1 << " " << count_2 << "\n";
    if (!write_line(command.str())) {
      return ReturnType::ERROR;
    }
    last_sent_target_1_ = static_cast<double>(count_1);
    last_sent_target_2_ = static_cast<double>(count_2);
    last_command_time_ = now;
  }

  return ReturnType::OK;
}

bool TTMotorSystem::open_serial()
{
  serial_fd_ = ::open(serial_port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (serial_fd_ < 0) {
    RCLCPP_ERROR(rclcpp::get_logger("TTMotorSystem"),
      "open(%s) failed: %s", serial_port_.c_str(), std::strerror(errno));
    return false;
  }

  termios tty{};
  if (tcgetattr(serial_fd_, &tty) != 0) {
    close_serial();
    return false;
  }

  cfmakeraw(&tty);
  speed_t speed = B115200;
  switch (baud_rate_) {
    case 9600: speed = B9600; break;
    case 19200: speed = B19200; break;
    case 38400: speed = B38400; break;
    case 57600: speed = B57600; break;
    case 115200: speed = B115200; break;
    default:
      RCLCPP_ERROR(rclcpp::get_logger("TTMotorSystem"),
        "Unsupported baud rate %d. Supported: 9600,19200,38400,57600,115200.", baud_rate_);
      close_serial();
      return false;
  }

  cfsetispeed(&tty, speed);
  cfsetospeed(&tty, speed);
  tty.c_cflag |= (CLOCAL | CREAD);
  tty.c_cflag &= ~CSTOPB;
  tty.c_cflag &= ~PARENB;
  tty.c_cflag &= ~CSIZE;
  tty.c_cflag |= CS8;
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;

  if (tcsetattr(serial_fd_, TCSANOW, &tty) != 0) {
    close_serial();
    return false;
  }
  tcflush(serial_fd_, TCIOFLUSH);
  return true;
}

void TTMotorSystem::close_serial()
{
  if (serial_fd_ >= 0) {
    ::close(serial_fd_);
    serial_fd_ = -1;
  }
}

bool TTMotorSystem::write_line(const std::string & line)
{
  if (serial_fd_ < 0) {
    return false;
  }
  const char * data = line.data();
  size_t remaining = line.size();
  while (remaining > 0) {
    const ssize_t written = ::write(serial_fd_, data, remaining);
    if (written < 0) {
      if (errno == EAGAIN || errno == EINTR) {
        usleep(1000);
        continue;
      }
      RCLCPP_ERROR(rclcpp::get_logger("TTMotorSystem"),
        "Serial write failed: %s", std::strerror(errno));
      return false;
    }
    data += written;
    remaining -= static_cast<size_t>(written);
  }
  return true;
}

void TTMotorSystem::read_serial_lines()
{
  if (serial_fd_ < 0) {
    return;
  }

  char buffer[256];
  while (true) {
    const ssize_t n = ::read(serial_fd_, buffer, sizeof(buffer));
    if (n > 0) {
      receive_buffer_.append(buffer, static_cast<size_t>(n));
      size_t newline = 0;
      while ((newline = receive_buffer_.find('\n')) != std::string::npos) {
        std::string line = receive_buffer_.substr(0, newline);
        receive_buffer_.erase(0, newline + 1);
        if (!line.empty() && line.back() == '\r') {
          line.pop_back();
        }
        parse_feedback(line);
      }
      if (receive_buffer_.size() > 1024) {
        receive_buffer_.clear();
      }
    } else {
      if (n < 0 && errno != EAGAIN && errno != EINTR) {
        RCLCPP_ERROR(rclcpp::get_logger("TTMotorSystem"),
          "Serial read failed: %s", std::strerror(errno));
      }
      break;
    }
  }
}

bool TTMotorSystem::parse_feedback(const std::string & line)
{
  if (line.rfind("F,", 0) != 0) {
    return false;
  }

  std::stringstream stream(line.substr(2));
  std::string field;
  long p1 = 0, p2 = 0;
  double v1 = 0.0, v2 = 0.0;

  try {
    if (!std::getline(stream, field, ',')) return false;
    p1 = std::stol(field);
    if (!std::getline(stream, field, ',')) return false;
    p2 = std::stol(field);
    if (!std::getline(stream, field, ',')) return false;
    v1 = std::stod(field);
    if (!std::getline(stream, field, ',')) return false;
    v2 = std::stod(field);
  } catch (...) {
    return false;
  }

  const double radians_per_count = (2.0 * M_PI) / counts_per_revolution_;
  position_1_ = static_cast<double>(p1) * radians_per_count;
  position_2_ = static_cast<double>(p2) * radians_per_count;
  velocity_1_ = v1 * radians_per_count;
  velocity_2_ = v2 * radians_per_count;
  have_feedback_ = true;
  return true;
}

void TTMotorSystem::stop_motors()
{
  if (serial_fd_ >= 0) {
    write_line("S\n");
  }
}

}  // namespace tt_motor_control

PLUGINLIB_EXPORT_CLASS(
  tt_motor_control::TTMotorSystem, hardware_interface::SystemInterface)
