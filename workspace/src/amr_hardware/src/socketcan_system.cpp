#include "amr_hardware/socketcan_system.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace amr_hardware
{

namespace
{
int64_t now_steady_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch())
    .count();
}

int16_t rad_s_to_mrad_s(double rad_s)
{
  double mrad = std::round(rad_s * 1000.0);
  mrad = std::clamp(mrad, -32767.0, 32767.0);
  return static_cast<int16_t>(mrad);
}
}  // namespace

SocketCanSystemInterface::~SocketCanSystemInterface()
{
  stop_diag_thread();
  can_.close();
}

hardware_interface::CallbackReturn SocketCanSystemInterface::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (info_.joints.size() != 2) {
    RCLCPP_ERROR(
      rclcpp::get_logger("SocketCanSystemInterface"),
      "Expected 2 wheel joints (left, right), got %zu", info_.joints.size());
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (info_.hardware_parameters.count("can_interface")) {
    can_interface_ = info_.hardware_parameters.at("can_interface");
  }
  if (info_.hardware_parameters.count("can_timeout_ms")) {
    can_timeout_ms_ = std::stoi(info_.hardware_parameters.at("can_timeout_ms"));
  }

  hw_positions_.assign(info_.joints.size(), 0.0);
  hw_velocities_.assign(info_.joints.size(), 0.0);
  hw_commands_.assign(info_.joints.size(), 0.0);

  for (const auto & joint : info_.joints) {
    if (joint.command_interfaces.size() != 1 ||
      joint.command_interfaces[0].name != hardware_interface::HW_IF_VELOCITY)
    {
      RCLCPP_ERROR(
        rclcpp::get_logger("SocketCanSystemInterface"),
        "Joint '%s' must have exactly 1 velocity command interface.", joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
    if (joint.state_interfaces.size() != 2) {
      RCLCPP_ERROR(
        rclcpp::get_logger("SocketCanSystemInterface"),
        "Joint '%s' must have position and velocity state interfaces.", joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  RCLCPP_INFO(
    rclcpp::get_logger("SocketCanSystemInterface"),
    "Initialized SocketCanSystemInterface on '%s' (timeout=%d ms)",
    can_interface_.c_str(), can_timeout_ms_);
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
SocketCanSystemInterface::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    state_interfaces.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_positions_[i]);
    state_interfaces.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_velocities_[i]);
  }
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface>
SocketCanSystemInterface::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    command_interfaces.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_commands_[i]);
  }
  return command_interfaces;
}

hardware_interface::CallbackReturn SocketCanSystemInterface::on_configure(
  const rclcpp_lifecycle::State &)
{
  std::string err;
  if (!can_.open(can_interface_, err)) {
    RCLCPP_ERROR(
      rclcpp::get_logger("SocketCanSystemInterface"),
      "Failed to open SocketCAN '%s': %s", can_interface_.c_str(), err.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }
  start_diag_thread();
  RCLCPP_INFO(
    rclcpp::get_logger("SocketCanSystemInterface"),
    "Configured SocketCAN on '%s'", can_interface_.c_str());
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn SocketCanSystemInterface::on_activate(
  const rclcpp_lifecycle::State &)
{
  std::fill(hw_commands_.begin(), hw_commands_.end(), 0.0);
  rx_seen_ = false;
  can_timeout_fault_ = false;
  activate_steady_ns_ = now_steady_ns();
  last_rx_steady_ns_ = activate_steady_ns_.load();
  active_ = true;

  RCLCPP_INFO(rclcpp::get_logger("SocketCanSystemInterface"), "Activated SocketCAN hardware");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn SocketCanSystemInterface::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  active_ = false;
  can_proto::CmdWheelVel stop_cmd{};
  stop_cmd.left_vel_mrad_s = 0;
  stop_cmd.right_vel_mrad_s = 0;
  stop_cmd.flags = can_proto::CMD_FLAG_ESTOP;
  stop_cmd.seq = tx_seq_++;
  uint8_t data[8];
  can_proto::encode_cmd_wheel_vel(stop_cmd, data);
  can_.send_frame(can_proto::CAN_ID_CMD_WHEEL_VEL, data);

  stop_diag_thread();
  can_.close();
  RCLCPP_INFO(rclcpp::get_logger("SocketCanSystemInterface"), "Deactivated SocketCAN hardware");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type SocketCanSystemInterface::read(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  struct can_frame frame {};
  int rc = 0;
  while ((rc = can_.read_frame(frame)) > 0) {
    const uint32_t id = frame.can_id & CAN_SFF_MASK;
    if (id == can_proto::CAN_ID_FB_WHEEL_VEL_STATUS && frame.can_dlc >= 8) {
      auto fb = can_proto::decode_fb_wheel_vel_status(frame.data);
      hw_velocities_[0] = static_cast<double>(fb.left_vel_mrad_s) / 1000.0;
      hw_velocities_[1] = static_cast<double>(fb.right_vel_mrad_s) / 1000.0;
      mcu_state_ = fb.mcu_state;
      mcu_fault_flags_ = fb.fault_flags;
      rx_count_++;
      rx_seen_ = true;
      last_rx_steady_ns_ = now_steady_ns();
      can_timeout_fault_ = false;
    } else if (id == can_proto::CAN_ID_FB_WHEEL_POS && frame.can_dlc >= 8) {
      auto pos = can_proto::decode_fb_wheel_pos(frame.data);
      hw_positions_[0] = static_cast<double>(pos.left_pos_mrad) / 1000.0;
      hw_positions_[1] = static_cast<double>(pos.right_pos_mrad) / 1000.0;
      rx_count_++;
      rx_seen_ = true;
      last_rx_steady_ns_ = now_steady_ns();
      can_timeout_fault_ = false;
    }
  }

  if (rc < 0) {
    can_timeout_fault_ = true;
    return hardware_interface::return_type::ERROR;
  }

  // Check CAN heartbeat timeout (allow 500 ms startup grace before first RX)
  const int64_t now_ns = now_steady_ns();
  const int64_t age_ms = (now_ns - last_rx_steady_ns_.load()) / 1000000LL;
  const int64_t since_act_ms = (now_ns - activate_steady_ns_.load()) / 1000000LL;

  if (active_ && ((rx_seen_ && age_ms > can_timeout_ms_) || (!rx_seen_ && since_act_ms > 500))) {
    if (!can_timeout_fault_.exchange(true)) {
      RCLCPP_ERROR(
        rclcpp::get_logger("SocketCanSystemInterface"),
        "CAN bus RX timeout (%ld ms > %d ms) on '%s'! Halting drive.",
        age_ms, can_timeout_ms_, can_interface_.c_str());
    }
    hw_velocities_[0] = 0.0;
    hw_velocities_[1] = 0.0;
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type SocketCanSystemInterface::write(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  can_proto::CmdWheelVel cmd{};
  if (!active_ || can_timeout_fault_) {
    cmd.left_vel_mrad_s = 0;
    cmd.right_vel_mrad_s = 0;
    cmd.flags = can_proto::CMD_FLAG_ESTOP;
  } else {
    cmd.left_vel_mrad_s = rad_s_to_mrad_s(hw_commands_[0]);
    cmd.right_vel_mrad_s = rad_s_to_mrad_s(hw_commands_[1]);
    cmd.flags = can_proto::CMD_FLAG_ENABLE;
  }
  cmd.seq = tx_seq_++;

  uint8_t data[8];
  can_proto::encode_cmd_wheel_vel(cmd, data);
  if (can_.send_frame(can_proto::CAN_ID_CMD_WHEEL_VEL, data)) {
    tx_count_++;
  }
  return hardware_interface::return_type::OK;
}

void SocketCanSystemInterface::start_diag_thread()
{
  if (diag_running_.exchange(true)) {
    return;
  }
  diag_thread_ = std::thread([this]() {
    auto node = std::make_shared<rclcpp::Node>("amr_can_diagnostics");
    auto pub = node->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
    rclcpp::Rate rate(5.0);

    while (rclcpp::ok() && diag_running_) {
      diagnostic_msgs::msg::DiagnosticArray arr;
      arr.header.stamp = node->now();

      diagnostic_msgs::msg::DiagnosticStatus status;
      status.name = "amr_hardware: SocketCAN (" + can_interface_ + ")";
      status.hardware_id = can_interface_;

      const int64_t age_ms = (now_steady_ns() - last_rx_steady_ns_.load()) / 1000000LL;
      const auto mcu_s = static_cast<can_proto::McuState>(mcu_state_.load());
      const bool timeout = can_timeout_fault_.load();

      if (timeout || mcu_s >= can_proto::McuState::FAULT_WDT) {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
        status.message = timeout ? "CAN RX timeout" :
          ("MCU fault: " + std::string(can_proto::mcu_state_to_str(mcu_s)));
      } else if (!rx_seen_) {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
        status.message = "Waiting for MCU CAN heartbeat";
      } else {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
        status.message = "CAN bus healthy";
      }

      auto add_kv = [&](const std::string & k, const std::string & v) {
        diagnostic_msgs::msg::KeyValue kv;
        kv.key = k;
        kv.value = v;
        status.values.push_back(kv);
      };
      add_kv("can_interface", can_interface_);
      add_kv("mcu_state", can_proto::mcu_state_to_str(mcu_s));
      add_kv("rx_age_ms", std::to_string(age_ms));
      add_kv("tx_frames", std::to_string(tx_count_.load()));
      add_kv("rx_frames", std::to_string(rx_count_.load()));
      add_kv("timeout_fault", timeout ? "true" : "false");

      arr.status.push_back(status);
      pub->publish(arr);
      rate.sleep();
    }
  });
}

void SocketCanSystemInterface::stop_diag_thread()
{
  diag_running_ = false;
  if (diag_thread_.joinable()) {
    diag_thread_.join();
  }
}

}  // namespace amr_hardware

PLUGINLIB_EXPORT_CLASS(
  amr_hardware::SocketCanSystemInterface,
  hardware_interface::SystemInterface)
