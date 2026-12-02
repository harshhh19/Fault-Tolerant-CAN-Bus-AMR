#pragma once

#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "amr_hardware/can_protocol.hpp"
#include "amr_hardware/socketcan_interface.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace amr_hardware
{

class SocketCanSystemInterface : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(SocketCanSystemInterface)

  ~SocketCanSystemInterface() override;

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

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
  void start_diag_thread();
  void stop_diag_thread();
  void publish_diagnostics();

  std::string can_interface_{"can0"};
  int can_timeout_ms_{100};

  // Joint storage (index 0: left_wheel_joint, index 1: right_wheel_joint)
  std::vector<double> hw_positions_;
  std::vector<double> hw_velocities_;
  std::vector<double> hw_commands_;

  SocketCanInterface can_;
  uint8_t tx_seq_{0};

  // Telemetry & fault tracking (shared with diagnostics thread)
  std::atomic<bool> active_{false};
  std::atomic<bool> rx_seen_{false};
  std::atomic<bool> can_timeout_fault_{false};
  std::atomic<uint8_t> mcu_state_{0};
  std::atomic<uint8_t> mcu_fault_flags_{0};
  std::atomic<uint64_t> tx_count_{0};
  std::atomic<uint64_t> rx_count_{0};
  std::atomic<int64_t> last_rx_steady_ns_{0};
  std::atomic<int64_t> activate_steady_ns_{0};

  // Diagnostics publisher node
  std::atomic<bool> diag_running_{false};
  std::thread diag_thread_;
};

}  // namespace amr_hardware
