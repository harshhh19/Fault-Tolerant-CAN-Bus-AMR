#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>

#include "amr_hardware/can_protocol.hpp"
#include "amr_hardware/socketcan_interface.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

namespace amr_hardware
{

/**
 * @brief Virtual MCU plant over SocketCAN (e.g. vcan0) for host-only
 *        sim-to-real & fault-injection testing without physical ESP32 hardware.
 */
class VcanMcuSimNode : public rclcpp::Node
{
public:
  VcanMcuSimNode()
  : Node("vcan_mcu_sim")
  {
    can_if_ = declare_parameter<std::string>("can_interface", "vcan0");
    declare_parameter<bool>("inject_can_drop", false);
    declare_parameter<bool>("inject_wheel_slip", false);
    declare_parameter<bool>("inject_wdt_fault", false);
    declare_parameter<double>("slip_factor", 0.2);

    std::string err;
    if (!can_.open(can_if_, err)) {
      RCLCPP_FATAL(get_logger(), "Failed to open CAN '%s': %s", can_if_.c_str(), err.c_str());
      throw std::runtime_error(err);
    }

    last_cmd_time_ = steady_now();
    timer_ = create_wall_timer(10ms, std::bind(&VcanMcuSimNode::tick, this));
    RCLCPP_INFO(get_logger(), "vcan_mcu_sim running on '%s' at 100 Hz", can_if_.c_str());
  }

private:
  static int64_t steady_now()
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch())
      .count();
  }

  void tick()
  {
    const bool drop_can = get_parameter("inject_can_drop").as_bool();
    const bool wheel_slip = get_parameter("inject_wheel_slip").as_bool();
    const bool wdt_fault = get_parameter("inject_wdt_fault").as_bool();
    const double slip_factor = get_parameter("slip_factor").as_double();

    // 1. Drain incoming CAN commands
    struct can_frame frame {};
    while (can_.read_frame(frame) > 0) {
      if ((frame.can_id & CAN_SFF_MASK) == can_proto::CAN_ID_CMD_WHEEL_VEL && frame.can_dlc >= 8) {
        auto cmd = can_proto::decode_cmd_wheel_vel(frame.data);
        target_left_ = static_cast<double>(cmd.left_vel_mrad_s) / 1000.0;
        target_right_ = static_cast<double>(cmd.right_vel_mrad_s) / 1000.0;
        cmd_flags_ = cmd.flags;
        last_cmd_time_ = steady_now();
      }
    }

    // 2. Check MCU-side CAN command timeout (150 ms) & ESTOP
    const int64_t cmd_age_ms = (steady_now() - last_cmd_time_) / 1000000LL;
    can_proto::McuState state = can_proto::McuState::ACTIVE;

    if (wdt_fault) {
      state = can_proto::McuState::FAULT_WDT;
      target_left_ = 0.0;
      target_right_ = 0.0;
    } else if (cmd_flags_ & can_proto::CMD_FLAG_ESTOP) {
      state = can_proto::McuState::ESTOP;
      target_left_ = 0.0;
      target_right_ = 0.0;
    } else if (cmd_age_ms > 150) {
      state = can_proto::McuState::FAULT_CAN_TIMEOUT;
      target_left_ = 0.0;
      target_right_ = 0.0;
    } else if (!(cmd_flags_ & can_proto::CMD_FLAG_ENABLE)) {
      state = can_proto::McuState::IDLE;
      target_left_ = 0.0;
      target_right_ = 0.0;
    }

    // 3. First-order motor + PID dynamics (dt = 0.01 s)
    constexpr double dt = 0.01;
    constexpr double alpha = 0.25;
    actual_left_ += alpha * (target_left_ - actual_left_);
    actual_right_ += alpha * (target_right_ - actual_right_);

    double meas_left = actual_left_;
    double meas_right = actual_right_;
    if (wheel_slip) {
      // Simulate right wheel spinning freely / slipping while left grips
      meas_right *= slip_factor;
    }

    pos_left_ += meas_left * dt;
    pos_right_ += meas_right * dt;

    if (drop_can) {
      // Simulate physical CAN bus disconnection / transceiver drop
      return;
    }

    // 4. Publish 0x201 (velocity + status) and 0x202 (32-bit encoder positions)
    can_proto::FbWheelVelStatus fb{};
    fb.left_vel_mrad_s = static_cast<int16_t>(std::round(meas_left * 1000.0));
    fb.right_vel_mrad_s = static_cast<int16_t>(std::round(meas_right * 1000.0));
    fb.mcu_state = static_cast<uint8_t>(state);
    fb.fault_flags = wdt_fault ? 0x01 : 0x00;
    fb.heartbeat_seq = hb_seq_++;
    fb.bus_load_pct = 12;

    uint8_t buf[8];
    can_proto::encode_fb_wheel_vel_status(fb, buf);
    can_.send_frame(can_proto::CAN_ID_FB_WHEEL_VEL_STATUS, buf);

    can_proto::FbWheelPos pos{};
    pos.left_pos_mrad = static_cast<int32_t>(std::round(pos_left_ * 1000.0));
    pos.right_pos_mrad = static_cast<int32_t>(std::round(pos_right_ * 1000.0));
    can_proto::encode_fb_wheel_pos(pos, buf);
    can_.send_frame(can_proto::CAN_ID_FB_WHEEL_POS, buf);
  }

  std::string can_if_;
  SocketCanInterface can_;
  rclcpp::TimerBase::SharedPtr timer_;

  double target_left_{0.0};
  double target_right_{0.0};
  double actual_left_{0.0};
  double actual_right_{0.0};
  double pos_left_{0.0};
  double pos_right_{0.0};
  uint8_t cmd_flags_{0};
  uint8_t hb_seq_{0};
  int64_t last_cmd_time_{0};
};

}  // namespace amr_hardware

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<amr_hardware::VcanMcuSimNode>());
  rclcpp::shutdown();
  return 0;
}
