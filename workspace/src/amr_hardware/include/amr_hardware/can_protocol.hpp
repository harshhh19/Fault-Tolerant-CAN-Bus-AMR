#pragma once

#include <cstdint>
#include <cstring>

namespace amr_hardware::can_proto
{

// 11-bit Standard CAN IDs
inline constexpr uint32_t CAN_ID_CMD_WHEEL_VEL = 0x101;
inline constexpr uint32_t CAN_ID_FB_WHEEL_VEL_STATUS = 0x201;
inline constexpr uint32_t CAN_ID_FB_WHEEL_POS = 0x202;

// Command flags (Host -> MCU)
inline constexpr uint8_t CMD_FLAG_ENABLE = 0x01;
inline constexpr uint8_t CMD_FLAG_ESTOP = 0x02;

// MCU operational & fault states
enum class McuState : uint8_t
{
  IDLE = 0,
  ACTIVE = 1,
  ESTOP = 2,
  FAULT_WDT = 3,
  FAULT_CAN_TIMEOUT = 4,
  FAULT_OVERCURRENT = 5
};

inline const char * mcu_state_to_str(McuState s)
{
  switch (s) {
    case McuState::IDLE: return "IDLE";
    case McuState::ACTIVE: return "ACTIVE";
    case McuState::ESTOP: return "ESTOP";
    case McuState::FAULT_WDT: return "FAULT_WDT";
    case McuState::FAULT_CAN_TIMEOUT: return "FAULT_CAN_TIMEOUT";
    case McuState::FAULT_OVERCURRENT: return "FAULT_OVERCURRENT";
    default: return "UNKNOWN";
  }
}

struct CmdWheelVel
{
  int16_t left_vel_mrad_s{0};
  int16_t right_vel_mrad_s{0};
  uint8_t flags{0};
  uint8_t seq{0};
};

struct FbWheelVelStatus
{
  int16_t left_vel_mrad_s{0};
  int16_t right_vel_mrad_s{0};
  uint8_t mcu_state{0};
  uint8_t fault_flags{0};
  uint8_t heartbeat_seq{0};
  uint8_t bus_load_pct{0};
};

struct FbWheelPos
{
  int32_t left_pos_mrad{0};
  int32_t right_pos_mrad{0};
};

inline void encode_cmd_wheel_vel(const CmdWheelVel & cmd, uint8_t out[8])
{
  std::memset(out, 0, 8);
  std::memcpy(&out[0], &cmd.left_vel_mrad_s, sizeof(int16_t));
  std::memcpy(&out[2], &cmd.right_vel_mrad_s, sizeof(int16_t));
  out[4] = cmd.flags;
  out[5] = cmd.seq;
}

inline CmdWheelVel decode_cmd_wheel_vel(const uint8_t data[8])
{
  CmdWheelVel cmd;
  std::memcpy(&cmd.left_vel_mrad_s, &data[0], sizeof(int16_t));
  std::memcpy(&cmd.right_vel_mrad_s, &data[2], sizeof(int16_t));
  cmd.flags = data[4];
  cmd.seq = data[5];
  return cmd;
}

inline void encode_fb_wheel_vel_status(const FbWheelVelStatus & fb, uint8_t out[8])
{
  std::memset(out, 0, 8);
  std::memcpy(&out[0], &fb.left_vel_mrad_s, sizeof(int16_t));
  std::memcpy(&out[2], &fb.right_vel_mrad_s, sizeof(int16_t));
  out[4] = fb.mcu_state;
  out[5] = fb.fault_flags;
  out[6] = fb.heartbeat_seq;
  out[7] = fb.bus_load_pct;
}

inline FbWheelVelStatus decode_fb_wheel_vel_status(const uint8_t data[8])
{
  FbWheelVelStatus fb;
  std::memcpy(&fb.left_vel_mrad_s, &data[0], sizeof(int16_t));
  std::memcpy(&fb.right_vel_mrad_s, &data[2], sizeof(int16_t));
  fb.mcu_state = data[4];
  fb.fault_flags = data[5];
  fb.heartbeat_seq = data[6];
  fb.bus_load_pct = data[7];
  return fb;
}

inline void encode_fb_wheel_pos(const FbWheelPos & fb, uint8_t out[8])
{
  std::memcpy(&out[0], &fb.left_pos_mrad, sizeof(int32_t));
  std::memcpy(&out[4], &fb.right_pos_mrad, sizeof(int32_t));
}

inline FbWheelPos decode_fb_wheel_pos(const uint8_t data[8])
{
  FbWheelPos fb;
  std::memcpy(&fb.left_pos_mrad, &data[0], sizeof(int32_t));
  std::memcpy(&fb.right_pos_mrad, &data[4], sizeof(int32_t));
  return fb;
}

}  // namespace amr_hardware::can_proto
