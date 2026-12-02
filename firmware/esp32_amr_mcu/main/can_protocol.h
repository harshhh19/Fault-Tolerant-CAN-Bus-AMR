#pragma once

#include <stdint.h>
#include <string.h>

#define CAN_ID_CMD_WHEEL_VEL      0x101U
#define CAN_ID_FB_WHEEL_VEL_STATUS 0x201U
#define CAN_ID_FB_WHEEL_POS       0x202U

#define CMD_FLAG_ENABLE           0x01U
#define CMD_FLAG_ESTOP            0x02U

typedef enum {
    MCU_STATE_IDLE = 0,
    MCU_STATE_ACTIVE = 1,
    MCU_STATE_ESTOP = 2,
    MCU_STATE_FAULT_WDT = 3,
    MCU_STATE_FAULT_CAN_TIMEOUT = 4,
    MCU_STATE_FAULT_OVERCURRENT = 5
} mcu_state_t;

typedef struct {
    int16_t left_vel_mrad_s;
    int16_t right_vel_mrad_s;
    uint8_t flags;
    uint8_t seq;
} cmd_wheel_vel_t;

static inline void decode_cmd_wheel_vel(const uint8_t data[8], cmd_wheel_vel_t *out)
{
    memcpy(&out->left_vel_mrad_s, &data[0], sizeof(int16_t));
    memcpy(&out->right_vel_mrad_s, &data[2], sizeof(int16_t));
    out->flags = data[4];
    out->seq = data[5];
}

static inline void encode_fb_wheel_vel_status(
    int16_t left_vel_mrad_s,
    int16_t right_vel_mrad_s,
    uint8_t mcu_state,
    uint8_t fault_flags,
    uint8_t heartbeat_seq,
    uint8_t bus_load_pct,
    uint8_t out[8])
{
    memset(out, 0, 8);
    memcpy(&out[0], &left_vel_mrad_s, sizeof(int16_t));
    memcpy(&out[2], &right_vel_mrad_s, sizeof(int16_t));
    out[4] = mcu_state;
    out[5] = fault_flags;
    out[6] = heartbeat_seq;
    out[7] = bus_load_pct;
}

static inline void encode_fb_wheel_pos(int32_t left_pos_mrad, int32_t right_pos_mrad, uint8_t out[8])
{
    memcpy(&out[0], &left_pos_mrad, sizeof(int32_t));
    memcpy(&out[4], &right_pos_mrad, sizeof(int32_t));
}
