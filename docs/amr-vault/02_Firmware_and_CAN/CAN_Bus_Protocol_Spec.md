---
title: "CAN Bus Binary Protocol Specification (0x101, 0x201, 0x202)"
tags: [amr, can-bus, socketcan, protocol]
status: active
source_files:
  - "workspace/src/amr_hardware/include/amr_hardware/can_protocol.hpp"
  - "firmware/esp32_amr_mcu/main/can_protocol.h"
---

# CAN Bus Binary Protocol Specification

Back to [[00_Dashboard_MOC]].

## Design Rationale
- **Why SocketCAN Binary Frames instead of UART ASCII Strings?**
  - **Determinism:** 8-byte standard CAN 2.0B frames (`11-bit` ID) at **500 kbps** have hardware CRC-15 error detection, automatic collision arbitration (`0x101` > `0x201` > `0x202`), and zero variable-length string parsing (`sscanf`/`strtok`) overhead.
  - **Cross-ABI Safety:** Both [[SocketCAN_ros2_control]] (`can_protocol.hpp`) and [[ESP32_FreeRTOS_Architecture]] (`can_protocol.h`) pack/unpack payloads using fixed byte offsets with `memcpy` rather than `__attribute__((packed))` struct pointer casts, avoiding unaligned-access UB across x86_64/ARM64 and Xtensa LX6.

## Scaling & Units
- **Angular Velocity (`int16_t`, `mrad/s`):**
  $$\omega_{\text{mrad/s}} = \text{clamp}\!\left(\text{round}(\omega_{\text{rad/s}} \times 1000),\; -32767,\; +32767\right)$$
  Range: $\pm 32.767\text{ rad/s}$ ($\approx \pm 2.13\text{ m/s}$ linear at $r = 0.065\text{ m}$), resolution $0.001\text{ rad/s}$.
- **Wheel Position (`int32_t`, `mrad`):**
  $$\theta_{\text{mrad}} = \text{round}(\theta_{\text{rad}} \times 1000)$$
  Range: $\pm 2.14 \times 10^6\text{ rad}$ (months of continuous driving without wraparound).

---

## Frame Bit-Layouts (Little-Endian, DLC = 8)

### `0x101` — `CMD_WHEEL_VEL` (Host → MCU, 50 Hz)
| Byte | Field | Type | Description |
|---|---|---|---|
| `0..1` | `left_vel_mrad_s` | `int16_t` | Left wheel target angular velocity |
| `2..3` | `right_vel_mrad_s` | `int16_t` | Right wheel target angular velocity |
| `4` | `flags` | `uint8_t` | Bit 0 (`0x01`): `CMD_FLAG_ENABLE`; Bit 1 (`0x02`): `CMD_FLAG_ESTOP` |
| `5` | `seq` | `uint8_t` | Rolling TX sequence counter (`0..255`) |
| `6..7` | `reserved` | `uint16_t` | Zero-padded |

### `0x201` — `FB_WHEEL_VEL_STATUS` (MCU → Host, 100 Hz)
| Byte | Field | Type | Description |
|---|---|---|---|
| `0..1` | `left_vel_mrad_s` | `int16_t` | Measured left wheel velocity from PCNT |
| `2..3` | `right_vel_mrad_s` | `int16_t` | Measured right wheel velocity from PCNT |
| `4` | `mcu_state` | `uint8_t` | Current `McuState` enum (`0..5`) |
| `5` | `fault_flags` | `uint8_t` | Bitmask (`0x01` = WDT/fault) |
| `6` | `heartbeat_seq` | `uint8_t` | Rolling MCU heartbeat (`0..255`) |
| `7` | `bus_load_pct` | `uint8_t` | Estimated CAN bus utilization `%` |

### `0x202` — `FB_WHEEL_POS` (MCU → Host, 100 Hz)
| Byte | Field | Type | Description |
|---|---|---|---|
| `0..3` | `left_pos_mrad` | `int32_t` | Cumulative left wheel angle |
| `4..7` | `right_pos_mrad` | `int32_t` | Cumulative right wheel angle |

---

## `McuState` State Machine

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> ACTIVE: 0x101 ENABLE=1 & ESTOP=0
    ACTIVE --> IDLE: 0x101 ENABLE=0
    ACTIVE --> ESTOP: 0x101 ESTOP=1
    ACTIVE --> FAULT_CAN_TIMEOUT: No 0x101 for > 150ms
    ACTIVE --> FAULT_WDT: Task Watchdog (500ms)
    ESTOP --> IDLE: ESTOP=0 & Reset
    FAULT_CAN_TIMEOUT --> ACTIVE: Fresh 0x101 ENABLE=1
```

## Live Wire Inspection (`candump`)
```bash
candump vcan0
# Example: 0x101 [8] E8 03 E8 03 01 2A 00 00  -> L=+1.000 rad/s, R=+1.000 rad/s, ENABLE, seq=0x2A
# Example: 0x201 [8] E5 03 E7 03 01 00 4F 0C  -> L=+0.997, R=+0.999, ACTIVE, hb=0x4F, load=12%
```

Related: [[ESP32_FreeRTOS_Architecture]], [[SocketCAN_ros2_control]], [[Fault_Injection_Runbook]].
