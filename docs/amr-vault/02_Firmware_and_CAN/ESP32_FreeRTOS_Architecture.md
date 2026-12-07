---
title: "ESP32 FreeRTOS, TWAI, PCNT & Watchdog Architecture"
tags: [amr, esp32, freertos, twai, firmware]
status: active
source_files:
  - "firmware/esp32_amr_mcu/main/main.c"
  - "firmware/esp32_amr_mcu/main/can_protocol.h"
  - "firmware/esp32_amr_mcu/CMakeLists.txt"
  - "firmware/esp32_amr_mcu/README.md"
---

# ESP32 FreeRTOS, TWAI, PCNT & Watchdog Architecture

Back to [[00_Dashboard_MOC]].

## Dual-Core Task Partitioning

```mermaid
flowchart TB
    subgraph Core0["Core 0 — Communications (Priority 8, 100 Hz)"]
        TWAI["TWAI Driver (500 kbps)\nTX GPIO 21 / RX GPIO 22"] --> CAN_TASK["can_comm_task\nRX 0x101 -> g_state_mux\nTX 0x201 & 0x202"]
    end
    subgraph Core1["Core 1 — Real-Time Control (Priority 10, 200 Hz)"]
        PCNT["Hardware PCNT Quadrature\nLeft (32,33) / Right (25,26)"] --> PID["pid_control_task\nAnti-windup PID + 150ms CAN WDT"]
        PID --> LEDC["20 kHz 10-bit LEDC PWM\nLeft (18,19) / Right (16,17)"]
    end
    CAN_TASK <-->|"portMUX_TYPE spinlock\n(g_state_mux)"| PID
    TWDT["Hardware Task Watchdog (500 ms)"] -.-> CAN_TASK
    TWDT -.-> PID
```

## Hardware GPIO Mapping (`main.c`)

| Subsystem | Signal | ESP32 GPIO | Peripheral |
|---|---|---|---|
| CAN Transceiver | `TWAI_TX` / `TWAI_RX` | `21` / `22` | TWAI (`500 kbps`, `TWAI_MODE_NORMAL`) |
| Left Encoder | `ENC_A` / `ENC_B` | `32` / `33` | `pulse_cnt` Unit 0 (`1000 ns` glitch filter) |
| Right Encoder | `ENC_A` / `ENC_B` | `25` / `26` | `pulse_cnt` Unit 1 (`1000 ns` glitch filter) |
| Left Motor | `PWM` / `DIR` | `18` / `19` | `LEDC_CHANNEL_0` (`20 kHz`, 10-bit) + GPIO |
| Right Motor | `PWM` / `DIR` | `16` / `17` | `LEDC_CHANNEL_1` (`20 kHz`, 10-bit) + GPIO |

## Control & Quadrature Math

1. **4x Quadrature Decoding (`init_quad_encoder`):**
   Configures dual-channel edge/level actions in silicon (`[-32768, 32767]`). Every `5 ms` (`PID_LOOP_HZ = 200`):
   $$\Delta\theta = \text{count} \times \frac{2\pi}{\text{ENCODER\_TICKS\_PER\_REV}} \quad (\text{2048 ticks/rev}), \qquad \omega_{\text{meas}} = \frac{\Delta\theta}{0.005\text{ s}}$$
2. **Discrete PID with Anti-Windup (`pid_step`):**
   $$u(t) = K_p e + K_i \cdot \text{clamp}\!\left(\int e\,dt,\; -2.0,\; 2.0\right) + K_d \frac{e - e_{\text{prev}}}{\Delta t}$$
   Default gains: `PID_KP = 0.12`, `PID_KI = 0.80`, `PID_KD = 0.002`, clamped to `[-1.0, 1.0]` (`LEDC` duty `0..1023`).
3. **Safety Overrides inside `pid_control_task`:**
   - `CMD_FLAG_ESTOP` → zero PWM, reset integrators, `MCU_STATE_ESTOP`.
   - `(esp_timer_get_time() - last_cmd) > 150000 us` (`150 ms`) → zero PWM, reset integrators, `MCU_STATE_FAULT_CAN_TIMEOUT`.
   - `!CMD_FLAG_ENABLE` → zero PWM, `MCU_STATE_IDLE`.
4. **Hardware Task Watchdog (`TWDT`):** `500 ms` timeout (`trigger_panic = true`); both `pid_control_task` and `can_comm_task` call `esp_task_wdt_reset()` every tick.

## Build & Flash (ESP-IDF v5.x)
```bash
cd firmware/esp32_amr_mcu
idf.py set-target esp32
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

Related: [[CAN_Bus_Protocol_Spec]], [[SocketCAN_ros2_control]].
