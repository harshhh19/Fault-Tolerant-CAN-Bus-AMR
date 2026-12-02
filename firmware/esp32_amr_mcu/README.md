# ESP32 AMR Low-Level MCU Firmware (ESP-IDF + FreeRTOS + TWAI)

Low-level motor controller for the fault-tolerant CAN-bus AMR:
- **200 Hz PID velocity loop** (`pid_control_task`, Core 1, high priority)
- **Hardware quadrature encoder decoding** via ESP32 `pulse_cnt` (PCNT)
- **TWAI (CAN 2.0B, 500 kbps)** at 100 Hz (`can_comm_task`, Core 0)
- **Hardware Task Watchdog Timer (TWDT)** + **150 ms CAN command timeout** safe-halt

## CAN Protocol (500 kbps, Standard 11-bit IDs)

| CAN ID | Direction | Payload (8 bytes) |
|---|---|---|
| `0x101` | Host → MCU | `int16 left_mrad_s`, `int16 right_mrad_s`, `uint8 flags` (`0x01`=ENABLE, `0x02`=ESTOP), `uint8 seq` |
| `0x201` | MCU → Host | `int16 left_mrad_s`, `int16 right_mrad_s`, `uint8 mcu_state`, `uint8 fault_flags`, `uint8 hb_seq`, `uint8 bus_load` |
| `0x202` | MCU → Host | `int32 left_pos_mrad`, `int32 right_pos_mrad` |

## Build & Flash (ESP-IDF v5.x)

```bash
cd firmware/esp32_amr_mcu
idf.py set-target esp32
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```
