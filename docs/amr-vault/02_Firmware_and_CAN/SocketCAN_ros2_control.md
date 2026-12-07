---
title: "SocketCAN ros2_control SystemInterface & Virtual MCU"
tags: [amr, ros2-jazzy, socketcan, ros2-control, cpp]
status: active
source_files:
  - "workspace/src/amr_hardware/include/amr_hardware/socketcan_interface.hpp"
  - "workspace/src/amr_hardware/src/socketcan_interface.cpp"
  - "workspace/src/amr_hardware/include/amr_hardware/socketcan_system.hpp"
  - "workspace/src/amr_hardware/src/socketcan_system.cpp"
  - "workspace/src/amr_hardware/src/vcan_mcu_sim.cpp"
  - "workspace/src/amr_hardware/amr_hardware_plugins.xml"
---

# SocketCAN `ros2_control` `SystemInterface` & Virtual MCU

Back to [[00_Dashboard_MOC]].

## `SocketCanInterface` (`socketcan_interface.cpp`)
RAII wrapper around Linux `PF_CAN` (`SOCK_RAW`, `CAN_RAW`):
- **`open(ifname, err)`:** Resolves `ifindex` via `ioctl(SIOCGIFINDEX)`, binds `sockaddr_can`, and sets `O_NONBLOCK` via `fcntl()` so `read_frame()` never blocks the real-time `ros2_control` thread.
- **`send_frame(id, data, dlc)`:** Masks `can_id` with `CAN_SFF_MASK` (`11-bit`), clamps `dlc <= 8`, and writes `struct can_frame`.
- **`read_frame(frame_out)`:** Returns `1` on valid frame, `0` on `EAGAIN`/`EWOULDBLOCK`, and `-1` on hard socket error (e.g., interface downed).

## `SocketCanSystemInterface` (`socketcan_system.cpp`)
Exported via `pluginlib` (`amr_hardware/SocketCanSystemInterface`) when `use_sim:=false`:

```mermaid
sequenceDiagram
    participant CM as controller_manager (50 Hz)
    participant HW as SocketCanSystemInterface
    participant Diag as amr_can_diagnostics (5 Hz thread)
    participant Bus as CAN Bus (can0 / vcan0)
    CM->>HW: on_configure()
    HW->>Bus: open(can_interface_) + O_NONBLOCK
    HW->>Diag: start_diag_thread()
    CM->>HW: on_activate()
    loop Every 20ms (50 Hz)
        CM->>HW: read()
        HW->>Bus: drain all 0x201 & 0x202 frames
        alt age_ms > can_timeout_ms_ (100ms)
            HW->>HW: can_timeout_fault_ = true, vel = 0
        end
        CM->>HW: write()
        alt active_ && !can_timeout_fault_
            HW->>Bus: send 0x101 (hw_commands_, ENABLE)
        else fault or inactive
            HW->>Bus: send 0x101 (0, 0, ESTOP)
        end
    end
    Diag->>Diag: publish /diagnostics from std::atomic telemetry
```

### Real-Time Safety Guarantees
- **Zero Heap/DDS Locks in RT Loop:** `read()` and `write()` only touch `std::vector` state arrays, `SocketCanInterface`, and `std::atomic` telemetry fields; `/diagnostics` publishing is isolated to `diag_thread_` at 5 Hz.
- **Monotonic Watchdog:** Uses `std::chrono::steady_clock` (`now_steady_ns()`) so NTP/wall-clock jumps never trigger false CAN timeouts.

## Virtual MCU (`vcan_mcu_sim.cpp`)
100 Hz ROS 2 node simulating the ESP32 on `vcan0`:
- **Plant Dynamics:** First-order lag $\omega_{k+1} = \omega_k + 0.25\,(\omega_{\text{target}} - \omega_k)$ at `dt = 0.01 s`, integrating position `pos += meas * dt`.
- **MCU Watchdog:** Enforces `150 ms` `0x101` command timeout (`FAULT_CAN_TIMEOUT`) and `CMD_FLAG_ESTOP`.
- **Live Fault-Injection Parameters:** `inject_can_drop`, `inject_wdt_fault`, `inject_wheel_slip`, `slip_factor` (`0.2`).

Related: [[CAN_Bus_Protocol_Spec]], [[Fault_Injection_Runbook]], [[Lifecycle_Safety_Supervisor]].
