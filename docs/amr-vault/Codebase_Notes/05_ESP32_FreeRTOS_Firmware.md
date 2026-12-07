---
title: "05 — ESP32 FreeRTOS Firmware (`firmware/esp32_amr_mcu`)"
tags:
  - esp32
  - freertos
  - firmware
  - can-bus
  - twai
  - pcnt
  - pid
  - codebase-audit
status: complete
---

# 05 — ESP32 FreeRTOS Firmware (`firmware/esp32_amr_mcu`)

> **Navigation:** [[00_Dashboard_MOC]] · [[00_Full_Codebase_Audit]]  
> **Related Architecture & Specs:** [[ESP32_FreeRTOS_Architecture]] · [[CAN_Bus_Protocol_Spec]]

This note documents the real-time microcontroller firmware located in `firmware/esp32_amr_mcu`, which bridges the host ROS 2 `ros2_control` hardware interface (`amr_hardware`) to physical H-bridge motor drivers and quadrature encoders over a 500 kbps CAN (TWAI) bus.

---

## 1. Project Structure & Hardware Pinout

### Build Configuration (`CMakeLists.txt`, `main/CMakeLists.txt`, `README.md`)
The firmware uses the standard ESP-IDF v5.x CMake project layout. The root `CMakeLists.txt` includes `$ENV{IDF_PATH}/tools/cmake/project.cmake` and defines `project(esp32_amr_mcu)`, while `main/CMakeLists.txt` registers `main.c` and declares explicit component dependencies on `driver` (TWAI, PCNT, LEDC, GPIO), `esp_timer` (microsecond-resolution command timeout tracking), and `esp_system` (Task Watchdog Timer / panic handling). `README.md` documents the pinout, CAN termination wiring, and `idf.py build flash monitor` commands.

### GPIO Pin Mapping & Control Constants (`main/main.c`)

| Signal | GPIO | Peripheral | Notes |
|---|---|---|---|
| `TWAI_TX_GPIO` / `TWAI_RX_GPIO` | `21` / `22` | TWAI (CAN) | 500 kbps to external CAN transceiver (e.g., SN65HVD230) |
| `LEFT_ENC_A_GPIO` / `LEFT_ENC_B_GPIO` | `32` / `33` | PCNT Unit 0 | 4x quadrature (`ENCODER_TICKS_PER_REV = 2048.0`) |
| `RIGHT_ENC_A_GPIO` / `RIGHT_ENC_B_GPIO` | `25` / `26` | PCNT Unit 1 | 4x quadrature (`ENCODER_TICKS_PER_REV = 2048.0`) |
| `LEFT_PWM_GPIO` / `LEFT_DIR_GPIO` | `18` / `19` | LEDC Ch 0 + GPIO | 20 kHz, 10-bit (`PWM_MAX_DUTY = 1023`) + sign-magnitude DIR |
| `RIGHT_PWM_GPIO` / `RIGHT_DIR_GPIO` | `16` / `17` | LEDC Ch 1 + GPIO | 20 kHz, 10-bit (`PWM_MAX_DUTY = 1023`) + sign-magnitude DIR |

- **Timing & Watchdogs:** `PID_LOOP_HZ = 200` (`dt = 0.005 s`, Core 1, priority `10`), `CAN_TX_HZ = 100` (Core 0, priority `8`), `CAN_CMD_TIMEOUT_US = 150000` (`150 ms`), `WDT_TIMEOUT_MS = 500` (`trigger_panic = true`).
- **PID Gains:** `PID_KP = 0.12f`, `PID_KI = 0.80f`, `PID_KD = 0.002f`, integral anti-windup clamp `[-2.0, 2.0]`.

---

## 2. CAN Protocol Codec (`main/can_protocol.h`)

The `main/can_protocol.h` header defines the C binary wire codec mirroring `amr_hardware/can_protocol.hpp` byte-for-byte:
- **`decode_cmd_wheel_vel(const uint8_t data[8], cmd_wheel_vel_t *out)`:** Unpacks incoming `0x101` frames (`left_vel_mrad_s`, `right_vel_mrad_s`, `flags`, `seq`) via explicit `memcpy`.
- **`encode_fb_wheel_vel_status(...)`:** Packs outgoing `0x201` frames (`left_vel_mrad_s`, `right_vel_mrad_s`, `mcu_state`, `fault_flags`, `heartbeat_seq`, `bus_load_pct`).
- **`encode_fb_wheel_pos(...)`:** Packs outgoing `0x202` frames (`left_pos_mrad`, `right_pos_mrad`).
- **Engineering Justification:** Explicit fixed-offset `memcpy` avoids compiler-specific struct-packing (`__attribute__((packed))`) alignment faults and strict-aliasing undefined behavior between Xtensa/ESP32 and x86_64/ARM64 Linux hosts.

---

## 3. Core Firmware Implementation (`main/main.c`)

### `clampf(float v, float lo, float hi)`

1. **What the Function Is:**
   `clampf` is a `static float` helper function that constrains an input floating-point value `v` to the closed interval `[lo, hi]`, returning `lo` if `v < lo`, `hi` if `v > hi`, and `v` otherwise.
2. **Role & Purpose:**
   It serves as the centralized saturation guard for the firmware's control pipeline, specifically bounding the PID controller's integral accumulator (`[-2.0, 2.0]`) for anti-windup and clamping the normalized motor command (`[-1.0, 1.0]`) before scaling into a 10-bit LEDC PWM duty cycle.
3. **Why It Was Necessary:**
   Without strict saturation bounds, a stalled wheel or large step setpoint causes the PID integral accumulator to wind up indefinitely, producing severe overshoot and sluggish recovery once the obstruction clears. Similarly, an unclamped normalized command exceeding `[-1.0, 1.0]` would overflow the 10-bit LEDC duty register (`PWM_MAX_DUTY = 1023`), causing wrap-around or erratic motor surges.
4. **Alternative Approaches Considered:**
   We considered inline ternary expressions (`(v < lo) ? lo : ((v > hi) ? hi : v)`) or C preprocessor macros (`CLAMP(v, lo, hi)`) at each call site. Both clutter the control loop, and preprocessor macros risk double-evaluation bugs when passed expressions with side effects.
5. **Why the Implemented Approach Was Chosen:**
   A single `static float` helper improves readability, eliminates duplicated bounds-checking logic across the PID and motor driver stages, and is trivially inlined by GCC at `-O2`.

---

### `init_quad_encoder(gpio_num_t gpio_a, gpio_num_t gpio_b)`

1. **What the Function Is:**
   `init_quad_encoder` configures and enables an ESP32 hardware Pulse Counter (`pcnt_unit_handle_t`) with a 16-bit signed count range of `[-32768, 32767]`, a `1000 ns` hardware glitch filter, and dual-channel A/B quadrature edge/level actions (increment/decrement on both rising and falling edges of channels A and B for full 4x resolution), then clears and starts the counter unit.
2. **Role & Purpose:**
   It offloads 4x quadrature encoder decoding from CPU interrupts to dedicated ESP32 PCNT silicon, allowing the microcontroller to track wheel ticks accurately at any motor speed with zero software interrupt overhead.
3. **Why It Was Necessary:**
   At high wheel RPM, 2048-CPR quadrature encoders generate thousands of edges per second. Handling those edges via GPIO interrupts (`ISR`) consumes substantial CPU cycles, risks dropping edges during `portENTER_CRITICAL` spinlocks, and starves the TWAI CAN task.
4. **Alternative Approaches Considered:**
   We considered attaching a GPIO `attachInterrupt` ISR to every encoder edge and decoding quadrature state transitions in software, or adding an external SPI quadrature counter IC such as the LS7366R. Software ISRs suffer edge loss under load, while external counter ICs add BOM cost and PCB complexity.
5. **Why the Implemented Approach Was Chosen:**
   The ESP32's on-chip PCNT peripheral performs full 4x quadrature decoding in hardware with zero CPU overhead, includes a built-in `1000 ns` glitch filter to reject H-bridge switching noise, and requires zero external components.

---

### `init_motors(void)` & `set_motor_output(ledc_channel_t ch, gpio_num_t dir_gpio, float norm_cmd)`

1. **What the Functions Are:**
   `init_motors()` configures `LEFT_DIR_GPIO` and `RIGHT_DIR_GPIO` as push-pull digital outputs and initializes a `20 kHz`, 10-bit (`LEDC_TIMER_10_BIT`, `PWM_MAX_DUTY = 1023`) LEDC hardware PWM timer and two channels (`LEDC_CHANNEL_0`, `LEDC_CHANNEL_1`). `set_motor_output()` clamps `norm_cmd` to `[-1.0, 1.0]`, drives `dir_gpio` high or low based on command sign, and updates the LEDC duty cycle proportional to `fabsf(norm_cmd)`.
2. **Role & Purpose:**
   Together, they generate ultrasonic `20 kHz` PWM and sign-magnitude direction signals to drive external H-bridge motor drivers cleanly and safely.
3. **Why They Were Necessary:**
   PWM switching frequencies below `16 kHz` fall within human hearing and produce an irritating audible whine from motor windings; `20 kHz` pushes switching harmonics above audible limits. Clamping `norm_cmd` inside `set_motor_output()` guarantees that no upstream bug can write an out-of-range duty cycle to the LEDC registers.
4. **Alternative Approaches Considered:**
   We considered software bit-banged PWM using a hardware timer interrupt, or configuring the ESP32's more complex MCPWM peripheral. Timer-ISR PWM introduces CPU jitter, while MCPWM adds unnecessary configuration complexity for simple sign-magnitude H-bridge control.
5. **Why the Implemented Approach Was Chosen:**
   The `ledc` hardware PWM peripheral is simple to configure, completely jitter-free once armed, and portable across all ESP32 variants.

---

### `pid_step(pid_state_t *pid, float target, float meas, float dt)`

1. **What the Function Is:**
   `pid_step` implements a discrete-time PID velocity controller (`PID_KP = 0.12`, `PID_KI = 0.80`, `PID_KD = 0.002`) with integral anti-windup clamping (`[-2.0, 2.0]`), taking the target and measured wheel velocities (`rad/s`) and timestep `dt` (`0.005 s`) and returning a normalized motor command in `[-1.0, 1.0]`.
2. **Role & Purpose:**
   It closes the inner velocity loop locally on the ESP32 at `200 Hz`, continuously adjusting motor PWM duty to track the host's wheel velocity setpoints despite variations in floor friction, ramps, or battery voltage sag.
3. **Why It Was Necessary:**
   Open-loop PWM commands cannot hold constant wheel velocity when the robot transitions between smooth concrete and carpet, climbs thresholds, or experiences battery discharge; furthermore, closing the inner loop on the Linux host over CAN adds transport latency.
4. **Alternative Approaches Considered:**
   We considered open-loop voltage feedforward mapping velocity directly to PWM, or running the PID loop on the Linux host inside `ros2_control` and streaming raw PWM duty cycles over CAN.
5. **Why the Implemented Approach Was Chosen:**
   Running a local `200 Hz` PID loop on the MCU eliminates CAN bus latency from the inner velocity loop and lets `diff_drive_controller` operate on clean, disturbance-rejected velocity tracking.

---

### `pid_control_task(void *arg)`

1. **What the Function Is:**
   `pid_control_task` is a FreeRTOS task pinned to **Core 1** (`priority = 10`, running at `200 Hz` via `vTaskDelayUntil`) and registered with the Task Watchdog (`esp_task_wdt_add(NULL)`). On every `5 ms` cycle, it reads and clears both PCNT encoder units, converts ticks to `rad/s` and cumulative `rad` using `RAD_PER_TICK`, reads shared targets/flags/timestamps under `portENTER_CRITICAL(&g_state_mux)`, enforces `CMD_FLAG_ESTOP` and the `150 ms` `CAN_CMD_TIMEOUT_US` watchdog (zeroing PWM and resetting PID integrators on E-STOP or timeout), runs `pid_step()` for both wheels when enabled, updates LEDC motor outputs, writes measured velocities/positions and `g_mcu_state` back under spinlock, and resets the TWDT (`esp_task_wdt_reset()`).
2. **Role & Purpose:**
   It serves as the deterministic, hard-real-time inner motor control loop and local CAN heartbeat watchdog on the microcontroller.
3. **Why It Was Necessary:**
   If the Linux host crashes, `ros2_control` hangs, or the CAN cable is severed, the MCU must brake both motors autonomously within `150 ms` rather than continuing at the last commanded velocity. Likewise, if the control task itself stalls, the hardware Task Watchdog must panic and reset the chip safely.
4. **Alternative Approaches Considered:**
   We considered a single-loop polling design using `vTaskDelay(5)` (whose period drifts with execution time) or an `esp_timer` callback without TWDT supervision.
5. **Why the Implemented Approach Was Chosen:**
   `vTaskDelayUntil` combined with Core 1 pinning and TWDT supervision guarantees a deterministic `5 ms` control period and automatic hardware reset if the task ever hangs.

---

### `can_comm_task(void *arg)`

1. **What the Function Is:**
   `can_comm_task` is a FreeRTOS task pinned to **Core 0** (`priority = 8`, running at `100 Hz` via `vTaskDelayUntil`) and registered with TWDT. On every `10 ms` tick, it drains the TWAI RX queue (`twai_receive` with `0` timeout) for `0x101` (`CmdWheelVel`) frames—updating `g_target_left_rad_s`, `g_target_right_rad_s`, `g_cmd_flags`, and `g_last_cmd_us` under `g_state_mux`—then reads measured velocities/positions/state under spinlock and transmits `0x201` (`FbWheelVelStatus`) and `0x202` (`FbWheelPos`) onto the TWAI bus.
2. **Role & Purpose:**
   It isolates all CAN bus RX/TX driver calls onto Core 0 so bus traffic, arbitration delays, or transceiver interrupts never introduce timing jitter into Core 1's `200 Hz` PID loop.
3. **Why It Was Necessary:**
   Sharing a single core or task for both blocking/queued CAN I/O and high-rate PID control introduces jitter into encoder velocity differentiation and PWM updates.
4. **Alternative Approaches Considered:**
   We considered a single monolithic task handling both CAN and PID sequentially, or updating floating-point targets directly inside a TWAI RX interrupt handler.
5. **Why the Implemented Approach Was Chosen:**
   Dual-core FreeRTOS separation (Core 0 for TWAI I/O, Core 1 for PID) synchronized via short `portMUX_TYPE` spinlocks provides lock-free, deterministic real-time execution on both cores.

---

### `app_main(void)`

1. **What the Function Is:**
   `app_main` is the ESP-IDF firmware entry point. It reconfigures the ESP32 Task Watchdog Timer (`timeout_ms = 500`, `trigger_panic = true`), initializes both quadrature PCNT encoders, initializes the 20 kHz LEDC motor outputs, installs and starts the TWAI driver at `500 kbps` (`TWAI_TIMING_CONFIG_500KBITS()`, `TWAI_MODE_NORMAL`, `TX=GPIO21`, `RX=GPIO22`), and spawns `pid_control_task` on Core 1 and `can_comm_task` on Core 0 via `xTaskCreatePinnedToCore`.
2. **Role & Purpose:**
   It performs one-time hardware peripheral initialization, arms the system-wide Task Watchdog, and launches the dual-core FreeRTOS scheduler architecture.
3. **Why It Was Necessary:**
   All hardware peripherals (PCNT, LEDC, TWAI) and the Task Watchdog must be initialized and verified before the control and CAN tasks begin polling encoders or transmitting frames.
4. **Alternative Approaches Considered:**
   We considered using the Arduino `setup()`/`loop()` framework atop ESP-IDF.
5. **Why the Implemented Approach Was Chosen:**
   Native ESP-IDF v5 exposes the TWAI CAN driver, hardware PCNT quadrature units, deterministic `xTaskCreatePinnedToCore`, and `esp_task_wdt` directly without Arduino abstraction overhead.
