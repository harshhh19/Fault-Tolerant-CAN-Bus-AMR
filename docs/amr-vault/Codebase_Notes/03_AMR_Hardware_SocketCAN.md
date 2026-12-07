---
title: "03 - AMR Hardware & SocketCAN (amr_hardware)"
tags:
  - amr-dev
  - codebase-audit
  - socketcan
  - ros2-control
  - can-bus
  - hardware-interface
status: complete
---

# 03 — `workspace/src/amr_hardware` (SocketCAN `ros2_control` Hardware & Virtual MCU)

> **Navigation:** [[00_Dashboard_MOC]] · [[00_Full_Codebase_Audit]]  
> **Related Specs:** [[CAN_Bus_Protocol_Spec]] | [[SocketCAN_ros2_control]]

This note documents the `amr_hardware` ROS 2 package, which implements the deterministic SocketCAN `ros2_control` `SystemInterface` plugin (`SocketCanSystemInterface`), the low-level Linux `PF_CAN` wrapper (`SocketCanInterface`), the binary CAN frame serialization protocol (`can_protocol.hpp`), and the virtual ESP32 MCU simulator (`vcan_mcu_sim`) used for hardware-in-the-loop and fault-injection testing over `vcan0`.

---

## 3.1 Build & Plugin Registration (`CMakeLists.txt`, `package.xml`, `amr_hardware_plugins.xml`)

- **`CMakeLists.txt`**: Compiles the shared library `libamr_hardware.so` from `src/socketcan_interface.cpp` and `src/socketcan_system.cpp` (with `include/` public headers), exports the `ros2_control` hardware plugin description via `pluginlib_export_plugin_description_file(hardware_interface amr_hardware_plugins.xml)`, and builds the standalone `vcan_mcu_sim` executable from `src/vcan_mcu_sim.cpp` and `src/socketcan_interface.cpp`.
- **`package.xml`**: Declares `ament_cmake` build and runtime dependencies on `diagnostic_msgs`, `hardware_interface`, `pluginlib`, `rclcpp`, and `rclcpp_lifecycle`.
- **`amr_hardware_plugins.xml`**: Registers `amr_hardware/SocketCanSystemInterface` (backed by `amr_hardware::SocketCanSystemInterface`, base class `hardware_interface::SystemInterface`) so `controller_manager` can dynamically load it from `amr.urdf.xacro` when `use_sim:=false`.

---

## 3.2 CAN Wire Protocol (`include/amr_hardware/can_protocol.hpp`)

All frames use 11-bit standard CAN IDs at 500 kbps with little-endian `memcpy` serialization:

| CAN ID | Direction | Name | Byte Layout (8 Bytes) | Rate |
|---|---|---|---|---|
| `0x101` | Host → MCU | `CmdWheelVel` | `[0..1] int16_t left_vel_mrad_s`, `[2..3] int16_t right_vel_mrad_s`, `[4] uint8_t flags` (`0x01=ENABLE`, `0x02=ESTOP`), `[5] uint8_t seq`, `[6..7] 0` | 50 Hz |
| `0x201` | MCU → Host | `FbWheelVelStatus` | `[0..1] int16_t left_vel_mrad_s`, `[2..3] int16_t right_vel_mrad_s`, `[4] uint8_t mcu_state`, `[5] uint8_t fault_flags`, `[6] uint8_t heartbeat_seq`, `[7] uint8_t bus_load_pct` | 100 Hz |
| `0x202` | MCU → Host | `FbWheelPos` | `[0..3] int32_t left_pos_mrad`, `[4..7] int32_t right_pos_mrad` | 100 Hz |

`McuState` enum values: `0 = IDLE`, `1 = ACTIVE`, `2 = ESTOP`, `3 = FAULT_WDT`, `4 = FAULT_CAN_TIMEOUT`, `5 = FAULT_OVERCURRENT`.

### `mcu_state_to_str(McuState s)`

1. **What the Function Is:**
   `inline const char * mcu_state_to_str(McuState s)` is a header-only utility function implemented as a pure `switch` statement mapping every enumerator of `McuState` (`IDLE`, `ACTIVE`, `ESTOP`, `FAULT_WDT`, `FAULT_CAN_TIMEOUT`, `FAULT_OVERCURRENT`) to its corresponding static string literal, with `"UNKNOWN"` as the default fallback.
2. **Role & Purpose:**
   It formats raw numeric MCU state codes received over CAN frame `0x201` into human-readable labels for the `/diagnostics` `DiagnosticStatus` key-value pairs and `RCLCPP_ERROR` console messages.
3. **Why It Was Necessary:**
   Raw numeric state codes (`0–5`) emitted in `/diagnostics` or `ros2 topic echo` obscure fault triage during live demonstrations and hardware bring-up, forcing operators to cross-reference `can_protocol.hpp` under time pressure. Having a single canonical stringifier also ensures consistent state naming across `amr_hardware` and `amr_safety`.
4. **Alternative Approaches Considered:**
   We considered maintaining a `std::unordered_map<McuState, std::string>` lookup table or logging raw integer values directly without string conversion. A hash map introduces heap allocations and static initialization order concerns, while raw integers degrade observability.
5. **Why the Implemented Approach Was Chosen:**
   A `switch` statement returning `const char *` incurs zero heap allocation, executes in constant time with no lookup overhead, and enables compiler warnings (`-Wswitch`) if a new `McuState` enumerator is added without updating the stringifier.

### `encode_cmd_wheel_vel(const CmdWheelVel & cmd, uint8_t out[8])` & `decode_cmd_wheel_vel(const uint8_t data[8])`

1. **What the Functions Are:**
   These inline serialization and deserialization helpers pack and unpack a `CmdWheelVel` struct (`int16_t left_vel_mrad_s`, `int16_t right_vel_mrad_s`, `uint8_t flags`, `uint8_t seq`) into and out of an 8-byte CAN `0x101` payload using `std::memset(out, 0, 8)` followed by fixed-offset `std::memcpy` calls.
2. **Role & Purpose:**
   They encode host `ros2_control` wheel velocity setpoints alongside `CMD_FLAG_ENABLE` (`0x01`) and `CMD_FLAG_ESTOP` (`0x02`) control bits onto the CAN bus, and decode them symmetrically on the MCU or `vcan_mcu_sim` side.
3. **Why They Were Necessary:**
   Directly casting raw byte buffers to C++ structs across heterogeneous architectures (x86_64/ARM64 Linux host vs. Xtensa/ESP32 MCU) invokes strict-aliasing undefined behavior and risks compiler-dependent struct padding mismatches. Zero-initializing unused bytes (`[6..7]`) also prevents leaking uninitialized stack memory onto the CAN bus.
4. **Alternative Approaches Considered:**
   We considered using `__attribute__((packed))` struct pointer casting or transmitting human-readable ASCII UART strings (e.g., `"L1200,R1200\n"`). Packed structs still cause undefined behavior on unaligned memory accesses, and ASCII strings consume multiple frames or UART bandwidth with parsing overhead.
5. **Why the Implemented Approach Was Chosen:**
   Fixed-offset `std::memcpy` is 100% standard-compliant C++, makes little-endian byte ordering explicit, and packs the entire command payload and sequence counter into a single deterministic 8-byte CAN frame.

### `encode_fb_wheel_vel_status(...)` & `decode_fb_wheel_vel_status(...)`

1. **What the Functions Are:**
   These inline functions serialize and deserialize `FbWheelVelStatus`—comprising `int16_t` left and right wheel velocities in `mrad/s`, `uint8_t mcu_state`, `uint8_t fault_flags`, `uint8_t heartbeat_seq`, and `uint8_t bus_load_pct`—into and from CAN frame `0x201`.
2. **Role & Purpose:**
   They carry closed-loop measured wheel velocities and real-time MCU health telemetry from the microcontroller back to `SocketCanSystemInterface` on the host at 100 Hz.
3. **Why They Were Necessary:**
   Combining velocity feedback and MCU fault status into a single 8-byte CAN frame halves bus utilization at 100 Hz compared to transmitting separate telemetry frames, leaving ample headroom on a 500 kbps bus.
4. **Alternative Approaches Considered:**
   We considered splitting velocity feedback and MCU status into two separate CAN IDs or encoding velocities as 32-bit IEEE-754 `float` values. Two 32-bit floats would consume all 8 bytes of a classic CAN frame, forcing status flags into a third frame.
5. **Why the Implemented Approach Was Chosen:**
   Representing velocities as `int16_t` `mrad/s` provides a dynamic range of `±32.767 rad/s` (far above the robot's `±20 rad/s` limit) at `0.001 rad/s` resolution while leaving 4 full bytes for `mcu_state`, `fault_flags`, `heartbeat_seq`, and `bus_load_pct`.

### `encode_fb_wheel_pos(...)` & `decode_fb_wheel_pos(...)`

1. **What the Functions Are:**
   These inline functions pack and unpack `FbWheelPos` (`int32_t left_pos_mrad`, `int32_t right_pos_mrad`) into and from CAN frame `0x202`.
2. **Role & Purpose:**
   They deliver cumulative 32-bit wheel angular positions (`±2.14 × 10^6 rad`, or roughly `±139 km` of travel at `r = 0.065 m`) to `diff_drive_controller` for odometry integration.
3. **Why They Were Necessary:**
   Transmitting 16-bit incremental encoder deltas per frame would permanently lose distance counts if even a single CAN frame were dropped or delayed, whereas 32-bit cumulative positions remain drift-free across transient frame loss.
4. **Alternative Approaches Considered:**
   We considered sending 16-bit delta counts per frame or 64-bit `double` positions split across two separate CAN IDs. Sixty-four-bit doubles would double CAN frame traffic for position feedback without improving odometry accuracy beyond `1 mrad` (`0.065 mm` linear travel).
5. **Why the Implemented Approach Was Chosen:**
   Two `int32_t` values fit exactly into one 8-byte CAN frame (`0x202`) with `0.001 rad` precision and zero practical wraparound risk over months of continuous operation.

---

## 3.3 `src/socketcan_interface.cpp` (`SocketCanInterface`)

### `SocketCanInterface::~SocketCanInterface()` & `SocketCanInterface::close()`

1. **What the Functions Are:**
   `close()` checks if `fd_ >= 0`, invokes POSIX `::close(fd_)`, and resets `fd_ = -1`. The destructor `~SocketCanInterface()` delegates directly to `close()`.
2. **Role & Purpose:**
   Together, they provide idempotent socket teardown during `on_deactivate()` and deterministic RAII cleanup of the Linux `PF_CAN` socket file descriptor when a `SocketCanInterface` instance is destroyed.
3. **Why They Were Necessary:**
   Without explicit idempotent `close()` and RAII cleanup, reloading `ros2_control` or restarting the controller manager could leak file descriptors or trigger double-close bugs on `fd_`.
4. **Alternative Approaches Considered:**
   We considered calling `::close(fd_)` only in the destructor or wrapping `fd_` in a `std::unique_ptr<int, Deleter>`. Destructor-only cleanup would keep the socket open after `on_deactivate()`, while a custom `unique_ptr` adds indirection for little gain.
5. **Why the Implemented Approach Was Chosen:**
   Standard C++ RAII encapsulation with an explicit idempotent `close()` method lets `on_deactivate()` release the CAN bus cleanly without destroying the `SocketCanSystemInterface` plugin instance.

### `SocketCanInterface::open(const std::string & interface_name, std::string & error_out)`

1. **What the Function Is:**
   `open()` creates a raw SocketCAN socket via `::socket(PF_CAN, SOCK_RAW, CAN_RAW)`, resolves the kernel interface index using `::ioctl(fd_, SIOCGIFINDEX, &ifr)` (storing `error_out` on failure), binds `struct sockaddr_can` (`AF_CAN`), and configures non-blocking I/O (`O_NONBLOCK`) via `::fcntl(fd_, F_SETFL, flags | O_NONBLOCK)`.
2. **Role & Purpose:**
   It establishes the kernel SocketCAN raw socket connection to either physical `can0` or virtual `vcan0`.
3. **Why It Was Necessary:**
   Without `O_NONBLOCK`, `read_frame()` would block the real-time `ros2_control` `read()` loop whenever the CAN bus is idle or the MCU is powered off, stalling `controller_manager` and freezing `/diagnostics`.
4. **Alternative Approaches Considered:**
   We considered using a blocking socket with `SO_RCVTIMEO` or relying on a user-space serial SLCAN daemon. Blocking with timeouts still introduces deterministic sleep jitter into the 50 Hz RT loop.
5. **Why the Implemented Approach Was Chosen:**
   Kernel `PF_CAN` with `O_NONBLOCK` provides sub-millisecond non-blocking reads, zero-copy kernel queuing, and native compatibility with `candump`, `cansend`, and `ip link`.

### `SocketCanInterface::send_frame(uint32_t can_id, const uint8_t data[8], uint8_t dlc)`

1. **What the Function Is:**
   `send_frame()` zero-initializes a `struct can_frame`, masks `can_id` with `CAN_SFF_MASK`, clamps `dlc` to `<= 8`, copies `data` into `frame.data`, and calls `::write(fd_, &frame, sizeof(frame))`, returning `true` only if the full `sizeof(frame)` bytes were written.
2. **Role & Purpose:**
   It transmits host `0x101` wheel velocity commands and virtual MCU `0x201`/`0x202` feedback frames onto the CAN bus.
3. **Why It Was Necessary:**
   Centralizing `struct can_frame` initialization, `CAN_SFF_MASK` masking, and DLC bounds clamping prevents buffer over-reads and malformed CAN frames across both `SocketCanSystemInterface` and `VcanMcuSimNode`.
4. **Alternative Approaches Considered:**
   We considered calling `::sendto()` per frame or pulling in `libsocketcan`. `libsocketcan` focuses on netlink link configuration rather than frame I/O, and `sendto()` is unnecessary on an already-bound `PF_CAN` socket.
5. **Why the Implemented Approach Was Chosen:**
   A direct `::write()` on a bound `PF_CAN` socket is minimal, dependency-free, and safe to call from the real-time `ros2_control` `write()` loop.

### `SocketCanInterface::read_frame(struct can_frame & frame_out)`

1. **What the Function Is:**
   `read_frame()` invokes `::read(fd_, &frame_out, sizeof(frame_out))` and returns a tri-state integer: `1` if a full `can_frame` was read, `0` if `errno` is `EAGAIN`/`EWOULDBLOCK` (or a partial read occurred), and `-1` on a hard socket error (e.g., interface brought down via `ip link set down`).
2. **Role & Purpose:**
   It provides non-blocking RX frame draining for both `SocketCanSystemInterface::read()` and `VcanMcuSimNode::tick()`.
3. **Why It Was Necessary:**
   Distinguishing "no frame currently available" (`0`) from "interface down or socket error" (`-1`) enables the real-time loop to immediately detect physical CAN adapter disconnection rather than waiting passively for a timeout.
4. **Alternative Approaches Considered:**
   We considered running `poll()`/`epoll()` in a dedicated RX thread protected by a mutex, or ignoring `errno` and returning a `bool`. Mutex-protected RX threads introduce lock contention into the RT loop, and a boolean hides hard socket errors.
5. **Why the Implemented Approach Was Chosen:**
   Direct non-blocking `::read()` in the `ros2_control` loop avoids mutex contention while giving immediate visibility into both normal empty-queue states and hard interface failures.

---

## 3.4 `src/socketcan_system.cpp` (`SocketCanSystemInterface`)

`SocketCanSystemInterface` manages two joints (`index 0: left_wheel_joint`, `index 1: right_wheel_joint`), configurable `can_interface` (default `"can0"`) and `can_timeout_ms` (default `100`), and shares lock-free `std::atomic` telemetry (`active_`, `rx_seen_`, `can_timeout_fault_`, `mcu_state_`, `mcu_fault_flags_`, `tx_count_`, `rx_count_`, `last_rx_steady_ns_`, `activate_steady_ns_`) with a 5 Hz background diagnostics thread.

### `now_steady_ns()` & `rad_s_to_mrad_s(double rad_s)`

1. **What the Functions Are:**
   `now_steady_ns()` reads `std::chrono::steady_clock::now()` and returns monotonic nanoseconds as `int64_t`. `rad_s_to_mrad_s(double rad_s)` multiplies `rad_s` by `1000.0`, rounds to the nearest integer via `std::llround`, and clamps the result to `[-32767, 32767]` before returning `int16_t`.
2. **Role & Purpose:**
   `now_steady_ns()` drives the CAN RX heartbeat watchdog and `/diagnostics` age reporting, while `rad_s_to_mrad_s()` converts floating-point `ros2_control` velocity commands into wire-format `int16_t` `mrad/s`.
3. **Why They Were Necessary:**
   Using wall-clock time (`system_clock` or `ROS` sim time) for hardware watchdogs would trigger false CAN timeouts during NTP clock steps. Likewise, casting an unclamped `double` directly to `int16_t` would wrap around on extreme commands and suddenly invert motor direction.
4. **Alternative Approaches Considered:**
   We considered using `rclcpp::Clock::now()` for timing and raw `static_cast<int16_t>(rad_s * 1000.0)` for conversion. Both introduce subtle failure modes (clock jumps and integer overflow).
5. **Why the Implemented Approach Was Chosen:**
   `std::chrono::steady_clock` is strictly monotonic and real-time safe, and `std::clamp` guarantees safe saturation at `±32.767 rad/s`.

### `SocketCanSystemInterface::~SocketCanSystemInterface()`

1. **What the Function Is:**
   The destructor calls `stop_diag_thread()` (setting `diag_running_ = false` and joining `diag_thread_`) followed by `can_.close()`.
2. **Role & Purpose:**
   It guarantees orderly shutdown of the background `/diagnostics` publisher thread and SocketCAN file descriptor when `controller_manager` unloads the plugin.
3. **Why It Was Necessary:**
   If a `std::thread` is still joinable when its destructor runs, C++ calls `std::terminate()`, crashing `ros2_control_node`; moreover, joining prevents the background thread from dereferencing destroyed atomic members.
4. **Alternative Approaches Considered:**
   Detaching `diag_thread_` (`detach()`) at startup so it runs independently until process exit.
5. **Why the Implemented Approach Was Chosen:**
   Explicitly joining `diag_thread_` via `stop_diag_thread()` eliminates use-after-free bugs during plugin reloads or clean shutdowns.

### `on_init(const hardware_interface::HardwareInfo & info)`

1. **What the Function Is:**
   `on_init()` validates the URDF `<ros2_control>` hardware description: it asserts exactly 2 joints, each with 1 `velocity` command interface and 2 state interfaces (`position` and `velocity`), reads `can_interface` and `can_timeout_ms` from `info_.hardware_parameters`, and zero-allocates `hw_positions_`, `hw_velocities_`, and `hw_commands_` (size 2).
2. **Role & Purpose:**
   It parses the URDF hardware configuration and initializes the joint state/command vectors before `controller_manager` claims resources.
3. **Why It Was Necessary:**
   Catching misconfigured URDF joint names or missing interfaces at load time prevents out-of-bounds memory accesses inside the 50 Hz `read()`/`write()` loop.
4. **Alternative Approaches Considered:**
   Hardcoding `"can0"` and `100 ms` inside C++, or reading ROS 2 node parameters separately from the URDF.
5. **Why the Implemented Approach Was Chosen:**
   Reading `<ros2_control>` `<param>` tags directly from `HardwareInfo` allows `amr.launch.py` and Xacro (`can_interface:=vcan0`) to switch interfaces cleanly with zero C++ edits.

### `export_state_interfaces()` & `export_command_interfaces()`

1. **What the Functions Are:**
   These overrides bind raw pointers to `hw_positions_[i]`, `hw_velocities_[i]`, and `hw_commands_[i]` into `hardware_interface::StateInterface` and `CommandInterface` descriptors for `left_wheel_joint` and `right_wheel_joint`.
2. **Role & Purpose:**
   They expose the wheel position/velocity states and velocity setpoints to `joint_state_broadcaster` and `diff_drive_controller`.
3. **Why They Were Necessary:**
   Implementing both exports is a mandatory contract of `hardware_interface::SystemInterface` so `controller_manager` can grant exclusive command ownership to `diff_drive_controller`.
4. **Alternative Approaches Considered:**
   Building a standalone topic-based ROS 2 driver node that publishes `/joint_states` and subscribes to `/cmd_vel` outside `ros2_control`.
5. **Why the Implemented Approach Was Chosen:**
   Using native `ros2_control` interfaces guarantees exact controller parity with `gz_ros2_control/GazeboSimSystem`.

### `on_configure()`, `on_activate()`, & `on_deactivate()`

1. **What the Functions Are:**
   `on_configure()` opens `can_` on `can_interface_` (returning `CallbackReturn::ERROR` if opening fails) and starts the 5 Hz diagnostics thread via `start_diag_thread()`. `on_activate()` zeroes `hw_commands_`, resets `rx_seen_` and `can_timeout_fault_`, timestamps `activate_steady_ns_` and `last_rx_steady_ns_`, and sets `active_ = true`. `on_deactivate()` sets `active_ = false`, immediately sends a `0x101` CAN frame with `CMD_FLAG_ESTOP` and zero velocities, stops the diagnostics thread, and closes `can_`.
2. **Role & Purpose:**
   They manage the `ros2_control` hardware lifecycle, ensuring SocketCAN resources are acquired during configuration, watchdog timers are armed cleanly on activation, and the MCU is explicitly braked on deactivation.
3. **Why They Were Necessary:**
   Opening SocketCAN in `on_init()` would make recovery harder, and arming the CAN timeout check without seeding `activate_steady_ns_` would cause immediate false-positive timeouts before the first `0x201` frame arrives. Sending `CMD_FLAG_ESTOP` in `on_deactivate()` ensures the robot brakes immediately on shutdown instead of coasting for 150 ms.
4. **Alternative Approaches Considered:**
   Opening the socket in `on_init()`, enabling `active_` in `on_configure()`, or simply closing the socket on deactivation and letting the MCU's 150 ms watchdog expire.
5. **Why the Implemented Approach Was Chosen:**
   Adhering strictly to `ros2_control` lifecycle semantics keeps motors disabled until controllers are active and achieves instantaneous hardware braking upon deactivation.

### `read(const rclcpp::Time &, const rclcpp::Duration &)` & `write(const rclcpp::Time &, const rclcpp::Duration &)`

1. **What the Functions Are:**
   At 50 Hz, `read()` drains all queued CAN frames in a `while` loop: `0x201` updates `hw_velocities_` (converting `mrad/s` to `rad/s`), `mcu_state_`, and `mcu_fault_flags_`; `0x202` updates `hw_positions_` (converting `mrad` to `rad`). Each valid frame updates `last_rx_steady_ns_`, sets `rx_seen_ = true`, and increments `rx_count_`. If `rx_seen_` is true and `age_ms > can_timeout_ms_` (or if `!rx_seen_` for `> 500 ms` after activation), `read()` latches `can_timeout_fault_ = true` and zeroes `hw_velocities_`. In `write()`, if `!active_ || can_timeout_fault_`, it transmits `0x101` with zero velocities and `CMD_FLAG_ESTOP`; otherwise it encodes `hw_commands_` with `CMD_FLAG_ENABLE`.
2. **Role & Purpose:**
   `read()` feeds encoder odometry to `diff_drive_controller` while monitoring MCU liveness, and `write()` streams 50 Hz velocity setpoints (or hardware E-STOP frames) to the ESP32.
3. **Why They Were Necessary:**
   Draining the socket in a `while` loop prevents stale buffered 100 Hz MCU frames from lagging behind the 50 Hz control loop. Latching `can_timeout_fault_` while returning `return_type::OK` keeps `write()` transmitting `CMD_FLAG_ESTOP` and keeps `/diagnostics` alive so `amr_safety` can observe and latch the fault.
4. **Alternative Approaches Considered:**
   Reading only one frame per `read()` cycle (which causes RX buffer lag when the MCU runs at 100 Hz vs. host 50 Hz) or returning `return_type::ERROR` on timeout (which halts `controller_manager` without sending `CMD_FLAG_ESTOP`).
5. **Why the Implemented Approach Was Chosen:**
   Full-drain `read()` + fault-latched `write()` guarantees zero-lag odometry, continuous 50 Hz host heartbeat to the MCU, and fail-safe E-STOP enforcement.

### `start_diag_thread()`, `stop_diag_thread()`, & `publish_diagnostics()`

1. **What the Functions Are:**
   `start_diag_thread()` spawns a `std::thread` running an internal `rclcpp::Node("amr_can_diagnostics")` at 5 Hz (`200 ms`) publishing `diagnostic_msgs::msg::DiagnosticArray` on `/diagnostics` from the atomic telemetry fields (`can_interface_`, `mcu_state_`, `last_rx_steady_ns_`, `tx_count_`, `rx_count_`, `can_timeout_fault_`). It reports `ERROR` if `can_timeout_fault_` is true or `mcu_state >= FAULT_WDT`.
2. **Role & Purpose:**
   It bridges real-time hardware state and CAN bus health to ROS 2 `/diagnostics` (consumed by `amr_safety`) without allocating memory or calling DDS locks inside the real-time `read()`/`write()` loop.
3. **Why They Were Necessary:**
   `rclcpp::Publisher::publish()` is not real-time safe and can block on DDS mutexes or heap allocations, which would introduce jitter into `diff_drive_controller`.
4. **Alternative Approaches Considered:**
   Publishing `/diagnostics` directly inside `read()`, or using `realtime_tools::RealtimePublisher` inside `SystemInterface`.
5. **Why the Implemented Approach Was Chosen:**
   A dedicated 5 Hz thread reading lock-free `std::atomic` fields guarantees zero RT jitter and decouples `amr_hardware` from `realtime_tools`.

---

## 3.5 `src/vcan_mcu_sim.cpp` (`VcanMcuSimNode`)

### `VcanMcuSimNode::VcanMcuSimNode()`, `steady_now()`, `tick()`, & `main()`

1. **What the Functions Are:**
   `VcanMcuSimNode` is a standalone `rclcpp::Node("vcan_mcu_sim")` declaring five parameters: `can_interface` (default `"vcan0"`), `inject_can_drop` (`false`), `inject_wheel_slip` (`false`), `inject_wdt_fault` (`false`), and `slip_factor` (`0.2`). It opens SocketCAN via `can_.open()` and runs `tick()` on a `10 ms` (`100 Hz`) wall timer. On each tick, `tick()` drains incoming `0x101` frames, checks `wdt_fault`, `CMD_FLAG_ESTOP`, `150 ms` command timeout, and `CMD_FLAG_ENABLE`, integrates first-order motor lag (`v += 0.25 * (target - v)` at `dt = 0.01 s`) and cumulative wheel positions, scales right-wheel velocity by `slip_factor` if `inject_wheel_slip` is true, and transmits `0x201` + `0x202` unless `inject_can_drop` is true. `main()` initializes `rclcpp`, spins `VcanMcuSimNode`, and shuts down cleanly.
2. **Role & Purpose:**
   It emulates the ESP32 microcontroller plant and closed-loop motor dynamics over Linux `vcan0`, enabling full SocketCAN protocol and fault-injection testing without physical hardware.
3. **Why They Were Necessary:**
   Testing `SocketCanSystemInterface` and `SafetySupervisorNode` against real CAN frames, 150 ms watchdog timeouts, and wheel slip scenarios inside Docker on a laptop requires a live virtual MCU speaking the exact `0x101`/`0x201`/`0x202` protocol.
4. **Alternative Approaches Considered:**
   We considered mocking `SocketCanSystemInterface` with an in-memory software stub, replaying static `cansend` scripts, or requiring physical ESP32 hardware for all CAN tests.
5. **Why the Implemented Approach Was Chosen:**
   Exercising real Linux `PF_CAN` sockets on `vcan0` tests the exact production `libamr_hardware.so` binary, while dynamic ROS 2 parameters (`ros2 param set /vcan_mcu_sim ...`) enable interactive fault injection and recovery during live demos.
