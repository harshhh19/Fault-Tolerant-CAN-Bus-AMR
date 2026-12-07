---
title: "01 - Docker & Host Infrastructure"
tags:
  - amr-dev
  - codebase-notes
  - docker
  - infrastructure
  - cyclonedds
  - wslg
  - nvidia
status: complete
---

# 01 — Docker & Host Infrastructure

> **Back-links:** [[00_Dashboard_MOC]] · [[00_Full_Codebase_Audit]]  
> **Related Topic Notes:** [[Docker_and_Overlays]] · [[CycloneDDS_and_Networking]] · [[Dev_Workflow_and_Commands]]

This note documents the containerization, host-device passthrough, GPU/display forwarding, DDS networking, and developer-launcher infrastructure of `amr-dev`. Together, these files provide a reproducible ROS 2 Jazzy + Gazebo Harmonic environment that runs identically across native Linux, hybrid NVIDIA laptops, and Windows 11 WSL2 (WSLg).

---

## 1. Docker Compose Overlays

### 1.1 `compose.yaml`

#### 1. What It Is
`compose.yaml` is the base Docker Compose service definition (`name: amr-dev`, service `amr`) built on `image: amr-dev:jazzy` using `dockerfile: docker/Dockerfile`. It passes `USER_UID=${HOST_UID:-1000}` and `USER_GID=${HOST_GID:-1000}` as build arguments, runs with `network_mode: host`, `ipc: host`, `init: true`, `stdin_open: true`, `tty: true`, and `command: sleep infinity` so developers can attach multiple interactive shells. It exports `DISPLAY`, `ROS_DOMAIN_ID` (`0`), `ROS_AUTOMATIC_DISCOVERY_RANGE` (`SUBNET`), `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, `QT_X11_NO_MITSHM=1`, and `QT_QPA_PLATFORM=xcb`. It also attaches host supplementary groups (`GID_VIDEO`, `GID_RENDER`, `GID_SERIAL`, `GID_INPUT`), bind-mounts `/tmp/.X11-unix`, `./workspace:/home/dev/ws`, and `./docker/cyclonedds.xml:/etc/amr/cyclonedds.xml:ro`, and persists `ccache` (`/home/dev/.ccache`) and `gz-cache` (`/home/dev/.gz`) across container rebuilds.

#### 2. Role & Purpose
It serves as the single canonical runtime contract for the `amr` container. By centralizing networking, shared memory, GUI display sockets, workspace bind-mounts, and compiler/Gazebo caches into one base file, it guarantees that every developer and CI/evaluation session starts with identical ROS 2 middleware, Qt rendering flags, and host-matched file ownership.

#### 3. Why It Was Necessary
ROS 2 DDS discovery, Gazebo Harmonic rendering, RViz2, and `colcon` workspace builds all fail or degrade severely in isolated bridge networks or mismatched-UID containers. Without `network_mode: host` and `ipc: host`, CycloneDDS multicast discovery and shared-memory transport are blocked or slowed across container boundaries. Without `QT_X11_NO_MITSHM=1` and `QT_QPA_PLATFORM=xcb`, Qt5/Qt6 applications (RViz2 and Gazebo GUI) crash with `BadShmSeg` errors over X11/XWayland. Finally, without host UID/GID mapping, `colcon build` inside the container creates `build/`, `install/`, and `log/` directories owned by `root` on the host filesystem.

#### 4. Alternative Approaches Considered
We considered using Docker bridge networking with explicit port-forwarding ranges for DDS and Gazebo Transport, running the container as `root` to bypass device/file permission issues, or maintaining completely separate monolithic `compose.*.yaml` files for Linux, NVIDIA, and WSL2. Bridge networking breaks dynamic ephemeral UDP ports used by DDS participant discovery, running as `root` pollutes the host workspace with root-owned build artifacts, and duplicating base definitions across three files causes configuration drift.

#### 5. Why the Implemented Approach Was Chosen
Composable Docker Compose overlays (`docker compose -f compose.yaml -f ...`) keep the base `amr` service completely DRY while cleanly layering platform-specific capabilities on top. Combining `network_mode: host`, `ipc: host`, persistent `ccache`/`gz-cache` volumes, and `.env`-driven UID/GID mapping delivers native-like performance, zero-overhead DDS/SHM, and clean host file ownership across all supported platforms.

---

### 1.2 `compose.hw.yaml`

#### 1. What It Is
`compose.hw.yaml` is a minimal Docker Compose overlay for the `amr` service that sets `privileged: true` and bind-mounts `/dev:/dev` and `/run/udev:/run/udev:ro`. It is automatically layered by `dev.sh` whenever `AMR_HW` is enabled (the default on Linux/WSL) and omitted when `AMR_HW=0` is set for pure simulation runs.

#### 2. Role & Purpose
It grants the containerized ROS 2 stack direct, dynamic access to host hardware peripherals—specifically USB-to-UART adapters (ESP32 MCU, 2D LiDAR), Linux SocketCAN interfaces (`can0` / `vcan0`), and udev device-enumeration metadata.

#### 3. Why It Was Necessary
Physical robot bringup and hardware-in-the-loop testing require access to `/dev/ttyUSB*`, `/dev/amr_mcu`, `/dev/amr_lidar`, and `/dev/bus/usb` device nodes that may be hot-plugged or reset after the container has already started. Without `/dev` and `/run/udev:ro`, unplugging and replugging a microcontroller or LiDAR would leave the container unable to see the re-enumerated device node.

#### 4. Alternative Approaches Considered
We considered enumerating static `--device` mappings in `compose.yaml` (for example, `/dev/ttyUSB0:/dev/ttyUSB0`). However, static `devices:` entries fail if the hardware is not plugged in at `docker compose up` time, and they break whenever a USB device reconnects under a different minor number or `/dev/ttyUSB1`.

#### 5. Why the Implemented Approach Was Chosen
Isolating `privileged: true` and `/dev` + `/run/udev:ro` inside a toggleable overlay (`AMR_HW=0` vs `1`) provides seamless USB hotplug and SocketCAN support for hardware runs while allowing simulation-only users to run completely unprivileged.

---

### 1.3 `compose.nvidia.yaml`

#### 1. What It Is
`compose.nvidia.yaml` is a GPU passthrough overlay that injects `NVIDIA_VISIBLE_DEVICES=all`, `NVIDIA_DRIVER_CAPABILITIES=all`, `__NV_PRIME_RENDER_OFFLOAD=1`, and `__GLX_VENDOR_LIBRARY_NAME=nvidia` into the `amr` service environment, along with a `deploy.resources.reservations.devices` block requesting `driver: nvidia`, `count: all`, `capabilities: [gpu]`.

#### 2. Role & Purpose
It enables hardware-accelerated OpenGL and Vulkan rendering inside the container for Gazebo Harmonic (`ogre2` render engine and `gpu_lidar` raytracing) and RViz2 on native Linux machines with NVIDIA GPUs, including hybrid Intel/AMD + NVIDIA Optimus laptops.

#### 3. Why It Was Necessary
Without `nvidia-container-toolkit` device reservations and PRIME render-offload variables, Gazebo's `Sensors` system (`ogre2`) and `gpu_lidar` plugin silently fall back to Mesa `llvmpipe` software rendering on the CPU. That fallback causes single-digit frame rates, high CPU saturation that starves Nav2/SLAM, or GLSL shader compilation failures.

#### 4. Alternative Approaches Considered
We considered embedding the `deploy.resources.reservations.devices` block directly in `compose.yaml` or asking users to manually pass `--gpus all` to `docker run`. Baking NVIDIA reservations into `compose.yaml` causes `docker compose up` to abort with a daemon error on Intel/AMD-only Linux hosts and Windows WSL2 hosts where `nvidia-container-toolkit` is absent.

#### 5. Why the Implemented Approach Was Chosen
Isolating NVIDIA-specific reservations in `compose.nvidia.yaml` and auto-detecting `/dev/nvidia0` + `nvidia-container-toolkit` in `dev.sh` makes GPU acceleration automatic on supported Linux hosts without breaking portability on non-NVIDIA machines.

---

### 1.4 `compose.wslg.yaml`

#### 1. What It Is
`compose.wslg.yaml` is a Windows 11 WSL2 / WSLg overlay that bind-mounts `/dev/dxg:/dev/dxg`, `/mnt/wslg:/mnt/wslg`, and `/usr/lib/wsl:/usr/lib/wsl:ro`, and sets `GALLIUM_DRIVER=d3d12` in the container environment.

#### 2. Role & Purpose
It bridges Gazebo Harmonic (Ogre2) and RViz2 OpenGL calls inside the Linux container to the Windows host GPU through WSLg's Wayland/XWayland server and Mesa's Direct3D 12 (`d3d12`) Gallium paravirtualization driver.

#### 3. Why It Was Necessary
WSL2 does not expose standard Linux `/dev/dri/renderD*` DRM nodes in the same manner as bare-metal Linux; instead, GPU paravirtualization is exposed via `/dev/dxg` and `/usr/lib/wsl`. Without those mounts and `GALLIUM_DRIVER=d3d12`, Gazebo and RViz2 either fail to open an X11 display or fall back to slow software rasterization.

#### 4. Alternative Approaches Considered
We considered requiring Windows users to install and configure a third-party Windows X server (such as VcXsrv or X410) with `LIBGL_ALWAYS_INDIRECT=1` over TCP. That approach breaks OpenGL 3.3+/4.x core profiles required by Ogre2 and adds fragile firewall and display-scaling issues.

#### 5. Why the Implemented Approach Was Chosen
Native WSLg + Mesa `d3d12` requires zero third-party Windows software, supports hardware-accelerated 3D rendering for Gazebo `gpu_lidar` and Ogre2, and is automatically selected by `dev.sh` when `/proc/version` indicates WSL2.

---

## 2. Container Image, Networking & Runtime Scripts

### 2.1 `docker/Dockerfile`

#### 1. What It Is
`docker/Dockerfile` is a single-image, multi-layer Dockerfile built atop `osrf/ros:jazzy-desktop`. It installs `ros-jazzy-ros-gz`, `ros-jazzy-gz-ros2-control`, `ros-jazzy-ros2-control`, `ros-jazzy-ros2-controllers`, `ros-jazzy-robot-localization`, `ros-jazzy-slam-toolbox`, `ros-jazzy-navigation2`, `ros-jazzy-nav2-bringup`, `ros-jazzy-twist-mux`, `ros-jazzy-rmw-cyclonedds-cpp`, `ros-jazzy-diagnostic-updater`, and Python packages (`python3-numpy`, `python3-pil`), alongside system/debugging utilities (`can-utils`, `iproute2`, `ccache`, `gdb`, `valgrind`). It creates a non-root user `dev` matching `USER_UID`/`USER_GID` with passwordless `sudo`, copies `entrypoint.sh`, `ros_env.sh`, and `selftest.sh` into `/etc/amr/` or `/usr/local/bin/`, and runs `rosdep update`.

#### 2. Role & Purpose
It provides a self-contained, batteries-included development, simulation, and hardware runtime image with every build tool, CAN utility, SLAM/Nav2 dependency, and debugger pre-installed.

#### 3. Why It Was Necessary
Relying on manual `apt install` commands inside a running container is non-reproducible and loses all installed packages whenever the container is recreated. Pre-installing `ccache`, `gdb`, `valgrind`, and `can-utils` guarantees that every developer and automated test starts with an identical, verified toolchain.

#### 4. Alternative Approaches Considered
We considered starting from a minimal `ros:jazzy-ros-core` image and compiling Nav2, Gazebo, and `ros2_control` from source, or splitting the environment into separate `sim` and `hw` Dockerfiles. Compiling the full stack from source adds 30–60 minutes to image builds, while splitting images introduces subtle version skew between simulation and robot deployments.

#### 5. Why the Implemented Approach Was Chosen
Building atop `osrf/ros:jazzy-desktop` minimizes build time while including all Qt/RViz2/OpenGL libraries, and a single unified image guarantees 100% binary parity between Gazebo simulation and physical hardware bringup.

---

### 2.2 `docker/cyclonedds.xml`

#### 1. What It Is
`docker/cyclonedds.xml` is the CycloneDDS XML profile bind-mounted read-only at `/etc/amr/cyclonedds.xml` (referenced via `CYCLONEDDS_URI=file:///etc/amr/cyclonedds.xml`). Inside `<Domain id="any"><General><Interfaces>`, it pins `<NetworkInterface name="lo"/>` and sets `<Discovery><MaxAutoParticipantIndex>100</MaxAutoParticipantIndex></Discovery>`. Commented instructions at the top of the file explain how to replace `"lo"` with a physical NIC (e.g., `"enp3s0"`) for multi-host PC ↔ Jetson DDS.

#### 2. Role & Purpose
It restricts CycloneDDS discovery and participant traffic exclusively to the Linux loopback interface (`lo`) during single-host development and Gazebo simulation, while allowing up to 100 concurrent ROS 2 participants per host.

#### 3. Why It Was Necessary
Because the container uses `network_mode: host`, CycloneDDS by default binds every active network interface on the host. On laptops connected to corporate Wi-Fi, VPNs, or mobile hotspots that block UDP multicast or introduce high jitter, DDS discovery either fails intermittently or leaks robot topics onto shared LANs. Furthermore, the default `MaxAutoParticipantIndex` (around 10–20) can be exhausted when launching Nav2 + SLAM + Gazebo + `ros2_control` + RViz2 simultaneously.

#### 4. Alternative Approaches Considered
We considered leaving `CYCLONEDDS_URI` unset or falling back to FastDDS with default UDPv4/SHM profiles. Both approaches suffer from multi-interface multicast storms on laptops and occasional participant-index exhaustion under large multi-node launches.

#### 5. Why the Implemented Approach Was Chosen
Pinning `lo` in `cyclonedds.xml` and raising `MaxAutoParticipantIndex` to `100` delivers instantaneous, deterministic discovery on a single machine while keeping multi-machine deployment a one-line documented edit.

---

### 2.3 `docker/entrypoint.sh` & `docker/ros_env.sh`

#### 1. What They Are
`docker/entrypoint.sh` is the container's `ENTRYPOINT` wrapper that sources `/etc/amr/ros_env.sh` and calls `exec "$@"` to hand PID 1 / command execution over to the requested command. `docker/ros_env.sh` is a POSIX/Bash setup script sourced both by `entrypoint.sh` (for non-interactive `docker exec` and `BASH_ENV`) and by `~/.bashrc` (for interactive terminals). It sources `/opt/ros/jazzy/setup.bash` and `~/ws/install/setup.bash` (if built), exports `CMAKE_C_COMPILER_LAUNCHER=ccache` and `CMAKE_CXX_COMPILER_LAUNCHER=ccache`, configures a custom `(amr-dev)` prompt, and defines five developer aliases: `cb` (`colcon build --symlink-install --event-handlers console_cohesion+`), `cbs` (`colcon build --symlink-install --packages-select`), `ct` (`colcon test && colcon test-result --verbose`), `rdi` (`rosdep install --from-paths src --ignore-src -r -y`), and `src` (`. ~/ws/install/setup.bash`).

#### 2. Role & Purpose
Together, they guarantee that every interactive shell, `docker exec` command, and `colcon` build inside the container automatically inherits the ROS 2 Jazzy environment, the compiled workspace overlay, and `ccache` compiler acceleration.

#### 3. Why They Were Necessary
`docker exec` and non-interactive shells do not evaluate `~/.bashrc`. Without an entrypoint sourcing `ros_env.sh`, running `./dev.sh exec ros2 topic list` or `./dev.sh build` would fail with `ros2: command not found` or miss workspace-built packages like `amr_bringup` and `amr_hardware`. Similarly, without centralized `ccache` variables, incremental C++ rebuilds would recompile unchanged translation units from scratch.

#### 4. Alternative Approaches Considered
We considered wrapping every `docker exec` call in `dev.sh` with `bash -lc "..."` or placing all exports solely inside `/home/dev/.bashrc`. Relying on `bash -lc` breaks direct `docker compose exec` invocations outside `dev.sh`, and `~/.bashrc` is skipped by non-interactive scripts.

#### 5. Why the Implemented Approach Was Chosen
Handling environment initialization in `entrypoint.sh` + `/etc/amr/ros_env.sh` keeps `dev.sh` and manual `docker exec` calls clean and uniform, while interactive-only guards (`case $- in *i*)`) prevent aliases and `PS1` from interfering with non-interactive subshells.

---

### 2.4 `docker/selftest.sh`

#### 1. What It Is
`docker/selftest.sh` is an in-container diagnostic script defining `ok()`, `bad()`, and `chk()` bash helpers. It verifies that 19 required ROS 2 Jazzy packages are installed, confirms `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, checks CLI tools (`gz`, `colcon`, `candump`, `cansend`), inspects OpenGL hardware acceleration via `glxinfo`, checks device nodes, and optionally runs a 300-iteration headless `gz sim` smoke test when passed `--sim`.

#### 2. Role & Purpose
It acts as a fast, automated pre-flight check to validate that the container image, GPU drivers, CycloneDDS configuration, and Gazebo physics engine are healthy before launching full navigation or SLAM stacks.

#### 3. Why It Was Necessary
Silent environment misconfigurations—such as missing `ros-jazzy-gz-ros2-control`, broken WSLg D3D12 OpenGL acceleration, or stale `rmw_fastrtps` defaults—otherwise manifest as cryptic runtime crashes deep inside a multi-node `amr.launch.py` startup.

#### 4. Alternative Approaches Considered
We considered documenting a manual checklist of `ros2 pkg list` and `glxinfo` commands in `README.md` for users to run by hand. Manual checklists are frequently skipped and hard to parse consistently across platforms.

#### 5. Why the Implemented Approach Was Chosen
A single self-contained script (`./dev.sh selftest` or `./dev.sh selftest --sim`) gives immediate green/red pass/fail feedback in seconds and doubles as an automated CI/container-build verification gate.

---

### 2.5 `host/99-amr-devices.rules.example`

#### 1. What It Is
`host/99-amr-devices.rules.example` is a template Linux `udev` rules file containing two `SUBSYSTEM=="tty"` rules matching `ATTRS{idVendor}=="10c4"`, `ATTRS{idProduct}=="ea60"` (Silicon Labs CP2102 USB-UART bridges) and distinct `ATTRS{serial}` strings (`REPLACE_MCU_SERIAL` and `REPLACE_LIDAR_SERIAL`), creating persistent symlinks `/dev/amr_mcu` and `/dev/amr_lidar` with `MODE="0666"`.

#### 2. Role & Purpose
It provides deterministic, hardware-bound device paths on the host (and inside the container via `compose.hw.yaml`) so ROS 2 drivers and flash scripts always address the correct physical peripheral regardless of USB enumeration order.

#### 3. Why It Was Necessary
Both the ESP32 devkit and many 2D LiDARs use identical CP2102 (`10c4:ea60`) USB-UART chips. Depending on which USB cable is plugged in first or how the kernel enumerates hubs at boot, `/dev/ttyUSB0` and `/dev/ttyUSB1` frequently swap, which would otherwise send motor commands to the LiDAR or read LiDAR frames as MCU telemetry.

#### 4. Alternative Approaches Considered
We considered hardcoding `/dev/ttyUSB0` and `/dev/ttyUSB1` in launch files or matching only by `idVendor`/`idProduct`. Hardcoding breaks on reboot or replug, and `VID:PID` alone cannot distinguish two identical CP2102 bridges.

#### 5. Why the Implemented Approach Was Chosen
Matching on `ATTRS{serial}` in `udev` is the standard Linux robotics practice: it binds each physical board to `/dev/amr_mcu` or `/dev/amr_lidar` permanently and grants non-root `MODE="0666"` access.

---

## 3. Developer Launcher Scripts (`dev.sh` & `dev.ps1`)

### 3.1 `dev.sh`

#### 1. What It Is
`dev.sh` is the primary Bash CLI wrapper (`build`, `up`, `shell`, `exec`, `selftest`, `down`, `doctor`, `logs`, `vcan`) that automates `.env` generation, platform/GPU overlay selection, X11 authorization, and container lifecycle management. Internally, it implements:
- `is_wsl()`: Greps `/proc/version` for `microsoft` to detect Windows 11 WSL2.
- `gid_of(name)`: Queries `getent group` to populate `.env` with `HOST_UID`, `HOST_GID`, `GID_VIDEO`, `GID_RENDER`, `GID_SERIAL`, and `GID_INPUT`.
- `die(msg)`: Prints an error message to `stderr` and exits with status `1`.
- `dc(...)`: Executes `docker compose` with the dynamically assembled `-f` overlay array (`compose.yaml` + optional `compose.hw.yaml`, `compose.nvidia.yaml`, `compose.wslg.yaml`).
- `allow_x11()`: Runs `xhost +local:docker` on native Linux X11/XWayland sessions.
- `ensure_image()` / `ensure_up()`: Builds `amr-dev:jazzy` if absent and brings up the `amr` service in detached mode.

#### 2. Role & Purpose
It abstracts away all platform-specific Docker Compose flags, X11 permissions, and host UID/GID plumbing behind simple single-word commands like `./dev.sh shell` and `./dev.sh build`.

#### 3. Why It Was Necessary
Asking developers to remember and type multi-flag `docker compose -f compose.yaml -f compose.hw.yaml -f compose.nvidia.yaml exec -it amr bash` commands, manually export host GIDs into `.env`, and run `xhost +local:docker` after every reboot is error-prone and slows down daily iteration.

#### 4. Alternative Approaches Considered
We considered documenting raw `docker compose` commands in `README.md` or using a `Makefile`. A `Makefile` handles argument forwarding awkwardly (`make exec CMD="..."`) and lacks clean runtime detection for WSLg vs NVIDIA vs `AMR_HW=0`.

#### 5. Why the Implemented Approach Was Chosen
A self-contained POSIX/Bash script (`dev.sh`) handles OS/GPU auto-detection, `.env` generation, `xhost` management, and arbitrary argument forwarding (`./dev.sh exec ...`) cleanly with zero external dependencies.

---

### 3.2 `dev.ps1`

#### 1. What It Is
`dev.ps1` is a lightweight PowerShell wrapper for Windows 11 users that translates the current Windows repository path into a WSL2 path via `wsl wslpath -a` and forwards all CLI arguments directly to `./dev.sh` inside the default WSL2 distribution.

#### 2. Role & Purpose
It allows Windows developers to manage the container (`.\dev.ps1 shell`, `.\dev.ps1 build`, `.\dev.ps1 selftest`) directly from PowerShell or Windows Terminal without manually opening a WSL2 shell and `cd`-ing into `/mnt/...` or `~/...`.

#### 3. Why It Was Necessary
WSL2 and Docker Desktop/WSLg workflows often start in a Windows PowerShell terminal. Without a thin path-translating wrapper, Windows users would have to maintain parallel PowerShell logic that inevitably diverges from `dev.sh`.

#### 4. Alternative Approaches Considered
We considered duplicating all overlay-detection and `.env`-generation logic in PowerShell (`dev.ps1`), or requiring Windows users to never use PowerShell. Duplicating logic across Bash and PowerShell creates a maintenance burden.

#### 5. Why the Implemented Approach Was Chosen
Forwarding `wsl wslpath -a` directly into `./dev.sh` keeps 100% of the business logic in a single Bash script while giving Windows users a native PowerShell entry point.
