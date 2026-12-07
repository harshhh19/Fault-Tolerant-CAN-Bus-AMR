---
title: "Docker Container & Compose Overlays"
tags: [amr, ros2-jazzy, docker, infrastructure]
status: active
source_files:
  - "compose.yaml"
  - "compose.hw.yaml"
  - "compose.nvidia.yaml"
  - "compose.wslg.yaml"
  - "docker/Dockerfile"
---

# Docker Container & Compose Overlays

Back to [[00_Dashboard_MOC]].

## Base Image (`docker/Dockerfile`)
Built on `osrf/ros:jazzy-desktop`, installing:
- **Simulation & Control:** `ros-jazzy-ros-gz`, `ros-jazzy-gz-ros2-control`, `ros-jazzy-ros2-control`, `ros-jazzy-ros2-controllers`, `ros-jazzy-xacro`
- **Navigation & Diagnostics:** `ros-jazzy-robot-localization`, `ros-jazzy-slam-toolbox`, `ros-jazzy-navigation2`, `ros-jazzy-nav2-bringup`, `ros-jazzy-twist-mux`, `ros-jazzy-diagnostic-updater`, `ros-jazzy-tf2-tools`
- **Middleware & Tooling:** `ros-jazzy-rmw-cyclonedds-cpp`, `can-utils`, `iproute2`, `ccache`, `gdb`, `valgrind`
- **Non-root User (`dev`):** Matches host `HOST_UID`/`HOST_GID` so `workspace/build/`, `install/`, and `log/` are never root-owned.

## Compose Overlay Stack

| File | Purpose | Key Settings |
|---|---|---|
| `compose.yaml` | Base service (`amr-dev:jazzy`) | `network_mode: host`, `ipc: host`, `init: true`, mounts `./workspace:/home/dev/ws`, `./docker/cyclonedds.xml:/etc/amr/cyclonedds.xml:ro`, `ccache`, `gz-cache` |
| `compose.hw.yaml` | Physical hardware passthrough | `privileged: true`, `/dev:/dev`, `/run/udev:/run/udev:ro` (disable with `AMR_HW=0`) |
| `compose.nvidia.yaml` | Linux NVIDIA GPU | `NVIDIA_VISIBLE_DEVICES=all`, `__NV_PRIME_RENDER_OFFLOAD=1`, `__GLX_VENDOR_LIBRARY_NAME=nvidia` |
| `compose.wslg.yaml` | Windows 11 WSL2 GUI | `/dev/dxg`, `/mnt/wslg`, `GALLIUM_DRIVER=d3d12` |

> [!TIP]
> For headless automated verification on any machine, launch with `AMR_HW=0 AMR_GPU=none ./dev.sh up`.

Related: [[CycloneDDS_and_Networking]], [[Dev_Workflow_and_Commands]].
