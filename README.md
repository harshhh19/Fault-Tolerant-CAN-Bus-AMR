# amr-dev: ROS 2 Jazzy + Gazebo Harmonic container

One image, one launcher, same behaviour on Linux (CachyOS/Arch/Ubuntu) and Windows 11 (WSL2).
Stack: `osrf/ros:jazzy-desktop`, Gazebo Harmonic, `ros2_control` + `gz_ros2_control`, Nav2,
slam_toolbox, robot_localization, CycloneDDS, MCAP, serial/CAN/USB tools, gdb/valgrind, ccache.

## Quick start

```bash
./dev.sh            # first run builds the image (~10-20 min), then drops you in a shell
./dev.sh doctor     # host checks + in-container self test (add --sim for a headless Gazebo run)
```

Put ROS packages in `workspace/src/`. Inside the container:

```bash
rdi          # rosdep install
cb           # colcon build --symlink-install (ccache enabled)
ros2 launch gz_ros2_control_demos diff_drive_example.launch.py   # GUI smoke test
```

`build/ install/ log/` live in `workspace/` on the host, owned by your UID (no root-owned files).

## Linux (CachyOS)

```bash
sudo pacman -S docker docker-compose nvidia-container-toolkit xorg-xhost
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl enable --now docker
sudo usermod -aG docker $USER      # log out/in once
```

`dev.sh` runs `xhost +local:docker` for you and enables the NVIDIA overlay automatically when
`nvidia-smi` and the toolkit are found. On a Wayland session the GUI runs through XWayland.
Force a mode with `AMR_GPU=none ./dev.sh` or `AMR_GPU=nvidia ./dev.sh`.

## Windows 11

1. `wsl --install -d Ubuntu-24.04`, reboot, then install **Docker Desktop** (WSL2 backend,
   enable integration for Ubuntu-24.04). Keep your NVIDIA Windows driver current.
2. Clone this repo **inside WSL** (`~/amr-dev`), not under `C:\`.
3. In the WSL shell run `./dev.sh`, or from PowerShell `.\dev.ps1`.

GUI uses WSLg; rendering goes through Mesa's D3D12 backend on `/dev/dxg` (on the Windows GPU).
Limits on Windows: USB needs [usbipd-win](https://github.com/dorssel/usbipd-win) attach, and the stock
WSL kernel may lack SocketCAN or some USB-serial drivers. Host networking reaches other containers
and WSL, not your LAN, unless WSL mirrored networking is enabled (matters for PC <-> Jetson DDS).

## Runtime settings (what the overlays apply)

| Need | How it is done |
|---|---|
| GPU (Linux) | `compose.nvidia.yaml`: nvidia device reservation, `NVIDIA_VISIBLE_DEVICES/DRIVER_CAPABILITIES=all`, PRIME offload vars |
| Display | `/tmp/.X11-unix` + `DISPLAY` (+ WSLg mounts on Windows), Qt forced to xcb |
| Network/IPC | `network_mode: host`, `ipc: host` |
| Hardware | `compose.hw.yaml`: `privileged` + `/dev:/dev` + `/run/udev` (hotplug works). Disable with `AMR_HW=0` for sim-only |
| Permissions | container user = your UID/GID, plus host `video/render/dialout|uucp/input` GIDs |
| Middleware | `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, config in `docker/cyclonedds.xml` |

Real hardware: copy `host/99-amr-devices.rules.example` to the host's `/etc/udev/rules.d/`, fill in
your serial numbers, and `/dev/amr_mcu` / `/dev/amr_lidar` will appear in the container.

## Commands

`./dev.sh [shell|build [--no-cache]|up|down|status|exec <cmd>|doctor [--sim]]`
