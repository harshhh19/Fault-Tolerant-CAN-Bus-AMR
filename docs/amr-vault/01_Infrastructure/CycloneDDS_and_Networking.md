---
title: "CycloneDDS, Gazebo Transport & Host Networking"
tags: [amr, ros2-jazzy, cyclonedds, networking, udev]
status: active
source_files:
  - "docker/cyclonedds.xml"
  - "workspace/src/amr_bringup/launch/amr.launch.py"
  - "host/99-amr-devices.rules.example"
---

# CycloneDDS, Gazebo Transport & Host Networking

Back to [[00_Dashboard_MOC]].

## CycloneDDS Configuration (`docker/cyclonedds.xml`)
The container sets `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` and mounts `./docker/cyclonedds.xml` at `/etc/amr/cyclonedds.xml:ro`.

- **Single-Host Loopback (`lo`):** Pins `<NetworkInterface name="lo"/>` with `<MaxAutoParticipantIndex>100</MaxAutoParticipantIndex>`.
- **Why not `autodetermine="true"`?** On Linux laptops with Wi-Fi or VPN interfaces, `autodetermine` can select an interface that drops multicast loopback, causing `ros2 node list` and Nav2 lifecycle managers to fail discovery even on the same host.
- **Multi-Host (PC ↔ Jetson):** Replace `"lo"` with the physical Ethernet interface (e.g., `<NetworkInterface name="enp3s0"/>`).

## Gazebo Transport Loopback (`GZ_IP=127.0.0.1`)
> [!IMPORTANT]
> Inside `amr.launch.py`, `SetEnvironmentVariable("GZ_IP", "127.0.0.1")` is set whenever `use_sim:=true`. Without `GZ_IP=127.0.0.1`, `ros_gz_sim create` and `ros_gz_bridge` hang on `Requesting list of world names.` under `network_mode: host`.

## Host Hardware Udev Rules (`host/99-amr-devices.rules.example`)
Maps USB-serial adapters by `ATTRS{serial}` to persistent device symlinks:
- `/dev/amr_mcu` (`MODE="0666"`)
- `/dev/amr_lidar` (`MODE="0666"`)

SocketCAN interfaces (`can0` / `vcan0`) are exposed via [[Docker_and_Overlays]] (`compose.hw.yaml`).

Related: [[SocketCAN_ros2_control]], [[Dev_Workflow_and_Commands]].
