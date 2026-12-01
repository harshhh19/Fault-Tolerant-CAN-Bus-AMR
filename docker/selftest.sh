#!/usr/bin/env bash
# amr-selftest [--sim]  -- verifies the toolchain inside the container.
# --sim additionally boots a headless Gazebo server for a few hundred steps.
. /etc/amr/ros_env.sh
pass=0; fail=0
ok()  { printf '  [ ok ] %s\n' "$1"; pass=$((pass+1)); }
bad() { printf '  [FAIL] %s\n' "$1"; fail=$((fail+1)); }
chk() { local name=$1; shift; if "$@" >/dev/null 2>&1; then ok "$name"; else bad "$name"; fi; }

echo "ROS packages"
for p in ros_gz_sim ros_gz_bridge gz_ros2_control controller_manager diff_drive_controller \
         joint_state_broadcaster xacro joint_state_publisher robot_localization slam_toolbox \
         nav2_bringup twist_mux teleop_twist_keyboard rmw_cyclonedds_cpp diagnostic_updater \
         tf2_tools rqt_tf_tree plotjuggler_ros rosbag2_storage_mcap ament_lint_auto; do
  chk "$p" ros2 pkg prefix "$p"
done

echo "Middleware"
[ "$RMW_IMPLEMENTATION" = "rmw_cyclonedds_cpp" ] && ok "RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION" || bad "RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION"

echo "Tools"
for t in gz colcon rosdep vcs ccache clang-format gdb valgrind htop candump cansend ip lsusb cmake git; do
  chk "$t" command -v "$t"
done
chk "libserial headers" test -e /usr/include/SerialStream.h -o -e /usr/include/libserial/SerialStream.h
chk "gz sim version" gz sim --versions

echo "Graphics"
if command -v glxinfo >/dev/null && [ -n "$DISPLAY" ]; then
  r=$(glxinfo -B 2>/dev/null | grep -E "OpenGL renderer" | sed 's/.*: //')
  if [ -z "$r" ]; then bad "OpenGL (no X display reachable: run xhost on host)"
  elif echo "$r" | grep -qiE "llvmpipe|softpipe"; then bad "OpenGL is SOFTWARE rendering: $r"
  else ok "OpenGL renderer: $r"; fi
else
  bad "no DISPLAY / glxinfo"
fi

echo "Hardware nodes (informational)"
for d in /dev/amr_mcu /dev/amr_lidar; do [ -e "$d" ] && echo "  found $d" || echo "  missing $d (expected unless hardware attached + udev rules installed)"; done

if [ "$1" = "--sim" ]; then
  echo "Headless Gazebo"
  if timeout 90 gz sim -s -r --iterations 300 empty.sdf >/dev/null 2>&1; then ok "gz sim server ran 300 iterations"; else bad "gz sim server"; fi
fi

echo; echo "passed=$pass failed=$fail"
[ "$fail" -eq 0 ]
