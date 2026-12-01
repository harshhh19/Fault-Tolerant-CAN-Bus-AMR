# syntax=docker/dockerfile:1
# ROS 2 Jazzy + Gazebo Harmonic dev image for an AMR (ros2_control, Nav2, SLAM).
FROM osrf/ros:jazzy-desktop

ARG USERNAME=dev
ARG USER_UID=1000
ARG USER_GID=1000

ENV DEBIAN_FRONTEND=noninteractive \
    LANG=C.UTF-8 \
    RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    CYCLONEDDS_URI=file:///etc/amr/cyclonedds.xml \
    BASH_ENV=/etc/amr/ros_env.sh \
    CCACHE_DIR=/home/${USERNAME}/.ccache \
    QT_X11_NO_MITSHM=1 \
    QT_QPA_PLATFORM=xcb

# ---- 1. ROS packages: sim, ros2_control, nav, diagnostics, tooling ----------
RUN apt-get update && apt-get install -y \
        ros-jazzy-ros-gz \
        ros-jazzy-gz-ros2-control \
        ros-jazzy-gz-ros2-control-demos \
        ros-jazzy-ros2-control \
        ros-jazzy-ros2-controllers \
        ros-jazzy-xacro \
        ros-jazzy-joint-state-publisher \
        ros-jazzy-joint-state-publisher-gui \
        ros-jazzy-robot-localization \
        ros-jazzy-slam-toolbox \
        ros-jazzy-navigation2 \
        ros-jazzy-nav2-bringup \
        ros-jazzy-twist-mux \
        ros-jazzy-teleop-twist-keyboard \
        ros-jazzy-rmw-cyclonedds-cpp \
        ros-jazzy-diagnostic-updater \
        ros-jazzy-tf2-tools \
        ros-jazzy-rqt-tf-tree \
        ros-jazzy-plotjuggler-ros \
        ros-jazzy-rosbag2-storage-mcap \
        ros-jazzy-ament-lint-auto \
        ros-jazzy-ament-lint-common \
    && rm -rf /var/lib/apt/lists/*

# ---- 2. System tools: hardware, debugging, build ----------------------------
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git ccache clang-format \
        python3-colcon-common-extensions python3-rosdep python3-vcstool \
        libserial-dev libasio-dev \
        can-utils iproute2 usbutils udev iputils-ping \
        gdb gdbserver valgrind htop \
        sudo nano less bash-completion mesa-utils vulkan-tools x11-apps \
    && rm -rf /var/lib/apt/lists/*

# ---- 3. Non-root user matching the host UID/GID (no root-owned files) -------
RUN set -eux; \
    if getent passwd "${USER_UID}" >/dev/null; then userdel -r "$(getent passwd "${USER_UID}" | cut -d: -f1)" || true; fi; \
    if getent group "${USER_GID}" >/dev/null; then groupdel "$(getent group "${USER_GID}" | cut -d: -f1)" || true; fi; \
    groupadd -g "${USER_GID}" "${USERNAME}"; \
    useradd -m -u "${USER_UID}" -g "${USER_GID}" -s /bin/bash "${USERNAME}"; \
    echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > "/etc/sudoers.d/${USERNAME}"; \
    chmod 0440 "/etc/sudoers.d/${USERNAME}"; \
    install -d -o "${USERNAME}" -g "${USER_GID}" \
        "/home/${USERNAME}/ws" "/home/${USERNAME}/.ccache" "/home/${USERNAME}/.gz"

COPY docker/ros_env.sh /etc/amr/ros_env.sh
COPY docker/cyclonedds.xml /etc/amr/cyclonedds.xml
COPY docker/entrypoint.sh /usr/local/bin/entrypoint.sh
COPY docker/selftest.sh /usr/local/bin/amr-selftest
RUN chmod +x /usr/local/bin/entrypoint.sh /usr/local/bin/amr-selftest \
    && echo '[ -f /etc/amr/ros_env.sh ] && . /etc/amr/ros_env.sh' >> "/home/${USERNAME}/.bashrc" \
    && chown "${USERNAME}:${USER_GID}" "/home/${USERNAME}/.bashrc"

USER ${USERNAME}
WORKDIR /home/${USERNAME}/ws

# rosdep database for the dev user (the base image only initialises it for root)
RUN rosdep update --rosdistro jazzy || true

ENTRYPOINT ["/usr/local/bin/entrypoint.sh"]
CMD ["bash"]
