# Dev container image — installs all deps but does NOT copy the workspace.
# The workspace is bind-mounted by devcontainer.json so edits are live.
#
# Base: Ubuntu 24.04 (Noble) — the only Ubuntu release with ROS2 Kilted packages.
# Python 3.12 is the system Python shipped with Ubuntu 24.04 (Noble).
FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=kilted
ENV LANG=en_US.UTF-8
ENV LC_ALL=en_US.UTF-8

# Locale
RUN apt-get update && apt-get install -y locales \
    && locale-gen en_US en_US.UTF-8 \
    && update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8 \
    && rm -rf /var/lib/apt/lists/*

# ROS2 Kilted apt repo
RUN apt-get update && apt-get install -y software-properties-common curl gnupg2 \
    && curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
       -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
       http://packages.ros.org/ros2/ubuntu noble main" \
       > /etc/apt/sources.list.d/ros2.list \
    && rm -rf /var/lib/apt/lists/*

# ROS2 desktop + tooling
RUN apt-get update && apt-get install -y \
    ros-kilted-desktop \
    ros-kilted-slam-toolbox \
    ros-kilted-foxglove-bridge \
    ros-kilted-robot-state-publisher \
    ros-kilted-joint-state-publisher-gui \
    ros-kilted-tf2-tools \
    ros-kilted-nav2-bringup \
    ros-kilted-teleop-twist-keyboard \
    ros-kilted-navigation2 \
    ros-kilted-robot-localization \
    ros-kilted-twist-mux \
    ros-kilted-rmw-cyclonedds-cpp \
    ros-dev-tools \
    python3.12 \
    python3.12-venv \
    python3.12-dev \
    python3-pip \
    python3-colcon-common-extensions \
    python3-rosdep \
    git \
    usbutils \
    udev \
    bash-completion \
    && rm -rf /var/lib/apt/lists/*

# Python 3.12 venv for project tooling.
# catkin_pkg is included so ament_cmake build scripts work even when cmake
# discovers this venv's Python via PATH (VS Code sources .bashrc before
# running postCreateCommand, so the venv is always in PATH during builds).
RUN python3.12 -m venv /opt/tumbller_venv \
    && /opt/tumbller_venv/bin/pip install --upgrade pip \
    && /opt/tumbller_venv/bin/pip install \
       pyserial \
       ruff \
       mypy \
       types-pyserial \
       platformio \
       catkin_pkg \
       empy==3.3.4 \
       lark==1.1.9

ENV PATH="/opt/tumbller_venv/bin:$PATH"

# rosdep init (run update in postCreateCommand so it gets the latest index)
RUN rosdep init || true

# Shell setup: source ROS2 in every interactive shell.
# The workspace source is added by setup.sh after the first build.
RUN echo "source /opt/ros/kilted/setup.bash" >> /root/.bashrc \
    && echo "export ROS_DOMAIN_ID=42" >> /root/.bashrc \
    && echo "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" >> /root/.bashrc \
    && echo 'if [ -f /workspace/ros2_ws/install/setup.bash ]; then' >> /root/.bashrc \
    && echo '    source /workspace/ros2_ws/install/setup.bash' >> /root/.bashrc \
    && echo 'fi' >> /root/.bashrc

WORKDIR /workspace
