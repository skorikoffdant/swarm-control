FROM osrf/ros:humble-desktop

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=humble \
    NVIDIA_VISIBLE_DEVICES=all \
    NVIDIA_DRIVER_CAPABILITIES=compute,utility,graphics,display \
    QT_X11_NO_MITSHM=1

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# Gazebo Fortress package repository (Ubuntu 22.04 / Jammy).
RUN apt-get update && apt-get install -y --no-install-recommends \
      ca-certificates curl gnupg lsb-release git tmux tmuxinator \
      python3-pip python3-yaml python3-numpy mesa-utils xauth \
    && install -d -m 0755 /etc/apt/keyrings \
    && curl -fsSL https://packages.osrfoundation.org/gazebo.gpg \
       | gpg --dearmor -o /etc/apt/keyrings/gazebo.gpg \
    && echo "deb [arch=amd64 signed-by=/etc/apt/keyrings/gazebo.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable jammy main" \
       > /etc/apt/sources.list.d/gazebo-stable.list \
    && apt-get update && apt-get install -y --no-install-recommends \
      ignition-fortress \
      ros-humble-aerostack2 \
      ros-humble-as2-platform-gazebo \
      ros-humble-as2-gazebo-assets \
      ros-humble-as2-behaviors-motion \
      ros-humble-as2-behaviors-trajectory-generation \
      ros-humble-as2-behavior-tree \
      ros-humble-as2-python-api \
      ros-humble-as2-alphanumeric-viewer \
    && rm -rf /var/lib/apt/lists/*

# The project is bind-mounted by scripts/start.sh; no example repository is cloned.
WORKDIR /workspace/swarm_control
RUN printf '%s\n' 'source /opt/ros/humble/setup.bash' >> /root/.bashrc
CMD ["/bin/bash"]
