# ROS 2 Jazzy next to the simulator's packages, for task: ros2 (docs/ros2.md). The code is mounted, not copied.
# Build it from the repository root:
#   docker build -f modular_uav/ros2/Dockerfile -t modular-uav-ros2:jazzy .
FROM ros:jazzy-ros-base
RUN apt-get update \
 && apt-get install -y --no-install-recommends python3-venv ros-jazzy-crazyflie-interfaces \
 && rm -rf /var/lib/apt/lists/*
COPY requirements.txt /tmp/requirements.txt
# rclpy needs some system packages, so the venv sees them. PyBullet is left out: it has no wheel for Python 3.12, and
# MuJoCo is the primary engine.
RUN python3 -m venv --system-site-packages /opt/venv \
 && grep -v '^pybullet' /tmp/requirements.txt > /tmp/without-pybullet.txt \
 && /opt/venv/bin/pip install --no-cache-dir -r /tmp/without-pybullet.txt
# HOME: ROS 2 and matplotlib write there, and the container runs under the caller's user id.
ENV PATH=/opt/venv/bin:$PATH HOME=/tmp
WORKDIR /repo
