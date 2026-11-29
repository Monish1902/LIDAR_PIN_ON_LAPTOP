#!/usr/bin/env bash
# =====================================================================
#  setup_workspace.sh - ONE-TIME setup on a new Ubuntu 24.04 machine
#
#  Prerequisite: ROS 2 Jazzy Desktop is already installed
#                (https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
#
#  Expects this repository at:  <workspace>/src/lidar_slam_bringup
#  Usage:                      ./setup_workspace.sh
# =====================================================================

set -e

ROS_DISTRO_NAME="jazzy"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# Workspace = the folder that contains the nearest parent "src" folder.
# Works for <ws>/src/lidar_slam_bringup and <ws>/src/<any-folder>/lidar_slam_bringup
find_ws() {
    local d="$SCRIPT_DIR"
    while [ "$d" != "/" ]; do
        if [ "$(basename "$d")" = "src" ]; then dirname "$d"; return 0; fi
        d="$(dirname "$d")"
    done
    return 1
}
WS="${ROS2_WS:-$(find_ws || true)}"
if [ -z "$WS" ]; then
    echo "ERROR: this folder must be inside a ROS 2 workspace 'src' folder,"
    echo "       e.g. ~/ros2_ws/src/lidar_slam_bringup  (see README.md)"
    exit 1
fi

if [ ! -f "/opt/ros/${ROS_DISTRO_NAME}/setup.bash" ]; then
    echo "ERROR: ROS 2 ${ROS_DISTRO_NAME} is not installed. Install it first (see README.md)."
    exit 1
fi

echo "=== 1/5  Installing ROS 2 packages with apt ==="
sudo apt update
sudo apt install -y \
    ros-${ROS_DISTRO_NAME}-slam-toolbox \
    ros-${ROS_DISTRO_NAME}-rplidar-ros \
    ros-${ROS_DISTRO_NAME}-rviz2 \
    ros-${ROS_DISTRO_NAME}-tf2-ros \
    ros-${ROS_DISTRO_NAME}-tf2-tools \
    ros-${ROS_DISTRO_NAME}-sensor-msgs-py \
    python3-colcon-common-extensions \
    git

# The launch file needs rplidar_ros/launch/rplidar_a1_launch.py.
# If the apt version does not provide it, build Slamtec's driver from source.
# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO_NAME}/setup.bash"
RPLIDAR_PREFIX="$(ros2 pkg prefix rplidar_ros 2>/dev/null || true)"
EXTRA_PKGS=""
if [ -z "$RPLIDAR_PREFIX" ] || \
   [ ! -f "$RPLIDAR_PREFIX/share/rplidar_ros/launch/rplidar_a1_launch.py" ]; then
    echo "apt rplidar_ros has no rplidar_a1_launch.py - building Slamtec driver from source"
    if [ ! -d "$WS/src/rplidar_ros" ]; then
        git clone -b ros2 https://github.com/Slamtec/rplidar_ros.git "$WS/src/rplidar_ros"
    fi
    EXTRA_PKGS="rplidar_ros"
fi

echo "=== 2/5  Getting RF2O laser odometry (built from source) ==="
if [ ! -d "$WS/src/rf2o_laser_odometry" ]; then
    git clone -b ros2 https://github.com/MAPIRlab/rf2o_laser_odometry.git \
        "$WS/src/rf2o_laser_odometry"
else
    echo "rf2o_laser_odometry already present - skipping clone"
fi

echo "=== 3/5  USB permission for the RPLIDAR ==="
sudo usermod -aG dialout "$USER"

echo "=== 4/5  Building the workspace ==="
# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO_NAME}/setup.bash"
cd "$WS"
# shellcheck disable=SC2086
colcon build --packages-select $EXTRA_PKGS rf2o_laser_odometry lidar_slam_bringup

echo "=== 5/5  Making scripts executable ==="
chmod +x "$SCRIPT_DIR/run.sh" "$SCRIPT_DIR/setup_workspace.sh"

echo ""
echo "Setup complete."
echo "IMPORTANT: log out and log back in once (for the USB permission)."
echo "Then start everything with:  $SCRIPT_DIR/run.sh"
