#!/usr/bin/env bash
# =====================================================================
#  run.sh - start the whole LiDAR SLAM system with ONE command
#
#  Starts: RPLIDAR A1 + RF2O odometry + SLAM Toolbox + P1-P6 flags + RViz2
#
#  Usage (from anywhere):
#     ~/ros2_ws/src/lidar_slam_bringup/run.sh
#     ~/ros2_ws/src/lidar_slam_bringup/run.sh --build          # rebuild first
#     ~/ros2_ws/src/lidar_slam_bringup/run.sh min_distance:=0.3
#     ~/ros2_ws/src/lidar_slam_bringup/run.sh serial_port:=/dev/ttyUSB1
#
#  Any name:=value argument is passed straight to system.launch.py.
# =====================================================================

set -e

ROS_DISTRO_NAME="jazzy"
PACKAGE="lidar_slam_bringup"

# This script lives in <workspace>/src/lidar_slam_bringup/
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

# --- 1. Leave any Python virtual environment (e.g. open3d_env) -------
#        ROS 2 Jazzy must use the system Python 3.12.
if [ -n "${VIRTUAL_ENV:-}" ]; then
    echo "[run.sh] Ignoring Python venv: $VIRTUAL_ENV"
    PATH="$(echo "$PATH" | tr ':' '\n' | grep -v "^${VIRTUAL_ENV}/bin$" | paste -sd: -)"
    export PATH
    unset VIRTUAL_ENV PYTHONHOME
fi

# --- 2. Load ROS 2 ---------------------------------------------------
if [ ! -f "/opt/ros/${ROS_DISTRO_NAME}/setup.bash" ]; then
    echo "[run.sh] ERROR: ROS 2 ${ROS_DISTRO_NAME} not found in /opt/ros. See README.md."
    exit 1
fi
# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO_NAME}/setup.bash"

# --- 3. Optional rebuild ---------------------------------------------
if [ "${1:-}" = "--build" ]; then
    shift
    echo "[run.sh] Building ${PACKAGE} in ${WS} ..."
    (cd "$WS" && colcon build --packages-select "$PACKAGE")
fi

# --- 4. Load this workspace ------------------------------------------
if [ ! -f "$WS/install/setup.bash" ]; then
    echo "[run.sh] ERROR: $WS/install/setup.bash not found."
    echo "         Build first:  cd $WS && colcon build"
    exit 1
fi
# shellcheck disable=SC1091
source "$WS/install/setup.bash"

# --- 5. Pre-flight checks --------------------------------------------
PORT="/dev/ttyUSB0"
for arg in "$@"; do
    case "$arg" in serial_port:=*) PORT="${arg#serial_port:=}" ;; esac
done
if [ ! -e "$PORT" ]; then
    echo "[run.sh] WARNING: $PORT not found - is the RPLIDAR plugged in?"
    echo "         Available ports: $(ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null | tr '\n' ' ')"
elif [ ! -r "$PORT" ] || [ ! -w "$PORT" ]; then
    echo "[run.sh] WARNING: no permission for $PORT."
    echo "         Fix once: sudo usermod -aG dialout \$USER   (then log out/in)"
fi

# Stop any leftover flag node so flags never duplicate or flicker
pkill -f "lib/${PACKAGE}/waypoint_marker" 2>/dev/null || true

# --- 6. Launch everything --------------------------------------------
echo "[run.sh] Workspace: $WS"
echo "[run.sh] Launching ${PACKAGE} system.launch.py $*"
exec ros2 launch "$PACKAGE" system.launch.py "$@"
