# LiDAR SLAM Bringup with Automatic P1–P6 Waypoint Flags

A ROS 2 Jazzy package that builds a live 2D map with an **RPLIDAR A1** and automatically plants up to six red flags (**P1–P6**) on the map in **RViz2**. A flag is planted every 10 seconds, but only where no flag exists yet.

**One command starts the whole system:**

```bash
~/ros2_ws/src/LIDAR_PIN_ON_LAPTOP/LIDAR_PIN_NR/lidar_slam_bringup/run.sh
```

> **Where the code is:** the ROS 2 package is in the folder
> [`LIDAR_PIN_NR/lidar_slam_bringup/`](LIDAR_PIN_NR/lidar_slam_bringup/).
> After cloning (section 3.2) its full path is `~/ros2_ws/src/LIDAR_PIN_ON_LAPTOP/LIDAR_PIN_NR/lidar_slam_bringup`.
> In this README that folder is called the **project folder**.

---

## 1. What the system does

| # | Component | Output |
|---|---|---|
| 1 | RPLIDAR A1 driver (`rplidar_ros`) | `/scan` (frame `laser`) |
| 2 | RF2O laser odometry | `/odom_rf2o` + TF `odom → laser` |
| 3 | SLAM Toolbox (online async) | `/map` + TF `map → odom` |
| 4 | LiDAR CSV recorder (optional) | `~/Documents/lidar_csv_data/LIDAR_DATA_###.csv` |
| 5 | **Waypoint flag marker** | `/waypoint_markers` (red flags P1–P6) |
| 6 | RViz2 with the saved layout | Map, scan, TF and flags |
| 7 | 2D map → 3D walls (off by default) | `/map_3d`, `/map_3d_walls` |

```
RPLIDAR A1 ──/scan──► RF2O ──TF odom→laser──┐
     │                                      ▼
     └──────/scan──────► SLAM Toolbox ──TF map→odom──► /map
                                             │
               TF map→laser (read only) ◄────┘
                        │
                        ▼
                waypoint_marker ──/waypoint_markers──► RViz2
```

### How the P1–P6 flags work

1. When SLAM is ready (TF `map → laser` becomes available), a **10-second timer** starts.
2. Every 10 s, the node reads the current LiDAR position on the map.
3. It compares that position with **all flags already planted**:
   - **A flag is closer than `min_distance` (default 0.5 m):** the spot is taken, so no flag is planted. The node waits for the next 10 s check.
   - **No flag is that close:** a new **red flag** is planted, labelled P1, P2, … in order.
4. After **6 flags** the node stops checking. The flags stay on the map.

If you move to a new spot before every check, all six flags appear in about 60 s. If you stay in place, the node keeps waiting until you move.

---

## 2. Requirements

### Hardware
- RPLIDAR A1 connected over USB (normally `/dev/ttyUSB0`)
- A PC running **Ubuntu 24.04 LTS**

### Software and libraries

| Library / package | Purpose | How it is installed |
|---|---|---|
| ROS 2 **Jazzy** Desktop | Middleware, RViz2, TF2, launch | Official apt install (step 3.1) |
| `ros-jazzy-rplidar-ros` | RPLIDAR A1 driver | apt (`setup_workspace.sh`) |
| `ros-jazzy-slam-toolbox` | 2D SLAM | apt |
| `ros-jazzy-rviz2` | Visualisation | apt (included in Desktop) |
| `ros-jazzy-tf2-ros`, `ros-jazzy-tf2-tools` | Transforms, `view_frames` | apt |
| `ros-jazzy-sensor-msgs-py` | Point-cloud helper for `map_to_pointcloud` | apt |
| `rf2o_laser_odometry` | Laser odometry | **Source**, `ros2` branch of [MAPIRlab/rf2o_laser_odometry](https://github.com/MAPIRlab/rf2o_laser_odometry) |
| `python3-colcon-common-extensions` | Build tool | apt |
| `git` | Clone and upload | apt |
| Python 3.12 (system) | Runs the Python nodes | Included with Ubuntu 24.04 |

The Python nodes use only ROS 2 libraries and the Python standard library: `rclpy`, `tf2_ros`, `visualization_msgs`, `geometry_msgs`, `sensor_msgs`, `nav_msgs`, `std_msgs`, `math`, `csv`, `os` and `glob`. No `pip install` is needed.

---

## 3. Setup on a new machine (one time)

### 3.1 Install ROS 2 Jazzy

Follow the official guide: <https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html> and install `ros-jazzy-desktop`.

Check that it worked:

```bash
source /opt/ros/jazzy/setup.bash
ros2 --help
```

### 3.2 Create a workspace and clone this repository

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/Monish1902/LIDAR_PIN_ON_LAPTOP.git
```

The project folder is then `~/ros2_ws/src/LIDAR_PIN_ON_LAPTOP/LIDAR_PIN_NR/lidar_slam_bringup`. It must be inside `~/ros2_ws/src`, not in `Downloads`, because ROS 2 only builds packages that are inside a workspace's `src` folder. `colcon` finds the package automatically, however deep it is inside `src`.

> **Do not clone into a workspace that already contains another copy of `lidar_slam_bringup`.** Two packages with the same name in one workspace make `colcon build` fail.

### 3.3 Run the setup script

```bash
cd ~/ros2_ws/src/LIDAR_PIN_ON_LAPTOP/LIDAR_PIN_NR/lidar_slam_bringup
chmod +x setup_workspace.sh run.sh
./setup_workspace.sh
```

The script does the following:
1. Installs every apt package listed in section 2.
2. Checks that `rplidar_ros` contains `rplidar_a1_launch.py`. If it doesn't, it builds Slamtec's driver from source.
3. Clones `rf2o_laser_odometry` into `~/ros2_ws/src`.
4. Adds your user to the `dialout` group, which gives permission to use the USB LiDAR.
5. Builds the workspace with `colcon build`.

**Log out and log back in once** afterwards so the USB permission takes effect.

<details>
<summary>Manual setup, if you prefer to type each command</summary>

```bash
# 1. Packages
sudo apt update
sudo apt install -y ros-jazzy-slam-toolbox ros-jazzy-rplidar-ros ros-jazzy-rviz2 \
    ros-jazzy-tf2-ros ros-jazzy-tf2-tools ros-jazzy-sensor-msgs-py \
    python3-colcon-common-extensions git

# 2. RF2O from source
cd ~/ros2_ws/src
git clone -b ros2 https://github.com/MAPIRlab/rf2o_laser_odometry.git

# 3. USB permission (then log out and back in)
sudo usermod -aG dialout $USER

# 4. Build
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select rf2o_laser_odometry lidar_slam_bringup
```
</details>

---

## 4. Running

### Option A: single script (recommended)

```bash
~/ros2_ws/src/LIDAR_PIN_ON_LAPTOP/LIDAR_PIN_NR/lidar_slam_bringup/run.sh
```

`run.sh` does the following:
- Leaves any active Python virtual environment, such as `open3d_env`. ROS needs the system Python.
- Sources ROS 2 Jazzy and your workspace.
- Warns you if the LiDAR port is missing or not permitted.
- Stops any leftover `waypoint_marker`, so flags never duplicate or flicker.
- Launches everything: LiDAR, RF2O, SLAM, the flags and RViz.

Useful variants (run from the project folder, `cd ~/ros2_ws/src/LIDAR_PIN_ON_LAPTOP/LIDAR_PIN_NR/lidar_slam_bringup`):

```bash
./run.sh --build                     # rebuild the package first, then launch
./run.sh min_distance:=0.3           # smaller "same spot" distance (small rooms)
./run.sh serial_port:=/dev/ttyUSB1   # LiDAR on another port
./run.sh use_rviz:=false             # no RViz (e.g. headless robot)
./run.sh record_csv:=false           # do not record CSV files
./run.sh show_3d_walls:=true         # bring back the yellow 3D walls
```

### Option B: plain ROS 2 commands

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch lidar_slam_bringup system.launch.py
```

### Launch arguments

| Argument | Default | Meaning |
|---|---|---|
| `serial_port` | `/dev/ttyUSB0` | RPLIDAR USB port |
| `use_rviz` | `true` | Open RViz2 with `rviz/slam_waypoints.rviz` |
| `record_csv` | `true` | Record LiDAR data to CSV |
| `show_3d_walls` | `false` | Run `map_to_pointcloud` (yellow 3D walls) |
| `sample_period` | `10.0` | Seconds between flag checks |
| `min_distance` | `0.5` | Metres. Closer than this counts as the same spot, so no new flag. |
| `max_points` | `6` | Maximum number of flags |

To list them all: `ros2 launch lidar_slam_bringup system.launch.py --show-args`

### Expected terminal output

```
[waypoint_marker]: SLAM is ready. First flag check in 10 s.
[waypoint_marker]: Check #1 at (+0.21, -2.01): no flag here - PLANTED P1
[waypoint_marker]: Check #2 at (+0.22, -2.01): flag P1 already here (0.01 m < 0.50 m) - waiting for a new location
[waypoint_marker]: Check #3 at (+0.85, -1.40): no flag here - PLANTED P2
...
[waypoint_marker]: All 6 flags planted. Sampling stopped; flags stay on the map.
```

---

## 5. Repository structure

```
LIDAR_PIN_ON_LAPTOP/                    ← GitHub repository
├── README.md                           ← this file
└── LIDAR_PIN_NR/
    └── lidar_slam_bringup/             ← project folder (ROS 2 package)
        ├── run.sh                      ← ONE command to start everything
        ├── setup_workspace.sh          ← one-time setup on a new PC
        ├── package.xml                 ← ROS 2 package manifest + dependencies
        ├── setup.py / setup.cfg        ← Python build configuration
        ├── resource/lidar_slam_bringup ← ament package marker (empty file)
        ├── config/
        │   └── slam_lidar.yaml         ← SLAM Toolbox parameters (frames: map/odom/laser)
        ├── launch/
        │   └── system.launch.py        ← single launch file for the whole system
        ├── rviz/
        │   └── slam_waypoints.rviz     ← RViz layout (map, scan, TF, flags)
        ├── lidar_slam_bringup/
        │   ├── waypoint_marker_node.py ← P1–P6 flag logic
        │   ├── lidar_csv_recorder.py   ← CSV logging of scan / odometry
        │   └── map_to_pointcloud.py    ← optional 3D walls from the 2D map
        └── test/                       ← standard ament lint tests
```

---

## 6. Verifying the system

Run these in a second terminal after `source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash`:

| Command | Expected result |
|---|---|
| `ros2 topic hz /scan` | About 7 Hz |
| `ros2 run tf2_ros tf2_echo map laser` | The LiDAR position, which changes when you move it |
| `ros2 run tf2_tools view_frames` | A PDF showing `map → odom → laser` |
| `ros2 topic info /waypoint_markers` | `Publisher count: 1` |
| `ros2 topic echo /waypoint_markers --once \| grep text:` | `text: P1`, `text: P2`, … |
| `ros2 param list /waypoint_marker` | `min_distance`, `sample_period`, `max_points`, … |

---

## 7. Troubleshooting

| Symptom | Cause | Fix |
|---|---|---|
| RViz: *Fixed Frame [map] does not exist / No tf data* | SLAM not running yet, or the LiDAR is not publishing | Check `ros2 topic hz /scan` and look at the launch output for errors from `rplidar_node` |
| `cannot bind to the specified serial port` | Wrong port or no permission | `ls /dev/ttyUSB*`, use `serial_port:=...`, and run `sudo usermod -aG dialout $USER`, then log out and back in |
| Flags jump, flicker, or more than 6 appear | Two `waypoint_marker` nodes running | `pkill -f waypoint_marker`, restart RViz, start only with `run.sh` |
| Node logs `ERROR … nodes are publishing on /waypoint_markers` | Same as above | Same as above |
| No flags appear, but the log says `PLANTED` | RViz has no MarkerArray display | **Add → By topic → /waypoint_markers → MarkerArray** (already in the provided `.rviz`) |
| Every check says `already here` | You did not move far enough | Move more than `min_distance`, or start with `min_distance:=0.3` |
| `Parameter … type mismatch` | Integer given for a decimal parameter | Write `1.0`, not `1` |
| Build or run uses the wrong Python | A Python venv is active | Run `deactivate`, or use `run.sh`, which ignores venvs |
| RViz `Message Filter dropping message` / `extrapolation into the future` | TF arrives slightly later than the scan | Harmless |
| RF2O `Waiting for laser_scans` warnings | RF2O runs at 10 Hz, the A1 scans at about 7 Hz | Harmless |

---

## 8. Updating the GitHub repository

Repository: <https://github.com/Monish1902/LIDAR_PIN_ON_LAPTOP>

**From the browser:** open the folder you changed on GitHub, for example `LIDAR_PIN_NR/lidar_slam_bringup/launch`. Click **Add file → Upload files**, drag in the changed files, and click **Commit changes**.

**From the terminal** (after `gh auth login` once, or with a personal access token from <https://github.com/settings/tokens>):

```bash
cd ~/ros2_ws/src/LIDAR_PIN_ON_LAPTOP
git add .
git commit -m "Describe your change"
git push
```

Scripts uploaded through the browser lose their "executable" setting. After cloning, run `chmod +x run.sh setup_workspace.sh` once (step 3.3), or start them with `bash run.sh`.

---

## 9. Credits

- [Slamtec rplidar_ros](https://github.com/Slamtec/rplidar_ros): RPLIDAR driver
- [MAPIRlab rf2o_laser_odometry](https://github.com/MAPIRlab/rf2o_laser_odometry): laser odometry
- [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox): 2D SLAM

License: Apache-2.0 (see `package.xml`).
