# lidar_costmap

LiDAR costmap block for the autonomous car. A Slamtec RPLIDAR A1 (A1M8) publishes
`sensor_msgs/LaserScan` on `/scan` through Slamtec's `sllidar_ros2` driver, and Nav2's
`nav2_costmap_2d` turns the scans into a local costmap on `/local_costmap/costmap`
(`nav_msgs/OccupancyGrid`, `odom` frame, 3 m × 3 m rolling window, 0.05 m cells, 5 Hz).

This repo contains only configuration, launch files and test tooling. See `CLAUDE.md` for the
interface contract and `PLAN.md` for the task list and status.

## 1. Install ROS 2 Jazzy and Nav2 (once, needs `sudo`)
Ubuntu 24.04 (native or WSL2: `wsl --install -d Ubuntu-24.04`). Follow the official guide to set up
the ROS 2 apt sources: https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html, then:

```bash
sudo apt install ros-jazzy-desktop ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  python3-colcon-common-extensions python3-rosdep python3-vcstool
sudo rosdep init && rosdep update
```

ROS is not sourced automatically. In every new terminal run:

```bash
source /opt/ros/jazzy/setup.bash
```

## 2. Get the code
```bash
mkdir -p ~/ros_ws/src && cd ~/ros_ws/src
git clone <lidar_costmap repo URL> lidar_costmap
vcs import < lidar_costmap/dependencies.repos   # clones sllidar_ros2 next to lidar_costmap
```

## 3. Install dependencies (needs `sudo`)
```bash
cd ~/ros_ws
rosdep install --from-paths src --ignore-src -y
```

## 4. Build
Always build from the workspace root:

```bash
cd ~/ros_ws
colcon build --packages-select sllidar_ros2 lidar_costmap
source install/setup.bash
```

## 5. Run
Simulation testbench (no LiDAR needed): costmap plus fake `/scan` and checker.

```bash
ros2 launch lidar_costmap sim_testbench.launch.py          # terminal 1 (add use_rviz:=true to view)
ros2 run lidar_costmap test_script                         # terminal 2
```

With the real LiDAR on USB:

```bash
ros2 launch lidar_costmap hardware.launch.py serial_port:=/dev/ttyUSB0
ros2 run lidar_costmap check_scan                          # nearest-object check
```

Useful checks:

```bash
ros2 topic hz /local_costmap/costmap
ros2 topic echo /local_costmap/costmap --once --no-arr
ros2 run tf2_ros tf2_echo odom laser
```

Status: the launch files and scripts are built up phase by phase; see `PLAN.md` for what is done.
