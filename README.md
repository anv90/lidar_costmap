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
## 5. Verification procedure
Step-by-step checks of `data_in` (the real LiDAR) and `data_out` (the costmap), with one RViz
screenshot per scenario.

### 5.0 Requirements
- A laptop with ROS 2 Jazzy, native Ubuntu 24.04 or WSL2, set up as in sections 1–4: this repo and
  the `sllidar_ros2` driver both in `~/ros_ws/src/`, built with colcon.
- **WSL2 only:** WSL cannot see USB devices by itself. Install `usbipd-win` once, from PowerShell:
  ```
  winget install usbipd
  ```
- Every terminal below starts with:
  ```bash
  source /opt/ros/jazzy/setup.bash && source ~/ros_ws/install/setup.bash
  ```

### 5.1 Expected results per scenario
These are the scenarios `test_script` runs (section 5.2). Positions are in metres in the `laser`
frame; on the bench this equals `odom`. Cost 100 = lethal, 99 = inscribed, 1–98 = inflated, 0 = free.

| Scenario | Fake obstacles | Expected result in RViz |
|---|---|---|
| `empty` | none | no lethal cells; the whole area is free (cost 0) |
| `single_obstacle` | one circle, front face at (1.00, 0) | lethal cells (100) at x = 1.00 m, cost fading out to `inflation_radius` (0.55 m) |
| `two_close` | two circles 0.60 m apart, at y = ±0.30 | both lethal (100); their inflation zones merge into one high-cost region |
| `wall` | wall at x = 1.00 m, y from −0.75 to 0.75 | a line of lethal cells (100), cost fading out to `inflation_radius` |
| `four_directions` | four circles, front faces 1.00 m from the laser: ahead, left, behind, right (≈1.41 m between neighbours) | four lethal spots (100), one on each axis; their inflation zones do not overlap |
| `removal` | the `single_obstacle` circle for 3 s, then nothing | the obstacle disappears from the map (all cells back to 0) within 3 s |

### 5.2 Verify data_in (hardware)
1. **Terminal A:** open a terminal and source ROS (6.0).
2. Plug the LiDAR into a USB port on the laptop.
3. **WSL2 only:** in an **administrator** PowerShell, run `usbipd list` and find the LiDAR's USB
   adapter, probably listed as *Silicon Labs CP210x USB to UART Bridge*. Note its BUSID. Then run:
   ```
   usbipd bind --busid <BUSID>
   usbipd attach --wsl --busid <BUSID>
   ```
   `bind` is needed only the first time. `attach` is needed again after every replug or WSL restart.
4. In terminal A, run `ls /dev/ttyUSB*`. Expect `/dev/ttyUSB0`, which shows the USB serial link works.
   If you get *permission denied* later, either:
   - run `sudo chmod 666 /dev/ttyUSB0` (quick, but resets on every replug), or
   - run `sudo usermod -aG dialout $USER` once, then log out and back in (permanent).
5. In terminal A, run `ros2 launch sllidar_ros2 sllidar_a1_launch.py`. The motor should spin, and the
   log should show the serial number, firmware version and health status with no errors. This
   shows the 115200 baud link and the Slamtec packet decoding work. Leave it running.
6. **Terminal B:** open a terminal and source ROS (6.0).
7. In terminal B, run `ros2 topic info /scan`. Expect type `sensor_msgs/msg/LaserScan`, 1 publisher.
8. In terminal B, run `ros2 topic echo /scan --once --no-arr`. Expect `frame_id: laser`, `angle_min`
   ≈ −3.14 and `angle_max` ≈ 3.14. That's a full 360° sweep, which shows the scan start flag is
   detected.
9. Stop the driver in terminal A with Ctrl-C. The next step starts its own driver, and two drivers
    can't share the serial port.
10. In terminal A, run `ros2 launch sllidar_ros2 view_sllidar_a1_launch.py`. RViz opens and should
    show red points where objects around the LiDAR are.
11. Stop it with Ctrl-C in terminal A, close terminal B, and unplug the LiDAR. On WSL2 the device
    detaches automatically when unplugged.

### 5.3 Set up the simulation (software only)
12. **Terminal A:** start the testbench and leave it running:
    `ros2 launch lidar_costmap sim_testbench.launch.py`
    Wait for `Managed nodes are active`.
13. **Terminal B:** run `rviz2`. Set *Global Options → Fixed Frame* to `odom`. Then
    **Add → By topic** → `/scan` (LaserScan) and `/local_costmap/costmap` (Map), and set the Map
    display's *Color Scheme* to `costmap`.
    (Alternatively, step 12 with `use_rviz:=true` opens RViz with fixed frame `odom` already set.)
14. **Terminal C:** run the tests in interactive mode:
    `ros2 run lidar_costmap test_script --ros-args -p interactive:=true`

### 5.4 Verify data_out
15. When `test_script` pauses at the first scenario, open **terminal D** and source ROS (6.0).
16. In terminal D, run `ros2 topic list` and check that `/local_costmap/costmap` is listed.
17. In terminal D, run `ros2 topic info /local_costmap/costmap`. Expect type
    `nav_msgs/msg/OccupancyGrid`.
18. In terminal D, run `ros2 topic hz /local_costmap/costmap`. The output rate should be about
    5 Hz. This is set by `update_frequency: 5.0`; `publish_frequency` is 10.0 on purpose (see the
    PLAN.md tuning log). Stop it with Ctrl-C. On WSL2 it may read around 4.5 Hz, because the
    wall clock jumps; `test_script` measures the rate with the monotonic clock instead.

### 5.5 Verify each scenario
19. At each pause, check that RViz matches the expected result in table 6.1, and take a screenshot.
20. Press Enter in terminal C to go on to the next scenario.
21. At the end, check that every row of the results table in terminal C says `PASS` and that it
    ends with `ALL TESTS PASSED`. The same table is saved to `results/results_<date>_<time>.md`.
22. Ctrl-C in all terminals and close RViz. The red `process has died ... exit code -11` from the
    costmap on Ctrl-C is a known harmless shutdown crash (see 6.6).


## 6. More detail on running the simulation testbench (no LiDAR needed)
The testbench checks the whole costmap pipeline without hardware. `sim_testbench.launch.py`
starts the costmap; `test_script` acts as a fake LiDAR (publishes `/scan` with simulated
obstacles) and checks the costmap it produces.

### 6.1 Start the costmap (terminal 1)
```bash
source /opt/ros/jazzy/setup.bash && source ~/ros_ws/install/setup.bash
ros2 launch lidar_costmap sim_testbench.launch.py
```
This starts:
- static transforms `odom → base_link` (identity) and `base_link → laser` (laser 0.10 m up)
- the Nav2 costmap node `/local_costmap/local_costmap` (parameters in `config/local_costmap_params.yaml`)
- a lifecycle manager that configures and activates it

Wait for `Managed nodes are active` in the log. Launch arguments:

| Argument | Default | Meaning |
|---|---|---|
| `use_rviz` | `false` | also open RViz (fixed frame `odom`) |
| `laser_yaw` | `0.0` | laser yaw in `base_link`, radians (e.g. `3.14159` = mounted backwards) |

Nothing publishes `/scan` yet, so the costmap is empty until step 5.2.

### 6.2 Run the tests (terminal 2)
```bash
source /opt/ros/jazzy/setup.bash && source ~/ros_ws/install/setup.bash
ros2 run lidar_costmap test_script
```
It takes about 20 s. First it checks the costmap interface once (rate 5 Hz ±10 %, `frame_id`
`odom`, 0.05 m resolution, 60 × 60 cells, valid cell values), then runs 6 scenarios:

| Scenario | Fake obstacles (laser frame, metres) | What is checked |
|---|---|---|
| `empty` | none | no lethal (100) cells |
| `single_obstacle` | circle at (1.10, 0) | lethal at the hit point (1.00, 0); inflated 0.35 m in front; free > 0.60 m away |
| `two_close` | circles at (1.10, ±0.30) | both lethal; the gap between them is inflated |
| `wall` | wall at x = 1.00, y −0.75…0.75 | lethal at y = −0.50, 0, 0.50 |
| `four_directions` | circles front, left, back, right at 1.10 m | all four lethal (checks angle signs) |
| `removal` | obstacle for 3 s, then nothing | the obstacle's cell clears within 3 s |

It prints a results table, ends with `ALL TESTS PASSED` or `N TESTS FAILED`, saves the table to
`results/results_<date>_<time>.md`, and exits with code 0 (all pass) or 1.

### 6.3 Options
Pass parameters with `--ros-args -p name:=value`:

| Parameter | Default | Meaning |
|---|---|---|
| `scenario` | `all` | run one scenario only, e.g. `scenario:=wall` |
| `interactive` | `false` | pause after each scenario until you press Enter |
| `scan_rate` | `7.5` | fake LiDAR rate in Hz (measured on our A1) |
| `num_beams` | `1080` | beams per scan (as recorded from our A1) |
| `noise_pct` | `0.0` | Gaussian range noise, % of range |
| `results_dir` | `~/ros_ws/src/lidar_costmap/results` | where the results table is saved |

Examples:
```bash
ros2 run lidar_costmap test_script --ros-args -p scenario:=single_obstacle
ros2 run lidar_costmap test_script --ros-args -p noise_pct:=1.0
```

### 6.4 Watch it in RViz (screenshots / recording)
1. Terminal 1: `ros2 launch lidar_costmap sim_testbench.launch.py use_rviz:=true`
2. In RViz: **Add → By topic → `/local_costmap/costmap` → Map**, then set the Map's
   *Color Scheme* to `costmap`. Optionally also add `/scan` (LaserScan) and TF.
3. Terminal 2: `ros2 run lidar_costmap test_script --ros-args -p interactive:=true`
4. After each scenario the script prints `<scenario>: take RViz screenshot, then press Enter...`.
   The fake obstacles stay in place while it waits, so take the screenshot, then press Enter.

### 6.5 Check the fake scan by hand
While `test_script` is waiting in interactive mode (step 5.4), open a third terminal:
```bash
source /opt/ros/jazzy/setup.bash && source ~/ros_ws/install/setup.bash
ros2 run lidar_costmap check_scan
```
In `single_obstacle` it should print `Nearest object: 1.000 m at -0.2°` and `PASS`. (No beam points
at exactly 0°: with 1080 beams the two nearest are at ±0.17°.) `check_scan` exits 0 on PASS, 1 on FAIL.

### 6.6 Stopping and known messages
- Stop with Ctrl-C in terminal 1. The costmap then prints a red
  `process has died ... exit code -11`: Nav2's standalone costmap crashes during shutdown, after it
  has already cleaned up. Harmless.
- `tf2_echo` may print `frame does not exist` once or twice right after launch, until it has
  received the transforms.
- **WSL2 only:** the results may end with *Notes: wall-clock jumps seen*. On some WSL2 machines the
  Linux clock runs a few % slow and is stepped forward 1–3 s every ~35 s. The tests time everything
  with the monotonic clock, so these jumps are listed but never cause a failure (details: PLAN.md 4.3).


## 7. Run with the real LiDAR
With the LiDAR on USB:

```bash
ros2 launch lidar_costmap hardware.launch.py serial_port:=/dev/ttyUSB0
ros2 run lidar_costmap check_scan                          # nearest object in ALL directions:
                                                           # only meaningful in an uncluttered area
```

`hardware.launch.py` also takes `laser_x`, `laser_y`, `laser_z`, `laser_yaw` (mounting pose,
TBD until the LiDAR is mounted), `use_fake_odom` (default `true`) and `use_rviz`; list them with
`ros2 launch lidar_costmap hardware.launch.py --show-args`.

## 8. Useful checks
```bash
ros2 topic hz /local_costmap/costmap                     # ≈ 5 Hz
ros2 topic echo /local_costmap/costmap --once --no-arr   # frame_id odom, 60 x 60, 0.05 m
ros2 topic info /local_costmap/costmap -v                # publisher QoS: RELIABLE, TRANSIENT_LOCAL
ros2 run tf2_ros tf2_echo odom laser                     # [0.000, 0.000, 0.100]
ros2 run tf2_tools view_frames                           # odom -> base_link -> laser
```

## 9. File Structure
```bash
lidar_costmap/                       ← git repo, and also the ROS 2 package
├── config/
│   └── local_costmap_params.yaml    the costmap settings
├── launch/
│   ├── sim_testbench.launch.py      costmap without a LiDAR (for testing)
│   └── hardware.launch.py           costmap with the real LiDAR driver
├── lidar_costmap/                   Python code (same name as the package)
│   ├── __init__.py
│   ├── test_script.py               fake LiDAR + costmap checker
│   └── check_scan.py                nearest-object check on /scan
├── results/                         saved test results tables
├── test/                            lint tests (colcon test)
├── resource/lidar_costmap           empty marker file for ROS
├── package.xml                      ROS package description + dependencies
├── setup.py / setup.cfg             how the package is built and installed
├── dependencies.repos               external repos to download (the driver)
├── README.md                        setup and how to run
├── CLAUDE.md                        project rules and interface contract
├── PLAN.md                          phased task list, status, tuning log
├── LICENSE                          Apache-2.0
└── .gitignore                       ignores Python caches
```
Status: see `PLAN.md` for what is done (Phases 0b–5 complete; 6–8 need hardware).
