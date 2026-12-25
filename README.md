# LIMO ROS 2 Autonomous Navigation

[![ROS 2 Build](https://github.com/Rehmanchaudhary/limo-ros2-autonomous-navigation/actions/workflows/ros2-build.yml/badge.svg)](https://github.com/Rehmanchaudhary/limo-ros2-autonomous-navigation/actions/workflows/ros2-build.yml)

Autonomous mapping and navigation for the AgileX LIMO robot on **ROS 2
Humble**: a from-scratch URDF/Xacro robot description, Gazebo simulation
with lidar, camera and IMU, online SLAM with `slam_toolbox`, goal
navigation with **Nav2**, and a waypoint-patrol node with retry/skip
behaviour and a lidar safety monitor.

![System architecture](docs/architecture.svg)

## Development status

Robot description, Gazebo simulation and Nav2 navigation components are implemented, with unit tests and CI build verified. Full integrated Gazebo/Nav2 execution is undergoing validation, and hardware deployment on a physical LIMO has not been demonstrated.

## What is inside

| Package | Contents |
| --- | --- |
| `limo_description` | LIMO URDF/Xacro (differential drive, 2D lidar, RGB camera, IMU), Gazebo sensor/drive plugins, RViz display launch |
| `limo_navigation` | Gazebo indoor world, simulation/SLAM/Nav2/patrol launch files, tuned `slam_toolbox` and Nav2 parameters, waypoint patrol and safety-monitor nodes, unit tests |

## System design

- **Simulation first.** The Gazebo model publishes `/scan`, `/odom`,
  `/camera/image_raw` and `/imu/data` with the same frame names a real
  LIMO stack uses (`map → odom → base_footprint → base_link →
  laser_link`), so launch files and parameters carry over to hardware.
- **Mapping while navigating.** `slam_toolbox` runs in online
  asynchronous mode and publishes the occupancy grid and `map → odom`
  transform; Nav2 plans on the live global costmap, so goals work
  before a map is saved. A saved map can then be reused with AMCL.
- **Parameters sized for the robot.** Costmap radius, DWB velocity and
  acceleration limits, and goal tolerances are set for a 0.32 m indoor
  robot with a 0.45 m/s top speed, not copied from a larger platform.
- **Patrol with failure handling.** The patrol node sends
  `NavigateToPose` goals in sequence, dwells at each waypoint, retries
  a failed goal once, then skips it instead of stalling the route.
  Sequencing logic is ROS-independent and unit-tested.
- **Safety monitor.** A forward-sector lidar check with hysteresis
  publishes `/safety/stop` when an obstacle is closer than 0.35 m.

## Requirements

- Ubuntu 22.04 with ROS 2 Humble (`ros-humble-desktop`)
- `ros-humble-navigation2`, `ros-humble-nav2-bringup`
- `ros-humble-slam-toolbox`
- `ros-humble-gazebo-ros-pkgs`
- `python3-colcon-common-extensions`

```bash
sudo apt update
sudo apt install ros-humble-desktop ros-humble-navigation2 \
  ros-humble-nav2-bringup ros-humble-slam-toolbox \
  ros-humble-gazebo-ros-pkgs python3-colcon-common-extensions
```

## Build

```bash
mkdir -p ~/limo_ws/src
cd ~/limo_ws/src
git clone https://github.com/Rehmanchaudhary/limo-ros2-autonomous-navigation.git
cd ~/limo_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Run

**Full stack — simulation, SLAM and Nav2 in one command:**

```bash
ros2 launch limo_navigation full_stack.launch.py
```

**Or step by step:**

```bash
# Terminal 1: Gazebo + robot
ros2 launch limo_navigation simulation.launch.py

# Terminal 2: SLAM mapping
ros2 launch limo_navigation slam.launch.py

# Terminal 3: Nav2
ros2 launch limo_navigation navigation.launch.py

# Terminal 4: RViz with the Nav2 view
ros2 run rviz2 rviz2 -d /opt/ros/humble/share/nav2_bringup/rviz/nav2_default_view.rviz
```

Drive manually while mapping, then save the map:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
ros2 run nav2_map_server map_saver_cli -f ~/limo_map
```

**Waypoint patrol** (with Nav2 running):

```bash
ros2 launch limo_navigation patrol.launch.py \
  waypoints:="dock,0.0,0.0,0; north,2.0,1.5,90; east,3.5,-1.0,180" \
  loop:=true
```

**Robot model only:**

```bash
ros2 launch limo_description display.launch.py
```

## Topics and frames

| Topic | Type | Source |
| --- | --- | --- |
| `/scan` | `sensor_msgs/LaserScan` | Gazebo lidar plugin |
| `/odom` | `nav_msgs/Odometry` | Differential-drive plugin |
| `/camera/image_raw` | `sensor_msgs/Image` | Gazebo camera plugin |
| `/imu/data` | `sensor_msgs/Imu` | Gazebo IMU plugin |
| `/map` | `nav_msgs/OccupancyGrid` | slam_toolbox |
| `/cmd_vel` | `geometry_msgs/Twist` | Nav2 controller / teleop |
| `/safety/stop` | `std_msgs/Bool` | Safety monitor |

Frame tree: `map → odom → base_footprint → base_link →`
`laser_link`, `camera_link → camera_optical_frame`, `imu_link`,
and the four wheel links.

## Tests

Pure-logic unit tests cover waypoint parsing, patrol sequencing
(retry/skip/loop), forward-sector obstacle detection and the safety
stop hysteresis. They run without a ROS graph:

```bash
python3 -m pytest src/limo_navigation/test -v
```

Continuous integration builds both packages with `colcon` on ROS 2
Humble, runs the unit tests, and validates the generated URDF.

## Notes and limits

- The URDF is a simulation model based on the published LIMO footprint,
  not manufacturer CAD; masses and inertias are engineering estimates.
- Differential-drive mode only. Ackermann and mecanum modes need their
  own kinematics and controller configuration.
- The full Gazebo/Nav2 stack has not yet been run end-to-end locally; unit tests and the CI build are verified, and simulation launch files are provided for that run.
- Parameters are tuned for indoor simulation. Real-hardware runs need
  lidar extrinsics, odometry calibration and speed limits re-checked on
  the physical robot before autonomous operation.
