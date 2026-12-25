# rbi_bot

An autonomous mobile robot with a 4-joint arm and gripper for warehouse work, built on **ROS 2 Lyrical Luth** and **Gazebo Jetty**.

rbi_bot maps an unknown hall, finds its way around vehicles that do not stop for it, and picks and places boxes. Every motion command
passes one safety node. The repository holds the simulation, the navigation and arm software, and the drivers, firmware and wiring plan
for the real robot.

| Robot | Warehouse |
|---|---|
| ![rbi_bot at its charging place](docs/images/rbi_bot.jpg) | ![Simulated warehouse](docs/images/warehouse.jpg) |

## Contents
[Project status](#project-status) ·
[Features](#features) ·
[Requirements](#requirements) ·
[Installation](#installation) ·
[Usage](#usage) ·
[How it works](#how-it-works) ·
[Packages](#packages) ·
[Tests and results](#tests-and-results) ·
[Real robot](#real-robot) ·
[Known limitations](#known-limitations) ·
[Authors](#authors) ·
[License](#license)

## Project status

| Part | Status |
|---|---|
| Simulation on ROS 2 Humble and Gazebo Fortress | Developed and tested, see [results](#tests-and-results) |
| Port to ROS 2 Lyrical and Gazebo Jetty (this repository) | Code complete, **not yet built or tested on Lyrical** |
| Real robot: drivers, firmware, wiring | Written, **not yet tested on hardware** |

## Features
- Differential-drive base, 0.96 x 0.70 m, up to 0.8 m/s, with a 4-joint arm and a two-finger gripper
- Warehouse of 60 x 40 m in real size with racks, dock doors, chargers and six moving vehicles: two forklifts, three transport robots and
  a tugger train
- Three separate mapping systems: 2D lidar with RGB camera (the sensors of the real robot), depth camera, and 3D lidar
- Navigation with Nav2 and two plugins of its own that plan around the predicted path of moving vehicles
- Autonomous exploration: maps the hall, returns to the start and saves the map
- Picking and placing with MoveIt and ros2_control
- Safety node with e-stop, command timeout, speed limits and a guard against the arm hitting the robot
- Raspberry Pi drivers and firmware for two ESP32 boards

## Requirements

| | |
|---|---|
| Operating system | Ubuntu 26.04 |
| ROS 2 | Lyrical Luth |
| Simulator | Gazebo Jetty |
| Computer | 8 CPU cores and 16 GB RAM recommended for the full warehouse with traffic |

## Installation
Install [ROS 2 Lyrical](https://docs.ros.org/en/lyrical/Installation.html) first. Then clone the repository; it is a complete workspace:

```bash
git clone https://github.com/<your-account>/rbi_bot.git ~/rbi_bot_ws
cd ~/rbi_bot_ws
./install.sh
source /opt/ros/lyrical/setup.bash
colcon build
```

In every new terminal:

```bash
source ~/rbi_bot_ws/install/setup.bash
```

## Usage

| Task | Command |
|---|---|
| Simulation only | `ros2 launch rbi_bot_laptop sim.launch.py gui:=true` |
| Drive by keyboard | `ros2 run rbi_bot_laptop teleop.py` |
| Mapping and navigation, 2D lidar and RGB camera | `ros2 launch rbi_bot_mapping_lidar2d mapping_lidar2d.launch.py sim:=true rviz:=true` |
| Mapping with the depth camera | `ros2 launch rbi_bot_mapping_camera mapping_camera.launch.py sim:=true` |
| Mapping with the 3D lidar | `ros2 launch rbi_bot_mapping_lidar3d mapping_lidar3d.launch.py sim:=true` |
| Autonomous exploration | `ros2 launch rbi_bot_exploration explore.launch.py sim:=true` |
| Arm and gripper | `ros2 launch rbi_bot_arm arm.launch.py sim:=true` |

Run one mapping system at a time. Common arguments:

| Argument | Meaning |
|---|---|
| `gui:=true` | open the Gazebo window |
| `rviz:=true` | open RViz (not available for the arm launch file) |
| `traffic:=false` | simulate without moving vehicles |
| `localization:=true` | use a saved map instead of making a new one (mapping launch files only) |

Maps are saved in `~/rbi_bot_ws/maps`. An earlier map with the same name is kept.

Pick up a box 8 cm high at x 0.82 m, y 0.06 m in front of the robot, and put it down at 0.80, -0.24:

```bash
ros2 run rbi_bot_arm pick.py 0.82 0.06 0.08 0.80 -0.24
```

Emergency stop; release it with `false`:

```bash
ros2 topic pub --once /e_stop std_msgs/msg/Bool "{data: true}"
```

## How it works

```mermaid
flowchart LR
    S[Lidar, camera, IMU, wheels] --> M[Mapping and position]
    S --> D[Detection of moving vehicles]
    M --> N[Nav2]
    D --> N
    D --> G[Vehicle guard]
    E[Exploration] -->|goals| N
    N --> G
    G -->|"/cmd_vel"| F[Safety node]
    K[MoveIt] --> C[ros2_control]
    C -->|"/arm_cmd"| F
    F -->|"/cmd_vel_out"| W[Wheels]
    F -->|"/joint/cmd_pos"| A[Arm and gripper]
```

**Moving vehicles.** The sensor data is searched for moving objects; their speed and turning are estimated and their path is predicted.
A Nav2 costmap layer (`MovingLayer`) keeps the planner away from the places where vehicles will be. A rule for the MPPI controller
(`MovingCritic`) compares every candidate movement with the predicted vehicles in time. The vehicle guard (`dodge.py`) checks the final
command: if the robot could no longer get out of the way, it brakes, reverses or steps aside.

**Safety.** Only the safety node commands the wheels and the arm. It stops the robot on an e-stop or when commands stay away for 0.5 s,
limits all speeds, keeps the arm from hitting the robot, and allows driving only with the arm in its driving pose.

## Packages

| Package | Content |
|---|---|
| `rbi_bot_description` | Robot model and calibration |
| `rbi_bot_base` | Safety node, arm guard, odometry, sensor preparation |
| `rbi_bot_warehouse` | Warehouse world and its vehicles |
| `rbi_bot_navigation` | Nav2 settings, detection of moving vehicles, costmap layer, controller rule, vehicle guard |
| [`rbi_bot_mapping_lidar2d`](src/rbi_bot_mapping_lidar2d/README.md) | Mapping with 2D lidar and RGB camera, slam_toolbox |
| `rbi_bot_mapping_camera` | Mapping with a depth camera, RTAB-Map |
| [`rbi_bot_mapping_lidar3d`](src/rbi_bot_mapping_lidar3d/README.md) | Mapping with a 3D lidar, RTAB-Map |
| [`rbi_bot_exploration`](src/rbi_bot_exploration/README.md) | Autonomous exploration |
| [`rbi_bot_arm`](src/rbi_bot_arm/README.md) | ros2_control, MoveIt, picking |
| [`rbi_bot_hardware`](src/rbi_bot_hardware/README.md) | Drivers, firmware, parts, wiring, calibration, first start |
| `rbi_bot_laptop` | Simulation launch file, keyboard control, tests |

## Tests and results
Each test starts its own simulation in the background:

```bash
tools/sim_test.sh base            # also: arm, loop, loop-quiet, explore, explore-quiet
tools/sim_test.sh status
```

GitHub builds the workspace on ROS 2 Lyrical after every push and loads all launch files ([build.yml](.github/workflows/build.yml)). This
check does not run the simulation.

The results below come from the simulation with **ROS 2 Humble and Gazebo Fortress** in December 2026. They still have to be repeated on
Lyrical.

| Test | Result |
|---|---|
| Base: driving, odometry, e-stop, timeout, arm guard | Passed |
| Navigation with traffic, 2D lidar and RGB camera, 99 m | Passed: 8 of 8 goals, no collision, closest vehicle 0.48 m, median position error 0.10 m |
| Exploration without traffic | Passed: 99.9 % of the reachable floor known, ended 0.06 m from the start, no collision |
| Exploration with traffic | No collision, 99.8 % of the floor known, but one check failed: the smallest gap to a fixed object was 0.00 m (0.05 m wanted) |
| Arm: pick and place, e-stop, loss of the controller | Passed in 2 of the last 3 runs. The box was put down 26, 27 and 32 mm from the wanted place; 30 mm is allowed |

![Map from the navigation test](docs/images/map_lidar2d.png)

*Map from the navigation test with traffic. Blue: true outlines of the racks and machines. Green and red: true and estimated path.*

## Real robot
The laptop does mapping, navigation and arm planning. A Raspberry Pi on the robot runs the safety node, the lidar and the camera; two ESP32
boards control the wheels and the arm. Parts, wiring, first start and calibration are described in the
[hardware guide](src/rbi_bot_hardware/README.md).

**This is not a certified safety system.** The robot weighs about 150 kg. Keep people away during tests and use a hardware e-stop that cuts
the motor power.

## Known limitations
- In a narrow aisle with two forklift lanes, a forklift at 1.3 m/s that does not stop can hit the robot: 2 collisions in the last 14 test
  drives through that aisle.
- Mapping with the depth camera did not pass its test with traffic. Mapping with the 3D lidar was not tested with the latest changes.
- There is no box detection; the place of a box has to be given.
- The arm planner knows the robot, the floor and the box, but not the racks.
- The arm motors are not chosen yet: with the estimated arm weight of 26 kg the shoulder has to hold 134 Nm.

## Authors
- **Bharath V**
- **Ilamthi M**
- **Roopini M S**

## License
Copyright 2026 Bharath V, Ilamthi M, Roopini M S. Released under the [Apache License 2.0](LICENSE).
