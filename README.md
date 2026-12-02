# Smart Wheelchair Autonomous Navigation System – Version 2.0

A ROS 2 Humble and Gazebo Classic-based autonomous wheelchair simulation using 3D LiDAR, a depth camera, IMU sensor fusion, SLAM and Nav2.

The system allows a simulated wheelchair to navigate through a hospital environment, plan paths automatically, detect obstacles, avoid collisions and stop safely when sensor data is unavailable.

---

## 1. Project Overview

The Smart Wheelchair Navigation System is designed to develop and test autonomous navigation capabilities for a wheelchair using ROS 2.

Version 2.0 introduces a more realistic hospital environment and an improved sensor and navigation architecture compared with Version 1.

The wheelchair can:
- Navigate autonomously to a selected destination.
- Plan paths through multiple rooms and doors.
- Detect permanent and unmapped obstacles.
- Detect low objects using a depth camera.
- Detect people and overhanging obstacles using 3D LiDAR and the depth camera.
- Estimate its position using wheel odometry and IMU sensor fusion.
- Follow paths smoothly using the Regulated Pure Pursuit controller.
- Stop automatically when obstacles are too close or sensor data is lost.

**Important:** This project is currently a simulation-based research and development system. It is not certified or tested for carrying real passengers.

---

## 2. Main Features

- ROS 2 Humble integration.
- Gazebo Classic hospital simulation.
- 3D LiDAR with 16 vertical channels.
- Front-mounted depth camera.
- IMU-based sensor fusion using EKF.
- 3D point-cloud processing.
- PointCloud-to-LaserScan conversion.
- SLAM using slam_toolbox.
- AMCL-based localization.
- Autonomous navigation using Nav2.
- NavFn global path planner with A* search.
- Regulated Pure Pursuit local controller.
- Velocity smoothing for gentle movement.
- Custom obstacle detection system.
- Custom safety controller.
- Automatic waypoint patrol through hospital rooms.
- Ready-made hospital map.

---

## 3. System Architecture

The system is divided into three main stages.

### 3.1 Sensor Layer

The wheelchair uses three main sensors:

| Sensor | ROS 2 Topic | Purpose |
|---|---|---|
| 3D LiDAR | `/lidar/points` | 3D obstacle detection and mapping |
| Depth Camera | `/camera/points` | Detection of low and nearby obstacles |
| IMU | `/imu/data` | Angular velocity and sensor fusion |
| Wheel Odometry | `/wheel/odom` | Wheel-based motion estimation |

### 3.2 Processing and Localization

- PointCloud-to-LaserScan converts the 3D LiDAR cloud into a 2D scan.
- EKF combines wheel odometry and IMU measurements.
- AMCL estimates the wheelchair position on the saved map.
- SLAM Toolbox creates maps when exploring a new environment.
- Costmaps combine obstacle information from the LiDAR and depth camera.

### 3.3 Navigation and Safety

The navigation command follows this sequence:

`Nav2 Controller → /cmd_vel_nav → Velocity Smoother → /cmd_vel_smoothed → Safety Controller → /cmd_vel_safe → Gazebo Drive Plugin`

The safety controller is the final software layer before the drive plugin.

It checks the available free space and modifies or blocks movement commands when necessary.

---

## 4. Sensors and Configuration

### 4.1 3D LiDAR

- 16 vertical channels.
- 360-degree horizontal scanning.
- 10 Hz update rate.
- Measurement range: 0.30–12 metres.
- Topic: `/lidar/points`.
- Mounted approximately 1.15 m above the ground.

The 3D LiDAR provides obstacle information for navigation and safety processing.

### 4.2 Depth Camera

- Resolution: 160 × 120 pixels.
- Update rate: 15 Hz.
- Approximate field of view: 80 degrees.
- Measurement range: 0.15–5 metres.
- Topic: `/camera/points`.
- Mounted at the front and tilted 20 degrees downward.

The depth camera helps detect low obstacles and objects inside the LiDAR's nearby floor-level blind zone.

### 4.3 IMU

- Update rate: 100 Hz.
- Topic: `/imu/data`.
- Used for angular velocity measurements and EKF sensor fusion.

### 4.4 EKF Sensor Fusion

The Extended Kalman Filter combines:
- Forward velocity from wheel odometry.
- Angular velocity from wheel odometry.
- Angular velocity from the IMU.

The EKF publishes:
- `/odom`
- `odom → base_footprint` transform.

The update rate is 30 Hz in 2D mode.

---

## 5. Hospital Simulation Environment

Version 2.0 uses a hospital environment measuring approximately 24 m × 16 m.

The environment contains:
- Three rooms.
- One central hall.
- Three doors, each approximately 1.3 m wide.
- Beds, pillars, crates and carts.
- People, low boxes and overhanging tables.

The environment contains both mapped and unmapped obstacles.

The unmapped obstacles are intended to test live obstacle detection using the 3D LiDAR and depth camera.

### Ready-made Map

The project includes:

- `hospital_v2.pgm` – Map image.
- `hospital_v2.yaml` – Map configuration.

The map represents the permanent walls and furniture.

---

## 6. Navigation System

The navigation system uses ROS 2 Nav2.

| Component | Technology |
|---|---|
| Global Planner | NavFn with A* search |
| Local Controller | Regulated Pure Pursuit |
| Localization | AMCL |
| Sensor Fusion | robot_localization EKF |
| Costmaps | Static, obstacle and inflation layers |
| Velocity Smoother | Nav2 Velocity Smoother |
| Recovery | Clear costmaps, spin, wait and backup |

### Navigation Parameters

Some important configured values:

| Parameter | Value |
|---|---:|
| Desired linear velocity | 0.45 m/s |
| Maximum forward velocity | 0.5 m/s |
| Maximum reverse velocity | 0.2 m/s |
| Maximum angular velocity | 0.8 rad/s |
| Look-ahead distance | 0.4–1.2 m |
| Inflation radius | 0.65 m |
| Goal position tolerance | 0.20 m |

---

## 7. Obstacle Detection and Safety System

Two custom Python programs are used.

### 7.1 obstacle_detection.py

This node:
- Receives LiDAR and depth-camera point clouds.
- Converts sensor points into the `base_footprint` frame.
- Calculates free space from the wheelchair body edge.
- Divides the surrounding area into six regions.

Published topics:

| Topic | Description |
|---|---|
| `/obstacle/front` | Front clearance |
| `/obstacle/rear` | Rear clearance |
| `/obstacle/left` | Left clearance |
| `/obstacle/right` | Right clearance |
| `/obstacle/front_left` | Front-left clearance |
| `/obstacle/front_right` | Front-right clearance |

The node publishes at approximately 20 Hz.

If either sensor stops providing data for more than 1 second, the free-space values are set to zero.

### 7.2 safety_controller.py

The safety controller receives `/cmd_vel_smoothed` and publishes the verified command to `/cmd_vel_safe`.

Important safety thresholds:

| Parameter | Value |
|---|---:|
| Front stop distance | 0.30 m |
| Front slow distance | 0.90 m |
| Rear stop distance | 0.30 m |
| Turning stop distance | 0.20 m |
| Sensor timeout | 1.0 s |
| Command timeout | 0.5 s |

The controller slows down or blocks movement when an obstacle is too close.

---

## 8. Repository Structure

```text
smart-wheelchair-3d-lidar/
│
├── README.md
├── .gitignore
│
└── src/
    └── wheelchair_sim_v2/
        │
        ├── CMakeLists.txt
        ├── package.xml
        │
        ├── config/
        │   ├── nav2_params.yaml
        │   ├── ekf.yaml
        │   └── slam_params.yaml
        │
        ├── launch/
        │   ├── sim.launch.py
        │   ├── navigation.launch.py
        │   └── slam.launch.py
        │
        ├── maps/
        │   ├── hospital_v2.pgm
        │   └── hospital_v2.yaml
        │
        ├── scripts/
        │   ├── generate_env.py
        │   └── waypoint_patrol.py
        │
        ├── urdf/
        │   └── wheelchair_v2.urdf.xacro
        │
        ├── worlds/
        │   └── hospital_v2.world
        │
        └── wheelchair_sim_v2/
            ├── obstacle_detection.py
            └── safety_controller.py
```

---

## 9. Installation and Setup

### Step 1: System Requirements

- Ubuntu 22.04 LTS.
- ROS 2 Humble.
- Gazebo Classic.
- Minimum 4 CPU cores.
- Minimum 8 GB RAM.
- Graphics card recommended.

For better performance, 16 GB RAM and 6 CPU cores are recommended.

### Step 2: Clone the Repository

```bash
cd ~

git clone https://github.com/nishantrazz/smart-wheelchair-3d-lidar.git wheelchair_3d_ws
```

### Step 3: Install Dependencies

```bash
sudo apt update

sudo apt install -y \
ros-humble-gazebo-ros-pkgs \
ros-humble-navigation2 \
ros-humble-nav2-bringup \
ros-humble-slam-toolbox \
ros-humble-xacro \
ros-humble-robot-state-publisher \
ros-humble-joint-state-publisher \
ros-humble-teleop-twist-keyboard \
ros-humble-tf2-tools \
ros-humble-robot-localization \
ros-humble-pointcloud-to-laserscan \
ros-humble-nav2-simple-commander \
python3-numpy \
python3-colcon-common-extensions
```

### Step 4: Build the Workspace

```bash
cd ~/wheelchair_3d_ws

source /opt/ros/humble/setup.bash

colcon build --symlink-install
```

### Step 5: Source the Workspace

```bash
source ~/wheelchair_3d_ws/install/setup.bash
```

Run this source command in every new terminal before using the package.

### Step 6: Verify Installation

```bash
ros2 pkg list | grep wheelchair_sim_v2
```

Check the URDF:

```bash
xacro ~/wheelchair_3d_ws/src/wheelchair_sim_v2/urdf/wheelchair_v2.urdf.xacro > /dev/null && echo "URDF OK"
```

---

## 10. Running the Project

Use separate terminals for the simulation and navigation.

### Step 1: Launch Gazebo Simulation

Terminal 1:

```bash
source /opt/ros/humble/setup.bash
source ~/wheelchair_3d_ws/install/setup.bash

ros2 launch wheelchair_sim_v2 sim.launch.py
```

The simulation starts with the wheelchair in Room A at approximately (-10, -5).

The first launch may take 1–3 minutes while Gazebo prepares its models.

### Step 2: Launch Autonomous Navigation

Terminal 2:

```bash
source /opt/ros/humble/setup.bash
source ~/wheelchair_3d_ws/install/setup.bash

ros2 launch wheelchair_sim_v2 navigation.launch.py
```

The ready-made hospital map loads automatically.

In RViz:

1. Set the Fixed Frame to `map`.
2. Check the map and laser scan.
3. Use **2D Pose Estimate** if the localization pose needs correction.
4. Select **Nav2 Goal**.
5. Click a free location on the map and select the desired direction.

The wheelchair should plan a path and navigate to the selected goal.

### Step 3: Run the Automatic Waypoint Patrol

Terminal 3:

```bash
source /opt/ros/humble/setup.bash
source ~/wheelchair_3d_ws/install/setup.bash

ros2 run wheelchair_sim_v2 waypoint_patrol.py
```

The patrol script sends six consecutive navigation goals through the hospital environment.

It reports whether each goal is reached or failed.

### Step 4: Optional Keyboard Control

While navigation is running:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
--ros-args -r cmd_vel:=/cmd_vel_nav
```

Keyboard controls:

| Key | Action |
|---|---|
| i | Forward |
| , | Backward |
| j | Turn left |
| l | Turn right |
| k | Stop |
| z | Reduce speed |

Keyboard commands pass through the velocity smoother and safety controller.

---

## 11. SLAM – Creating a New Map

The project includes a ready-made hospital map. SLAM is required when changing the environment or creating a map for a new location.

### Step 1: Start SLAM

Stop any running simulation and navigation launch files first.

Terminal 1:

```bash
source /opt/ros/humble/setup.bash
source ~/wheelchair_3d_ws/install/setup.bash

ros2 launch wheelchair_sim_v2 slam.launch.py
```

This starts Gazebo, the wheelchair, sensors, EKF, SLAM Toolbox and RViz.

### Step 2: Drive the Wheelchair

Terminal 2:

```bash
source /opt/ros/humble/setup.bash
source ~/wheelchair_3d_ws/install/setup.bash

ros2 run teleop_twist_keyboard teleop_twist_keyboard \
--ros-args -r cmd_vel:=/cmd_vel_smoothed
```

Drive slowly through the environment.

During SLAM, the velocity smoother is not running, so the keyboard publishes directly to `/cmd_vel_smoothed`, which is checked by the safety controller.

### Step 3: Explore the Environment

- Drive along all walls in Room A.
- Pass through Door D1 into the hall.
- Explore the hall and its obstacles.
- Pass through Door D2 into Room B2.
- Continue through Door D3 into Room B1.
- Explore all walls and furniture.
- Return to the starting location.

Drive slowly and revisit areas from different directions to improve scan matching and loop closure.

### Step 4: Save the Map

Terminal 3:

```bash
mkdir -p ~/wheelchair_3d_ws/maps

ros2 run nav2_map_server map_saver_cli \
-f ~/wheelchair_3d_ws/maps/my_map \
--ros-args -p use_sim_time:=true
```

This generates:

```text
my_map.pgm
my_map.yaml
```

### Step 5: Use the New Map

Stop the SLAM launch and restart the simulation:

```bash
ros2 launch wheelchair_sim_v2 sim.launch.py
```

Then launch navigation with the new map:

```bash
ros2 launch wheelchair_sim_v2 navigation.launch.py \
map:=$HOME/wheelchair_3d_ws/maps/my_map.yaml
```

Use 2D Pose Estimate in RViz to set the wheelchair's starting position.

**Note:** The supplied patrol goals are designed for the original hospital map and may need updating when using a new map.

---

## 12. Testing and Verification

After starting the simulation, verify the main sensor topics.

| Component | Command | Expected Rate |
|---|---|---:|
| 3D LiDAR | `ros2 topic hz /lidar/points` | 10 Hz |
| Laser Scan | `ros2 topic hz /scan` | 10 Hz |
| Depth Camera | `ros2 topic hz /camera/points` | 15 Hz |
| IMU | `ros2 topic hz /imu/data` | 100 Hz |
| Odometry | `ros2 topic hz /odom` | 30 Hz |

Check obstacle detection:

```bash
ros2 topic echo /obstacle/front --once
```

Check TF frames:

```bash
ros2 run tf2_tools view_frames
```

Expected frame chain:

```text
map
 └── odom
      └── base_footprint
           └── base_link
                ├── lidar_link
                ├── camera_link
                ├── imu_link
                └── wheels
```

---

## 13. Troubleshooting

| Problem | Possible Solution |
|---|---|
| Package not found | Source the workspace and rebuild |
| Gazebo is slow | Try `gui:=false` |
| Chair does not move | Check command topics and safety controller |
| Camera TF not ready | Wait and verify TF frames |
| Camera topic missing | Check `ros2 topic list` |
| Obstacle data stale | Check LiDAR and camera topic rates |
| Navigation fails | Check map, costmaps and obstacle clearance |
| Laser scan drifts from map | Correct the pose using 2D Pose Estimate |
| SLAM map is distorted | Drive more slowly and avoid rapid turns |
| Message filter errors | Check simulation time configuration |

---

## 14. Limitations and Future Improvements

### Current Limitations

- The system operates in simulation only.
- People in the environment are static.
- The 3D LiDAR has a nearby floor-level blind zone.
- The depth camera has limited resolution.
- Safety protection is software-based.
- The velocity smoother uses open-loop feedback.
- The supplied map and waypoint goals are specific to the hospital environment.

### Future Improvements

- Add moving people and dynamic obstacle detection.
- Improve depth-camera resolution.
- Add automated navigation performance evaluation.
- Add unit tests for obstacle detection.
- Integrate a joystick control system.
- Add a hardware-style emergency stop.
- Expand the environment with ramps, stairs and dynamic doors.
- Conduct hardware integration only after appropriate engineering and safety reviews.

---

## 15. Safety Notice

This project is intended for research, software development and simulation testing.

It has not been validated or certified for carrying real passengers.

A real wheelchair requires additional hardware emergency stops, redundant sensing, bumpers or cliff sensors, mechanical safety provisions and formal safety testing.

---

## 16. Conclusion

Smart Wheelchair Navigation System Version 2.0 provides an improved simulation environment for autonomous wheelchair navigation.

By combining 3D LiDAR, depth-camera perception, IMU-based EKF sensor fusion, SLAM, Nav2 and a custom safety system, the project demonstrates autonomous navigation through a multi-room hospital environment.

The ready-made map, waypoint patrol script and step-by-step instructions support repeatable simulation and testing.

---

**Technology Stack**

`Ubuntu 22.04` · `ROS 2 Humble` · `Gazebo Classic` · `Python` · `3D LiDAR` · `Depth Camera` · `IMU` · `EKF` · `SLAM Toolbox` · `Nav2` · `RViz`

**Repository:** https://github.com/nishantrazz/smart-wheelchair-3d-lidar