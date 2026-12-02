# wheelchair_sim_v2  (version 2.0.0)
ROS 2 Humble + Gazebo Classic 11 + Nav2. Successor of `wheelchair_sim_fixed` (v1).

## What is new in v2
| # | Change | Where |
|---|---|---|
| 1 | **New environment**: 24 x 16 m hospital with 3 rooms, 3 doors (1.3 m), beds, pillars, crates, **plus new unmapped things**: people, low boxes, overhanging tables | `worlds/hospital_v2.world`, `scripts/generate_env.py` |
| 2 | **Depth camera** (160x120, 15 Hz) at the front, tilted 20 deg down. Feeds the costmaps and the safety node. Sees low things the LiDAR misses | `urdf/wheelchair_v2.urdf.xacro` |
| 3 | **IMU + EKF** (robot_localization). Wheel odometry + IMU yaw rate -> `/odom` and TF `odom->base_footprint` | `config/ekf.yaml` |
| 4 | **Velocity smoother** (gentle start/stop): `/cmd_vel_nav -> /cmd_vel_smoothed` | `config/nav2_params.yaml`, `launch/navigation.launch.py` |
| 5 | **Regulated Pure Pursuit** controller replaces DWB | `config/nav2_params.yaml` |
| 6 | **3D LiDAR** (16 channels x 360, on a rear mast) replaces the 2D LiDAR. Its cloud goes to the costmaps; a 2D slice (`/scan`) feeds AMCL / SLAM | URDF + `launch/sim.launch.py` |
| 7 | Obstacle detection now measures **clearance from the chair edge** using both sensors; safety node uses it | `wheelchair_sim_v2/*.py` |

## Data flow
```
3D LiDAR /lidar/points --> costmaps (obstacle layer)
        \--> cloud_to_scan --> /scan --> AMCL, SLAM, obstacle_detection
Depth camera /camera/points --> costmaps, obstacle_detection
wheel odom /wheel/odom + IMU /imu/data --> EKF --> /odom + TF odom->base_footprint
Nav2 controller (RPP) --> /cmd_vel_nav --> velocity_smoother --> /cmd_vel_smoothed
        --> safety_controller --> /cmd_vel_safe --> wheelchair
```
TF: `map -> odom -> base_footprint -> base_link -> {lidar_link, camera_link -> camera_optical_frame, imu_link, wheels...}`

## Install (Ubuntu 22.04, ROS 2 Humble already installed)
```bash
sudo apt install -y ros-humble-gazebo-ros-pkgs ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-slam-toolbox ros-humble-xacro ros-humble-robot-state-publisher \
  ros-humble-joint-state-publisher ros-humble-teleop-twist-keyboard ros-humble-tf2-tools \
  ros-humble-robot-localization ros-humble-pointcloud-to-laserscan ros-humble-nav2-simple-commander \
  python3-numpy python3-colcon-common-extensions
mkdir -p ~/wheelchair_ws/src && cp -r wheelchair_sim_v2 ~/wheelchair_ws/src/
cd ~/wheelchair_ws && rm -rf build install log && colcon build --symlink-install
source install/setup.bash
```
(New in v2 vs v1: `robot-localization`, `pointcloud-to-laserscan`, `python3-numpy`.)

## Run
```bash
# 1. simulation (start pose -10,-5)
ros2 launch wheelchair_sim_v2 sim.launch.py
#    headless:  ros2 launch wheelchair_sim_v2 sim.launch.py gui:=false

# 2. navigation (a ready-made map of the permanent walls/furniture is included)
ros2 launch wheelchair_sim_v2 navigation.launch.py
#    RViz: "Nav2 Goal", or run the long test through all 3 rooms:
ros2 run wheelchair_sim_v2 waypoint_patrol.py

# optional: manual driving (goes through smoother + safety)
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_nav

# optional: make your own map
ros2 launch wheelchair_sim_v2 slam.launch.py
ros2 run nav2_map_server map_saver_cli -f ~/wheelchair_ws/maps/my_map --ros-args -p use_sim_time:=true
ros2 launch wheelchair_sim_v2 navigation.launch.py map:=$HOME/wheelchair_ws/maps/my_map.yaml
```
Regenerate world + map (after editing objects): `python3 scripts/generate_env.py` then rebuild.

## Quick health check
```bash
ros2 topic hz /lidar/points   # ~10 Hz        ros2 topic hz /scan          # ~10 Hz
ros2 topic hz /camera/points  # ~15 Hz        ros2 topic hz /imu/data      # ~100 Hz
ros2 topic hz /odom           # ~30 Hz (EKF)  ros2 topic echo /obstacle/front --once
ros2 run tf2_tools view_frames
```
If `/camera/points` does not exist, run `ros2 topic list | grep camera` and use the real
name in `config/nav2_params.yaml` (two places each in local/global costmap) and in
`obstacle_detection.py`.

## Good to know
* People, low boxes and overhanging tables are NOT in the saved map. Nav2 must find them live
  (3D LiDAR sees tables and people; the camera sees the low boxes). Good test goals are near them.
* The 3D LiDAR cannot see the floor within ~2.4 m of the chair (vertical FOV -25 deg). The depth
  camera covers that blind zone.
* Safety thresholds are clearances from the chair edge (stop 0.30 m, slow zone to 0.90 m).
* Simulation only. Not for carrying a real person without full safety engineering.
