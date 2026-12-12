# UGV Graduation Project

This project simulates a tracked unmanned ground vehicle (UGV) that maps and explores an indoor environment. The robot starts outside a single-story, three-room building with obstacles. It can drive through the entrance and explore autonomously, or an operator can drive it with a PS5 controller while monitoring Mission View.

## Features

| Feature | What it does |
| --- | --- |
| LiDAR | Bridges a simulated 3D point cloud to ROS 2 on `/scan/points` and converts it to a 2D laser scan on `/scan` for mapping and navigation. |
| SLAM and live mapping | SLAM Toolbox uses laser scans, odometry, and TF to estimate the robot’s pose and build a live 2D occupancy grid on `/map`. |
| Autonomous exploration | The robot enters the building, then selects reachable frontiers at the edges of mapped space. Nav2 plans and follows routes using obstacle costmaps. |
| Manual driving | A PS5 controller allows the operator to take over from autonomous exploration. |
| Mission View | A dashboard with the front camera, a rear chase-camera inset, a live SLAM map with robot position and heading, and person-detection overlays. |
| Normal view | Shows the front RGB camera feed with optional sharpening. |
| Night view | Brightens a grayscale version of the front image and applies a green tint for the simulated night view. |
| Thermal-style view | Uses a false-color palette and simulated person silhouettes derived from RGB segmentation. It represents a visual effect based on the RGB feed. |
| Person detection | Uses a YOLOv8 segmentation model to generate person bounding boxes and masks for the camera views. |

## Build

The project targets **Ubuntu 22.04**, **ROS 2 Humble**, and **Gazebo Fortress**. The ROS package is `articubot_one`. Install the project’s dependencies before building, including `ros_gz`, Nav2, SLAM Toolbox, RViz2, and the Python packages used by Mission View and the detector. The detector’s default weights file is `~/.cache/ugv_models/yolov8n-seg.pt`.

From the project directory, build after cloning or changing the source:

```bash
cd ~/Documents/UGV-gradproject
source /opt/ros/humble/setup.bash
colcon build --base-paths . --packages-select articubot_one
```

## Run the simulation

### Terminal 1 — Mission View

This starts the simulator, SLAM, and autonomous exploration. Mission View is the only window opened by this command. The Gazebo server runs in the background with its GUI disabled.

```bash
cd ~/Documents/UGV-gradproject
source /opt/ros/humble/setup.bash
source install/local_setup.bash

export IGN_GAZEBO_RESOURCE_PATH="$PWD/worlds${IGN_GAZEBO_RESOURCE_PATH:+:$IGN_GAZEBO_RESOURCE_PATH}"

UGV_AUTO_ENTRY=1 UGV_USE_DESKTOP_GL=1 UGV_NORMAL_SHARPEN=1 \
UGV_CAMERA_DELAY=1 UGV_HUD_DEMO=1 UGV_PHOTO_DEMO=1 \
  ros2 launch articubot_one bringup_explore.launch.py \
  start_explorer:=true show_dashboard:=true show_rviz:=false show_gazebo:=false
```

The launch reports `/scan ready`, `/map ready`, and `Nav2 ready` as each part becomes available. Wait for `Nav2 ready` before testing autonomous exploration.

### Terminal 2 — RViz (optional)

Keep Terminal 1 running. Open RViz with the project’s exploration configuration to inspect the map, sensor data, and navigation.

```bash
cd ~/Documents/UGV-gradproject
source /opt/ros/humble/setup.bash
source install/local_setup.bash

ros2 run rviz2 rviz2 -d "$(ros2 pkg prefix articubot_one)/share/articubot_one/rviz/exploration.rviz" \
  --ros-args -p use_sim_time:=true
```

### Terminal 3 — Gazebo GUI (optional)

Keep Terminal 1 running. This opens the Gazebo Fortress GUI and connects it to the running simulation.

```bash
cd ~/Documents/UGV-gradproject
export IGN_GAZEBO_RESOURCE_PATH="$PWD/worlds${IGN_GAZEBO_RESOURCE_PATH:+:$IGN_GAZEBO_RESOURCE_PATH}"
ign gazebo -g
```

## References

### Robotics and simulation

- [ROS 2](https://github.com/ros2/ros2) — robot middleware and tools
- [Gazebo Fortress](https://gazebosim.org/docs/fortress/getstarted/) — simulation and GUI
- [ROS–Gazebo integration (`ros_gz`)](https://github.com/gazebosim/ros_gz) — ROS and Gazebo message bridge
- [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox) — 2D mapping and localization
- [Nav2](https://github.com/ros-navigation/navigation2) — path planning, control, and costmaps
- [RViz2](https://index.ros.org/p/rviz2/) — ROS data visualization

### Vision and interface

- [Ultralytics YOLOv8](https://docs.ultralytics.com/models/yolov8/) — person detection and segmentation
- [OpenCV](https://docs.opencv.org/4.x/) — image processing
- [PyQt](https://www.riverbankcomputing.com/software/pyqt/) — Mission View interface
