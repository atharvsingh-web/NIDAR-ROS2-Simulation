# NIDAR ROS 2 Simulation

An AI engineering project exploring autonomous drone navigation and survivor detection in a simulated indoor search and rescue environment. Built with ROS 2, this project combines a simulated drone, LiDAR based obstacle avoidance, waypoint navigation, and a survivor detection pipeline with optional YOLO model loading support.

## Project Overview

NIDAR simulates a drone searching a maze like arena for survivors. Separate ROS 2 nodes handle the arena simulation, navigation, and detection. RViz displays the drone, map, path, and survivor markers.

The current detector uses simulated survivor locations and proximity to demonstrate the detection workflow. Although the detector includes optional YOLO model loading support, camera based AI detection is not currently implemented.

## Features

- Simulated 12 m × 12 m indoor arena with walls and obstacles
- Simulated drone motion, odometry, and 2D LiDAR
- Autonomous waypoint based exploration
- Reactive obstacle avoidance
- 2D occupancy grid map
- Simulated survivor targets and proximity based detection
- Optional YOLO model loading support in the detector node
- RViz visualization of the drone, map, path, and survivor markers

## System Architecture

```text
Mission Manager ── /cmd_vel ──► Arena Simulator
      ▲                                │
      │ /odom and /scan                ├── /map
      │                                ├── /arena_markers
Survivor Detector ◄──── /odom          │
      │                                ▼
      └── /detected_survivors         RViz
```

## Repository Structure

```text
NIDAR-ROS2-Simulation/
└── src/
    └── airmouse_autonomy/
        ├── airmouse_autonomy/
        │   ├── arena_simulator.py
        │   ├── mission_manager.py
        │   └── survivor_detector.py
        ├── launch/
        │   └── simulation.launch.py
        ├── rviz/
        │   └── airmouse.rviz
        ├── urdf/
        │   └── airmouse_drone.urdf
        ├── package.xml
        └── setup.py
```

## Technology

- Python
- ROS 2
- RViz
- URDF
- Ultralytics YOLO

## Requirements

- Ubuntu with ROS 2 installed
- `colcon`
- `rosdep`
- ROS 2 dependencies declared in `src/airmouse_autonomy/package.xml`

## Build and Run

Clone the repository:

```bash
git clone https://github.com/atharvsingh-web/NIDAR-ROS2-Simulation.git
cd NIDAR-ROS2-Simulation
```

Source your ROS 2 installation. Replace `<ros-distro>` with your installed distribution:

```bash
source /opt/ros/<ros-distro>/setup.bash
```

Install dependencies, build the workspace, and source it:

```bash
rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash
```

Launch the simulation:

```bash
ros2 launch airmouse_autonomy simulation.launch.py
```

## ROS 2 Topics

| Topic | Type | Purpose |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Drone velocity commands |
| `/odom` | `nav_msgs/msg/Odometry` | Simulated drone pose |
| `/scan` | `sensor_msgs/msg/LaserScan` | Simulated LiDAR readings |
| `/map` | `nav_msgs/msg/OccupancyGrid` | Arena occupancy map |
| `/drone_path` | `nav_msgs/msg/Path` | Recorded exploration path |
| `/arena_markers` | `visualization_msgs/msg/MarkerArray` | Simulated survivor locations |
| `/detected_survivors` | `visualization_msgs/msg/MarkerArray` | Detected survivor locations |

## Nodes

- **`arena_simulator`** — Simulates the arena, drone motion, odometry, LiDAR, map, and survivor markers.
- **`mission_manager`** — Guides the drone through waypoints and reacts to nearby obstacles using LiDAR data.
- **`survivor_detector`** — Detects simulated targets based on the drone's proximity and publishes detected survivor markers.
- **`robot_state_publisher`** — Publishes the drone's robot description and transforms.
- **RViz** — Visualizes the simulation.

## Detection Notes

By default, the survivor detector checks the drone's simulated position against predefined survivor coordinates. When the drone comes within range, the target is marked as detected and displayed in RViz.

The detector includes optional YOLO model loading parameters (`use_yolo` and `model_path`). The current project does not include camera image input or an end to end image detection pipeline.

## Future Improvements

- Add a simulated or real camera image topic.
- Connect YOLO inference to camera frames.
- Publish detection confidence, class labels, and bounding boxes.
- Replace fixed waypoints with an exploration strategy.
- Evaluate detection performance using precision, recall, and inference time.

## License

This project is licensed under the MIT License.
