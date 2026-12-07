# ros2_gazebo_actuator_control

A 2-DOF humanoid arm (shoulder pitch + elbow) simulated in Gazebo Harmonic and controlled
with ROS 2 Jazzy and ros2_control, with swappable actuator models (geared DC motor,
series-elastic actuator, antagonistic pneumatic artificial muscles) and a
processor-in-the-loop setup on an OpenRB-150 microcontroller.

> Work in progress.

## Overview
<!-- TODO: GIF of the arm in Gazebo -->

## Architecture
<!-- TODO: diagram: reference -> PID controller -> actuator model -> Gazebo joint -->

## Packages

| Package | Contents |
|---|---|
| `arm_description` | URDF/xacro model, RViz config |
| `arm_gazebo` | Gazebo worlds and simulation launch |
| `actuator_models` | C++ actuator models (DC gearmotor, SEA, artificial muscle) |
| `arm_control` | ros2_control PID controller plugin |
| `arm_bringup` | Top-level launch files and parameters |
| `arm_analysis` | rosbag2 evaluation, metrics and plots |
| `arm_firmware` | OpenRB-150 firmware for processor-in-the-loop (not a ROS package) |

## Requirements
- Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic
- `sudo apt install ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-gz-ros2-control ros-jazzy-xacro ros-jazzy-joint-state-publisher-gui`

## Build
```bash
cd ~/ros2_ws/src
git clone https://github.com/gokaysarac/ros2_gazebo_actuator_control.git
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

## Usage
<!-- TODO -->

## Results
<!-- TODO: metrics table and plots per actuator model -->

## Design decisions
<!-- TODO -->

## Limitations and next steps
<!-- TODO -->

## License
Apache-2.0
