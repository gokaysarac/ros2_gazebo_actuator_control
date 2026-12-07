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

View the model in RViz with joint sliders (no physics):
```bash
ros2 launch arm_description display.launch.py
```

Run the Gazebo simulation with ros2_control (joint_state_broadcaster + forward effort controller):
```bash
ros2 launch arm_gazebo sim.launch.py initial_shoulder:=1.0 initial_elbow:=0.5
```
Options: `headless:=true` (no Gazebo GUI), `rviz:=true`.

Command joint torques directly ([shoulder, elbow] in N·m):
```bash
ros2 topic pub -r 10 /effort_controller/commands std_msgs/msg/Float64MultiArray "{data: [5.0, 0.0]}"
```
With 5 N·m on the shoulder the arm settles near 0.51 rad, where gravity torque balances
the command (10.3 N·m · sin q = 5 N·m).

## Results
<!-- TODO: metrics table and plots per actuator model -->

## Design decisions
<!-- TODO -->

## Limitations and next steps
<!-- TODO -->

## License
Apache-2.0
