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

Run the Gazebo simulation with the PID position controller (`arm_control/ArmPidController`):
```bash
ros2 launch arm_gazebo sim.launch.py
```
Options: `headless:=true` (no Gazebo GUI), `rviz:=true`,
`actuator_model:=ideal|dc_gearmotor|series_elastic|pneumatic_muscle`,
`controller:=effort_controller` (raw torque commands instead of the PID),
`initial_shoulder:=<rad>`, `initial_elbow:=<rad>`.

Example, the arm driven by antagonistic pneumatic muscles:
```bash
ros2 launch arm_gazebo sim.launch.py actuator_model:=pneumatic_muscle
```

Send a joint position reference ([shoulder, elbow] in rad):
```bash
ros2 topic pub --once /arm_pid_controller/reference std_msgs/msg/Float64MultiArray "{data: [1.0, 0.8]}"
```
Reference, measurement, error and torque of each joint are published on
`/arm_pid_controller/controller_state` (`control_msgs/MultiDOFStateStamped`).

With `controller:=effort_controller`, command joint torques directly ([shoulder, elbow] in N·m):
```bash
ros2 topic pub -r 10 /effort_controller/commands std_msgs/msg/Float64MultiArray "{data: [5.0, 0.0]}"
```
With 5 N·m on the shoulder the arm settles near 0.51 rad, where gravity torque balances
the command (10.3 N·m · sin q = 5 N·m).

## Controller
Per joint: `τ = sat(kp·e + I + kd·ė + τ_gravity)` with anti-windup (conditional integration),
derivative on the measured velocity, and model-based gravity feedforward. The PID core is plain
C++ without ROS so it can also run on a microcontroller. Details and step-response results:
[docs/notes/phase3_pid_controller.md](docs/notes/phase3_pid_controller.md).

## Actuator models
The controller's torque request passes through a model of the physical actuator before it
reaches the joint (`actuator_models`, plain C++):

| Model | Physics | Inner loop |
|---|---|---|
| `ideal` | perfect torque source (baseline) | – |
| `dc_gearmotor` | current & voltage limits (torque–speed curve), gearbox, Coulomb + viscous friction | current loop (1st-order lag) |
| `series_elastic` | motor + gearbox + torsional spring, motor-side dynamics | PI spring-torque control + active damping |
| `pneumatic_muscle` | antagonistic McKibben muscles (Chou–Hannaford force model), pulley geometry | inverse static model, co-contraction (stiffness), valve lag |

Per-joint actuator signals (current, spring deflection, muscle pressures) are published on
`/arm_pid_controller/actuator_state`. Equations, tuning and results:
[docs/notes/phase4_actuator_models.md](docs/notes/phase4_actuator_models.md).

## Results
<!-- TODO: metrics table and plots per actuator model -->

## Design decisions
<!-- TODO -->

## Limitations and next steps
<!-- TODO -->

## License
Apache-2.0
