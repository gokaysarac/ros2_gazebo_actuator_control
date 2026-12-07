# ros2_gazebo_actuator_control

[![CI](https://github.com/gokaysarac/ros2_gazebo_actuator_control/actions/workflows/ci.yml/badge.svg)](https://github.com/gokaysarac/ros2_gazebo_actuator_control/actions/workflows/ci.yml)

A 2-DOF humanoid arm (shoulder pitch + elbow) simulated in Gazebo Harmonic and controlled
with ROS 2 Jazzy and ros2_control, with swappable actuator models (geared DC motor,
series-elastic actuator, antagonistic pneumatic artificial muscles) and a
processor-in-the-loop setup on an OpenRB-150 microcontroller.

## Overview

![Recorded run with pneumatic muscles](docs/media/overview.gif)

*A recorded Gazebo run, replayed from the rosbag (`animate_run`): the arm driven by an
antagonistic pair of pneumatic artificial muscles per joint reaches through three poses,
then holds a 1 kg object. Dashed: reference. Right: joint angles and the elbow's muscle
pressures (co-contraction at rest, the flexor takes over the load).*

<img src="docs/media/gazebo_arm.png" width="420" align="right" alt="The arm in Gazebo">

What the project shows:
- **Actuator modelling.** The same joint controller drives four actuator models: ideal
  torque source, geared DC motor, series-elastic actuator, and antagonistic McKibben
  muscles, each with its own inner loop (current, spring torque, pressure).
- **Simulation-based comparison.** One scripted experiment (minimum-jerk reaches + payload)
  per actuator, recorded with rosbag2 and evaluated with metrics and plots.
- **Control on a microcontroller.** The same C++ control law runs on an OpenRB-150
  (Cortex-M0+) in the loop with Gazebo; tracking matches the PC, timing is measured.
- **Engineering hygiene.** Unit tests, a simulation smoke test, linters, CI on every push.

<br clear="right"/>

## Architecture

```mermaid
flowchart LR
  ref["Reference q, q̇<br/>experiment_runner<br/>(min-jerk trajectories)"] --> law

  subgraph C["ArmPidController: ros2_control plugin, 1 kHz"]
    direction TB
    law["ArmControlLaw<br/>PID + gravity feedforward<br/>(plain C++, no ROS)"]
    act["Actuator model<br/>ideal | DC gearmotor |<br/>series-elastic | pneumatic muscles"]
    law -- "torque request" --> act
  end

  mcu["OpenRB-150 (Cortex-M0+)<br/>same ArmControlLaw"]
  law <-. "control_location: mcu<br/>USB serial, CRC-16 frames" .-> mcu

  subgraph G["Gazebo Harmonic"]
    direction TB
    phys["2-DOF arm (URDF)<br/>physics 1 kHz, gz_ros2_control"]
    pay["1 kg payload<br/>ApplyLinkWrench"]
    pay --> phys
  end

  act -- "joint torque" --> phys
  phys -- "q, q̇" --> law
  C -- "controller and actuator state" --> bag[("rosbag2")]
  bag --> ana["arm_analysis<br/>metrics, plots"]
```

- The **controller** is a ros2_control plugin (`ArmPidController`) running at 1 kHz inside
  Gazebo's controller manager. It reads joint position and velocity and writes joint effort.
- The **control law** (`ArmControlLaw`: PID per joint + model-based gravity feedforward) is
  plain C++ without ROS. With `control_location:=mcu` the plugin sends the measurements to
  the OpenRB-150 and applies the torque it returns; the board runs the same class.
- The **actuator model** sits between the control law and the joint, so the controller's
  request is turned into the torque the physical actuator would deliver.
- The **experiment runner** publishes references and payload events; the bag is evaluated
  offline by `arm_analysis`.

## Packages

| Package | Contents |
|---|---|
| `arm_description` | URDF/xacro model, RViz config |
| `arm_gazebo` | Gazebo worlds and simulation launch |
| `actuator_models` | C++ actuator models (DC gearmotor, SEA, pneumatic muscles), no ROS dependency |
| `arm_control` | ros2_control controller plugin, control law, PIL serial protocol and link, `virtual_mcu` |
| `arm_bringup` | Top-level launch files and parameters |
| `arm_analysis` | Experiment runner, rosbag2 evaluation, metrics, plots, animation |
| `arm_firmware` | OpenRB-150 firmware for processor-in-the-loop (not a ROS package) |

## Quick start

Requirements: Ubuntu 24.04 with [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
(`ros-jazzy-ros-base` or desktop) and rosdep (once: `sudo apt install python3-rosdep`,
`sudo rosdep init`, `rosdep update`). Gazebo Harmonic, ros2_control and all other
dependencies are installed by rosdep from the `package.xml` files, as in CI.

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/gokaysarac/ros2_gazebo_actuator_control.git
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

Watch the arm in Gazebo and send it a reference ([shoulder, elbow] in rad):
```bash
ros2 launch arm_gazebo sim.launch.py actuator_model:=pneumatic_muscle
ros2 topic pub --once /arm_pid_controller/reference std_msgs/msg/Float64MultiArray "{data: [1.0, 0.8]}"
```

Reproduce the main result (all four actuators, headless, ≈ 2 min): records
`~/ros2_ws/bags/`, rewrites the table and plots in `docs/results/` and the animation above.
```bash
./src/ros2_gazebo_actuator_control/scripts/run_experiments.sh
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
Appending velocities (`{data: [q_s, q_e, q̇_s, q̇_e]}`) makes the controller follow a moving
reference (used by the trajectory experiments). Reference, measurement, error and torque of
each joint are published on `/arm_pid_controller/controller_state`
(`control_msgs/MultiDOFStateStamped`).

Run the recorded experiment (reach trajectories + 1 kg payload, see [Results](#results)) for
every actuator and regenerate the plots and table in `docs/results/`:
```bash
./src/ros2_gazebo_actuator_control/scripts/run_experiments.sh
```
or a single run, recorded to `bags/reach_and_payload_<model>`:
```bash
ros2 launch arm_bringup experiment.launch.py actuator_model:=series_elastic
ros2 run arm_analysis analyze_experiments bags/reach_and_payload_series_elastic --out /tmp/results
```
Headless runs (`headless:=true`, used by the experiments and tests) run Gazebo inside the
`ros_gz_sim` `gzserver` node, which stops together with the launch. With the GUI, the `gz sim`
wrapper can leave its server running after the launch has stopped; check with
`pgrep -fa arm_empty.sdf` and stop it with `pkill -INT -f arm_empty.sdf`.

Run the control law on the **OpenRB-150 microcontroller** instead of the PC
(processor-in-the-loop; firmware setup and upload in [arm_firmware/](arm_firmware/README.md)):
```bash
ros2 launch arm_gazebo sim.launch.py control_location:=mcu mcu_port:=/dev/ttyACM0
./src/ros2_gazebo_actuator_control/scripts/run_pil.sh          # benchmark + experiment + comparison
./src/ros2_gazebo_actuator_control/scripts/run_pil.sh virtual  # same without hardware
```

With `controller:=effort_controller`, command joint torques directly ([shoulder, elbow] in N·m):
```bash
ros2 topic pub -r 10 /effort_controller/commands std_msgs/msg/Float64MultiArray "{data: [5.0, 0.0]}"
```
With 5 N·m on the shoulder the arm settles near 0.51 rad, where gravity torque balances
the command (10.3 N·m · sin q = 5 N·m).

## Tests

```bash
colcon test && colcon test-result --verbose
```
- **Unit tests (gtest, 59 cases)**: PID (terms, integral clamp, anti-windup, saturation,
  invalid input, closed loop on a pendulum), gravity model (hand calculation, gradient of
  the potential energy), actuator models (steady state, limits, lags), control law, PIL
  protocol (CRC check value, byte order, parser finds frames in garbage and rejects corrupted
  ones), MCU-side device logic, PIL link against the virtual MCU, controller plugin loading.
- **Python tests (pytest)**: trajectories, metrics, stability margins.
- **Smoke test (`launch_testing`, `arm_bringup/test/test_sim_smoke.py`)**: starts headless
  Gazebo with the controllers, once with the PID on the PC and once on the virtual MCU
  (firmware logic on a pseudo-terminal). Checks that both controllers activate, that a step
  reference settles within 3 s simulation time to ±0.02 rad and holds, that the serial link
  reports no CRC errors, and that every process exits cleanly. About 25 s.
- **Linters**: `ament_lint_common` (cpplint, uncrustify, cppcheck, flake8, pep257,
  xmllint, lint_cmake, copyright).

[GitHub Actions](.github/workflows/ci.yml) runs all of them on Ubuntu 24.04 / Jazzy on every
push, with the dependencies installed by rosdep from the `package.xml` files.

## Controller
Per joint: `τ = sat(kp·e + I + kd·ė + τ_gravity)` with anti-windup (conditional integration),
`ė = q̇_ref − q̇` from the measured velocity (no differentiated noise), and model-based
gravity feedforward. The control law (`ArmControlLaw`: PID + gravity model) is plain C++
without ROS; it runs inside the ros2_control loop or on the OpenRB-150
(`control_location:=pc|mcu`). Details and step-response results:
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
One experiment, the same controller and gains, four actuators. The arm reaches through three
poses along minimum-jerk trajectories, picks up a **1 kg** object at the hand (a constant
downward force), holds it for 4 s, drops it and returns. The experiment is defined in
[`arm_bringup/config/experiments.yaml`](arm_bringup/config/experiments.yaml), recorded with
rosbag2 and evaluated by `arm_analysis` (`scripts/run_experiments.sh` reproduces everything).

![Tracking error](docs/results/compare_tracking_error.png)

Elbow (angles in rad, full table for both joints in [docs/results/results.md](docs/results/results.md)):

| Actuator | RMS error during moves | Max error during moves | Max deviation with 1 kg | Error after 4 s with 1 kg | RMS(requested − delivered torque) [N·m] |
|---|---|---|---|---|---|
| Ideal torque source | 0.065 | 0.165 | 0.329 | 0.141 | 0.00 |
| DC gearmotor | 0.085 | 0.202 | 0.300 | 0.168 | 0.27 |
| Series-elastic | 0.065 | 0.165 | 0.329 | 0.141 | 0.03 |
| Pneumatic muscles | 0.076 | 0.186 | 0.330 | 0.141 | 0.13 |

What the data shows:
- **The controller limits performance more than the actuators do.** All four reject the
  payload in the same slow way. The error decays with a time constant of ≈ 4 s, which equals
  kp/ki, the slow closed-loop pole created by the small integral gain chosen in Phase 3 to
  avoid overshoot. The errors during moves most likely come from the missing inertia (acceleration)
  feedforward: the PID only produces the accelerating torque after an error has built up.
- **Series-elastic ≈ ideal** (its blue/green lines lie on top of each other): its inner torque
  loop is much faster than the arm loop, so the spring is transparent at these speeds. During
  fast moves its torque shows a ~170 Hz ripple of up to 1.2 N·m.
- **DC gearmotor:** friction makes the joint *stick*. It deflects less under the payload but
  stays put until the integrator overcomes friction (the flat part of the orange line), and
  leaves small steady errors after moves. Elbow RMS error +30 %.
- **Pneumatic muscles:** the valve/pressure lag overshoots the delivered torque (16.5 vs
  15.3 N·m on the shoulder) and adds tracking error (elbow RMS +17 %).

![Payload](docs/results/compare_payload.png)

Per-run plots (angle, error, requested vs. delivered torque): `docs/results/run_<actuator>.png`.
Method, metric definitions and a discussion of the results:
[docs/notes/phase5_experiments.md](docs/notes/phase5_experiments.md).

### Control law on the microcontroller (processor-in-the-loop)
The same experiment with the PID + gravity feedforward running on an **OpenRB-150**
(SAMD21 Cortex-M0+, 48 MHz, no FPU) over USB, Gazebo as the plant. The board runs the same
C++ classes as the PC controller (`ArmControlLaw`); a binary protocol with CRC-16 carries
measurements and torques.

![PC vs MCU](docs/results/pil/pil_tracking.png)

| | PC | OpenRB-150 |
|---|---|---|
| Elbow RMS error during moves [rad] | 0.065 | 0.066 |
| Elbow max deviation with 1 kg [rad] | 0.329 | 0.329 |
| Control loop rate | 1000 /s | 737 /s |
| Round trip PC → MCU → PC (median / max) | – | 1.42 / 2.45 ms |
| Control law compute time (median) | ≈ 1 µs | 590 µs (software floating point) |
| Age of the applied torque (median / max) | 0 (same cycle) | 3 / 5 ms |
| Timeouts / CRC errors | – | 0 / 0 in 22 671 cycles |

- The tracking is practically the same. Each joint loop has ≈ 73° phase margin at a
  crossover of ≈ 22 rad/s, so it tolerates ≈ 57 ms of delay; the MCU adds at most 5 ms.
- The round trip is ≈ 0.6 ms control law (double precision emulated in software on the M0+)
  plus ≈ 0.8 ms USB and Linux.
- The spikes in the difference plot at payload on/off are not caused by the MCU: the
  payload reached Gazebo 17 ms after the event in the PC run and 55 ms in the MCU run.

![Timing](docs/results/pil/pil_timing.png)

Full table: [docs/results/pil/pil_results.md](docs/results/pil/pil_results.md); design,
timing analysis and limitations:
[docs/notes/phase6_processor_in_the_loop.md](docs/notes/phase6_processor_in_the_loop.md).

## Design decisions

| Decision | Why | Alternative considered |
|---|---|---|
| Effort (torque) interface, own controller plugin | The actuator models need the controller's torque request and the joint state in the same 1 kHz cycle; a plugin gets both without topic latency. | `effort_controllers` + a separate node: extra latency, no place for the actuator model. |
| Control law and actuator models in plain C++ (no ROS) | Unit-testable without ROS, and the identical code compiles for the microcontroller. | Logic inside the plugin: not portable. |
| Gravity feedforward + PID per joint | With gravity cancelled each joint is close to a pure inertia, so the gains follow from pole placement (ωn = 12 rad/s, ζ = 0.9). | Computed-torque control: better coupling compensation, needs the full model (next step). |
| Actuator model between controller and joint, each with its own inner loop | Compares actuators with an identical outer loop, like swapping hardware under the same controller. | Gazebo system plugin per actuator: ties the models to Gazebo. |
| Payload as a force on the hand (ApplyLinkWrench) | Repeatable, switchable from the experiment script, no contact modelling. | Attaching a body: adds inertia but needs a joint or contacts. |
| Experiments recorded with rosbag2 in sim time, evaluated offline | Results do not depend on PC speed; plots can be regenerated without rerunning. | Live plotting: not reproducible. |
| Serial link inside the controller for processor-in-the-loop, binary frames with CRC-16 | PC and MCU runs use the same experiments and analysis (like-for-like); fixed-size frames are cheap to parse on a 32 KB RAM device. | Separate bridge node (adds topic latency, bypasses the actuator models); micro-ROS (too heavy for the SAMD21). |
| `virtual_mcu` (firmware logic on a pseudo-terminal) | The PIL path is testable without hardware, also in CI. | Testing only with the board. |

Details per phase in [docs/notes/](docs/notes/).

## Limitations and next steps

Limitations:
- **Model fidelity.** Actuator parameters are plausible for a human-scale arm, not from one
  datasheet. Not modelled: DC motor rotor inertia, muscle hysteresis and valve flow limits,
  backlash, sensor noise and encoder quantisation.
- **Controller.** No inertia (acceleration) feedforward and a small integral gain, so the
  payload is rejected slowly (time constant ≈ kp/ki ≈ 4 s) and moves lag the reference.
  The shoulder gains are tuned for the extended arm; coupling between the joints is not
  compensated.
- **Payload.** Applies the object's weight, not its inertia.
- **Processor-in-the-loop is not hard real-time.** USB and Linux add jitter (max torque age
  5 ms, far below the 57 ms delay margin, but not guaranteed). Only the control law runs
  on the board; the actuator models run on the PC. The delay margin is a linear
  single-joint estimate and was not validated by increasing the delay to instability.
- **2-DOF in a plane.** Shoulder pitch and elbow only.

Next steps:
- Computed-torque / inertia feedforward and a higher integral gain with the velocity
  reference; a disturbance observer for unknown payloads.
- Validate the delay margin with `virtual_mcu --delay-us`; a float version of the law for
  a faster MCU loop.
- A real actuator on the OpenRB-150 (Dynamixel servo on its TTL bus) to identify friction
  and compare one model with hardware.
- Firmware compile job in CI; a smoke test per actuator model.

## License
Apache-2.0
