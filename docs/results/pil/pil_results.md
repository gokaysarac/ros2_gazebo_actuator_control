# Processor-in-the-loop results

Same experiment (reach + 1 kg payload, ideal actuator), control law on the PC vs. on the OpenRB-150 (SAMD21, 48 MHz, no FPU). Angles in rad.

## Tracking

| Joint | Metric | PC | MCU |
|---|---|---|---|
| Shoulder | RMS error during moves | 0.024 | 0.024 |
| Shoulder | Max error during moves | 0.057 | 0.058 |
| Shoulder | Residual error after moves | 0.013 | 0.013 |
| Shoulder | Max deviation with payload | 0.089 | 0.089 |
| Shoulder | Error at end of payload | 0.035 | 0.035 |
| Elbow | RMS error during moves | 0.065 | 0.066 |
| Elbow | Max error during moves | 0.165 | 0.165 |
| Elbow | Residual error after moves | 0.053 | 0.053 |
| Elbow | Max deviation with payload | 0.329 | 0.329 |
| Elbow | Error at end of payload | 0.141 | 0.143 |
| Elbow | Payload takes effect after the event [ms] | 17 | 55 |
| Elbow | Payload removal takes effect after the event [ms] | 14 | 35 |

The payload is applied through ROS and the Gazebo bridge, which are not synchronised with simulation time; the different onset delay (not the MCU) causes the spikes in the difference plot at payload on/off.

## Timing (Gazebo run)

median / 99th percentile / max

| Quantity | Value |
|---|---|
| Control loops closed by the MCU | 737 per simulated second (PC loop: 1000) |
| Round trip PC → MCU → PC [ms] | 1.42 / 1.54 / 2.45 |
| MCU compute time of the control law [µs] | 590 / 660 / 686 |
| Age of the applied torque [ms] | 3.0 / 4.0 / 5.0 |
| Timeouts / CRC errors / fail-safe cycles | 0 / 0 / 0 (of 22671 cycles) |
| Benchmark without Gazebo (5000 loops): round trip [ms] | 1.45 / 1.53 / 2.15 |
| Benchmark: MCU compute [µs] | 624 / 638 / 640 |

## Stability margins (PID + inertia, continuous time)

| Joint | Crossover [rad/s] | Phase margin [deg] | Delay margin [ms] | Max measured delay [ms] |
|---|---|---|---|---|
| Shoulder | 22.5 | 73.5 | 57 | 5.0 |
| Elbow | 22.2 | 73.2 | 58 | 5.0 |

Torque age = simulation time between the measurement the MCU used and the control cycle that applied its torque (round trip + waiting for the next 1 ms control cycle).
