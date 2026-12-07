# arm_firmware

Processor-in-the-loop (PIL) firmware for the ROBOTIS **OpenRB-150** (SAMD21 Cortex-M0+,
48 MHz, 32 KB RAM, no FPU). The board runs the arm's control law (PID + gravity
feedforward); Gazebo on the PC is the plant. Not a ROS package (`COLCON_IGNORE`).

```
Gazebo + ros2_control (PC)                      OpenRB-150
ArmPidController  ── State (44 B, CRC-16) ──►   PilDevice ─► ArmControlLaw
  (control_location:=mcu)  ◄── Torque (19 B) ──              (same C++ as the PC)
  └─► actuator model ─► joint torque
```

- `arm_pil/arm_pil.ino`: thin Arduino shell (USB serial, `micros()`, LED).
- All logic lives in `arm_control` (`pil_device.cpp`, `pil_protocol.cpp`,
  `arm_control_law.cpp`, `pid.cpp`, `arm_gravity_model.cpp`). `build.sh` copies these
  files into `arm_pil/src/core/` (git-ignored) before compiling, so the board always runs
  the same code as the PC.
- Gains and gravity model are sent by the PC on controller activation (from
  `arm_control/config/controllers.yaml`); nothing is hard-coded in the firmware.
- LED on: the PC is sending states. After 100 ms without a state the integrators reset.

## Setup (once)

```bash
# arduino-cli (official installer, into ~/.local/bin)
mkdir -p ~/.local/bin && curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh | BINDIR=$HOME/.local/bin sh
arduino-cli config init
arduino-cli config add board_manager.additional_urls https://raw.githubusercontent.com/ROBOTIS-GIT/OpenRB-150/master/package_openrb_index.json
arduino-cli core update-index && arduino-cli core install OpenRB-150:samd

# serial port access (log out and back in afterwards)
sudo usermod -aG dialout $USER
```

## Build and upload

```bash
./arm_firmware/build.sh                          # compile only
./arm_firmware/build.sh --upload /dev/ttyACM0    # compile and flash
```

Size (v0.2.1 core): 26.7 KB flash (10 %), 4.1 KB RAM (12 %).

### If the upload fails ("No device found on ttyACM0")

1. Stop ModemManager, which probes new serial devices and disturbs the bootloader:
   `sudo systemctl stop ModemManager` (it starts again after a reboot).
2. Double-press the reset button: the LED fades in and out (bootloader mode).
3. Upload again.

## Run

```bash
./scripts/run_pil.sh               # benchmark + experiment on the board + comparison
./scripts/run_pil.sh virtual       # same without hardware (virtual_mcu on a pseudo-terminal)
ros2 run arm_control pil_benchmark --port /dev/ttyACM0    # link timing only
ros2 launch arm_gazebo sim.launch.py control_location:=mcu mcu_port:=/dev/ttyACM0
```

Results: [docs/results/pil/pil_results.md](../docs/results/pil/pil_results.md), study note:
[docs/notes/phase6_processor_in_the_loop.md](../docs/notes/phase6_processor_in_the_loop.md).
