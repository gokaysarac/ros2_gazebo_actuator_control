#!/usr/bin/env bash
# Build (and optionally upload) the processor-in-the-loop firmware for the OpenRB-150.
#
#   ./arm_firmware/build.sh                          # compile only
#   ./arm_firmware/build.sh --upload [/dev/ttyACM0]  # compile and flash
#
# The control code is NOT copied by hand: this script copies the ROS-free core of
# arm_control (PID, gravity model, control law, protocol, PilDevice) into the sketch's
# src/ folder (git-ignored), so the MCU always runs exactly the code the PC runs.
#
# Needs arduino-cli with the board package OpenRB-150:samd (see arm_firmware/README.md).
set -euo pipefail

FW_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${FW_DIR}/.." && pwd)"
SKETCH="${FW_DIR}/arm_pil"
CORE="${SKETCH}/src/core"
FQBN="OpenRB-150:samd:OpenRB-150"
SRC="${REPO_DIR}/arm_control"

HEADERS=(pid.hpp arm_gravity_model.hpp arm_control_law.hpp pil_protocol.hpp pil_device.hpp)
SOURCES=(pid.cpp arm_gravity_model.cpp arm_control_law.cpp pil_protocol.cpp pil_device.cpp)

rm -rf "${CORE}"
mkdir -p "${CORE}/include/arm_control"
for h in "${HEADERS[@]}"; do cp "${SRC}/include/arm_control/${h}" "${CORE}/include/arm_control/"; done
for s in "${SOURCES[@]}"; do cp "${SRC}/src/${s}" "${CORE}/"; done

# The core compiles with -std=gnu++11 by default; the shared code uses C++17.
# A later -std flag overrides the earlier one.
# -Wno-register: the vendor CMSIS headers use `register`, which C++17 deprecated.
FLAGS="-std=gnu++17 -Wno-register -I${CORE}/include"

ARGS=(compile --fqbn "${FQBN}" --warnings default
  --build-property "compiler.cpp.extra_flags=${FLAGS}")
if [ "${1:-}" = "--upload" ]; then
  PORT="${2:-/dev/ttyACM0}"
  ARGS+=(--upload --port "${PORT}")
fi
arduino-cli "${ARGS[@]}" "${SKETCH}"
