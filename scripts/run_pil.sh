#!/usr/bin/env bash
# Processor-in-the-loop: run the reach + payload experiment with the control law on the
# microcontroller, benchmark the link, and compare with the PC run.
#
#   ./scripts/run_pil.sh                       # OpenRB-150 on /dev/ttyACM0
#   ./scripts/run_pil.sh /dev/ttyACM1          # other port
#   ./scripts/run_pil.sh virtual               # no hardware: firmware logic on the PC
#
# Needs the firmware on the board (arm_firmware/build.sh --upload) and, for the comparison,
# the PC run bags/reach_and_payload_ideal (created here if missing).
# Results: docs/results/pil/ (real board) or <workspace>/bags/pil/virtual/ (virtual MCU,
# bags there too, so the real-board recording is never overwritten).
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS_DIR="$(cd "${REPO_DIR}/../.." && pwd)"
BAG_DIR="${WS_DIR}/bags"
EXPERIMENT="reach_and_payload"
TARGET="${1:-/dev/ttyACM0}"
VIRTUAL_LINK="/tmp/virtual_mcu"

set +u
# shellcheck disable=SC1091
source "${WS_DIR}/install/setup.bash"
set -u
mkdir -p "${BAG_DIR}/pil"

# Same guard as run_experiments.sh: a leftover Gazebo server would corrupt the recording.
# Matches the GUI simulation (`gz sim ... arm_empty.sdf` and its child `gz sim server`) and
# the headless one (the ros_gz_sim gzserver node, world file only as a ROS parameter).
SIM_PATTERN="[a]rm_gazebo/worlds/arm_empty.sdf|[r]os_gz_sim/gzserver|[g]z sim server"
sim_running() { pgrep -f "${SIM_PATTERN}" > /dev/null; }
stop_leftover_sim() {
  pkill -INT -f "${SIM_PATTERN}" || true
  for _ in $(seq 1 20); do
    sim_running || return 0
    sleep 0.5
  done
  pkill -KILL -f "${SIM_PATTERN}" || true
}
if sim_running; then
  echo "A Gazebo simulation is already running. Stop it first." >&2
  exit 1
fi

VIRTUAL_PID=""
cleanup() {
  if [ -n "${VIRTUAL_PID}" ]; then
    kill -TERM "${VIRTUAL_PID}" 2> /dev/null || true
  fi
}
trap cleanup EXIT

if [ "${TARGET}" = "virtual" ]; then
  # Start the binary itself (not via `ros2 run`), so the PID we stop later is the process.
  "$(ros2 pkg prefix arm_control)/lib/arm_control/virtual_mcu" --link "${VIRTUAL_LINK}" \
    > "${BAG_DIR}/pil/virtual_mcu.log" 2>&1 &
  VIRTUAL_PID=$!
  sleep 1
  PORT="${VIRTUAL_LINK}"
  OUT="${BAG_DIR}/pil/virtual"
  MCU_BAG_DIR="${BAG_DIR}/pil/virtual"   # never overwrite the real-board recording
  BENCH="${BAG_DIR}/pil/benchmark_virtual.csv"
else
  PORT="${TARGET}"
  OUT="${REPO_DIR}/docs/results/pil"
  MCU_BAG_DIR="${BAG_DIR}"
  BENCH="${BAG_DIR}/pil/benchmark_openrb150.csv"
fi
mkdir -p "${MCU_BAG_DIR}"

run_experiment() {  # $1 = control_location, $2 = bag directory
  local label="ideal"
  [ "$1" = "mcu" ] && label="ideal_mcu"
  local bag="$2/${EXPERIMENT}_${label}"
  echo "=== ${label} -> ${bag}"
  rm -rf "${bag}"
  ros2 launch arm_bringup experiment.launch.py actuator_model:=ideal control_location:="$1" \
    mcu_port:="${PORT}" experiment:="${EXPERIMENT}" bag_dir:="$2" \
    > "${bag}.log" 2>&1
  stop_leftover_sim
}

[ -d "${BAG_DIR}/${EXPERIMENT}_ideal" ] || run_experiment pc "${BAG_DIR}"

echo "=== link benchmark on ${PORT}"
ros2 run arm_control pil_benchmark --port "${PORT}" --count 5000 --csv "${BENCH}"

run_experiment mcu "${MCU_BAG_DIR}"

ros2 run arm_analysis analyze_pil --pc "${BAG_DIR}/${EXPERIMENT}_ideal" \
  --mcu "${MCU_BAG_DIR}/${EXPERIMENT}_ideal_mcu" --benchmark "${BENCH}" --out "${OUT}"
