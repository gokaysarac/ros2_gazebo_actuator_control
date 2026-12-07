#!/usr/bin/env bash
# Run the reach + payload experiment once per actuator model, then evaluate all bags.
#
#   ./scripts/run_experiments.sh                      # all four actuators
#   ./scripts/run_experiments.sh dc_gearmotor ideal   # a subset
#
# Bags go to <workspace>/bags (git-ignored), plots and tables to docs/results/.
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS_DIR="$(cd "${REPO_DIR}/../.." && pwd)"
BAG_DIR="${WS_DIR}/bags"
EXPERIMENT="reach_and_payload"
MODELS=("$@")
if [ ${#MODELS[@]} -eq 0 ]; then
  MODELS=(ideal dc_gearmotor series_elastic pneumatic_muscle)
fi

set +u
# shellcheck disable=SC1091
source "${WS_DIR}/install/setup.bash"
set -u
mkdir -p "${BAG_DIR}"

# `gz sim` is a Ruby wrapper around the Gazebo server process. When launch stops it, the
# wrapper exits but the server it started keeps running (orphaned). A leftover server keeps
# publishing /clock and controller topics, so the next bag would mix data from two
# simulations. Hence: refuse to start next to a running arm simulation, and clean up after
# each run.
SIM_PATTERN="[a]rm_gazebo/worlds/arm_empty.sdf"

sim_running() { pgrep -f "${SIM_PATTERN}" > /dev/null; }

stop_leftover_sim() {
  pkill -INT -f "${SIM_PATTERN}" || true
  for _ in $(seq 1 20); do
    sim_running || return 0
    sleep 0.5
  done
  pkill -KILL -f "${SIM_PATTERN}" || true
  sleep 0.5
}

if sim_running; then
  echo "An arm simulation (arm_empty.sdf) is already running. Stop it first:" >&2
  pgrep -fa "${SIM_PATTERN}" >&2
  exit 1
fi

for model in "${MODELS[@]}"; do
  bag="${BAG_DIR}/${EXPERIMENT}_${model}"
  echo "=== ${model} -> ${bag}"
  rm -rf "${bag}"   # ros2 bag record refuses to overwrite an existing bag
  ros2 launch arm_bringup experiment.launch.py actuator_model:="${model}" \
    experiment:="${EXPERIMENT}" bag_dir:="${BAG_DIR}" > "${BAG_DIR}/${EXPERIMENT}_${model}.log" 2>&1
  stop_leftover_sim
done

bags=()
for model in ideal dc_gearmotor series_elastic pneumatic_muscle; do
  [ -d "${BAG_DIR}/${EXPERIMENT}_${model}" ] && bags+=("${BAG_DIR}/${EXPERIMENT}_${model}")
done
ros2 run arm_analysis analyze_experiments "${bags[@]}" --out "${REPO_DIR}/docs/results"
