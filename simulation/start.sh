#!/usr/bin/env bash
set -euo pipefail
SIM_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
SIM_DEPS_ROOT="${SIM_DEPS_ROOT:-$SIM_ROOT/robonix}"
SIM_MAP_ROOT="$SIM_DEPS_ROOT/services/mapping_outdoor"
DEPLOY="$SIM_DEPS_ROOT/robots/deep-robotics-lynx-s10/deploy/outdoor"
SIM_PYTHON="${SIM_PYTHON:-$DEPLOY/.venv/bin/python}"
unset NTRIP_PASSWORD ROBONIX_VLM_API_KEY OUTDOOR_DEPLOY_ROOT
export ROBONIX_SOURCE_PATH="$SIM_DEPS_ROOT" ROS_LOCALHOST_ONLY=1
if [[ ! -x "$SIM_PYTHON" ]]; then
  echo 'Set SIM_PYTHON to a ROS-compatible uv environment Python.' >&2
  exit 2
fi
set +u
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
source "$SIM_MAP_ROOT/rbnx-build/codegen/ros2_idl/install/setup.bash"
set -u
export SIM_DEPS_ROOT
export PATH="$DEPLOY/bin:$SIM_DEPS_ROOT/target/debug:$(dirname "$SIM_PYTHON"):$PATH"
export PYTHONPATH="$SIM_ROOT:${PYTHONPATH:-}"
cd "$SIM_ROOT"
exec "$SIM_PYTHON" -m simulation.launch "$@"
