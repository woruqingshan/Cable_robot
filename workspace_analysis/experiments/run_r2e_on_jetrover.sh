#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
set -u
REPO=/home/ubuntu/zsy_projects/Cable_robot
export PYTHONPATH="/home/ubuntu/zsy_projects/runtime/python:$REPO/workspace_analysis/src:$REPO/vla_protocol/src:${PYTHONPATH:-}"
cd "$REPO"
OUTPUT_NAME=analysis.json
if [[ " $* " == *" --stage baseline "* ]]; then
  OUTPUT_NAME=baseline.json
fi
exec /usr/bin/python3 workspace_analysis/experiments/r2e_failure_analysis.py \
  --run /home/ubuntu/zsy_projects/data/experiments/r17_live_20261208/run_20261208T070151Z_252e7e2e05a9403fb674accbb0c99d4e \
  --model-config workspace_analysis/config/workspace.yaml \
  --output "/home/ubuntu/zsy_projects/data/experiments/r2e_20261208/$OUTPUT_NAME" \
  "$@"
