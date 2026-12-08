#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
set -u
REPO=/home/ubuntu/zsy_projects/Cable_robot
export PYTHONPATH="/home/ubuntu/zsy_projects/runtime/python:$REPO/workspace_analysis/src:$REPO/vla_protocol/src:${PYTHONPATH:-}"
export R2E_RUN=/home/ubuntu/zsy_projects/data/experiments/r17_live_20261208/run_20261208T070151Z_252e7e2e05a9403fb674accbb0c99d4e
export R2E_MODEL_CONFIG="$REPO/workspace_analysis/config/workspace.yaml"
cd "$REPO"
exec /usr/bin/python3 -m pytest -q -m integration workspace_analysis/tests/test_r2e_failure_analysis.py \
  workspace_analysis/tests/test_r2_retargeting.py \
  workspace_analysis/tests/test_model_fk.py "$@"
