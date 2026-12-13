#!/usr/bin/env bash
# Offline source binding only: no vendor launch, controller or model download.
set -euo pipefail
if [ "$#" -ne 3 ]; then
  echo "Usage: $0 SYSTEM_SOURCE RUNTIME_DIR FRESH_OUTPUT_DIR" >&2
  exit 2
fi
r3b_vendor=$(realpath "$1")
r3b_runtime=$(realpath -m "$2")
r3b_output=$(realpath -m "$3")
r3b_repo=$(cd "$(dirname "$0")/../.." && pwd)
r3b_description="$r3b_vendor/simulations/jetrover_description"
test -f "$r3b_description/urdf/jetrover.xacro"
mkdir -p "$r3b_runtime/prefix/share/ament_index/resource_index/packages"
touch "$r3b_runtime/prefix/share/ament_index/resource_index/packages/jetrover_description"
if [ -L "$r3b_runtime/prefix/share/jetrover_description" ]; then
  test "$(readlink -f "$r3b_runtime/prefix/share/jetrover_description")" = "$r3b_description"
elif [ -e "$r3b_runtime/prefix/share/jetrover_description" ]; then
  echo "Refusing existing non-symlink description" >&2
  exit 2
else
  ln -s "$r3b_description" "$r3b_runtime/prefix/share/jetrover_description"
fi
export AMENT_PREFIX_PATH="$r3b_runtime/prefix:${AMENT_PREFIX_PATH:-}"
export PYTHONPATH="$r3b_repo/workspace_analysis/src:$r3b_repo/vla_protocol/src:${PYTHONPATH:-}"
python3 -c 'import PyKDL, scipy, xacro, urdf_parser_py; from pydantic import model_validator; print("R3-B dependencies OK")'
exec python3 "$r3b_repo/workspace_analysis/experiments/run_r3b_vendor.py" --output-dir "$r3b_output"
