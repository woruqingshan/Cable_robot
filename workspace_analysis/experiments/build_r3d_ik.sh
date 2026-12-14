#!/usr/bin/env bash
# Build only upstream TRAC-IK library plus our stdio API adapter in a local prefix.
set -eo pipefail
if [ "$#" -ne 2 ]; then
  echo 'Usage: build_r3d_ik.sh VERIFIED_TRAC_IK_SOURCE ISOLATED_RUNTIME_DIR' >&2
  exit 2
fi
R3D_REPO="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
R3D_TRAC="$(realpath -- "$1")"
R3D_RUNTIME="$(realpath -m -- "$2")"
R3D_EXPECTED=8bb7afd440e4635601aa99a5920c0816ee5b595d
if [ "$(git -C "$R3D_TRAC" rev-parse HEAD)" != "$R3D_EXPECTED" ] || [ -n "$(git -C "$R3D_TRAC" status --porcelain=v1)" ]; then
  echo 'BLOCKED: expected clean, pinned official TRAC-IK source' >&2
  exit 2
fi
source /opt/ros/humble/setup.bash
set -u
mkdir -p -- "$R3D_RUNTIME"
export AMENT_PREFIX_PATH=/opt/ros/humble
export CMAKE_PREFIX_PATH=/opt/ros/humble
cmake -S "$R3D_TRAC/trac_ik_lib" -B "$R3D_RUNTIME/trac_build" \
  -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3 \
  -DCMAKE_INSTALL_PREFIX="$R3D_RUNTIME/trac_overlay"
cmake --build "$R3D_RUNTIME/trac_build" -j 2
cmake --install "$R3D_RUNTIME/trac_build"
export AMENT_PREFIX_PATH="$R3D_RUNTIME/trac_overlay:/opt/ros/humble"
export CMAKE_PREFIX_PATH="$R3D_RUNTIME/trac_overlay:/opt/ros/humble"
cmake -S "$R3D_REPO/workspace_analysis/cpp/ik_bridge" -B "$R3D_RUNTIME/bridge_build" \
  -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3 \
  -Dtrac_ik_lib_DIR="$R3D_RUNTIME/trac_overlay/share/trac_ik_lib/cmake"
cmake --build "$R3D_RUNTIME/bridge_build" -j 2
python3 - "$R3D_RUNTIME" "$R3D_EXPECTED" <<'PY'
from pathlib import Path
from hashlib import sha256
import json,sys
r=Path(sys.argv[1]);paths=['bridge_build/r3d_ik_bridge','trac_overlay/lib/libtrac_ik.so']
(r/'build_identity.json').write_text(json.dumps(dict(upstream_commit=sys.argv[2],files={p:sha256((r/p).read_bytes()).hexdigest() for p in paths}),indent=2)+'\n')
PY
