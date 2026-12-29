#!/usr/bin/env bash
# One private directory per real observation. The paired FK file is transferred by SSH.
set -euo pipefail
run=${1:?private directory}
source deployment/cloud/scripts/pi05_env.sh check
[[ -s $run/fk.json && ! -e $run/request.json ]]
"$V" -u -m deployment.local.e6.live "$run" receive
[[ -s $run/receipt.json ]]
for flag in false true; do
    "$V" -u -m deployment.local.e6.live "$run" "$flag" "$F/models/pi05_libero" >"$run/$flag.log" 2>&1
done
(cd "$run"; sha256sum *.json *.jsonl *.log >cloud.sha256)
