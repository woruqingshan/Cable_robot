#!/usr/bin/env bash
# From repository root. Inputs and outputs live outside the checkout.
set -euo pipefail
run=${1:?private directory}
stage=${2:-pilot}
switch=${3:?false or true}
kind=${4:?tokens or infer}
shift 4
source deployment/cloud/scripts/pi05_env.sh check
case "$kind" in
  tokens) flags=(--tokens-only) ;;
  infer) flags=() ;;
  *) exit 2 ;;
esac
exec "$V" -u -m deployment.local.e6.run "$run" "$F/models/pi05_libero" \
  "$run/${stage}_${switch}_${kind}.jsonl" --stage "$stage" \
  --discrete-state-input "$switch" "${flags[@]}" "$@"
