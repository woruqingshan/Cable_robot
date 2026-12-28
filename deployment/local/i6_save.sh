#!/usr/bin/env bash
# Run on the Mac from the script directory or by absolute path.
set -euo pipefail
umask 077
host=${1:-jetrover}
here=$(cd "$(dirname "$0")" && pwd)
out=$(mktemp -d "$HOME/I6-private.XXXXXXXX")
echo "Private destination: $out"
ssh -o StrictHostKeyChecking=yes -o ConnectTimeout=7 "$host" 'timeout 60 ~/jet status' >"$out/status.log" 2>&1 || {
    code=$?
    if [[ $code == 255 ]]; then cat "$out/status.log"; exit 1; fi
    echo "Status not READY. Continuing read-only backup."
}
ssh -o StrictHostKeyChecking=yes -o ConnectTimeout=7 "$host" 'python3 -' <"$here/i6_capture.py" >"$out/private.tar.gz"
python3 "$here/i6_capture.py" "$out/private.tar.gz"
