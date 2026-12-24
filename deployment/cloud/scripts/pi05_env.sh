#!/usr/bin/env bash
# Run from Cable_robot. No credentials, downloads of weights or driver changes.
set -euo pipefail
umask 077
B=${IDC_WORK:-/root/autodl-tmp/idc-vla}
F=${IDC_ASSETS:-/root/autodl-fs/idc-vla}
V=${PI05_BASE_PYTHON:-$B/venvs/vla-model/bin/python}
O=$F/third_party/openpi-RLT
L=0cf864870cf29f4738d3ade893e6fd13fbd7cdb5
E=${PI05_ENV:-$B/venvs/pi05-b18}
mode=${1:-check}
[[ -f deployment/cloud/phase18_gpu.py ]]
[[ $(git -C "$O" rev-parse HEAD) == c1e40ac360185778c98cf20da2820e22d2d415e7 ]]
[[ -z $(git -C "$O" status --porcelain -uno) ]]
[[ -s $F/cache/openpi/big_vision/paligemma_tokenizer.model ]]
[[ -s $F/models/pi05_libero/params/_METADATA ]]
[[ -s $F/models/pi05_libero/assets/physical-intelligence/libero/norm_stats.json ]]
if [[ $mode == build ]]; then
    [[ ! -e $E ]] || { echo 'Existing environment protected. Use check or choose a new PI05_ENV.'; exit 2; }
    "$V" -c 'import sys, torch; assert sys.version_info[:2]==(3,12) and torch.cuda.is_available()'
    git -C "$F/third_party/lerobot" cat-file -e "$L^{commit}"
    mkdir -p "$E"
    "$V" -m pip install --no-deps --target "$E/lib" -r deployment/cloud/requirements-phase18-overlay.lock \
        "git+file://$F/third_party/lerobot@$L"
fi
if [[ -d $E/sup ]]; then
    layers=$E/sup:$E/missing:$E/fix:$E/pin:$E/lib3:$E/lerobot:$E/lib2:$E/lib
else
    layers=$E/lib
fi
[[ -d $E/lib ]]
export OPENPI_DATA_HOME=$F/cache/openpi XLA_PYTHON_CLIENT_PREALLOCATE=false OMP_NUM_THREADS=4
export PYTHONPATH=$layers:$O/src:$O/packages/openpi-client/src:$PWD/vla_protocol/src:$PWD/vla_server/src:$PWD
"$V" - "$L" <<'END'
import importlib.metadata as md, json, sys, jax
from openpi.policies import policy_config
from openpi.training import config
from vla_server.policies.pi05_libero import Pi05LiberoPolicyAdapter
assert json.loads(md.distribution('lerobot').read_text('direct_url.json'))['vcs_info']['commit_id']==sys.argv[1]
assert jax.__version__=='0.5.3' and jax.devices()[0].platform=='gpu'
print('GPU_IMPORT_PASS',jax.devices(),config.get_config('pi05_libero').model)
END
case $mode in
    build|check) ;;
    d1) exec "$V" -u deployment/local/phase18d/gpu.py "${2:?private observation directory}" ;;
    serve)
        run=${2:?private directory with replay.json}
        [[ -s $run/replay.json && ! -e $run/compare.json && ! -e $run/config.yaml ]]
        sed -e "s|/root/autodl-tmp/idc-vla/third_party|$F/third_party|;s|/root/autodl-tmp/idc-vla/cache|$F/cache|;s|/root/autodl-fs/idc-vla/models|$F/models|;s/duplicate_if_unusable/reject/; /environment_optional/a\\    allow_host_receive_diagnostic: true" deployment/cloud/config/pi05_libero.research.example.yaml > "$run/config.yaml"
        exec "$V" -u deployment/cloud/phase18_gpu.py "$run"
        ;;
    *) exit 2 ;;
esac
