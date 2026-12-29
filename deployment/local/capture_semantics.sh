#!/usr/bin/env bash
# On JetRover after the two cameras, inference server and tunnel are ready.
# Only invokes preview. No bringup, motion or control-mode switches.
set -euo pipefail
umask 077
root=${1:?usage: bash capture_semantics.sh NEW_DIRECTORY [scene ...]}
shift
if (($#==0)); then
    set -- yl_br bl_yr center absent left right up down
fi
for scene in "$@"; do
    case "$scene" in
        yl_br) label='黄色在 +Y，蓝色在 −Y' ;;
        bl_yr) label='蓝色在 +Y，黄色在 −Y' ;;
        center) label='仅黄色，中央' ;;
        absent) label='移走目标插头' ;;
        left) label='仅黄色，+Y' ;;
        right) label='仅黄色，−Y' ;;
        up) label='仅黄色，+Z' ;;
        down) label='仅黄色，−Z' ;;
        *) echo "Invalid scene $scene" >&2; exit 2 ;;
    esac
    [[ ! -e "$root/$scene" ]] || { echo "Already exists: $root/$scene" >&2; exit 2; }
    read -r -p "$scene · $label · 基座坐标，固定机械臂，手离开画面，回车采集或输入 q 退出 " answer
    [[ -z "$answer" ]] || exit 0
    "$HOME/jet" vla preview --cycles 1 --execution-horizon 1 --adapter E --state true \
        --seed 7 --full-cube --save-scene "$root/$scene"
done
echo "Private observations: $root"
