#!/bin/zsh
# Configure the alias and authenticated host key in ~/.ssh first.
set -eu
host=${JETROVER_SSH_HOST:-jetrover}
[[ "$host" != -* ]] || exit 2
echo "双相机 http://127.0.0.1:18765/　测量 http://127.0.0.1:18767/"
exec /usr/bin/ssh -tt -o ExitOnForwardFailure=yes -o ConnectTimeout=10 \
  -o ServerAliveInterval=15 -o ServerAliveCountMax=3 -o StrictHostKeyChecking=yes \
  -L 127.0.0.1:18765:127.0.0.1:8765 -L 127.0.0.1:18767:127.0.0.1:8767 \
  "$host" 'if ! ~/jet status; then
    echo "启动完成后会移动到 B。确认启动检查失败原因、现场静止、净空、无人控制后输入 START 恢复，其他输入退出"
    read -r answer
    [ "$answer" = START ] && ~/jet start || exit 1
  fi
  echo "保持窗口开启，输入 exit 关闭隧道"
  exec /bin/zsh -l'
