#!/usr/bin/env bash
# 停掉本功能启动的 elec_foxglove.py
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=../common/env.sh
source "$HERE/../common/env.sh"

# 用「第一个参数是 python」排除调用方 shell 自身（bash -c "... elec_foxglove.py"）
pids="$(ps -eo pid=,args= 2>/dev/null | awk '$2 ~ /python/ && /elec_foxglove\.py/ {print $1}')"
if [ -z "$pids" ]; then
  info "没有在跑的 elec_foxglove.py"
  exit 0
fi
for p in $pids; do kill -TERM "$p" 2>/dev/null || true; done
sleep 0.4
for p in $pids; do kill -KILL "$p" 2>/dev/null || true; done
ok "已停止 elec_foxglove.py: $(echo $pids | tr '\n' ' ')"
