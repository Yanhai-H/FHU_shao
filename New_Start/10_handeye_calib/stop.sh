#!/usr/bin/env bash
# 功能 10 · 停掉残留的采集/标定进程
#
# 注意不用 pgrep -f：调用方命令行本身就含脚本名，会匹配到 shell 自己。
# 这里用 ps 列进程，按「可执行文件路径」或「python + 脚本名」精确匹配。
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$HERE/../common/env.sh"

pids="$(ps -eo pid=,args= 2>/dev/null | awk '
  $1 == "awk" { next }
  $2 ~ /python/ && /(capture_serial|auto_advance)\.py/ { print $1 }
  $1 ~ /(^|\/)build\/capture$/ { print $1 }
  $1 ~ /(^|\/)build\/calibrate_(robotworld_)?handeye$/ { print $1 }
')"

if [ -z "$pids" ]; then
  info "没有运行中的手眼标定相关进程"
  exit 0
fi

for p in $pids; do kill -TERM "$p" 2>/dev/null || true; done
sleep 0.5
for p in $pids; do
  if kill -0 "$p" 2>/dev/null; then kill -KILL "$p" 2>/dev/null || true; fi
done
ok "已停止: $(echo $pids | tr '\n' ' ')"
