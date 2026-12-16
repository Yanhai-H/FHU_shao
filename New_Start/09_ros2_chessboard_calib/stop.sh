#!/usr/bin/env bash
# 功能 9 · 停止 hik_image_publisher.py（图像发布节点）
#
# 不用 pgrep -f：调用方自己的命令行里就含脚名，会匹配到 shell 本身。
# 判断「第一个参数是 python」即可排除 shell（shell 的 $2 是 -c）。
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$HERE/../common/env.sh"

pids="$(ps -eo pid=,args= 2>/dev/null \
        | awk '$2 ~ /python/ && /hik_image_publisher\.py/ {print $1}')"
if [ -z "$pids" ]; then
  info "没有运行中的 hik_image_publisher.py"
  exit 0
fi

for p in $pids; do kill -TERM "$p" 2>/dev/null || true; done
sleep 0.5
for p in $pids; do
  if kill -0 "$p" 2>/dev/null; then kill -KILL "$p" 2>/dev/null || true; fi
done
ok "已停止 hik_image_publisher.py (pid: $(echo $pids | tr '\n' ' '))"
