#!/usr/bin/env bash
# ============================================================================
# 功能2 辅助：停掉残留的 foxglove_nows.py 进程
#
# start.sh 用 exec 启动，Ctrl-C 会直接结束 python，正常情况下不会残留。
# 本脚本用于终端被强关、ssh 断线、nohup 后台跑等异常情况。
# ============================================================================
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=../common/env.sh
source "$HERE/../common/env.sh"

printf '%s\n' "${C_BLD}清理功能2 进程${C_OFF}"
hr

PIDS="$(nows_pids | tr '\n' ' ')"
if [ -n "${PIDS// /}" ]; then
  for p in $PIDS; do
    kill "$p" 2>/dev/null && ok "已停止 pid=$p"
  done
  sleep 0.4
  LEFT="$(nows_pids | tr '\n' ' ')"
  if [ -n "${LEFT// /}" ]; then
    for p in $LEFT; do kill -9 "$p" 2>/dev/null; done
    warn "有进程需要 -9 强制结束"
  fi
else
  ok "没有正在运行的实例"
fi

echo
if port_in_use_tcp 8765; then
  dim "TCP 8765 仍被占用（不是本脚本的进程，别的程序在用）"
fi
ok "完成"
