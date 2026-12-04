#!/usr/bin/env bash
# ============================================================================
# 功能4 辅助：收掉残留的收发台进程
#
# 什么时候需要它：start.sh 用 exec 前台跑，Ctrl-C 会正常结束；
# 但关终端窗口（SIGHUP）、被 kill -9、或 ssh 断线，会留下 serial_io.py
# 一直占着串口和 8765/9872，下次启动就报"端口被占 / 串口被占"。
#
# 不用 pkill -f serial_io.py：调用方自己的命令行里就含这个字符串
# （`bash -c "... ./stop.sh"`），会把 shell 本身也匹配进来。
# ============================================================================
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=../common/env.sh
source "$HERE/../common/env.sh"

io_pids() {
  ps -eo pid=,args= 2>/dev/null \
    | awk '$2 ~ /python/ && /serial_io\.py/ {print $1}'
}

printf '%s\n' "${C_BLD}功能4 · 停止${C_OFF}"
hr

PIDS="$(io_pids | tr '\n' ' ')"
if [ -z "${PIDS// /}" ]; then
  ok "没有正在跑的收发台"
else
  info "停止 pid: ${PIDS% }"
  for p in $PIDS; do kill -TERM "$p" 2>/dev/null; done
  sleep 0.6
  LEFT="$(io_pids | tr '\n' ' ')"
  if [ -n "${LEFT// /}" ]; then
    warn "还有 ${LEFT% } 没退，强制结束"
    for p in $LEFT; do kill -9 "$p" 2>/dev/null; done
    sleep 0.3
  fi
  if [ -z "$(io_pids)" ]; then
    ok "已全部停止"
  else
    err "仍有进程存活：$(io_pids | tr '\n' ' ')"
  fi
fi

# 端口确认（9870 是本功能用不到的，但顺带看一眼有没有别的东西在占）
if port_in_use_tcp 8765; then
  warn "TCP 8765 仍被占用（可能不是本功能的进程）"
  ss -ltnp 2>/dev/null | grep ':8765 ' | sed 's/^/        /'
fi
if port_in_use_udp 9872; then
  warn "UDP 9872 仍被占用（可能不是本功能的进程）"
  ss -lunp 2>/dev/null | grep ':9872 ' | sed 's/^/        /'
fi
