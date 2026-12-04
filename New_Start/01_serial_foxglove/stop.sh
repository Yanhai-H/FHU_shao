#!/usr/bin/env bash
# ============================================================================
# 功能1 辅助：停掉本功能启动的全部后台进程
#
# start.sh 正常退出（Ctrl-C / --duration 到期）时会自己清理；
# 本脚本用于异常情况：终端被强关、ssh 断线、nohup 残留、端口被占。
# ============================================================================
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=../common/env.sh
source "$HERE/../common/env.sh"

LOGD="$HERE/logs"

printf '%s\n' "${C_BLD}清理功能1 后台进程${C_OFF}"
hr

FOUND=0

# ---------------------------------------------------------------- 1. pid 文件
for pair in "foxglove.pid:foxglove_bridge" "bridge.pid:plotter_bridge" "start.pid:start.sh"; do
  pidf="$LOGD/${pair%%:*}"
  name="${pair##*:}"
  if [ -f "$pidf" ]; then
    pid="$(cat "$pidf" 2>/dev/null)"
    if [ -n "${pid:-}" ] && kill -0 "$pid" 2>/dev/null; then
      kill "$pid" 2>/dev/null
      sleep 0.3
      kill -9 "$pid" 2>/dev/null
      ok "$name (pid=$pid) 已停止"
      FOUND=$((FOUND + 1))
    else
      dim "$name pid 文件残留（进程已不在）"
    fi
    rm -f "$pidf"
  fi
done

# ---------------------------------------------------------------- 2. 兜底扫描
# 用完整路径片段匹配，避免误杀别人起的同名程序
declare -a PATTERNS=(
  "tools/gimbal_live.py"
  "tools/plotter_bridge.py --port 9871 --prefix /gimbal"
)
for pat in "${PATTERNS[@]}"; do
  pids="$(pgrep -f "$pat" 2>/dev/null | tr '\n' ' ')"
  if [ -n "${pids// /}" ]; then
    for p in $pids; do
      kill "$p" 2>/dev/null && ok "已停止 pid=$p  ($pat)"
    done
    FOUND=$((FOUND + 1))
  fi
done

# foxglove_bridge 是通用服务，只在确实没有本功能的桥时才提示
if pgrep -f "foxglove_bridge" >/dev/null 2>&1; then
  dim "仍有 foxglove_bridge 在运行（可能是别的项目在用，未动它）"
  dim "  需要一起停: pkill -f foxglove_bridge"
fi

echo
if [ "$FOUND" -eq 0 ]; then
  ok "没有需要清理的进程"
else
  ok "清理完成"
fi

# 顺带确认端口
if port_in_use_udp 9871; then
  warn "UDP 9871 仍被占用:"
  ss -lunp 2>/dev/null | grep 9871 | sed 's/^/        /'
fi
if port_in_use_tcp 8765; then
  dim "TCP 8765 仍被占用（foxglove_bridge 还在跑）"
fi
