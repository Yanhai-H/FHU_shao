#!/usr/bin/env bash
# ============================================================================
# 功能3 收尾：停掉可视化服务、串口旁路、残留的 C++ 主程序
#
#   ./stop.sh              只停后台服务（可视化 / 旁路）
#   ./stop.sh --program    连 build/ 下的视觉主程序一起停
#   ./stop.sh --port 9870  顺便报告端口占用
# ============================================================================
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=../common/env.sh
source "$HERE/../common/env.sh"

LOGD="$HERE/logs"
KILL_PROG=0
for a in "$@"; do
  case "$a" in
    --program) KILL_PROG=1 ;;
    -h|--help) sed -n '3,8p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
  esac
done

# 只匹配「解释器是 python 且脚本名对上」的进程：
# 直接 pgrep -f 会把调用本脚本的 shell 自己也算进去（命令行里含同样的字符串）
py_pids() { ps -eo pid=,args= 2>/dev/null | awk -v pat="$1" '$2 ~ /python/ && $0 ~ pat {print $1}'; }

for f in "$LOGD/viz.pid" "$LOGD/tap.pid"; do
  [ -f "$f" ] && kill_pidf "$f" "$(basename "$f" .pid)"
done

# pid 文件丢了也能收干净
for pat in foxglove_cpp.py gimbal_tap.py; do
  PIDS="$(py_pids "$pat" | tr '\n' ' ')"
  if [ -n "${PIDS// /}" ]; then
    for p in $PIDS; do kill "$p" 2>/dev/null && ok "已停止 $(basename "$pat") pid=$p"; done
    sleep 0.3
    for p in $(py_pids "$pat"); do kill -9 "$p" 2>/dev/null; done
  fi
done

if [ "$KILL_PROG" = "1" ]; then
  # 只认 build/ 目录下的可执行文件，避免误伤别的同名进程
  PIDS="$(ps -eo pid=,args= 2>/dev/null \
    | awk -v b="$PROJECT_ROOT/build/" 'index($2, b) == 1 {print $1}')"
  if [ -n "${PIDS// /}" ]; then
    for p in $PIDS; do kill "$p" 2>/dev/null && ok "已停止主程序 pid=$p"; done
    sleep 0.5
    for p in $(ps -eo pid=,args= 2>/dev/null | awk -v b="$PROJECT_ROOT/build/" 'index($2, b) == 1 {print $1}'); do
      kill -9 "$p" 2>/dev/null
    done
  else
    dim "没有正在运行的 build/ 主程序"
  fi
fi

rm -f "$LOGD/pty.slave"
echo
for p in 9870 9871; do
  port_in_use_udp "$p" && warn "UDP $p 仍被占用" || ok "UDP $p 已释放"
done
port_in_use_tcp 8765 && warn "TCP 8765 仍被占用" || ok "TCP 8765 已释放"
