#!/usr/bin/env bash
# ============================================================================
# 功能4：串口收发台 —— 只验证「能不能收」+「能不能主动发」，附 Foxglove 布局
#
# 与功能2 的唯一区别：功能2 一个字节都不往下位机写，本功能会写。
# 所以这里多做三件事：默认强调会写、--read-only 一键退回只读、停发时补 mode=0。
#
# 端口
#   8765/TCP   Foxglove WebSocket（被占自动顺延，终端会打印实际值）
#   9872/UDP   指令口，tx.py / 任何语言都能往里发 JSON
#
# 用法
#   ./start.sh                   收发台 + Foxglove（可下发）
#   ./start.sh --read-only       只验证收得到，绝不写串口
#   ./start.sh --selftest        模拟下位机，不碰硬件，验证全链路
#   ./start.sh --baud 115200 --port /dev/ttyUSB0
# ============================================================================
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=../common/env.sh
source "$HERE/../common/env.sh"

APP="$HERE/serial_io.py"
TX="$HERE/tx.py"
PORT=""
BAUD=115200
HOST="127.0.0.1"
WS_PORT=8765
CTRL_PORT=9872
READ_ONLY=0
SELFTEST=0
PASS=()

usage() {
  cat <<EOF
${C_BLD}功能4：MicroUSB 串口收发台（收 + 下发）${C_OFF}

用法: ./start.sh [选项]

  --port <dev>      串口设备，默认自动查找
                    （/dev/gimbal → /dev/serial/by-id/* → /dev/ttyUSB*）
  --baud <n>        波特率，默认 115200（与 io::Gimbal 用的 serial.h 默认值一致）
  --read-only      纯只读：不向下位机写任何字节，tx 指令一律拒绝
  --ws-port <n>     Foxglove WebSocket 端口，默认 8765（被占自动顺延）
  --ctrl-port <n>   UDP 指令端口，默认 9872（被占自动顺延）
  --host <addr>     监听地址，默认 127.0.0.1；远程看要改 0.0.0.0
  --duration <s>    运行秒数，默认 0（一直跑）
  --fps <n>         Foxglove 广播频率，默认 50 Hz；0 = 全速（200 Hz 封顶）
                    太小会让 Plot 一秒一个点、看着像数据不刷新
  --verbose         每秒打印一行收/发统计
  --selftest        模拟下位机，不碰串口（验证协议 + 布局）
  --dump <path>     把收到的原始字节存文件
  --tx-dump <path>  把发出去的每帧 hex 存文件
  -h, --help        显示本帮助

启动后（另一个终端）：
  ./io_check.py                      只读体检，回答「收得到吗」
  ./io_check.py --tx-test            收发双向验证（原地保持 0.5 秒，不开火）
  ./tx.py --status                   问服务要状态
  ./tx.py --mode 1 --yaw 0 --pitch 0 -t 3        下发 3 秒（弧度）
  ./tx.py --deg --mode 1 --yaw 10 --pitch -3 -t 3  用度
  ./tx.py --stop                     立刻停发并放行

Foxglove:
  Open connection → ws://localhost:8765 → Import layout
  布局1 layout_1_link.json  链路体检（收得到吗）
  布局2 layout_2_loop.json  收发闭环（我发的角 vs 云台实际角）
EOF
}

while [ $# -gt 0 ]; do
  case "$1" in
    --port)      PORT="${2:-}"; shift 2 ;;
    --baud)      BAUD="${2:-115200}"; shift 2 ;;
    --ws-port)   WS_PORT="${2:-8765}"; shift 2 ;;
    --ctrl-port) CTRL_PORT="${2:-9872}"; shift 2 ;;
    --host)      HOST="${2:-127.0.0.1}"; shift 2 ;;
    --read-only) READ_ONLY=1; shift ;;
    --selftest)  SELFTEST=1; PASS+=(--selftest); shift ;;
    --duration|--dump|--tx-dump|--fps)
                 PASS+=("$1" "${2:-}"); shift 2 ;;
    --verbose)   PASS+=(--verbose); shift ;;
    -h|--help)   usage; exit 0 ;;
    *)           err "未知参数: $1"; echo; usage; exit 1 ;;
  esac
done

[ -f "$APP" ] || die "找不到 $APP"

printf '%s\n' "${C_BLD}功能4 · 串口收发台${C_OFF}"
hr

# ------------------------------------------------------------- 1. 串口
if [ "$SELFTEST" = "1" ]; then
  ok "自检模式：不打开串口，模拟下位机"
else
  if [ -z "$PORT" ]; then PORT="$(find_serial)" || PORT=""; fi
  if [ -z "$PORT" ] || [ ! -e "$PORT" ]; then
    err "没有找到串口设备"
    dim "已查找: /dev/gimbal、/dev/serial/by-id/*、/dev/ttyUSB*、/dev/ttyACM*"
    echo
    dim "  1) 物理连接: lsusb | grep -i 1a86"
    dim "  2) 是否枚举: dmesg | tail -20"
    dim "  3) 显式指定: ./start.sh --port /dev/ttyUSB0"
    dim "  4) 没有硬件: ./start.sh --selftest"
    exit 1
  fi
  ok "串口: $PORT"
  dim "$(ls -l "$PORT" 2>/dev/null | sed 's/  */ /g')"
  if [ ! -r "$PORT" ] || [ ! -w "$PORT" ]; then
    warn "读写权限不足（下发需要写权限）"
    dim "sudo usermod -aG dialout \$USER && newgrp dialout"
  fi

  HOLD="$(serial_holders "$PORT")"
  if [ -n "$HOLD" ]; then
    err "串口已被占用 —— 本功能要独占它，否则收不全、下发还会和对方抢着写："
    printf '%s' "$HOLD" | sed 's/^/        /'
    dim "先停掉: ./stop.sh  或  pkill -f auto_aim_debug_mpc"
    exit 1
  fi
  ok "串口独占可用"
fi

# ------------------------------------------------------------- 2. python
[ -x "$PY" ] || die "$PY 不存在"
ok "python: $PY  ($("$PY" -V 2>&1))"
"$PY" -c 'import socket, select, struct, termios, json, hashlib, base64' 2>/dev/null \
  || die "标准库缺失（检查 python 安装是否被裁剪）"
ok "标准库齐全（无需 ROS / rclpy / pyserial）"

# ------------------------------------------------------------- 3. 协议自检
if "$PY" "$HERE/proto.py" >"$HERE/logs/.proto_check.$$" 2>&1; then
  ok "协议自检 6/6（下行 29 字节 / 上行 43 字节 / CRC 双向）"
else
  err "协议自检未通过："
  sed 's/^/        /' "$HERE/logs/.proto_check.$$"
  rm -f "$HERE/logs/.proto_check.$$"
  exit 1
fi
rm -f "$HERE/logs/.proto_check.$$"

# ------------------------------------------------------------- 4. 端口
if port_in_use_tcp "$WS_PORT"; then
  ALT="$(find_free_tcp "$WS_PORT" 20)" || die "TCP $WS_PORT~$((WS_PORT + 19)) 全被占用"
  warn "TCP $WS_PORT 被占用，改用 $ALT"
  WS_PORT="$ALT"
fi
ok "Foxglove WebSocket: TCP $WS_PORT"

if port_in_use_udp "$CTRL_PORT"; then
  ALT="$(find_free_udp "$CTRL_PORT" 20)" || die "UDP $CTRL_PORT~$((CTRL_PORT + 19)) 全被占用"
  warn "UDP $CTRL_PORT 被占用，改用 $ALT"
  CTRL_PORT="$ALT"
fi
ok "UDP 指令口: $CTRL_PORT"

# ------------------------------------------------------------- 5. 布局
NLAYOUT=0
for f in "$HERE/layout_1_link.json" "$HERE/layout_2_loop.json"; do
  [ -f "$f" ] && NLAYOUT=$((NLAYOUT + 1))
done
if [ "$NLAYOUT" -eq 2 ]; then
  ok "布局: layout_1_link.json（链路体检） / layout_2_loop.json（收发闭环）"
else
  warn "布局文件不全，重跑: $PY $HERE/make_layout.py"
fi

# ------------------------------------------------------------- 6. 清理自家残留
io_pids() {
  ps -eo pid=,args= 2>/dev/null \
    | awk '$2 ~ /python/ && /serial_io\.py/ {print $1}'
}
STALE="$(io_pids | tr '\n' ' ')"
if [ -n "${STALE// /}" ]; then
  warn "上次残留的收发台进程：${STALE% }，自动清理"
  for p in $STALE; do kill "$p" 2>/dev/null; done
  sleep 0.5
  for p in $(io_pids); do kill -9 "$p" 2>/dev/null; done
  ok "已清理"
fi

# ------------------------------------------------------------- 7. 启动
echo
hr
if [ "$HOST" = "0.0.0.0" ]; then
  printf '%sFoxglove%s  ws://<本机IP>:%s\n' "$C_BLD" "$C_OFF" "$WS_PORT"
else
  printf '%sFoxglove%s  ws://%s:%s\n' "$C_BLD" "$C_OFF" "$HOST" "$WS_PORT"
fi
printf '%s端口%s      TCP %s  Foxglove WebSocket\n' "$C_BLD" "$C_OFF" "$WS_PORT"
printf '            UDP %s  指令口（tx.py / 任意语言发 JSON）\n' "$CTRL_PORT"
printf '%s布局%s      %s\n' "$C_BLD" "$C_OFF" "$HERE/layout_1_link.json"
printf '            %s\n' "$HERE/layout_2_loop.json"
printf '%s模式%s      %s\n' "$C_BLD" "$C_OFF" \
  "$([ "$READ_ONLY" = "1" ] && echo "只读（不写串口）" || echo "${C_YEL}可下发 —— mode=1 会让云台动，mode=2 会开火${C_OFF}")"
hr
dim "另一个终端: ./io_check.py --tx-test     验证收 + 发"
dim "            ./tx.py --status            查状态"
dim "            ./tx.py --mode 1 --yaw 0 --pitch 0 -t 3"
dim "本终端 Ctrl-C 结束"
echo

ARGS=(-u "$APP" --baud "$BAUD" --host "$HOST"
      --ws-port "$WS_PORT" --ctrl-port "$CTRL_PORT")
[ "$SELFTEST" = "1" ] || ARGS+=(--port "$PORT")
[ "$READ_ONLY" = "1" ] && ARGS+=(--read-only)
if [ ${#PASS[@]} -gt 0 ]; then ARGS+=("${PASS[@]}"); fi

# exec 替换掉 bash：Ctrl-C 直接落到 python，它会自己补 mode=0 放行
exec "$PY" "${ARGS[@]}"
