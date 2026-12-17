#!/usr/bin/env bash
# =============================================================================
# 功能11：电控上报数据（43B 上行帧）→ Foxglove
#
#   串口 /dev/gimbal ──只读──> elec_foxglove.py ──WS:8765──> Foxglove
#       每收到一帧，本地记 time.time_ns() 作时间戳；
#       该帧派生的所有消息都用这个时间戳 → Foxglove x 轴时间跟着真实时间走。
#       协议帧（43B 上报）一个字节都不改，也不向下位机写任何字节。
#
#   ./start.sh                     自动找串口（/dev/gimbal…），起 WS 8765
#   ./start.sh --sim               无硬件：10Hz 模拟电控帧（走同一个 Parser）
#   ./start.sh --sim --sim-hz 50   模拟 50Hz
#   ./start.sh --port /dev/ttyUSB0 --baud 115200
#   ./start.sh --replay capture.bin  回放原始字节流
#   ./start.sh --ws-port 8766      指定 Foxglove WS 端口
#   ./start.sh --record logs/elec.jsonl  每帧+本地时间戳记 JSONL
#   ./start.sh --check             只自检，不启动
# =============================================================================
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=../common/env.sh
source "$HERE/../common/env.sh"

PORT=""
BAUD=115200
HOST="127.0.0.1"
WS_PORT=8765
WS_EXPLICIT=0
MODE_ARGS=()
EXTRA=()
CHECK=0

usage() {
  cat <<EOF
${C_BLD}功能11：电控上报 43B 帧 → Foxglove（本地收帧时间戳）${C_OFF}

用法: ./start.sh [选项]

  --port <dev>       串口设备，默认自动找（/dev/gimbal → /dev/serial/by-id/* → /dev/ttyUSB*）
  --baud <n>         波特率，默认 115200
  --sim              不连串口：按 --sim-hz 模拟电控上报（encode_gimbal → 真 Parser）
  --sim-hz <hz>      模拟/回放帧率，默认 10
  --replay <file>    回放原始字节流（按 --sim-hz 节奏发，每帧时间戳 = 本地发出时刻）
  --record <file>    把每帧 + 本地时间戳追加写成 JSONL
  --ws-port <n>      Foxglove WebSocket 端口，默认 8765（被占时自动顺延）
  --host <addr>      WS 监听地址，默认 127.0.0.1（远程看改 0.0.0.0）
  --duration <s>     运行秒数，默认 0（一直跑，Ctrl+C 结束）
  --verbose          每 2 秒打印一行当前帧信息
  --check            只做环境自检（不启动）
  -h, --help         显示本帮助

启动后：
  Foxglove Studio → Open connection → ws://127.0.0.1:8765
  Layouts → Import from file → $HERE/layout.json

注意：串口是独占资源 —— C++ sentry_noros / elec_protocol.py --monitor / 功能1、2
      在跑时不能再开本功能（反之亦然）。没有电控就用 --sim 看界面。
EOF
}

while [ $# -gt 0 ]; do
  case "$1" in
    --port)     PORT="${2:-}"; shift 2 ;;
    --baud)     BAUD="${2:-115200}"; shift 2 ;;
    --sim)      MODE_ARGS=(--sim); shift ;;
    --sim-hz)   MODE_ARGS=(--sim --sim-hz "${2:-10}"); shift 2 ;;
    --replay)   MODE_ARGS=(--replay "${2:-}"); shift 2 ;;
    --record)   EXTRA+=(--record "${2:-}"); shift 2 ;;
    --ws-port)  WS_PORT="${2:-8765}"; WS_EXPLICIT=1; shift 2 ;;
    --host)     HOST="${2:-127.0.0.1}"; shift 2 ;;
    --duration) EXTRA+=(--duration "${2:-0}"); shift 2 ;;
    --verbose)  EXTRA+=(--verbose); shift ;;
    --check)    CHECK=1; shift ;;
    -h|--help)  usage; exit 0 ;;
    *)          die "未知参数: $1（-h 看用法）" ;;
  esac
done

if [ "$CHECK" -eq 1 ]; then
  exec bash "$HERE/check.sh"
fi

# ---- 数据源：默认串口
if [ ${#MODE_ARGS[@]} -eq 0 ]; then
  if [ -z "$PORT" ]; then
    PORT="$(find_serial || true)"
  fi
  if [ -z "$PORT" ]; then
    err "没找到串口（/dev/gimbal、/dev/serial/by-id/*、/dev/ttyUSB* 都不存在）"
    dim "没有电控也能看界面：$0 --sim"
    dim "或指定端口：$0 --port /dev/ttyUSB0"
    exit 1
  fi
  [ -e "$PORT" ] || die "串口不存在: $PORT"
  holders="$(serial_holders "$PORT" || true)"
  if [ -n "$holders" ]; then
    warn "$PORT 正被占用（C++ / 功能1、2 / elec_protocol 在跑？串口只能一个进程开）："
    printf '%s' "$holders" | sed 's/^/        /' >&2
  fi
  MODE_ARGS=(--port "$PORT" --baud "$BAUD")
fi

# ---- WS 端口：被外部占用时自动顺延（显式 --ws-port 则不动）
if [ "$WS_EXPLICIT" -eq 0 ] && port_in_use_tcp "$WS_PORT"; then
  new_port="$(find_free_tcp "$WS_PORT" 20 || true)"
  if [ -n "$new_port" ] && [ "$new_port" != "$WS_PORT" ]; then
    warn "端口 $WS_PORT 被占用，改用 $new_port"
    WS_PORT="$new_port"
  fi
fi

hr
info "功能11：电控上报 → Foxglove（本地收帧时间戳）"
dim "数据源: ${MODE_ARGS[*]}"
dim "WS: ws://$HOST:$WS_PORT"
dim "布局: $HERE/layout.json（从功能7 Youhua.json 复制后修改）"
hr

exec "$PY" -u -B "$HERE/elec_foxglove.py" \
  --host "$HOST" --ws-port "$WS_PORT" \
  ${MODE_ARGS[@]+"${MODE_ARGS[@]}"} ${EXTRA[@]+"${EXTRA[@]}"}
