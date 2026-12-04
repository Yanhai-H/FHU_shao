#!/usr/bin/env bash
# ============================================================================
# 功能2：MicroUSB 串口 → Foxglove（完全不依赖 ROS）
#
# 与功能1 的区别只有一处：不走 ROS2 那一圈。
#
#   功能1: gimbal_live.py → UDP → plotter_bridge → ROS2 话题 → foxglove_bridge → Foxglove
#   功能2: foxglove_nows.py ─────── 自己实现 Foxglove WebSocket 协议 ───────→ Foxglove
#
# 少了两级进程、少了一整套 ROS 环境（不需要 rclpy/colcon/ros2 命令），
# 只要 python3 标准库。串口仍是只读，一个字节都不往下位机写。
# ============================================================================
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=../common/env.sh
source "$HERE/../common/env.sh"

APP="$HERE/foxglove_nows.py"
LAYOUT="$HERE/layout.json"

PORT=""
BAUD=0                      # 0 = 让 python 自己扫
HOST="127.0.0.1"
WS_PORT=8765
WS_EXPLICIT=0
PASS=()                     # 直接透传给 python 的其余参数

usage() {
  cat <<EOF
${C_BLD}功能2：读 MicroUSB 串口真实数据，不经 ROS 直接推给 Foxglove${C_OFF}

用法: ./start.sh [选项]

  --port <dev>      串口设备，默认自动查找
                    （/dev/gimbal → /dev/serial/by-id/* → /dev/ttyUSB*）
  --baud <n>        波特率，默认 0 = 自动扫描（8 档约 10 秒）
  --ws-port <n>     WebSocket 端口，默认 8765（被占时自动顺延）
  --host <addr>     WebSocket 监听地址，默认 127.0.0.1
                    远程机器上看要改成 0.0.0.0
  --duration <s>    运行秒数，默认 0（一直跑，Ctrl-C 结束）
  --verbose         每秒打印一行统计
  --selftest        合成数据自检（不碰串口，验证协议与布局）
  --probe           只扫波特率后退出
  -h, --help        显示本帮助

启动后：
  Foxglove Studio → Open connection → ws://localhost:8765
  Import layout   → $LAYOUT

配套：
  ./check.sh   环境自检（串口/python/端口/布局字段）
  ./stop.sh    停掉残留进程
EOF
}

while [ $# -gt 0 ]; do
  case "$1" in
    --port)     PORT="${2:-}"; shift 2 ;;
    --baud)     BAUD="${2:-0}"; shift 2 ;;
    --ws-port)  WS_PORT="${2:-8765}"; WS_EXPLICIT=1; shift 2 ;;
    --host)     HOST="${2:-127.0.0.1}"; shift 2 ;;
    --duration|--probe-time)
                PASS+=("$1" "${2:-}"); shift 2 ;;
    --verbose|--selftest|--probe)
                PASS+=("$1"); shift ;;
    -h|--help)  usage; exit 0 ;;
    *)          err "未知参数: $1"; echo; usage; exit 1 ;;
  esac
done

[ -f "$APP" ] || die "找不到 $APP"

printf '%s\n' "${C_BLD}功能2 · 串口 → Foxglove（无 ROS）${C_OFF}"
hr

# ------------------------------------------------------------- 1. 串口
# --selftest 不碰串口，跳过全部设备检查
SELFTEST=0
if [ ${#PASS[@]} -gt 0 ]; then
  for a in "${PASS[@]}"; do [ "$a" = "--selftest" ] && SELFTEST=1; done
fi

if [ "$SELFTEST" = "0" ]; then
  if [ -z "$PORT" ]; then PORT="$(find_serial)" || PORT=""; fi

  if [ -z "$PORT" ] || [ ! -e "$PORT" ]; then
    err "没有找到串口设备"
    dim "已查找: /dev/gimbal、/dev/serial/by-id/*、/dev/ttyUSB*、/dev/ttyACM*"
    echo
    dim "  1) 物理连接: lsusb | grep -i 1a86"
    dim "  2) 是否枚举: dmesg | tail -20"
    dim "  3) 显式指定: ./start.sh --port /dev/ttyUSB0"
    dim "  4) 没有硬件: ./start.sh --selftest    # 验证协议与布局"
    exit 1
  fi

  ok "串口: $PORT"
  dim "$(ls -l "$PORT" 2>/dev/null | sed 's/  */ /g')"
  [ -r "$PORT" ] || {
    warn "无读权限"
    dim "sudo usermod -aG dialout \$USER && newgrp dialout"
  }

  HOLD="$(serial_holders "$PORT")"
  if [ -n "$HOLD" ]; then
    warn "串口已被占用（两个读者会瓜分字节流）："
    printf '%s' "$HOLD" | sed 's/^/        /'
    dim "先停掉 C++ 程序（standard_mpc / auto_aim_debug_mpc / gimbal_test）"
  fi
else
  ok "自检模式：不打开串口"
fi

# ------------------------------------------------------------- 2. python
if [ ! -x "$PY" ]; then
  die "$PY 不存在"
fi
ok "python: $PY  ($("$PY" -V 2>&1))"
# 本功能不需要 rclpy，这里只确认标准库齐全
"$PY" -c 'import socket, select, struct, termios, json, hashlib, base64' 2>/dev/null \
  || die "标准库缺失（很少见，检查 python 安装是否被裁剪）"
ok "标准库齐全（无需 ROS / rclpy / pyserial）"

# ------------------------------------------------------------- 3. 端口
if port_in_use_tcp "$WS_PORT"; then
  if [ "$WS_EXPLICIT" = "1" ]; then
    warn "TCP $WS_PORT 被占用（你显式指定的）"
    dim "换端口: --ws-port 8766"
    die "端口冲突，已中止"
  fi
  ALT="$(find_free_tcp "$WS_PORT" 5)" \
    || die "TCP $WS_PORT~$((WS_PORT + 4)) 全被占用"
  warn "TCP $WS_PORT 已被占用，改用 $ALT"
  WS_PORT="$ALT"
fi
ok "WebSocket 端口: $WS_PORT"

# ------------------------------------------------------------- 4. 布局
if [ -f "$LAYOUT" ]; then
  ok "布局: $LAYOUT"
else
  warn "缺少 layout.json，Foxglove 里需要手动搭面板"
fi

# ------------------------------------------------------------- 5. 启动
echo
hr
printf 'Foxglove 连接地址: %sws://%s:%s%s\n' "$C_BLD" "$( [ "$HOST" = "0.0.0.0" ] && echo "<本机IP>" || echo "$HOST")" "$WS_PORT" "$C_OFF"
printf '布局文件:         %s\n' "$LAYOUT"
dim "Foxglove → Connections → Open connection → 填上面的地址"
dim "         → Import layout → 选择 layout.json"
dim "面板: 6 个曲线 + 开火/模式/弹数 三个指示灯"
hr
echo

ARGS=(-u "$APP" --baud "$BAUD" --host "$HOST" --ws-port "$WS_PORT")
[ "$SELFTEST" = "0" ] && ARGS+=(--port "$PORT")
if [ ${#PASS[@]} -gt 0 ]; then ARGS+=("${PASS[@]}"); fi

# exec 替换掉 bash：Ctrl-C 直接落到 python，不需要额外的清理逻辑
exec "$PY" "${ARGS[@]}"
