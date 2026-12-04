#!/usr/bin/env bash
# ============================================================================
# 功能1：MicroUSB 虚拟串口 → 检测 → 接收真实数据 → Foxglove 可视化
#
# 一条命令起完整链路：
#   串口(/dev/gimbal) ──只读──> gimbal_live.py ──UDP:9871──> plotter_bridge.py
#                                                              │
#                                                              ▼ ROS2 话题 /gimbal/*
#                                                       foxglove_bridge (:8765)
#                                                              │
#                                                              ▼
#                                                    Foxglove Studio（浏览器/桌面）
#
# 全程只读串口，一个字节都不往回写，不影响下位机与云台。
# ============================================================================
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=../common/env.sh
source "$HERE/../common/env.sh"

LOGD="$HERE/logs"
LAYOUT="$HERE/layout.json"
LIVE="$PROJECT_ROOT/tools/gimbal_live.py"
BRIDGE="$PROJECT_ROOT/tools/plotter_bridge.py"

PORT=""
BAUD="auto"
DURATION=0
VERBOSE=1
START_FOX=1
UDP_PORT=9871
FOX_PORT=8765
UDP_EXPLICIT=0
FOX_EXPLICIT=0

usage() {
  cat <<EOF
${C_BLD}功能1：读 MicroUSB 串口真实数据并在 Foxglove 显示${C_OFF}

用法: ./start.sh [选项]

  --port <dev>      串口设备，默认自动查找
                    （/dev/gimbal → /dev/serial/by-id/* → /dev/ttyUSB*）
  --baud <n|auto>   波特率，auto = 先扫描再选（默认 auto）
  --duration <s>    运行秒数，默认 0（一直跑，Ctrl-C 结束）
  --quiet           不每秒打印统计行
  --no-foxglove     不启动 foxglove_bridge（外部已有实例时用）
  --udp-port <n>    UDP 端口，默认 9871（9870 留给 C++ 自己的 Plotter）
  --fox-port <n>    Foxglove WebSocket 端口，默认 8765
  -h, --help        显示本帮助

启动后：
  Foxglove Studio → Open connection → ws://localhost:8765
  Import layout   → $LAYOUT

配套：
  ./probe.sh   只检测串口 + 扫波特率，不启动任何服务
  ./check.sh   环境自检（串口/ROS/依赖/端口/布局）
  ./stop.sh    停掉本功能启动的全部后台进程
EOF
}

# ----------------------------------------------------------------- 参数解析
while [ $# -gt 0 ]; do
  case "$1" in
    --port)        PORT="${2:-}"; shift 2 ;;
    --baud)        BAUD="${2:-}"; shift 2 ;;
    --duration)    DURATION="${2:-0}"; shift 2 ;;
    --udp-port)    UDP_PORT="${2:-9871}"; UDP_EXPLICIT=1; shift 2 ;;
    --fox-port)    FOX_PORT="${2:-8765}"; FOX_EXPLICIT=1; shift 2 ;;
    --quiet)       VERBOSE=0; shift ;;
    --no-foxglove) START_FOX=0; shift ;;
    -h|--help)     usage; exit 0 ;;
    *)             err "未知参数: $1"; echo; usage; exit 1 ;;
  esac
done

[ -f "$LIVE" ]   || die "找不到 $LIVE（本脚本必须放在 sp_vision_25/New_Start 下）"
[ -f "$BRIDGE" ] || die "找不到 $BRIDGE"
mkdir -p "$LOGD"

printf '%s\n' "${C_BLD}功能1 · MicroUSB 串口 → Foxglove${C_OFF}"
hr

# ------------------------------------------------------------- 1. 定位串口
if [ -z "$PORT" ]; then
  PORT="$(find_serial)" || PORT=""
fi

if [ -z "$PORT" ] || [ ! -e "$PORT" ]; then
  err "没有找到串口设备"
  dim "已查找: /dev/gimbal、/dev/serial/by-id/*、/dev/ttyUSB*、/dev/ttyACM*"
  echo
  dim "排查步骤："
  dim "  1) 物理连接: lsusb | grep -i 1a86     # CH340/CH341"
  dim "  2) 是否枚举: dmesg | tail -20         # 找 ch341-uart / ttyUSB0"
  dim "  3) 现有节点: ls -l /dev/ttyUSB* /dev/serial/by-id/ 2>&1"
  dim "  4) 没有 /dev/gimbal 但有小节点，就显式指定："
  dim "     ./start.sh --port /dev/ttyUSB0"
  exit 1
fi

ok "串口: $PORT"
dim "$(ls -l "$PORT" 2>/dev/null | sed 's/  */ /g')"

# 权限：普通用户常因不在 dialout 组而打不开
if [ ! -r "$PORT" ]; then
  warn "对 $PORT 没有读权限 —— 先执行："
  dim "sudo usermod -aG dialout \$USER && newgrp dialout"
  dim "或临时：sudo chmod 666 $PORT"
fi

# 真实节点（by-id 是软链，报给用户看更容易对上）
REAL="$(readlink -f "$PORT" 2>/dev/null || echo "$PORT")"
[ "$REAL" != "$PORT" ] && dim "真实节点: $REAL"

# ------------------------------------------------------------- 2. 占用检测
HOLD="$(serial_holders "$PORT")"
if [ -n "$HOLD" ]; then
  warn "串口已被以下进程打开（两个读者会瓜分字节流，双方都收不全）："
  printf '%s' "$HOLD" | sed 's/^/        /'
  dim "请先停掉 C++ 程序（standard_mpc / auto_aim_debug_mpc / gimbal_test）再运行本脚本"
  echo
fi

# ------------------------------------------------------------- 3. ROS 环境
ros_source || die "找不到 $ROS_SETUP，无法提供 Foxglove 话题"
ros_py_ok  || die "$PY 无法 import rclpy（必须用系统 python3.10，不能是 3.13）"
ok "ROS2: ${ROS_DISTRO:-unknown}  ($PY)"

# ------------------------------------------------------------- 4. 端口占用
# 只对「默认端口」自动顺延；用户显式指定的端口被占则直接报错，不擅自改
if port_in_use_udp "$UDP_PORT"; then
  if [ "$UDP_EXPLICIT" = "1" ]; then
    warn "UDP $UDP_PORT 已被占用（你显式指定的）"
    dim "清理：./stop.sh   或换端口：--udp-port 9872"
    die "端口冲突，已中止"
  fi
  ALT="$(find_free_udp "$UDP_PORT" 5)" \
    || die "UDP $UDP_PORT~$((UDP_PORT + 4)) 全被占用，无可用端口"
  warn "UDP $UDP_PORT 已被占用（可能是上次没退干净的桥），改用 $ALT"
  UDP_PORT="$ALT"
fi
ok "UDP $UDP_PORT 空闲（gimbal_live → 桥）"

# ------------------------------------------------------------- 5. 波特率
if [ "$BAUD" = "auto" ]; then
  info "扫描波特率（8 档 × 1.2s ≈ 10 秒）..."
  PROBE_OUT="$("$PY" "$LIVE" --port "$PORT" --probe 2>&1)"
  printf '%s\n' "$PROBE_OUT" | sed 's/^/        /'
  BAUD="$(printf '%s\n' "$PROBE_OUT" \
          | sed -n 's/.*推荐波特率: *\([0-9][0-9]*\).*/\1/p' | head -n 1)"
  if [ -z "$BAUD" ]; then
    err "所有候选速率都没解出有效帧"
    dim "可能原因：下位机未上电发帧 / TX-RX 没交叉 / 被别的进程占用 / 不是本协议"
    dim "若已知速率，可跳过扫描：./start.sh --baud 115200"
    exit 1
  fi
  ok "选定波特率: $BAUD"
else
  ok "波特率: $BAUD（手动指定，跳过扫描）"
fi

# ------------------------------------------------------------- 6. 退出清理
# 必须在启动任何后台进程之前注册，否则中途失败会留下孤儿进程占着端口
cleanup() {
  trap - EXIT INT TERM          # 先解除，避免 exit 触发二次清理
  echo
  info "正在停止后台服务 ..."
  kill_pidf "$LOGD/foxglove.pid" "foxglove_bridge"
  kill_pidf "$LOGD/bridge.pid"   "plotter_bridge"
  rm -f "$LOGD/start.pid"
  ok "已退出"
}
on_signal() { cleanup; exit 130; }
trap cleanup   EXIT
trap on_signal INT TERM
echo $$ >"$LOGD/start.pid"

# ------------------------------------------------------------- 7. 启动桥
info "启动 plotter_bridge (UDP:$UDP_PORT → ROS2 /gimbal/*) ..."
spawn_bg "plotter_bridge" "$LOGD/bridge.log" "$LOGD/bridge.pid" \
  "$PY" "$BRIDGE" --port "$UDP_PORT" --prefix /gimbal --raw \
  || die "桥启动失败"
ok "桥已就绪  pid=$(cat "$LOGD/bridge.pid")"

# ------------------------------------------------------------- 8. Foxglove 服务
if [ "$START_FOX" = "1" ] && ! command -v ros2 >/dev/null 2>&1; then
  warn "找不到 ros2 命令，跳过 foxglove_bridge（串口与桥仍会工作）"
  START_FOX=0
fi

if [ "$START_FOX" = "1" ] && port_in_use_tcp "$FOX_PORT"; then
  if [ "$FOX_EXPLICIT" = "1" ]; then
    warn "TCP $FOX_PORT 已被占用 —— 当作你已手动起过 foxglove_bridge，直接复用"
    START_FOX=0
  else
    ALT="$(find_free_tcp "$FOX_PORT" 5)" || ALT=""
    if [ -n "$ALT" ]; then
      warn "TCP $FOX_PORT 已被占用，foxglove_bridge 改用 $ALT"
      FOX_PORT="$ALT"
    else
      warn "TCP $FOX_PORT~$((FOX_PORT + 4)) 全被占用，跳过 foxglove_bridge"
      START_FOX=0
    fi
  fi
fi

if [ "$START_FOX" = "1" ]; then
  info "启动 foxglove_bridge (ws://localhost:$FOX_PORT) ..."
  if spawn_bg "foxglove_bridge" "$LOGD/foxglove.log" "$LOGD/foxglove.pid" \
       ros2 run foxglove_bridge foxglove_bridge \
         --ros-args -p port:="$FOX_PORT"; then
    ok "foxglove_bridge 已就绪  pid=$(cat "$LOGD/foxglove.pid")"
  else
    warn "foxglove_bridge 起不来，详见 $LOGD/foxglove.log"
    dim "不影响取数：gimbal_live 与桥仍在跑，可用 ros2 topic echo 验证"
  fi
fi

# ------------------------------------------------------------- 9. 使用说明
echo
hr
printf '%s Foxglove 连接地址 %s\n' "$C_BLD" "$C_OFF"
printf '   ws://localhost:%s\n' "$FOX_PORT"
[ "$START_FOX" = "0" ] && dim "（foxglove_bridge 未由本脚本启动，请连你已有的实例）"
printf '%s 布局文件 %s\n' "$C_BLD" "$C_OFF"
printf '   %s\n' "$LAYOUT"
dim "Foxglove → Connections → Open connection → ws://localhost:$FOX_PORT"
dim "         → Import layout → 选择上面 layout.json"
dim "主要话题: /gimbal/g_yaw_deg  g_pitch_deg  g_bullet_speed  s_rx_hz  s_crc_err"
hr
echo

# ------------------------------------------------------------- 10. 前台读串口
LIVE_ARGS=(--port "$PORT" --baud "$BAUD" --udp-port "$UDP_PORT")
[ "$VERBOSE" = "1" ]        && LIVE_ARGS+=(--verbose)
[ "$DURATION" != "0" ]      && LIVE_ARGS+=(--duration "$DURATION")

"$PY" "$LIVE" "${LIVE_ARGS[@]}"
RC=$?

echo
if [ "$RC" = "2" ]; then
  err "一帧都没收到（crc_err 也在涨说明速率不对，一直 0 说明根本没数据）"
  dim "跑 ./probe.sh 看每个速率的字节数，能区分「无数据」和「有数据但解不出」"
elif [ "$RC" = "0" ]; then
  ok "正常结束"
fi
exit "$RC"
