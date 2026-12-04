#!/usr/bin/env bash
# ============================================================================
# 功能1 辅助：只做「检测」不做「启动」
#
# 用来回答三个问题：
#   1. 串口在不在、有没有权限、有没有被别的进程占着
#   2. 下位机到底在发多快（8 档波特率逐个试，靠 CRC 校验判定）
#   3. 收得到字节但解不出帧时，问题出在哪一层
#
# 本脚本不启动桥、不启动 foxglove_bridge、不写串口，跑完就退。
# ============================================================================
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=../common/env.sh
source "$HERE/../common/env.sh"

LIVE="$PROJECT_ROOT/tools/gimbal_live.py"
PORT=""
PROBE_TIME="1.2"

while [ $# -gt 0 ]; do
  case "$1" in
    --port)       PORT="${2:-}"; shift 2 ;;
    --probe-time) PROBE_TIME="${2:-1.2}"; shift 2 ;;
    -h|--help)
      cat <<EOF
用法: ./probe.sh [--port <dev>] [--probe-time <s>]

  --port <dev>        指定串口，默认自动查找
  --probe-time <s>    每个波特率采集时长，默认 1.2s（总耗时 ≈ 8 × 该值）
EOF
      exit 0 ;;
    *) err "未知参数: $1"; exit 1 ;;
  esac
done

printf '%s\n' "${C_BLD}串口检测${C_OFF}"
hr

# ------------------------------------------------------------- 1. 设备
if [ -z "$PORT" ]; then PORT="$(find_serial)" || PORT=""; fi

if [ -z "$PORT" ] || [ ! -e "$PORT" ]; then
  err "没有找到串口设备"
  dim "已查找: /dev/gimbal、/dev/serial/by-id/*、/dev/ttyUSB*、/dev/ttyACM*"
  echo
  info "USB 层现状："
  if command -v lsusb >/dev/null 2>&1; then
    lsusb 2>/dev/null | grep -iE '1a86|ch34|serial' | sed 's/^/        /' \
      || dim "lsusb 里没有 CH340/CH341（1a86:7523）—— 线没插好、或只有充电线没有数据线"
  else
    dim "系统没有 lsusb（apt install usbutils）"
  fi
  echo
  info "内核有没有认到："
  if command -v dmesg >/dev/null 2>&1; then
    dmesg 2>/dev/null | grep -iE 'ch341|ttyUSB|ttyACM' | tail -n 5 | sed 's/^/        /' \
      || dim "dmesg 无相关记录（可能权限不足，试 sudo dmesg | tail）"
  fi
  exit 1
fi

ok "串口: $PORT"
dim "$(ls -l "$PORT" 2>/dev/null | sed 's/  */ /g')"
REAL="$(readlink -f "$PORT" 2>/dev/null || echo "$PORT")"
[ "$REAL" != "$PORT" ] && dim "真实节点: $REAL"

# ------------------------------------------------------------- 2. 权限
PERM_OK=1
[ -r "$PORT" ] || { warn "无读权限"; PERM_OK=0; }
if [ "$PERM_OK" = "0" ]; then
  dim "修复: sudo usermod -aG dialout \$USER && newgrp dialout"
  dim "  或: sudo chmod 666 $PORT"
  echo
fi

# ------------------------------------------------------------- 3. 占用
HOLD="$(serial_holders "$PORT")"
if [ -n "$HOLD" ]; then
  warn "被以下进程占用（会导致本脚本和它都收不全）："
  printf '%s' "$HOLD" | sed 's/^/        /'
  dim "两个读者瓜分同一路字节流，先停掉对方再检测"
  echo
else
  ok "没有其他进程占用"
fi

# ------------------------------------------------------------- 4. stty 现状
if command -v stty >/dev/null 2>&1; then
  CUR="$(stty -F "$PORT" -a 2>/dev/null | grep -o 'speed [0-9]*' | head -n 1)"
  [ -n "$CUR" ] && info "当前接口速率: $CUR（仅供参照，本工具会自己 tcsetattr）"
fi

# ------------------------------------------------------------- 5. 扫波特率
echo
printf '%s\n' "${C_BLD}波特率扫描（每档 ${PROBE_TIME}s）${C_OFF}"
dim "判定依据：帧头 'SP' + CRC16 双重校验都过才算有效帧"
echo

PROBE_OUT="$("$PY" "$LIVE" --port "$PORT" --probe --probe-time "$PROBE_TIME" 2>&1)"
printf '%s\n' "$PROBE_OUT" | sed 's/^/    /'

BAUD="$(printf '%s\n' "$PROBE_OUT" \
        | sed -n 's/.*推荐波特率: *\([0-9][0-9]*\).*/\1/p' | head -n 1)"

echo
hr
if [ -n "$BAUD" ]; then
  ok "结论: 下位机速率 = $BAUD"
  echo
  info "下一步（二选一）："
  dim "看可视化:  ./start.sh --baud $BAUD"
  dim "只看数字:  $PY $LIVE --port $PORT --baud $BAUD --verbose --no-udp"
else
  err "结论: 没有一档能解出有效帧"
  echo
  info "按现象判断故障层："
  dim "所有档都是「无数据」(bytes=0)   → 下位机没发 / 线不通 / 被占用"
  dim "有字节但「无帧头」             → 发的不是本协议，或速率极端不匹配"
  dim "有帧头但「CRC 全错」           → 速率接近但不对，或存在丢字节"
  echo
  info "手工确认字节流（会短暂占用串口）："
  dim "timeout 2 stty -F $PORT 115200 raw -echo && timeout 2 xxd -l 128 $PORT"
  dim "正常应能看 53 50 (即 'S''P') 开头的重复图案"
fi
exit 0
