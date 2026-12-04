#!/usr/bin/env bash
# ============================================================================
# 功能3：启动自瞄真车（C++ 原生程序）+ 不经 ROS 的 Foxglove 可视化
#
# 做的事和 run_test.sh 一样：cd 项目根目录、前置迈德威视库、把 GPU 降级成 CPU，
# 然后 exec build/auto_aim_debug_mpc <生成的配置>。区别只在于：
#   · 配置可选（默认 configs/sentry.yaml）
#   · 顺手起一个自实现的 Foxglove WebSocket 服务，把 plotter/串口/图像推到面板
#
# 两种启动方式
#   ./start.sh            方式1：先体检，有致命项就停下并说明缺什么
#   ./start.sh --force    方式2：不管缺什么，先启动，并把缺失清单和后果打出来
#
# 常用选项
#   -c, --config <路径|名字>   默认 configs/sentry.yaml（可写 sentry.yaml）
#   -p, --program <程序名>     默认 auto_aim_debug_mpc
#       --check                只体检，不启动
#       --dry-run              只打印将要执行的命令
#       --no-image             不抓 reprojection 窗口（无 GUI 时）
#       --no-viz               不起可视化服务，纯跑程序
#       --tap                  开串口旁路（能看 mode/CRC/弹速，多一跳延迟）
#       --no-probe             跳过启动前的串口预检（默认会花 2 秒确认下位机在发数据）
#       --com-port <设备>      串口，默认 /dev/gimbal
#       --ws-port <端口>       Foxglove WebSocket，默认 8765
#       --device <CPU|GPU>     默认 CPU（与 run_test.sh 一致）
# ============================================================================
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=../common/env.sh
source "$HERE/../common/env.sh"

PROGRAM="auto_aim_debug_mpc"
CONFIG="configs/sentry.yaml"
FORCE=0
CHECK_ONLY=0
DRY=0
DO_IMAGE=1
DO_VIZ=1
DO_TAP=0
DO_PROBE=1
COM_PORT=""
WS_PORT=0
DEVICE="CPU"

while [ $# -gt 0 ]; do
  case "$1" in
    -h|--help)   sed -n '3,30p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    -c|--config) CONFIG="${2:-}"; shift 2 ;;
    -p|--program) PROGRAM="${2:-}"; shift 2 ;;
    --force)     FORCE=1; shift ;;
    --check)     CHECK_ONLY=1; shift ;;
    --dry-run)   DRY=1; shift ;;
    --no-image)  DO_IMAGE=0; shift ;;
    --no-viz)    DO_VIZ=0; shift ;;
    --tap)       DO_TAP=1; shift ;;
    --no-probe)  DO_PROBE=0; shift ;;
    --com-port)  COM_PORT="${2:-}"; shift 2 ;;
    --ws-port)   WS_PORT="${2:-8765}"; shift 2 ;;
    --device)    DEVICE="${2:-CPU}"; shift 2 ;;
    *)           warn "忽略未知参数: $1"; shift ;;
  esac
done

BUILD="$PROJECT_ROOT/build"
GEN="$HERE/_gen"
LOGD="$HERE/logs"
VIZ="$HERE/foxglove_cpp.py"
TAP="$HERE/gimbal_tap.py"
GENCFG="$GEN/$(basename "${CONFIG%.yaml}").run.yaml"
mkdir -p "$GEN" "$LOGD"

# 配置名可以只写 "sentry.yaml" 或 "sentry"
if [ ! -f "$CONFIG" ] && [ -f "$PROJECT_ROOT/configs/$CONFIG" ]; then
  CONFIG="configs/$CONFIG"
fi
if [ ! -f "$CONFIG" ] && [ -f "$PROJECT_ROOT/configs/$CONFIG.yaml" ]; then
  CONFIG="configs/$CONFIG.yaml"
fi
# 后面所有子进程的 cwd 都不一定是项目根，统一换成绝对路径
CFG_ABS="$CONFIG"
case "$CFG_ABS" in
  /*) : ;;
  *)  [ -f "$PROJECT_ROOT/$CFG_ABS" ] && CFG_ABS="$PROJECT_ROOT/$CFG_ABS" ;;
esac

# ---------------------------------------------------------------- 体检
CHECK_ARGS=(-p "$PROGRAM" -c "$CFG_ABS")
[ "$DO_TAP" = "1" ] && CHECK_ARGS+=(--tap)
# 预检在 check.sh 里做（那里已经有串口段），这里只负责把开关转过去
[ "$DO_PROBE" = "0" ] && CHECK_ARGS+=(--no-probe)
printf '\n%s══ 功能3 · 自瞄真车 + Foxglove（无 ROS）══%s\n' "$C_BLD" "$C_OFF"
"$HERE/check.sh" "${CHECK_ARGS[@]}"
CHECK_RC=$?

if [ "$CHECK_ONLY" = "1" ]; then
  exit "$CHECK_RC"
fi

if [ "$CHECK_RC" -ne 0 ]; then
  if [ "$FORCE" = "0" ] && [ "$DRY" = "0" ]; then
    echo
    err "体检未通过（存在致命项），已停止。"
    dim "方式1 就是这样：缺什么先补什么。"
    dim "确实要带病启动：./start.sh --force    （会再打印一次缺失清单，然后照常启动）"
    exit 3
  fi
  echo
  warn "── 强制启动 ── 上面的致命项一个都没解决，下面这些后果会发生："
  dim "· 缺相机/SDK    → Camera 构造抛异常，进程立刻退出（或 imshow 报错）"
  dim "· 缺串口        → [Gimbal] Failed to open serial ... 然后 exit(1)"
  dim "· 缺模型文件    → YOLO 构造抛异常"
  dim "· 9870 被占用   → C++ 发的数据没人收，Foxglove 全是 NO DATA"
  dim "· 无 X           → cv::imshow 抛异常，图像面板也抓不到"
  echo
fi

# ---------------------------------------------------------------- 前置
[ -x "$BUILD/$PROGRAM" ] || { err "没有 $BUILD/$PROGRAM"; exit 1; }
[ -f "$VIZ" ] || DO_VIZ=0
[ -f "$TAP" ] || DO_TAP=0

SER="$COM_PORT"
[ -n "$SER" ] || SER="$(find_serial || true)"
[ -n "$SER" ] || SER="/dev/gimbal"

# ---------------------------------------------------------------- 端口
# 先清自家残留：上一次没退干净（关终端发 SIGHUP、被 kill -9）会留下
# foxglove_cpp.py / gimbal_tap.py 一直占着 9870/9871/8765。
# 这类占用不是"别人抢端口"，直接收掉即可，不该让你手工 kill。
own_pids() {
  ps -eo pid=,args= 2>/dev/null \
    | awk -v pat="$1" '$2 ~ /python/ && $0 ~ pat {print $1}'
}
stale="$( { own_pids "foxglove_cpp\.py"; own_pids "gimbal_tap\.py"; } | tr '\n' ' ')"
if [ -n "${stale// /}" ]; then
  warn "发现上次遗留的进程：$(echo "$stale" | sed 's/ $//')，自动清理"
  for p in $stale; do kill "$p" 2>/dev/null; done
  sleep 0.6
  for p in $( { own_pids "foxglove_cpp\.py"; own_pids "gimbal_tap\.py"; } ); do
    kill -9 "$p" 2>/dev/null
  done
  rm -f "$LOGD/viz.pid" "$LOGD/tap.pid"
  sleep 0.3
  ok "已清理，端口恢复"
fi

TAP_PORT=9871
if [ "$DO_VIZ" = "1" ]; then
  if port_in_use_udp 9870; then
    err "UDP 9870 被占用：tools/plotter.hpp 写死发这里，改不了"
    dim "占用者不是本方案进程，先手工处理："
    ss -lunp 2>/dev/null | grep ':9870 ' | sed 's/^/       /'
    [ "$FORCE" = "1" ] || exit 1
  fi
  if [ "$WS_PORT" = "0" ]; then
    WS_PORT="$(find_free_tcp 8765 20 || echo 8765)"
  elif port_in_use_tcp "$WS_PORT"; then
    err "TCP $WS_PORT 被占用（可用 --ws-port 换一个）"
    exit 1
  fi
  TAP_PORT="$(find_free_udp 9871 20 || echo 9871)"
fi

# ---------------------------------------------------------------- 命令预览
declare -a PLAN=()
PLAN+=("VIS  : $PY $VIZ --config $CFG_ABS --plotter-port 9870 --tap-port $TAP_PORT --ws-port $WS_PORT$([ "$DO_IMAGE" = 1 ] && echo "" || echo " --no-image")")
[ "$DO_TAP" = "1" ] && PLAN+=("TAP  : $PY $TAP --port $SER --udp-port $TAP_PORT --slave-file $LOGD/pty.slave")
PLAN+=("CONF : $PY $HERE/gen_config.py --src $CFG_ABS --dst $GENCFG --device $DEVICE")
PLAN+=("C++  : LD_LIBRARY_PATH=$PROJECT_ROOT/io/mindvision/lib/amd64 $BUILD/$PROGRAM $GENCFG   (cwd=$PROJECT_ROOT)")

if [ "$DRY" = "1" ]; then
  echo
  printf '%s将要执行（未真正启动）：%s\n' "$C_BLD" "$C_OFF"
  for l in "${PLAN[@]}"; do printf '  %s\n' "$l"; done
  echo
  exit 0
fi

# ---------------------------------------------------------------- 清理
cleanup() {
  trap - EXIT INT TERM HUP
  echo
  info "收尾：停后台服务"
  kill_pidf "$LOGD/viz.pid" "可视化服务"
  kill_pidf "$LOGD/tap.pid" "串口旁路"
  rm -f "$LOGD/pty.slave"
  [ -f "$LOGD/viz.log" ] && dim "可视化日志: $LOGD/viz.log"
  [ -f "$LOGD/tap.log" ] && dim "旁路日志:   $LOGD/tap.log"
  ok "已退出"
}
on_signal() { cleanup; exit 130; }
trap cleanup EXIT
trap on_signal INT TERM
# HUP：关终端窗口 / SSH 断开会发这个信号。不接的话本脚本直接死掉，
# 而 spawn_bg 用 setsid 起的子进程自成会话，不会跟着退出 → 孤儿占住 9870。
trap on_signal HUP

# ---------------------------------------------------------------- 可视化服务
if [ "$DO_VIZ" = "1" ]; then
  VIZ_ARGS=(--config "$CFG_ABS" --plotter-port 9870 --tap-port "$TAP_PORT" --ws-port "$WS_PORT")
  [ "$DO_IMAGE" = "1" ] || VIZ_ARGS+=(--no-image)
  info "启动可视化服务（9870→Foxglove ws:$WS_PORT）"
  if ! spawn_bg "可视化服务" "$LOGD/viz.log" "$LOGD/viz.pid" "$PY" "$VIZ" "${VIZ_ARGS[@]}"; then
    err "可视化服务起不来，见 $LOGD/viz.log"
    [ "$FORCE" = "1" ] || exit 1
  fi
else
  warn "已跳过可视化服务（--no-viz）"
fi

# ---------------------------------------------------------------- 串口旁路
PTY_COM=""
if [ "$DO_TAP" = "1" ]; then
  [ -e "$SER" ] || { err "串口不存在: $SER"; [ "$FORCE" = "1" ] || exit 1; }
  rm -f "$LOGD/pty.slave"
  info "启动串口旁路（$SER → pty，双向转发）"
  if spawn_bg "串口旁路" "$LOGD/tap.log" "$LOGD/tap.pid" \
       "$PY" "$TAP" --port "$SER" --udp-port "$TAP_PORT" --slave-file "$LOGD/pty.slave"; then
    for _ in $(seq 1 30); do
      [ -s "$LOGD/pty.slave" ] && break
      sleep 0.1
    done
    if [ -s "$LOGD/pty.slave" ]; then
      PTY_COM="$(cat "$LOGD/pty.slave")"
      ok "pty 从端 $PTY_COM（C++ 将连它）"
    else
      err "旁路没给出 pty 路径，退回直连串口"
      DO_TAP=0
    fi
  else
    err "旁路起不来，退回直连串口（见 $LOGD/tap.log）"
    DO_TAP=0
  fi
  [ "$DO_TAP" = "1" ] || kill_pidf "$LOGD/tap.pid" "串口旁路"
fi

# ---------------------------------------------------------------- 生成配置
GEN_COM="$SER"
[ -n "$PTY_COM" ] && GEN_COM="$PTY_COM"
info "生成运行配置（com_port=$GEN_COM, device=$DEVICE）"
"$PY" "$HERE/gen_config.py" --src "$CFG_ABS" --dst "$GENCFG" \
  --com-port "$GEN_COM" --device "$DEVICE" || { err "配置生成失败"; exit 1; }

# ---------------------------------------------------------------- 横幅
echo
hr
printf '%sFoxglove%s  ws://127.0.0.1:%s\n' "$C_BLD" "$C_OFF" "$WS_PORT"
printf '%s端口%s      9870 UDP  C++ plotter → 可视化服务（写死，不可改）\n' "$C_BLD" "$C_OFF"
printf '            %s UDP  串口旁路 → 可视化服务%s\n' "$TAP_PORT" "$([ "$DO_TAP" = 1 ] && echo "（本次已启用）" || echo "（本次未启用）")"
printf '            %s TCP  Foxglove WebSocket\n' "$WS_PORT"
printf '%s布局%s      %s/../ 目录下\n' "$C_BLD" "$C_OFF" "$HERE"
printf '  布局1 相机接口与调试参数   %s\n' "$HERE/layout_1_camera.json"
printf '  布局2 MicroUSB 双向通信    %s\n' "$HERE/layout_2_gimbal.json"
printf '  布局3 识别/预测/卡尔曼      %s\n' "$HERE/layout_3_vision.json"
printf '%s硬件%s      程序=%s  配置=%s  串口=%s\n' "$C_BLD" "$C_OFF" "$PROGRAM" "$(basename "$CONFIG")" "$GEN_COM"
hr
dim "C++ 窗口里按 q 退出；本终端 Ctrl-C 会连带停掉可视化服务与旁路"
echo

# ---------------------------------------------------------------- 启动 C++
cd "$PROJECT_ROOT" || exit 1
# 只能前置迈德威视：系统里的大华同名旧库缺 CameraSetAeState
export LD_LIBRARY_PATH="$PROJECT_ROOT/io/mindvision/lib/amd64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
"$BUILD/$PROGRAM" "$GENCFG"
RC=$?
info "程序退出，返回码 $RC"
exit "$RC"
