#!/bin/bash
# =============================================================================
# 功能99：Sentry 运行时实时调参（热改 control.json，C++ 200ms 内生效）
#
#   原理：sentry_ros2 / sentry_noros 每 200ms 轮询 --control 指向的 control.json，
#         内容变化就 apply_control()（EKF/偏角/YOLO/开火/模式/导航/相机 全部热生效）。
#   界面：tune.html（本目录）经 Foxglove WS 发 /tuning → tune_bridge.py 校验后原子落盘；
#         也可用命令行：New_Start/99_sentry_tuning/tune.py key=value ...
#   服务：tune_bridge.py = 复用功能12 foxglove_sentry.py + 三处补丁
#         （写入前重读磁盘、sanitize 校验防 C++ type_error、4Hz 广播 /tuning/state）
#
#   ./start.sh                 自检 → 生成配置 → 起调参服务 → 前台跑哨兵
#   ./start.sh -c demo         换配置（configs/demo.yaml），可写路径
#   ./start.sh --noros         用 build/sentry_noros（不带 ROS2 接口）
#   ./start.sh --no-camera     强制无相机（黑图，验证链路）
#   ./start.sh --no-serial     强制虚拟云台（不发串口）
#   ./start.sh --no-foxglove   只跑哨兵 + tune.py 写盘（不起 WS 调参服务）
#   ./start.sh --ws-port 8770  指定调参页面端口（默认 8766，被占自动顺延）
#   ./start.sh --check         只自检，不启动
#   ./start.sh --force         9870 被占（功能12 桥接在跑）时也强行启动（不推荐）
#   ./start.sh -c xxx --device CPU --com-port /dev/ttyACM0   透传给 gen_config
#
# 注意：C++ 的可视化 UDP 端口写死 9870/9874/9875，不能与功能12/07 同时跑。
# =============================================================================
set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"

# 同名库防护：把残留的大华路径剔掉（海康专用构建，绝不前置 io/hikrobot/lib/amd64）
_sp_strip_dahua() {
  local IFS=: out=() p
  for p in ${LD_LIBRARY_PATH:-}; do
    [ "${p#*DahuaTech}" = "$p" ] && out+=("$p")
  done
  LD_LIBRARY_PATH="${out[*]}"
  export LD_LIBRARY_PATH
}
_sp_strip_dahua

DIR="$ROOT/New_Start/99_sentry_tuning"
RUN="$ROOT/_run/99_tune"
BIN="$ROOT/build/sentry_ros2"
CFG_NAME="sentry.yaml"                 # 可用 -c 切换
CFG_SRC="$ROOT/configs/$CFG_NAME"
CFG_RUN="$RUN/sentry.run.yaml"
GEN_ARGS=()                            # 透传给 gen_config.py 的参数
VIZ="$DIR/tune_bridge.py"
WS_PORT=8766
WS_PORT_AUTO=1     # 1=端口被外部进程占用时自动顺延；用户显式 --ws-port 则不再改
PLOT_PORT=9870
IMG_PORT=9874
ANN_PORT=9875
NAV_PORT=9877      # 导航规划器 → C++ UDP 指令口（C++ --nav-port 必须与此一致）

USE_FOXGLOVE=1
USE_CAMERA=1
USE_SERIAL=1
USE_NOROS=0
CHECK_ONLY=0
FORCE=0
EXTRA=()

while [ $# -gt 0 ]; do
  case "$1" in
    -c|--config)
      [ $# -ge 2 ] || { echo "[错误] $1 需要一个值，如 -c demo"; exit 2; }
      CFG_NAME="$2"; shift 2; continue ;;
    --config=*)    CFG_NAME="${1#*=}" ;;
    --device)
      [ $# -ge 2 ] || { echo "[错误] --device 需要一个值，如 CPU"; exit 2; }
      GEN_ARGS+=(--device "$2"); shift 2; continue ;;
    --device=*)    GEN_ARGS+=(--device "${1#*=}") ;;
    --com-port)
      [ $# -ge 2 ] || { echo "[错误] --com-port 需要一个设备路径"; exit 2; }
      GEN_ARGS+=(--com-port "$2"); shift 2; continue ;;
    --com-port=*)  GEN_ARGS+=(--com-port "${1#*=}") ;;
    --keep-device) GEN_ARGS+=(--keep-device) ;;
    --ws-port)
      [ $# -ge 2 ] || { echo "[错误] $1 需要一个端口号，如 8770"; exit 2; }
      WS_PORT="$2"; WS_PORT_AUTO=0; shift 2; continue ;;
    --ws-port=*)   WS_PORT="${1#*=}"; WS_PORT_AUTO=0 ;;
    --no-foxglove) USE_FOXGLOVE=0 ;;
    --foxglove)    USE_FOXGLOVE=1 ;;
    --no-camera)   USE_CAMERA=0 ;;
    --no-serial)   USE_SERIAL=0 ;;
    --noros)       USE_NOROS=1 ;;
    --check)       CHECK_ONLY=1 ;;
    --force)       FORCE=1 ;;
    -h|--help)     sed -n '3,23p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *)             EXTRA+=("$1") ;;
  esac
  shift
done

[ "$USE_NOROS" -eq 1 ] && BIN="$ROOT/build/sentry_noros"

# 配置名归一化：允许写 demo / demo.yaml / configs/demo.yaml / 绝对路径
case "$CFG_NAME" in
  /*)              CFG_SRC="$CFG_NAME" ;;
  configs/*)       CFG_SRC="$ROOT/$CFG_NAME" ;;
  *.yaml|*.yml)    CFG_SRC="$ROOT/configs/$CFG_NAME" ;;
  *)               CFG_SRC="$ROOT/configs/$CFG_NAME.yaml" ;;
esac
CFG_BASE="$(basename "$CFG_SRC")"
CFG_BASE="${CFG_BASE%.*}"
CFG_RUN="$RUN/$CFG_BASE.run.yaml"

# 从源配置取一个顶层标量（去引号、去空白、去 CRLF 的 \r），取不到返回空
CFG_GET() {
  grep -E "^$1:" "$CFG_SRC" 2>/dev/null | head -1 \
    | sed 's/^[^:]*:[[:space:]]*//' | tr -d '"'"'"'\r' | sed 's/[[:space:]]*$//'
}

if [ -t 1 ]; then
  G=$'\033[32m'; Y=$'\033[33m'; R=$'\033[31m'; B=$'\033[36m'; D=$'\033[2m'; N=$'\033[0m'
else
  G=""; Y=""; R=""; B=""; D=""; N=""
fi
ok()   { printf '  %s[OK]%s   %s\n'   "$G" "$N" "$*"; }
warn() { printf '  %s[警告]%s %s\n'   "$Y" "$N" "$*"; }
bad()  { printf '  %s[缺]%s   %s\n'   "$R" "$N" "$*"; }
info() { printf '  %s[--]%s   %s\n'   "$D" "$N" "$*"; }
sec()  { printf '\n%s%s%s\n' "$B" "$*" "$N"; }

# ---------------- 收尾
VIZ_PID=""
cleanup() {
  [ -n "$VIZ_PID" ] && kill "$VIZ_PID" 2>/dev/null
  local i
  for i in $(seq 1 30); do
    { [ -z "$VIZ_PID" ] || ! kill -0 "$VIZ_PID" 2>/dev/null; } && break
    sleep 0.1
  done
  [ -n "$VIZ_PID" ] && kill -9 "$VIZ_PID" 2>/dev/null
  printf '\n%s已退出。%s\n' "$D" "$N"
}
trap 'cleanup; exit 130' INT TERM

# =============================================================================
sec "0. 前置检查"
if [ ! -x "$BIN" ]; then
  bad "未找到可执行文件 ${BIN#$ROOT/}"
  info "尝试编译 $(basename "$BIN") …"
  if [ "$USE_NOROS" -eq 0 ] && [ -f "$ROOT/build/CMakeCache.txt" ] \
     && ! grep -q '^SP_ENABLE_ROS2:BOOL=ON' "$ROOT/build/CMakeCache.txt"; then
    info "把 build 的 SP_ENABLE_ROS2 从 OFF 改成 ON（需重新 configure）…"
    cmake -S "$ROOT" -B "$ROOT/build" -DSP_ENABLE_ROS2=ON >/dev/null 2>&1 || true
  fi
  make -C "$ROOT/build" "$(basename "$BIN")" -j4 2>&1 | tail -5 | sed 's/^/      /'
  if [ ! -x "$BIN" ]; then
    bad "仍无法编译 $(basename "$BIN")"
    info "可改用：./start.sh --noros（build/sentry_noros，无 ROS2 接口但热调参完全一样）"
    exit 2
  fi
fi
ok "哨兵程序: ${BIN#$ROOT/}"

if [ -f "$CFG_SRC" ]; then
  ok "基础配置: ${CFG_SRC#$ROOT/}（运行配置 → ${CFG_RUN#$ROOT/}）"
else
  bad "找不到配置: $CFG_SRC"
  echo
  info "configs/ 下可选："
  ls -1 "$ROOT"/configs/*.yaml 2>/dev/null | sed 's|.*/configs/|      |'
  info "用法：./start.sh -c standard3"
  exit 2
fi
mkdir -p "$RUN"
# control.json 必须存在：不存在写 {}（全部沿用 Control 默认值），已存在则保留
if [ ! -f "$RUN/control.json" ]; then
  printf '{}\n' > "$RUN/control.json"
  info "新建空的 control.json（全部字段走默认值）"
fi
ok "调参文件: ${RUN#$ROOT/}/control.json"

# =============================================================================
sec "1. 相机"
CAM_DEV=""
for f in /sys/bus/usb/devices/*/idVendor; do
  [ "$(cat "$f" 2>/dev/null)" = "2bdf" ] && CAM_DEV=$(dirname "$f")
done
if [ "$USE_CAMERA" -eq 0 ]; then
  info "--no-camera：跳过相机，使用黑图占位（链路与调参照常工作）"
else
  if [ -z "$CAM_DEV" ]; then
    bad "未枚举到海康相机(VID 2bdf) → 将自动降级为黑图，不影响其他功能"
    warn "检查：USB3 线插在蓝色口、dmesg | tail 看是否有枚举失败"
  else
    ok "海康相机在总线上: $(basename "$CAM_DEV")"
    if [ -d /dev/bus/usb ]; then
      ok "usbfs 已挂载，SDK 可访问"
    else
      bad "/dev/bus/usb 不存在 → SDK 会报 0x80000006，自动降级为黑图"
    fi
  fi
fi

# =============================================================================
sec "2. 串口（云台，43B 上行 / 38B 合并帧下行）"
if [ "$USE_SERIAL" -eq 0 ]; then
  info "--no-serial：使用虚拟云台（tune.html 里 sim_yaw_deg / sim_pitch_deg / sim_sweep 可实时驱动）"
else
  PORT_OVERRIDE=""
  i=0
  while [ "$i" -lt "${#GEN_ARGS[@]}" ]; do
    [ "${GEN_ARGS[$i]}" = "--com-port" ] && PORT_OVERRIDE="${GEN_ARGS[$((i+1))]:-}"
    i=$((i+1))
  done
  PORT="$PORT_OVERRIDE"
  [ -z "$PORT" ] && PORT=$(CFG_GET com_port)
  PORT=${PORT:-/dev/gimbal}
  if [ ! -e "$PORT" ]; then
    bad "$PORT 不存在 → 自动降级为虚拟云台"
    warn "udev 规则见 readme；或用 /dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"
  else
    ok "串口存在: $PORT"
    if [ -r "$PORT" ] && [ -w "$PORT" ]; then
      ok "读写权限正常"
    else
      bad "无读写权限 → 需 chmod 666 或加入 dialout 组"
    fi
    BAUDRATE=$(stty -F "$PORT" -a 2>/dev/null | grep -o 'speed [0-9]*' | awk '{print $2}')
    [ -n "$BAUDRATE" ] && info "当前波特率: $BAUDRATE"
  fi
fi

# =============================================================================
sec "3. 依赖"
/usr/bin/python3 -c "import yaml" 2>/dev/null && ok "Python PyYAML 可用" || bad "PyYAML 缺失 → 无法生成运行配置"
/usr/bin/python3 -c "import numpy" 2>/dev/null && ok "Python numpy 可用" || warn "numpy 缺失（可视化不强依赖）"
GEN12="$ROOT/New_Start/12_sentry_ros2_foxglove/gen_config.py"
[ -f "$GEN12" ] && ok "复用功能12 的 gen_config.py" || bad "缺 $GEN12（功能12 被移动了？）"
[ -f "$ROOT/New_Start/12_sentry_ros2_foxglove/foxglove_sentry.py" ] \
  && ok "复用功能12 的 foxglove_sentry.py" || bad "缺 12 的 foxglove_sentry.py（tune_bridge 依赖它）"
CAL_LINE=$(/usr/bin/python3 - "$CFG_SRC" <<'PY' 2>/dev/null
import sys, yaml
d = yaml.safe_load(open(sys.argv[1], encoding="utf-8")) or {}
cm = d.get("camera_matrix") or []
fx = cm[0] if cm and not isinstance(cm[0], list) else (cm[0][0] if cm else 0)
t = d.get("t_camera2gimbal") or [0, 0, 0]
print("标定: fx=%.0f  t=(%.3f, %.3f, %.3f)  enemy=%s"
      % (fx, t[0], t[1], t[2], d.get("enemy_color")))
PY
)
[ -n "$CAL_LINE" ] && info "$CAL_LINE"

# =============================================================================
sec "4. 端口"
port_busy() { (ss -ltnu 2>/dev/null || netstat -ltnu 2>/dev/null) | grep -q ":$1 "; }
port_holder() { ss -ltnpe 2>/dev/null | grep ":$1 " | sed -n 's/.*cgroup:\([^ ]*\).*/\1/p' | head -1; }

if [ "$USE_FOXGLOVE" -eq 1 ]; then
  # 9870 是 C++ 写死的 JSON 数据口：功能12/07 的 foxglove_sentry.py 也在抢它
  if (ss -lun 2>/dev/null || netstat -lun 2>/dev/null) | grep -q ":$PLOT_PORT "; then
    HOLD="$(ss -lunp 2>/dev/null | grep ":$PLOT_PORT " | head -2)"
    warn "UDP $PLOT_PORT（哨兵 JSON 数据口）已被占用：$HOLD"
    if echo "$HOLD" | grep -q "tune_bridge.py"; then
      info "是上次残留的 tune_bridge.py，清理后继续"
      pkill -f tune_bridge.py 2>/dev/null
      sleep 1
    elif echo "$HOLD" | grep -q "foxglove_sentry.py"; then
      bad "功能12/07 的 foxglove_sentry.py 正在跑，它和功能99 抢同一个 9870 端口"
      if [ "$FORCE" -eq 0 ]; then
        info "先停掉功能12/07，再启动功能99；或加 --force 强行继续（数据会混流）"
        exit 2
      fi
      warn "--force：强行继续，9870 上可能收不到数据"
    else
      bad "占用者不是本脚本的进程，不能杀：$HOLD"
      [ "$FORCE" -eq 0 ] && exit 2
    fi
  else
    ok "UDP $PLOT_PORT 空闲"
  fi

  if port_busy "$WS_PORT"; then
    warn "端口 $WS_PORT 已被占用，先尝试清理上次残留的调参服务"
    pkill -f tune_bridge.py 2>/dev/null
    sleep 1
  fi
  if port_busy "$WS_PORT"; then
    holder="$(port_holder "$WS_PORT")"
    if [ "$WS_PORT_AUTO" -eq 1 ]; then
      bad "端口 $WS_PORT 仍被占用${holder:+；占用者 cgroup: $holder}"
      for p in $(seq $((WS_PORT + 1)) $((WS_PORT + 10))); do
        port_busy "$p" || { WS_PORT="$p"; break; }
      done
      if port_busy "$WS_PORT"; then
        bad "$WS_PORT 附近 10 个端口都被占用 → 用 --ws-port 指定一个空闲端口"
        exit 2
      else
        warn "已自动改用 $WS_PORT。tune.html 必须连 ws://127.0.0.1:$WS_PORT"
      fi
    else
      bad "端口 $WS_PORT 被占用（--ws-port 指定，不自动顺延）${holder:+；cgroup: $holder}"
      exit 2
    fi
  else
    ok "调参服务端口 $WS_PORT 空闲"
  fi
else
  info "--no-foxglove：跳过调参服务（用 tune.py 写盘）"
fi
printf '%s\n' "$WS_PORT" > "$RUN/ws_port" 2>/dev/null || true
info "哨兵 UDP: $PLOT_PORT(JSON) / $IMG_PORT(原图) / $ANN_PORT(标注图) / $NAV_PORT(导航指令)"

# =============================================================================
sec "5. 生成运行配置"
if /usr/bin/python3 "$GEN12" -c "$CFG_SRC" -o "$CFG_RUN" ${GEN_ARGS[@]+"${GEN_ARGS[@]}"} 2>&1 | sed 's/^/  /'; then
  ok "运行配置: ${CFG_RUN#$ROOT/}"
else
  bad "配置生成失败，直接使用原配置（device 可能仍是 GPU）"
  CFG_RUN="$CFG_SRC"
fi

if [ "$CHECK_ONLY" -eq 1 ]; then
  printf '\n%s自检完成（未启动）。%s\n' "$D" "$N"
  exit 0
fi

# =============================================================================
sec "6. 启动调参服务（WS + /tuning/state）"
if [ "$USE_FOXGLOVE" -eq 1 ]; then
  /usr/bin/python3 "$VIZ" --ws-port "$WS_PORT" --plot-port "$PLOT_PORT" \
      --img-port "$IMG_PORT" --ann-port "$ANN_PORT" \
      --nav-port "$NAV_PORT" \
      --control "$RUN/control.json" --config "$CFG_RUN" \
      > "$RUN/viz.log" 2>&1 &
  VIZ_PID=$!
  for _ in $(seq 1 30); do
    port_busy "$WS_PORT" && break
    sleep 0.2
  done
  if port_busy "$WS_PORT"; then
    ok "调参服务已就绪 ws://127.0.0.1:$WS_PORT (pid $VIZ_PID)"
  else
    bad "调参服务启动失败，日志尾部："
    tail -8 "$RUN/viz.log" | sed 's/^/      /'
    VIZ_PID=""
  fi
else
  info "跳过"
fi

# =============================================================================
sec "7. 启动哨兵"
ARGS=("$CFG_RUN")
[ "$USE_CAMERA" -eq 0 ] && ARGS+=(--no-camera)
[ "$USE_SERIAL" -eq 0 ] && ARGS+=(--no-serial)
# ⚠ C++ 的 cv::CommandLineParser 只认 --key=value，空格写法会把值丢成 0
ARGS+=("--control=$RUN/control.json")
ARGS+=("--nav-port=$NAV_PORT")
[ ${#EXTRA[@]} -gt 0 ] && ARGS+=("${EXTRA[@]}")

printf '\n  %s调参页面：file://%s/tune.html?ws=ws://127.0.0.1:%s%s\n' "$D" "$DIR" "$WS_PORT" "$N"
printf '  %sWS 地址：ws://127.0.0.1:%s（Foxglove Publish 面板发 /tuning 也行）%s\n' "$D" "$WS_PORT" "$N"
printf '  %s命令行：/usr/bin/python3 New_Start/99_sentry_tuning/tune.py --show%s\n' "$D" "$N"
printf '  %s         /usr/bin/python3 New_Start/99_sentry_tuning/tune.py ekf_accel_var=200 fire_enable=false%s\n' "$D" "$N"
printf '  %scontrol：%s（C++ 200ms 热加载）%s\n' "$D" "${RUN#$ROOT/}/control.json" "$N"
printf '  %s命令：%s %s%s\n' "$D" "${BIN#$ROOT/}" "${ARGS[*]}" "$N"
printf '  %s退出：Ctrl+C%s\n\n' "$D" "$N"

"$BIN" "${ARGS[@]}"
RC=$?

cleanup
exit $RC
