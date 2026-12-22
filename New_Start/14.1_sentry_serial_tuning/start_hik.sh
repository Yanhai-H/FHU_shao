#!/bin/bash
# =============================================================================
# 功能14.1 · 海康相机专用一键启动（start_hik.sh）
#
# 功能14（纯视觉、无雷达/无导航、47B（含时间戳）上行 / 29B 下行） + 13.1 调参体系（tune141_bridge / tune.html / 启动项 / PlotJuggler）
#
# 与 start.sh 的区别只有"相机这一段"，其余流程一致：
#   1. 只认海康 MVS，显式把 /opt/MVS/lib/64 放进 LD_LIBRARY_PATH
#      （仓库内 io/hikrobot/lib/amd64 缺 libMvUsb3vTL.so 传输层，
#        用它会一直返回 0x80000006「设备不可用」）
#   2. 启动前用 build/camera_probe -g 真的抓一帧，把分辨率/像素格式/帧率打出来
#      —— 相机没连上、被别的进程占用、USB 带宽不够，在这一步就能看出来，
#         不用等哨兵跑起来再从"等待首帧"里猜
#   3. 曝光/增益可直接命令行覆盖（写进 _run/control.json，C++ 200ms 内热加载）
#
# 用法：
#   ./start_hik.sh                    自检 → 生成配置/布局 → 可视化 → 跑哨兵
#   ./start_hik.sh -c standard3       换配置（默认 sentry.yaml）
#   ./start_hik.sh --exposure 2.5 --gain 16.9
#   ./start_hik.sh --skip-probe       跳过取帧预检（相机不方便上电时）
#   ./start_hik.sh --no-camera        强制黑图，只验链路
#   ./start_hik.sh --no-serial        不打开串口，用虚拟云台
#   ./start_hik.sh --no-foxglove      只跑哨兵，不开可视化服务
#   ./start_hik.sh --check            只自检，不启动
#   ./start_hik.sh --ws-port 8766     指定端口（默认 8765，被占则自动顺延）
#
# 设计原则：自检只报告不阻断。缺相机 → 黑图占位；缺串口 → 虚拟云台；
#           端口被占 → 顺延。任何一项失败都能继续跑。
# =============================================================================
set -uo pipefail

SELF="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/$(basename "${BASH_SOURCE[0]}")"
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT" || exit 2

DIR="$ROOT/New_Start/14.1_sentry_serial_tuning"
RUN="$ROOT/_run/14.1_serial"
BIN="$ROOT/build/sentry_noros"
PROBE="$ROOT/build/camera_probe"
VIZ="$DIR/tune141_bridge.py"
MVS_LIB="/opt/MVS/lib/64"

CFG_NAME="sentry.yaml"
CFG_SRC="$ROOT/configs/$CFG_NAME"
CFG_RUN=""
GEN_ARGS=()
EXPOSURE=""
GAIN=""

WS_PORT=8765
WS_PORT_AUTO=1
PLOT_PORT=9870
IMG_PORT=9874
ANN_PORT=9875

USE_FOXGLOVE=1
USE_CAMERA=1
USE_SERIAL=1
USE_PROBE=1
CHECK_ONLY=0
EXTRA=()

# -----------------------------------------------------------------------------
while [ $# -gt 0 ]; do
  case "$1" in
    -c|--config)   CFG_NAME="$2"; shift 2; continue ;;
    --config=*)    CFG_NAME="${1#*=}" ;;
    --exposure)    EXPOSURE="$2"; shift 2; continue ;;
    --exposure=*)  EXPOSURE="${1#*=}" ;;
    --gain)        GAIN="$2"; shift 2; continue ;;
    --gain=*)      GAIN="${1#*=}" ;;
    --device)      GEN_ARGS+=(--device "$2"); shift 2; continue ;;
    --device=*)    GEN_ARGS+=(--device "${1#*=}") ;;
    --com-port)    GEN_ARGS+=(--com-port "$2"); shift 2; continue ;;
    --com-port=*)  GEN_ARGS+=(--com-port "${1#*=}") ;;
    --keep-device) GEN_ARGS+=(--keep-device) ;;
    --ws-port)     WS_PORT="$2"; WS_PORT_AUTO=0; shift 2; continue ;;
    --ws-port=*)   WS_PORT="${1#*=}"; WS_PORT_AUTO=0 ;;
    --no-foxglove) USE_FOXGLOVE=0 ;;
    --no-camera)   USE_CAMERA=0 ;;
    --no-serial)   USE_SERIAL=0 ;;
    --skip-probe)  USE_PROBE=0 ;;
    --check)       CHECK_ONLY=1 ;;
    -h|--help)     awk 'NR>=2 && /^#/ { sub(/^# ?/, ""); print; next } NR>1 { exit }' "$SELF"; exit 0 ;;
    *)             EXTRA+=("$1") ;;
  esac
  shift
done

# 配置名归一化：demo / demo.yaml / configs/demo.yaml / 绝对路径
case "$CFG_NAME" in
  /*)           CFG_SRC="$CFG_NAME" ;;
  configs/*)    CFG_SRC="$ROOT/$CFG_NAME" ;;
  *.yaml|*.yml) CFG_SRC="$ROOT/configs/$CFG_NAME" ;;
  *)            CFG_SRC="$ROOT/configs/$CFG_NAME.yaml" ;;
esac
CFG_BASE="$(basename "$CFG_SRC")"
CFG_BASE="${CFG_BASE%.*}"
CFG_RUN="$RUN/$CFG_BASE.run.yaml"

# 从源配置取一个顶层标量（去引号、去 CRLF、去尾空白）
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

# -----------------------------------------------------------------------------
# 动态库：只认海康
#   · 剔掉大华 MVviewer 路径：大华的 libMVSDK.so 与迈德威视同名却没 CameraSetAeState，
#     历史上就是它导致的 symbol lookup error（现工程已不编迈德威视后端，这里兜底）
#   · 补 /opt/MVS/lib/64：传输层 libMvUsb3vTL.so 必须与 libMvCameraControl.so 同目录
# -----------------------------------------------------------------------------
_clean_ld() {
  local IFS=: out=() p
  for p in ${LD_LIBRARY_PATH:-}; do
    [ "${p#*DahuaTech}" = "$p" ] && [ "$p" != "$MVS_LIB" ] && out+=("$p")
  done
  [ -d "$MVS_LIB" ] && out=("$MVS_LIB" "${out[@]}")
  LD_LIBRARY_PATH="$(IFS=:; echo "${out[*]}")"
  export LD_LIBRARY_PATH
}
_clean_ld

VIZ_PID=""; FG_PID=""
cleanup() {
  [ -n "$VIZ_PID" ] && kill "$VIZ_PID" 2>/dev/null
  [ -n "$FG_PID" ]  && kill "$FG_PID"  2>/dev/null
  local i
  for i in $(seq 1 30); do
    { [ -z "$VIZ_PID" ] || ! kill -0 "$VIZ_PID" 2>/dev/null; } &&
    { [ -z "$FG_PID" ]  || ! kill -0 "$FG_PID"  2>/dev/null; } && break
    sleep 0.1
  done
  [ -n "$VIZ_PID" ] && kill -9 "$VIZ_PID" 2>/dev/null
  [ -n "$FG_PID" ]  && kill -9 "$FG_PID"  2>/dev/null
  printf '\n%s已退出。%s\n' "$D" "$N"
}
trap 'cleanup; exit 130' INT TERM

port_busy()    { (ss -ltnu 2>/dev/null || netstat -ltnu 2>/dev/null) | grep -q ":$1 "; }
port_holder()  { ss -ltnpe 2>/dev/null | grep ":$1 " | sed -n 's/.*cgroup:\([^ ]*\).*/\1/p' | head -1; }

# =============================================================================
sec "0. 环境（海康 MVS）"
MISS=0

if [ -d "$MVS_LIB" ]; then
  ok "MVS 库目录: $MVS_LIB"
else
  bad "找不到 $MVS_LIB → 海康 SDK 未安装或装到了别处"
  warn "官方安装包装完通常就在 /opt/MVS；用 dpkg -L 或 find / -name libMvCameraControl.so 定位"
  MISS=1
fi

for lib in libMvCameraControl.so libMvUsb3vTL.so; do
  if [ -e "$MVS_LIB/$lib" ]; then
    ok "$lib"
  else
    bad "$MVS_LIB/$lib 不存在"
    [ "$lib" = "libMvUsb3vTL.so" ] && \
      warn "缺传输层 → SDK 会报 0x80000006「设备不可用」，这是最容易被误判成'相机坏了'的坑"
    MISS=1
  fi
done

if [ ! -x "$BIN" ]; then
  bad "未找到可执行文件 $BIN"
  warn "首次使用先编译：make -C build sentry_noros -j4"
  if ! make -C build sentry_noros -j4 2>&1 | tail -3; then
    bad "编译失败，无法继续"; exit 2
  fi
else
  ok "哨兵程序: build/sentry_noros"
  if ldd "$BIN" 2>/dev/null | grep -q "libMvCameraControl.*$MVS_LIB"; then
    ok "二进制链接到 $MVS_LIB（不是仓库内那份缺传输层的）"
  else
    warn "ldd 未指向 $MVS_LIB，检查 io/CMakeLists.txt 的海康库路径"
  fi
fi

if [ -f "$CFG_SRC" ]; then
  ok "配置: ${CFG_SRC#$ROOT/}（运行配置 → ${CFG_RUN#$ROOT/}）"
else
  bad "找不到配置: $CFG_SRC"
  ls -1 "$ROOT"/configs/*.yaml 2>/dev/null | sed 's|.*/configs/|      |'
  exit 2
fi
mkdir -p "$RUN"

# =============================================================================
sec "1. 海康相机"
CAM_VID="2bdf"                       # 海康机器人（Hikrobot）USB VID
CAM_SYS=""
for f in /sys/bus/usb/devices/*/idVendor; do
  [ "$(cat "$f" 2>/dev/null)" = "$CAM_VID" ] && CAM_SYS=$(dirname "$f")
done

if [ "$USE_CAMERA" -eq 0 ]; then
  info "--no-camera：跳过相机，用黑图占位（链路与画布照常工作）"
else
  if [ -z "$CAM_SYS" ]; then
    bad "USB 总线上没有海康相机（VID $CAM_VID）→ 自动降级为黑图"
    warn "依次查：①线插在蓝色 USB3 口 ②dmesg | tail -20 有无枚举失败 ③换线换口"
  else
    ok "海康相机已在总线: $(basename "$CAM_SYS")（$(cat "$CAM_SYS/product" 2>/dev/null | tr -d '\r')）"
    for p in /proc/[0-9]*; do
      if ls -l "$p/fd" 2>/dev/null | grep -q "usb/.*/$(basename "$CAM_SYS")"; then
        warn "pid $(basename "$p") 似乎占着这个相机（$(tr -d '\0' < "$p/comm" 2>/dev/null)）"
      fi
    done
    if [ -d /dev/bus/usb ]; then
      ok "usbfs 已挂载，SDK 可访问设备节点"
    else
      bad "/dev/bus/usb 不存在 → SDK 必报 0x80000006，自动降级为黑图"
      warn "容器/沙箱环境常见；实机请确认 usbfs 已挂载，且当前用户对节点有读写权限"
    fi

    # 真抓一帧：这一步同时验证 采集模式 / 像素格式 / 帧率 / USB 带宽
    if [ "$USE_PROBE" -eq 1 ] && [ -x "$PROBE" ]; then
      info "取帧预检：./build/camera_probe -g（最多等 15 秒）"
      PROBE_OUT="$(timeout 15 "$PROBE" -g 2>&1)"
      PROBE_RC=$?
      echo "$PROBE_OUT" | sed -n '/分辨率\|像素格式\|采集模式\|帧率\|首帧\|成功\|失败\|错误/p' \
        | tail -8 | sed 's/^/      /'
      if [ "$PROBE_RC" -eq 0 ] && echo "$PROBE_OUT" | grep -q "首帧"; then
        ok "相机可出图（上面那行就是实际分辨率/格式）"
      elif [ "$PROBE_RC" -eq 124 ]; then
        warn "取帧预检超时（15s）→ 多半是 USB 带宽不足或相机被占用，哨兵里会显示 NO-FRAME"
      else
        warn "取帧预检未成功（rc=$PROBE_RC）→ 哨兵会先出占位图，修好相机后无需重启服务"
      fi
    elif [ "$USE_PROBE" -eq 1 ]; then
      warn "没有 build/camera_probe，跳过取帧预检（make -C build camera_probe -j4）"
    else
      info "--skip-probe：跳过取帧预检"
    fi
  fi

  info "配置里的相机参数: exposure_ms=$(CFG_GET exposure_ms) gain=$(CFG_GET gain) camera=$(CFG_GET camera_name)"
  [ -n "$EXPOSURE" ] && info "命令行覆盖曝光: ${EXPOSURE} ms（写入 control.json 热生效）"
  [ -n "$GAIN" ]     && info "命令行覆盖增益: ${GAIN}（写入 control.json 热生效）"
fi

# =============================================================================
sec "2. 串口（云台）"
if [ "$USE_SERIAL" -eq 0 ]; then
  info "--no-serial：使用虚拟云台（control.json 的 sim_yaw_deg / sim_sweep 可驱动 3D）"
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
    warn "备选稳定路径：/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"
  else
    ok "串口存在: $PORT"
    for p in /proc/[0-9]*; do
      if ls -l "$p/fd" 2>/dev/null | grep -q "$PORT"; then
        warn "pid $(basename "$p") 正在占用 $PORT（可能是上次残留），将尝试结束"
        kill "$(basename "$p")" 2>/dev/null
      fi
    done
    if [ -r "$PORT" ] && [ -w "$PORT" ]; then
      ok "读写权限正常"
    else
      bad "无读写权限 → chmod 666 $PORT 或把用户加入 dialout 组"
    fi
    BAUD=$(stty -F "$PORT" -a 2>/dev/null | grep -o 'speed [0-9]*' | awk '{print $2}')
    [ -n "$BAUD" ] && info "当前波特率: $BAUD（io::Gimbal 不设波特率，取决于串口库默认值）"
  fi
fi

# =============================================================================
sec "3. 模型与依赖"
MODEL=$(CFG_GET yolo11_model_path); [ -z "$MODEL" ] && MODEL=$(CFG_GET model)
info "配置项: camera=$(CFG_GET camera_name) device=$(CFG_GET device) model=$MODEL"
if [ -n "$MODEL" ]; then
  MODEL_OK=0
  for cand in "$ROOT/$MODEL" "$ROOT/assets/$MODEL" "$ROOT/tasks/auto_aim/$MODEL"; do
    [ -f "$cand" ] && { ok "模型: ${cand#$ROOT/}"; MODEL_OK=1; break; }
  done
  [ "$MODEL_OK" -eq 0 ] && { bad "模型文件缺失: $MODEL → YOLO 初始化会失败"; MISS=1; }
fi
/usr/bin/python3 -c "import yaml" 2>/dev/null && ok "PyYAML 可用" || bad "PyYAML 缺失 → 无法生成运行配置"

# =============================================================================
sec "4. 端口与显示"
if [ "$USE_FOXGLOVE" -eq 1 ]; then
  if port_busy $WS_PORT; then
    warn "端口 $WS_PORT 被占用，先清理上次残留的可视化服务"
    pkill -f tune141_bridge.py 2>/dev/null
    pkill -f foxglove_sentry.py 2>/dev/null
    sleep 1
  fi
  if port_busy $WS_PORT; then
    holder="$(port_holder $WS_PORT)"
    if [ "$WS_PORT_AUTO" -eq 1 ]; then
      bad "端口 $WS_PORT 仍被占用（外部进程，不能杀）${holder:+；cgroup: $holder}"
      for p in $(seq $((WS_PORT + 1)) $((WS_PORT + 10))); do
        port_busy "$p" || { WS_PORT="$p"; break; }
      done
      port_busy "$WS_PORT" && bad "$WS_PORT 附近都占满 → 用 --ws-port 指定空闲端口" \
                            || warn "已自动改用 $WS_PORT，Foxglove 要连 ws://127.0.0.1:$WS_PORT"
    else
      bad "端口 $WS_PORT 被占用（--ws-port 指定，不顺延）${holder:+；cgroup: $holder}"
    fi
  else
    ok "可视化端口 $WS_PORT 空闲"
  fi
else
  info "--no-foxglove：跳过可视化"
fi
printf '%s\n' "$WS_PORT" > "$RUN/ws_port" 2>/dev/null || true
info "哨兵 UDP: $PLOT_PORT(JSON) / $IMG_PORT(原图) / $ANN_PORT(标注图)"

if [ -n "${DISPLAY:-}" ]; then
  ok "DISPLAY=$DISPLAY"
else
  warn "无 DISPLAY → 不打开 Foxglove 窗口，仅提供服务"
fi
if command -v foxglove-studio >/dev/null 2>&1; then
  FG_BIN=foxglove-studio; ok "foxglove-studio 已安装"
else
  FG_BIN=""; warn "未安装 foxglove-studio，只起 WebSocket 服务"
fi

# =============================================================================
sec "5. 生成运行配置与布局"
OV_ARGS=()
if [ -f "$RUN/startup_overrides.yaml" ]; then
  OV_ARGS+=(--overrides "$RUN/startup_overrides.yaml")
  info "发现启动项覆盖: ${RUN#$ROOT/}/startup_overrides.yaml（合并进运行 yaml，本次启动生效）"
fi
if /usr/bin/python3 "$DIR/gen_config.py" -c "$CFG_SRC" -o "$CFG_RUN" \
     ${OV_ARGS[@]+"${OV_ARGS[@]}"} ${GEN_ARGS[@]+"${GEN_ARGS[@]}"} 2>&1 | sed 's/^/  /'; then
  ok "运行配置: ${CFG_RUN#$ROOT/}"
else
  bad "配置生成失败，直接使用原配置"
  CFG_RUN="$CFG_SRC"
fi

# 下行节拍默认 tx_rate_hz=60（与相机帧率解耦；已有值不覆盖）
/usr/bin/python3 - "$RUN/control.json" <<'PY'
import json, os, sys
p = sys.argv[1]
d = {}
try:
    with open(p, encoding="utf-8") as f:
        d = json.load(f)
    if not isinstance(d, dict):
        d = {}
except (OSError, ValueError):
    pass
if "tx_rate_hz" not in d:
    d["tx_rate_hz"] = 60
    os.makedirs(os.path.dirname(p) or ".", exist_ok=True)
    tmp = p + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(d, f, ensure_ascii=False, indent=2)
    os.replace(tmp, p)
    print("      control.json 写入默认 tx_rate_hz=60")
PY

# 曝光/增益：C++ 每 200ms 热加载 control.json，写在这里比改 yaml 更安全（不污染源配置）
if [ -n "$EXPOSURE" ] || [ -n "$GAIN" ]; then
  /usr/bin/python3 - "$RUN/control.json" "$EXPOSURE" "$GAIN" <<'PY'
import json, os, sys
path, exp, gain = sys.argv[1], sys.argv[2], sys.argv[3]
try:
    d = json.load(open(path, encoding="utf-8")) if os.path.exists(path) else {}
except Exception:
    d = {}
cam = d.setdefault("camera", {})
if exp:
    cam["exposure_ms"] = float(exp)
if gain:
    cam["gain"] = float(gain)
json.dump(d, open(path, "w", encoding="utf-8"), ensure_ascii=False, indent=2)
print("      control.json camera → %s" % json.dumps(cam, ensure_ascii=False))
PY
  ok "已写入 ${RUN#$ROOT/}/control.json（热加载，无需重启）"
fi

if /usr/bin/python3 "$DIR/make_layout.py" -o "$DIR/layout.json" > "$RUN/layout.log" 2>&1; then
  ok "布局: ${DIR#$ROOT/}/layout.json（Layouts → Import from file）"
else
  warn "布局生成失败（不影响出图），详见 ${RUN#$ROOT/}/layout.log"
fi

if [ "$CHECK_ONLY" -eq 1 ]; then
  printf '\n%s自检完成（未启动）。%s\n' "$D" "$N"
  exit 0
fi

# =============================================================================
sec "6. 启动可视化服务"
if [ "$USE_FOXGLOVE" -eq 1 ]; then
  /usr/bin/python3 "$VIZ" --ws-port "$WS_PORT" --plot-port "$PLOT_PORT" \
      --img-port "$IMG_PORT" --ann-port "$ANN_PORT" \
      --control "$RUN/control.json" --config "$CFG_RUN" \
      > "$RUN/viz.log" 2>&1 &
  VIZ_PID=$!
  for _ in $(seq 1 30); do port_busy "$WS_PORT" && break; sleep 0.2; done
  if port_busy "$WS_PORT"; then
    ok "可视化服务已就绪 ws://127.0.0.1:$WS_PORT (pid $VIZ_PID)"
  else
    bad "可视化服务启动失败，日志尾部："
    tail -5 "$RUN/viz.log" | sed 's/^/      /'
    VIZ_PID=""
  fi

  # 通道描述自检：Foxglove 按 schemaName 给通道分桶，空的通道 Image/3D 面板
  # 根本不会订阅（界面空白、零报错）。这里一眼判死，不用去界面上猜。
  if [ -n "$VIZ_PID" ]; then
    SEC_OUT="$(/usr/bin/python3 "$DIR/ws_grab.py" --schema-only --port "$WS_PORT" --timeout 4 2>&1)"
    if echo "$SEC_OUT" | grep -q "通道描述全部正确"; then
      ok "通道描述：图像 schemaName + jsonschema(base64) 全部正确"
    else
      bad "通道描述有问题 → 面板会空白，原文："
      echo "$SEC_OUT" | sed -n '/通道描述/,$p' | sed 's/^/      /'
    fi
  fi
else
  info "跳过"
fi

# =============================================================================
sec "7. 启动哨兵"
ARGS=("$CFG_RUN")
[ "$USE_CAMERA" -eq 0 ] && ARGS+=(--no-camera)
[ "$USE_SERIAL" -eq 0 ] && ARGS+=(--no-serial)
# 功能14.1 固定 47B(含时间戳)/29B 协议：没有导航链路 → 只发 29B 'S','P' 云台帧（不发 13B 导航帧/38B 合并帧）
ARGS+=("--control=$RUN/control.json")
ARGS+=("--nav-port=0")
[ ${#EXTRA[@]} -gt 0 ] && ARGS+=("${EXTRA[@]}")

if [ "$USE_FOXGLOVE" -eq 1 ] && [ -n "${DISPLAY:-}" ] && [ -n "$FG_BIN" ]; then
  # exec 让 foxglove-studio 顶替子 shell，否则 kill 的是外层 shell，Electron 窗口留着不退
  ( sleep 2; exec "$FG_BIN" > "$RUN/foxglove.log" 2>&1 ) &
  FG_PID=$!
  info "2 秒后打开 Foxglove"
fi

printf '\n  %s连接：ws://127.0.0.1:%s%s\n' "$D" "$WS_PORT" "$N"
printf '  %s布局：%s/layout.json（Layouts → Import from file）%s\n' "$D" "${DIR#$ROOT/}" "$N"
printf '  %s命令：build/sentry_noros %s%s\n' "$D" "${ARGS[*]}" "$N"
printf '  %s调参：file://%s/tune.html?ws=ws://127.0.0.1:%s（control + yaml 热覆盖 + 启动项 + 卡尔曼预测）%s\n' "$D" "$DIR" "$WS_PORT" "$N"
printf '  %s图像判定：./New_Start/14.1_sentry_serial_tuning/ws_grab.py --check%s\n' "$D" "$N"
printf '  %s退出：Ctrl+C%s\n\n' "$D" "$N"

"$BIN" "${ARGS[@]}"
RC=$?
cleanup
exit $RC
