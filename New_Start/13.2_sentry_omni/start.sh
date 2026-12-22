#!/bin/bash
# =============================================================================
# 功能13.2：13.1 副本 + 4 轮全向轮（万向轮正方形四顶点）底盘适配
#         默认全向平移不旋转车体（vx/vy，wz=0），导航帧 42 B 'S','Y'（frame_mode=omni）
#         （sentry.yaml 的检测/跟踪/瞄准/开火参数运行中热覆盖；启动项写 startup_overrides.yaml 下次生效；
#           tune.html 增加卡尔曼预测计算与推荐值）
#
#   ./start.sh                 自检 → 生成配置 → 探测雷达 → 启可视化 → 前台跑哨兵
#   ./start.sh --no-lidar      不接雷达（等价功能6：只跑视觉）
#   ./start.sh --usb-throughput 0      吞吐上限 MB/s（0=关闭限制跑满带宽，默认 0）
#   ./start.sh --usb-fps 0             帧率上限 fps（0=相机最大帧率，默认 0）
#   ./start.sh --usb-pixel-format BayerRG8  像素格式（1 字节/像素最省带宽）
#   ./start.sh --usb-roi 1920x1080      ROI 居中裁切分辨率（缩小视场换帧率：1080p≈113fps / 720p≈165fps；
#                                      默认 0x0 = 全幅 3072x2048 ≈ 59.6fps；启动后也能在 UI 面板热切）
#   ./start.sh --no-usb-max    不写 usb_* 参数（相机沿用当前设置，等价功能7）
#   ./start.sh --lidar-ip 192.168.1.12   跳过广播发现，直连指定雷达
#   ./start.sh --maps-dir DIR            地图文件夹（默认 13.2 目录下的 maps；运行中可在 tune.html 更改）
#   ./start.sh --map maps/my_map.yaml    使用预建栅格地图（ROS map_server 的 .yaml/.pgm；
#                                        默认 <maps-dir>/my_map.yaml；静态地图定位/导航，不再在线建图）
#   ./start.sh --map-pose 3.4,0.6,0      地图系初始位姿 x,y,yaw_deg（不填=首帧自动全局定位）
#   ./start.sh --no-map                  不用地图：一直扫描模式（只持续采集并推送实时点云，
#                                        不建图/不定位/不规划/不导航）
#   ./start.sh --clearance 0.35          规划净空半径（米，默认按车体外接圆 0.392）
#   ./start.sh --self-margin 0.05        车体自身反射过滤边距（米，默认 0.05；0=仅外廓；<0=关闭）
#   ./start.sh --lidar-flip yz          雷达倒装坐标取反轴（默认 yz：绕 x 轴 180° 倒装；none=不翻转）
#   ./start.sh --lidar-yaw 90           翻转后绕 z 轴旋转（度）；前进却向右走填 90（仍不对改 -90）
#   ./start.sh --goal-port 9876          目标点 UDP 端口（0=关）
#   ./start.sh --no-nav-send             只算/显示速度，不下发底盘（安全演练）
#   ./start.sh --nav-serial /dev/ttyUSB0 可选直发底盘串口：shaobing 导航仓 rm_serial_driver 59 B 帧
#                                        （帧头 0xA5，linear_x/linear_y/angular_z ×8，CRC16@57，115200 8N1）；
#                                        默认空=关闭，只走 C++ 42 B 'S','Y'
#   ./start.sh --nav-vx-sign 1           前后轴正发；默认 -1=反发（当前实车左右对、前后反）
#   ./start.sh --nav-max-vx 0.5          底盘前进速度上限（m/s，默认 0.8）
#   ./start.sh --nav-max-vy 0.8          底盘横移速度上限（m/s，默认 0.8；车体左为正）
#   ./start.sh --nav-rotate              车体朝向（大 yaw）不固定：回退 13.1 差速转向（vy=0，用 wz 转车体）；
#                                        默认固定：全向轮底盘纯平移沿路径走（wz=0，到点也不打转）；
#                                        运行中可在 tune.html 导航组「车体朝向固定（大 yaw）」热切
#                                        （写 control.json 的 nav_fix_yaw，有值时优先于本参数）
#   ./start.sh -c demo          换配置（configs/demo.yaml），可写路径
#   ./start.sh --no-foxglove   只跑哨兵（不开可视化服务与界面）
#   ./start.sh --no-camera     强制无相机（黑图，验证链路）
#   ./start.sh --no-serial     强制虚拟云台（不发串口）
#   ./start.sh --check         只自检，不启动
#   ./start.sh --ws-port 8766  指定可视化端口（8765 常被 VS Code 占用，默认自动顺延）
#   ./start.sh --plotjuggler   启动并自动连接 PlotJuggler 4（--pj 同义；默认交互终端会询问 [y/N]）
#   ./start.sh --no-plotjuggler  不启动也不询问 PlotJuggler（--no-pj 同义）
#   ./start.sh --pj-ws-port 8767 PlotJuggler 专用 WS 端口（默认 8767，被占自动顺延）
#      PlotJuggler 用自带 Foxglove Bridge 插件连 ws://127.0.0.1:<pj端口>，
#      该端口只发 /sentry/raw（10Hz 数值字段），自动建 6 个曲线页签：
#      航向角预测与跟随 / 检测位置与预测位置 / 卡尔曼与距离 / 通信与打弹延迟 / IMU 时间戳与对齐 / 相机与 USB。
#      （pj_connect.py 还会把 PlotJuggler 流缓冲 MainWindow.streamingBufferValue 设为 999s，
#       默认 5s 会丢弃旧样本导致放大回看被覆盖；已运行的窗口需重启或 --restart）
#      实时流下直接放大总会跳回全范围（PlotJuggler 每 50ms 都 resetZoom；空格暂停回放无效）：
#      点左侧 Stream 页的暂停流按钮，或运行 pj_connect.py --freeze 冻结 / --resume 恢复
#   ./start.sh -c xxx --device GPU --com-port /dev/ttyACM0   透传给 gen_config
#
# 相机传输调参 UI：启动后浏览器打开 DIR/viewer.html?ws=ws://127.0.0.1:<端口>
#   「相机传输 / USB 链路」面板可实时拖吞吐上限 / 帧率上限，点应用即热生效。
# 全参数实时调参 UI：DIR/tune.html?ws=ws://127.0.0.1:<端口>
#   算法(EKF/YOLO/偏角) / 运行(模式/开火/虚拟云台/图像) / 导航 / 相机 共 37 项，
#   改动即写 _run/13.2_omni/control.json，sentry_noros 200ms 内热加载生效；
#   sentry.yaml 除标定外的参数热覆盖在 control.json 的 yaml 段；启动项写 startup_overrides.yaml（下次启动生效）。
# 设计原则：自检只报告不阻断。缺相机就黑图，缺串口就虚拟云台，
#           端口被占就复用/清残留，任何一项失败都能继续跑。
# =============================================================================
set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"

# 同名库防护：大华 MVviewer 会把 /opt/DahuaTech/MVviewer/lib（大华相机 SDK）
# 塞进 LD_LIBRARY_PATH 最前，而大华的 libMVSDK.so 与迈德威视完全同名、却没有
# CameraSetAeState，运行时报 symbol lookup error。
# 现工程已改为「海康专用构建」（默认不编迈德威视，二进制里没有 libMVSDK.so），
# 这里只做兜底：把残留的大华路径从 LD_LIBRARY_PATH 里剔掉。
#
# ⚠ 不要前置 io/hikrobot/lib/amd64：那里没有 libMvUsb3vTL.so 传输层，
#   SDK 会返回 0x80000006，相机永远打不开。海康库走 /opt/MVS/lib/64。
_sp_strip_dahua() {
  local IFS=: out=() p
  for p in ${LD_LIBRARY_PATH:-}; do
    [ "${p#*DahuaTech}" = "$p" ] && out+=("$p")
  done
  LD_LIBRARY_PATH="${out[*]}"
  export LD_LIBRARY_PATH
}
_sp_strip_dahua

DIR="$ROOT/New_Start/13.2_sentry_omni"
RUN="$ROOT/_run/13.2_omni"
BIN="$ROOT/build/sentry_noros"
CFG_NAME="sentry.yaml"                 # 可用 -c 切换
CFG_SRC="$ROOT/configs/$CFG_NAME"
CFG_RUN="$RUN/sentry.run.yaml"
GEN_ARGS=()                            # 透传给 gen_config.py 的参数
VIZ="$DIR/tune132_bridge.py"           # 复用 foxglove_sentry.py + 调参校验/状态广播
WS_PORT=8765
WS_PORT_AUTO=1     # 1=端口被外部进程占用时自动顺延；用户显式 --ws-port 则不再改
PLOT_PORT=9870
IMG_PORT=9874
ANN_PORT=9875

PJ_WS_PORT=8767          # PlotJuggler 专用 WS 端口（tune132_bridge --pj-ws-port）
PJ_WS_PORT_AUTO=1        # 1=被占自动顺延；--pj-ws-port 指定则不改
USE_PJ=0                 # 0=询问（交互终端）/ 1=启动 / 2=不启动
PJ_ACTIVE=0              # 本次是否真的启动了 PlotJuggler 连接（cleanup 用）

USE_FOXGLOVE=1
USE_CAMERA=1
USE_SERIAL=1
CHECK_ONLY=0
EXTRA=()

# ---- 功能7：雷达 / 建图 / 导航
USE_LIDAR=1
LIDAR_ARGS=()          # 透传给 foxglove_sentry.py
LIDAR_IP=""
LIDAR_HOST=""
Z_MIN=-0.25
Z_MAX=0.65
CLEARANCE=0.392
GOAL_PORT=9876
NAV_PORT=9877
NAV_SERIAL=""
USE_NAV_SEND=1
NAV_VX_SIGN=-1
NAV_MAX_VX=0.8
NAV_MAX_VY=0.8
NAV_MAX_WZ=1.5
NAV_ROTATE=0
# 预建地图（静态地图：只定位不建图；默认用 13.2 目录下的 maps/my_map.yaml）
USE_MAP=1
MAPS_DIR="$DIR/maps"
MAP_FILE="$DIR/maps/my_map.yaml"
MAP_FILE_SET=0
MAP_POSE=""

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
    --usb-throughput)
      [ $# -ge 2 ] || { echo "[错误] $1 需要一个值（MB/s，0=最大）"; exit 2; }
      GEN_ARGS+=(--usb-throughput "$2"); shift 2; continue ;;
    --usb-throughput=*) GEN_ARGS+=(--usb-throughput "${1#*=}") ;;
    --usb-fps)
      [ $# -ge 2 ] || { echo "[错误] $1 需要一个值（fps，0=最大）"; exit 2; }
      GEN_ARGS+=(--usb-fps "$2"); shift 2; continue ;;
    --usb-fps=*) GEN_ARGS+=(--usb-fps "${1#*=}") ;;
    --usb-pixel-format)
      [ $# -ge 2 ] || { echo "[错误] $1 需要一个像素格式名，如 BayerRG8"; exit 2; }
      GEN_ARGS+=(--usb-pixel-format "$2"); shift 2; continue ;;
    --usb-pixel-format=*) GEN_ARGS+=(--usb-pixel-format "${1#*=}") ;;
    --usb-roi)
      [ $# -ge 2 ] || { echo "[错误] $1 需要一个值，如 1920x1080（0x0=全幅）"; exit 2; }
      GEN_ARGS+=(--usb-roi "$2"); shift 2; continue ;;
    --usb-roi=*) GEN_ARGS+=(--usb-roi "${1#*=}") ;;
    --no-usb-max) GEN_ARGS+=(--no-usb-max) ;;
    --ws-port)
      [ $# -ge 2 ] || { echo "[错误] $1 需要一个端口号，如 8766"; exit 2; }
      WS_PORT="$2"; WS_PORT_AUTO=0; shift 2; continue ;;
    --ws-port=*)   WS_PORT="${1#*=}"; WS_PORT_AUTO=0 ;;
    --no-foxglove) USE_FOXGLOVE=0 ;;
    --plotjuggler|--pj)    USE_PJ=1 ;;
    --no-plotjuggler|--no-pj) USE_PJ=2 ;;
    --pj-ws-port)
      [ $# -ge 2 ] || { echo "[错误] $1 需要一个端口号，如 8767"; exit 2; }
      PJ_WS_PORT="$2"; PJ_WS_PORT_AUTO=0; shift 2; continue ;;
    --pj-ws-port=*) PJ_WS_PORT="${1#*=}"; PJ_WS_PORT_AUTO=0 ;;
    --no-lidar)    USE_LIDAR=0 ;;
    --lidar)       USE_LIDAR=1 ;;
    --lidar-ip)
      [ $# -ge 2 ] || { echo "[错误] $1 需要一个 IP，如 192.168.1.12"; exit 2; }
      LIDAR_ARGS+=(--lidar-ip "$2"); LIDAR_IP="$2"; shift 2; continue ;;
    --lidar-host)
      [ $# -ge 2 ] || { echo "[错误] $1 需要一个本机 IP"; exit 2; }
      LIDAR_ARGS+=(--lidar-host "$2"); LIDAR_HOST="$2"; shift 2; continue ;;
    --z-min)
      [ $# -ge 2 ] || { echo "[错误] $1 需要高度（米，可为负）"; exit 2; }
      LIDAR_ARGS+=(--z-min "$2"); Z_MIN="$2"; shift 2; continue ;;
    --z-max)
      [ $# -ge 2 ] || { echo "[错误] $1 需要高度（米）"; exit 2; }
      LIDAR_ARGS+=(--z-max "$2"); Z_MAX="$2"; shift 2; continue ;;
    --lidar-flip)
      [ $# -ge 2 ] || { echo "[错误] $1 需要取反轴（如 yz / z / none）"; exit 2; }
      LIDAR_ARGS+=(--lidar-flip "$2"); shift 2; continue ;;
    --lidar-flip=*)
      LIDAR_ARGS+=("$1"); shift; continue ;;
    --lidar-yaw)
      [ $# -ge 2 ] || { echo "[错误] $1 需要旋转角度（度，如 90 / -90）"; exit 2; }
      LIDAR_ARGS+=(--lidar-yaw "$2"); shift 2; continue ;;
    --lidar-yaw=*)
      LIDAR_ARGS+=("$1"); shift; continue ;;
    --self-margin)
      [ $# -ge 2 ] || { echo "[错误] $1 需要边距（米，如 0.05）"; exit 2; }
      LIDAR_ARGS+=(--self-margin "$2"); shift 2; continue ;;
    --self-margin=*)
      LIDAR_ARGS+=("$1"); shift; continue ;;
    --clearance)
      [ $# -ge 2 ] || { echo "[错误] $1 需要净空半径（米）"; exit 2; }
      LIDAR_ARGS+=(--clearance "$2"); CLEARANCE="$2"; shift 2; continue ;;
    --maps-dir)
      [ $# -ge 2 ] || { echo "[错误] $1 需要地图文件夹路径"; exit 2; }
      MAPS_DIR="$2"; shift 2; continue ;;
    --maps-dir=*) MAPS_DIR="${1#*=}" ;;
    --map)
      [ $# -ge 2 ] || { echo "[错误] $1 需要地图路径（如 maps/my_map.yaml 或 .pgm）"; exit 2; }
      MAP_FILE="$2"; MAP_FILE_SET=1; USE_MAP=1; shift 2; continue ;;
    --map=*)      MAP_FILE="${1#*=}"; MAP_FILE_SET=1; USE_MAP=1 ;;
    --no-map)     USE_MAP=0 ;;
    --map-pose)
      [ $# -ge 2 ] || { echo "[错误] $1 需要 x,y,yaw_deg（如 3.4,0.6,0）"; exit 2; }
      MAP_POSE="$2"; shift 2; continue ;;
    --map-pose=*) MAP_POSE="${1#*=}" ;;
    --goal-port)
      [ $# -ge 2 ] || { echo "[错误] $1 需要端口号（0=关闭）"; exit 2; }
      LIDAR_ARGS+=(--goal-port "$2"); GOAL_PORT="$2"; shift 2; continue ;;
    --nav-port)
      [ $# -ge 2 ] || { echo "[错误] $1 需要端口号（0=关闭下发）"; exit 2; }
      NAV_PORT="$2"; shift 2; continue ;;
    --nav-serial)
      [ $# -ge 2 ] || { echo "[错误] $1 需要串口路径（如 /dev/ttyUSB0；空字符串=关闭直发）"; exit 2; }
      NAV_SERIAL="$2"; shift 2; continue ;;
    --nav-serial=*)
      NAV_SERIAL="${1#*=}"; shift; continue ;;
    --nav-send)    USE_NAV_SEND=1 ;;
    --no-nav-send) USE_NAV_SEND=0 ;;
    --nav-vx-sign)
      [ $# -ge 2 ] || { echo "[错误] $1 需要 -1 或 1"; exit 2; }
      [ "$2" = "-1" ] || [ "$2" = "1" ] || { echo "[错误] --nav-vx-sign 只接受 -1 或 1"; exit 2; }
      NAV_VX_SIGN="$2"; shift 2; continue ;;
    --nav-vx-sign=*)
      NAV_VX_SIGN="${1#*=}"
      [ "$NAV_VX_SIGN" = "-1" ] || [ "$NAV_VX_SIGN" = "1" ] || { echo "[错误] --nav-vx-sign 只接受 -1 或 1"; exit 2; }
      shift; continue ;;
    --nav-max-vx)
      [ $# -ge 2 ] || { echo "[错误] $1 需要速度上限（m/s）"; exit 2; }
      NAV_MAX_VX="$2"; shift 2; continue ;;
    --nav-max-vy)
      [ $# -ge 2 ] || { echo "[错误] $1 需要横移速度上限（m/s）"; exit 2; }
      NAV_MAX_VY="$2"; shift 2; continue ;;
    --nav-max-vy=*) NAV_MAX_VY="${1#*=}" ;;
    --nav-rotate)  NAV_ROTATE=1 ;;
    --nav-max-wz)
      [ $# -ge 2 ] || { echo "[错误] $1 需要角速度上限（rad/s）"; exit 2; }
      NAV_MAX_WZ="$2"; shift 2; continue ;;
    --foxglove)    USE_FOXGLOVE=1 ;;
    --no-camera)   USE_CAMERA=0 ;;
    --no-serial)   USE_SERIAL=0 ;;
    --check)       CHECK_ONLY=1 ;;
    -h|--help)     sed -n '3,54p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *)             EXTRA+=("$1") ;;
  esac
  shift
done

# 地图文件夹归一化（相对项目根 / 13.2 目录）；未显式 --map 时默认地图跟随文件夹
case "$MAPS_DIR" in
  /*) ;;
  *)  if [ -d "$ROOT/$MAPS_DIR" ]; then MAPS_DIR="$ROOT/$MAPS_DIR"; else MAPS_DIR="$DIR/$MAPS_DIR"; fi ;;
esac
[ "$MAP_FILE_SET" -eq 0 ] && MAP_FILE="$MAPS_DIR/my_map.yaml"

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
VIZ_PID=""; FG_PID=""
cleanup() {
  # 先停掉 PlotJuggler 的数据流（保留窗口和页签，不杀用户开的 PlotJuggler）
  if [ "${PJ_ACTIVE:-0}" -eq 1 ]; then
    timeout 3 /usr/bin/python3 "$DIR/pj_connect.py" --ws-port "$PJ_WS_PORT" --stop --keep-tabs >/dev/null 2>&1 || true
  fi
  [ -n "$VIZ_PID" ] && kill "$VIZ_PID" 2>/dev/null
  [ -n "$FG_PID" ]  && kill "$FG_PID"  2>/dev/null
  # 等它们自己收尾，但最多 3 秒：Electron 之类偶尔不响应 SIGTERM，
  # 原来的 `wait` 会把终端一直卡住（表现就是 Ctrl+C 退不掉）。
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

# =============================================================================
sec "0. 前置检查"
MISS=0

if [ ! -x "$BIN" ]; then
  bad "未找到可执行文件 $BIN"
  warn "首次使用请先编译：make -C build sentry_noros -j\$(nproc)"
  if ! make -C build sentry_noros -j"$(nproc)" 2>&1 | tail -3; then
    bad "编译失败，无法继续"; exit 2
  fi
else
  ok "哨兵程序: build/sentry_noros"
fi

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
# 调参文件：可视化服务（tune132_bridge.py）与 C++（--control=）必须共用同一份；
# 13.2 每次启动都固定 frame_mode=omni（42 B 'S','Y'），避免上次联调留下的 merged/legacy
# 导致本次仍发旧帧；运行中若确需回退，仍可在 tune.html 临时改 frame_mode。
/usr/bin/python3 - "$RUN/control.json" <<'PY'
import json, sys
p = sys.argv[1]
try:
    with open(p, "r", encoding="utf-8") as f:
        c = json.load(f)
    if not isinstance(c, dict):
        c = {}
except Exception:
    c = {}
c["frame_mode"] = "omni"
with open(p, "w", encoding="utf-8") as f:
    json.dump(c, f, ensure_ascii=False, indent=2)
    f.write("\n")
PY

# =============================================================================
sec "1. 相机"
CAM_DEV=""
for f in /sys/bus/usb/devices/*/idVendor; do
  [ "$(cat "$f" 2>/dev/null)" = "2bdf" ] && CAM_DEV=$(dirname "$f")
done
if [ "$USE_CAMERA" -eq 0 ]; then
  info "--no-camera：跳过相机，使用黑图占位（链路与画布照常工作）"
else
  if [ -z "$CAM_DEV" ]; then
    bad "未枚举到海康相机(VID 2bdf) → 将自动降级为黑图，不影响其他功能"
    warn "检查：USB3 线插在蓝色口、dmesg | tail 看是否有枚举失败"
  else
    ok "海康相机在总线上: $(basename "$CAM_DEV")"
    USB_SPEED=$(cat "$CAM_DEV/speed" 2>/dev/null || true)
    USB_VER=$(cat "$CAM_DEV/version" 2>/dev/null || true)
    USB_PROD=$(cat "$CAM_DEV/product" 2>/dev/null || true)
    [ -n "$USB_PROD" ] && info "型号: $USB_PROD"
    case "$USB_SPEED" in
      20000) ok "USB 协商速率: 20000 Mbps（USB 3.2 Gen2x2 20Gbps，bcdUSB ${USB_VER:-?}）" ;;
      10000) ok "USB 协商速率: 10000 Mbps（USB 3.2 Gen2 / 3.1 10Gbps，bcdUSB ${USB_VER:-?}）" ;;
      5000)  ok "USB 协商速率: 5000 Mbps（USB 3.2 Gen1 / 3.0 5Gbps，bcdUSB ${USB_VER:-?}）" ;;
      480)   bad "USB 协商速率: 480 Mbps（USB 2.0！带宽上限约 40 MB/s，3072x2048 会严重丢帧）"
             warn "换 USB3 口 / USB3 线 / USB3.0+ 转接板（USB-C 转接板必须是 3.0/3.2，2.0 转接板会锁 480Mbps）" ;;
      "")    warn "读不到 USB 协商速率（sysfs 无 speed）" ;;
      *)     warn "USB 协商速率: $USB_SPEED Mbps（bcdUSB ${USB_VER:-?}）" ;;
    esac
    CHAIN=""; P=$(readlink -f "$CAM_DEV" 2>/dev/null || true)
    for _ in 1 2 3 4; do
      [ -z "$P" ] && break
      P=$(dirname "$P"); NM=$(basename "$P")
      SP=$(cat "$P/speed" 2>/dev/null || true)
      [ -n "$SP" ] && CHAIN="$CHAIN <- $NM(${SP}Mbps)"
      case "$NM" in usb*) break ;; esac
    done
    [ -n "$CHAIN" ] && info "USB 链路: $(basename "$CAM_DEV")(${USB_SPEED:-?}Mbps)$CHAIN"
    if [ -d /dev/bus/usb ]; then
      ok "usbfs 已挂载，SDK 可访问"
    else
      bad "/dev/bus/usb 不存在 → SDK 会报 0x80000006，自动降级为黑图"
      warn "容器/沙箱环境常见；实机请确认 usbfs 已挂载"
    fi
  fi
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
  [ -n "$PORT_OVERRIDE" ] && info "串口来自 --com-port 覆盖（配置里是 $(CFG_GET com_port)）"
  if [ ! -e "$PORT" ]; then
    bad "$PORT 不存在 → 自动降级为虚拟云台"
    warn "udev 规则见 readme；或用 /dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"
  else
    ok "串口存在: $PORT"
    for p in /proc/[0-9]*; do
      if ls -l "$p/fd" 2>/dev/null | grep -q "$PORT"; then
        warn "$(basename "$p") 正在占用 $PORT（可能是上次残留），将尝试结束"
        kill "$(basename "$p")" 2>/dev/null
      fi
    done
    if [ -r "$PORT" ] && [ -w "$PORT" ]; then
      ok "读写权限正常"
    else
      bad "无读写权限 → 需 chmod 666 或加入 dialout 组"
    fi
    BAUDRATE=$(stty -F "$PORT" -a 2>/dev/null | grep -o 'speed [0-9]*' | awk '{print $2}')
    [ -n "$BAUDRATE" ] && info "当前波特率: $BAUDRATE（io::Gimbal 不设波特率，取决于串口库默认值）"
  fi
fi

# =============================================================================
sec "3. 模型与依赖"
YOLO_NAME=$(CFG_GET yolo_name)
MODEL=$(CFG_GET yolo11_model_path)
[ -z "$MODEL" ] && MODEL=$(CFG_GET model)
DEV=$(CFG_GET device)
CAM=$(CFG_GET camera_name)
info "配置项: yolo=$YOLO_NAME  camera=$CAM  device=$DEV"
# 标定指纹：切配置时一眼确认用的是哪套内参/外参（配错会系统性偏移，但不报错）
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
[ "$CFG_BASE" != "sentry" ] && info "切换了配置：./New_Start/06_sentry_foxglove/cfg_diff.py --check $CFG_BASE 可核对差异"
if [ -n "$MODEL" ]; then
  MODEL_OK=0
  for cand in "$ROOT/$MODEL" "$ROOT/assets/$MODEL" "$ROOT/tasks/auto_aim/$MODEL"; do
    [ -f "$cand" ] && { ok "模型: ${cand#$ROOT/}"; MODEL_OK=1; break; }
  done
  [ "$MODEL_OK" -eq 0 ] && { bad "模型文件缺失: $MODEL → YOLO 初始化会失败"; MISS=1; }
else
  warn "配置里没有 yolo11_model_path，跳过模型检查"
fi
/usr/bin/python3 -c "import yaml" 2>/dev/null && ok "Python PyYAML 可用" || bad "PyYAML 缺失 → 无法生成运行配置"
/usr/bin/python3 -c "import numpy" 2>/dev/null && ok "Python numpy 可用" || warn "numpy 缺失（可视化不强依赖）"

# =============================================================================
sec "4. 端口与显示"
port_busy() { (ss -ltnu 2>/dev/null || netstat -ltnu 2>/dev/null) | grep -q ":$1 "; }
# 打印占用者的 cgroup：用来区分「自家残留的 foxglove_sentry.py」和
# 「别人的进程（实测 VS Code 会占 8765）」，后者不能杀也杀不掉。
port_holder() { ss -ltnpe 2>/dev/null | grep ":$1 " | sed -n 's/.*cgroup:\([^ ]*\).*/\1/p' | head -1; }

if [ "$USE_FOXGLOVE" -eq 1 ]; then
  if port_busy $WS_PORT; then
    warn "端口 $WS_PORT 已被占用，先尝试清理上次残留的可视化服务"
    pkill -f tune132_bridge.py 2>/dev/null
    pkill -f foxglove_sentry.py 2>/dev/null
    sleep 1
  fi

  if port_busy $WS_PORT; then
    holder="$(port_holder $WS_PORT)"
    if [ "$WS_PORT_AUTO" -eq 1 ]; then
      bad "端口 $WS_PORT 仍被占用（不是本脚本的进程，不能杀）${holder:+；占用者 cgroup: $holder}"
      for p in $(seq $((WS_PORT + 1)) $((WS_PORT + 10))); do
        port_busy "$p" || { WS_PORT="$p"; break; }
      done
      if port_busy "$WS_PORT"; then
        bad "$WS_PORT 附近 10 个端口都被占用 → 用 --ws-port 指定一个空闲端口"
      else
        warn "已自动改用 $WS_PORT。Foxglove 里必须连 ws://127.0.0.1:$WS_PORT（不是 8765）"
      fi
    else
      bad "端口 $WS_PORT 被占用（--ws-port 指定，不自动顺延）${holder:+；cgroup: $holder}"
    fi
  else
    ok "可视化端口 $WS_PORT 空闲"
  fi
else
  info "--no-foxglove：跳过可视化"
fi
# 记下实际端口，ws_probe.py 默认读它（否则端口顺延后探针会连错地方）
printf '%s\n' "$WS_PORT" > "$RUN/ws_port" 2>/dev/null || true
info "哨兵 UDP: $PLOT_PORT(JSON) / $IMG_PORT(原图) / $ANN_PORT(标注图)"

# ---- PlotJuggler 4 适配：专用 WS 端口 + 是否启动 ----
PJ_BIN="$(command -v plotjuggler4 2>/dev/null || true)"
if [ -z "$PJ_BIN" ] && [ -x "$HOME/.local/bin/plotjuggler4" ]; then
  PJ_BIN="$HOME/.local/bin/plotjuggler4"
fi
if [ "$USE_FOXGLOVE" -eq 1 ] && [ "$USE_PJ" -ne 2 ]; then
  if port_busy "$PJ_WS_PORT"; then
    if [ "$PJ_WS_PORT_AUTO" -eq 1 ]; then
      for p in $(seq $((PJ_WS_PORT + 1)) $((PJ_WS_PORT + 10))); do
        port_busy "$p" || { PJ_WS_PORT="$p"; break; }
      done
    fi
    if port_busy "$PJ_WS_PORT"; then
      warn "PlotJuggler 端口 $PJ_WS_PORT 被占用 → 用 --pj-ws-port 指定空闲端口"
    fi
  fi
  printf '%s\n' "$PJ_WS_PORT" > "$RUN/pj_ws_port" 2>/dev/null || true
  info "PlotJuggler 专用 WS: ws://127.0.0.1:$PJ_WS_PORT（只发 /sentry/raw，10Hz 数值字段）"
  if [ "$USE_PJ" -eq 0 ]; then
    if [ -n "$PJ_BIN" ] && [ -t 0 ] && [ "$CHECK_ONLY" -eq 0 ]; then
      printf '  %s启动 PlotJuggler 4 并自动连接（6 个曲线页签）？[y/N] %s' "$D" "$N"
      read -r -t 15 _ans || _ans=""
      case "${_ans:-}" in
        y|Y|yes|YES) USE_PJ=1 ;;
        *) USE_PJ=2 ;;
      esac
    else
      USE_PJ=2
    fi
  fi
  if [ "$USE_PJ" -eq 1 ] && [ -z "$PJ_BIN" ]; then
    warn "找不到 plotjuggler4（~/.local/bin/plotjuggler4），无法启动 PlotJuggler"
    USE_PJ=2
  fi
  if [ "$USE_PJ" -eq 1 ] && [ -z "${DISPLAY:-}" ] && [ -z "${WAYLAND_DISPLAY:-}" ]; then
    warn "无 DISPLAY / WAYLAND_DISPLAY：PlotJuggler 窗口无法自动启动（已有实例仍可连接）"
  fi
else
  [ "$USE_PJ" -ne 2 ] && USE_PJ=2
fi

if [ -n "${DISPLAY:-}" ]; then
  ok "DISPLAY=$DISPLAY"
else
  warn "无 DISPLAY → 不打开 Foxglove 窗口，只提供服务（可远程用浏览器/另一台机器连）"
fi
if command -v foxglove-studio >/dev/null 2>&1; then
  ok "foxglove-studio 已安装"
  FG_BIN=foxglove-studio
else
  warn "未安装 foxglove-studio，只起 WebSocket 服务"
  FG_BIN=""
fi

# =============================================================================
sec "5. 生成运行配置"
OV_ARGS=()
if [ -f "$RUN/startup_overrides.yaml" ]; then
  OV_ARGS+=(--overrides "$RUN/startup_overrides.yaml")
  info "发现启动项覆盖: ${RUN#$ROOT/}/startup_overrides.yaml（合并进运行 yaml，本次启动生效）"
fi
if /usr/bin/python3 "$DIR/gen_config.py" -c "$CFG_SRC" -o "$CFG_RUN" ${OV_ARGS[@]+"${OV_ARGS[@]}"} ${GEN_ARGS[@]+"${GEN_ARGS[@]}"} 2>&1 | sed 's/^/  /'; then
  ok "运行配置: ${CFG_RUN#$ROOT/}"
else
  bad "配置生成失败，直接使用原配置（device 可能仍是 GPU）"
  CFG_RUN="$CFG_SRC"
fi

# 布局必须每次现生成：Image 面板配置在早期版本写成 {"imageMode": "image"}，
# 而 Foxglove 2.42 读的是 config.imageMode.imageTopic，会一直白屏。
# 生成到 DIR/layout.json，导入时认这个路径就行。
sec "5b. 生成 Foxglove 布局"
if /usr/bin/python3 "$DIR/make_layout.py" -o "$DIR/Youhua.json" > "$RUN/layout.log" 2>&1; then
  cp -f "$DIR/Youhua.json" "$DIR/layout.json" 2>/dev/null || true
  ok "布局: ${DIR#$ROOT/}/Youhua.json（Layouts → Import from file；含相机 Plot!cam / RawMessages!cam）"
else
  warn "布局生成失败（不影响出图），详见 ${RUN#$ROOT/}/layout.log"
fi

# 雷达只探测不阻断：网线没插/雷达没上电时视觉部分照常跑，只是雷达面板空着。
sec "5c. 雷达（Livox Mid-360S）"
if [ "$USE_LIDAR" -eq 1 ]; then
  PROBE_ARGS=(--probe 3)
  [ -n "$LIDAR_IP" ] && PROBE_ARGS+=(--lidar "$LIDAR_IP")
  [ -n "$LIDAR_HOST" ] && PROBE_ARGS+=(--host "$LIDAR_HOST")
  if /usr/bin/python3 "$DIR/livox_mid360.py" "${PROBE_ARGS[@]}" 2>&1 | sed 's/^/  /'; then
    ok "雷达在线（点云 56301 / 高度带 ${Z_MIN}~${Z_MAX} m / 净空 ${CLEARANCE} m）"
  else
    warn "未发现雷达 —— 网线/网段/防火墙检查一下；视觉与串口不受影响"
    warn "  雷达默认 192.168.1.1 网段，本机有线网卡要设在同网段（示例 192.168.1.50/24）"
    warn "  确认没有 Livox Viewer / 其它驱动占着 56000/56101/56301"
  fi
  if [ "$USE_MAP" -eq 1 ]; then
    if [ -f "$MAP_FILE" ] || [ -f "$ROOT/$MAP_FILE" ]; then
      info "预建地图：${MAP_FILE}${MAP_POSE:+（初值 $MAP_POSE）} → 静态地图定位（goal 用该 yaml 的 map 坐标系；地图文件夹 $MAPS_DIR）"
    else
      warn "预建地图不存在：$MAP_FILE → 退回在线建图（找不到就检查路径或加 --no-map）"
    fi
  else
    info "地图：不用地图（--no-map）→ 一直扫描：只持续采集并推送实时点云，不建图/不定位/不导航"
  fi
  [ "$GOAL_PORT" -gt 0 ] && info "目的地：3D!map 双击地面，或 echo '{\"x\":1.5,\"y\":0}' | nc -u -w0 127.0.0.1 $GOAL_PORT"
  [ "$GOAL_PORT" -gt 0 ] && info "手动点动：echo '{\"vx\":0.25,\"vy\":0,\"wz\":0,\"ttl_ms\":400}' | nc -u -w0 127.0.0.1 $GOAL_PORT（停发即停，ttl 上限 3 s）"
  [ "$GOAL_PORT" -gt 0 ] && info "定点移动：/usr/bin/python3 ${DIR#$ROOT/}/go.py 1.5 -0.4（--tour 走多点，--stop 停车）"
  if [ "$USE_NAV_SEND" -eq 1 ] && { [ "$NAV_PORT" -gt 0 ] || [ -n "$NAV_SERIAL" ]; }; then
    info "导航速度：vx≤${NAV_MAX_VX} vy≤${NAV_MAX_VY} m/s，wz≤${NAV_MAX_WZ} rad/s；下发 vx 符号 ${NAV_VX_SIGN}（-1=前后反发，vy 不变）"
    if [ "$NAV_ROTATE" -eq 1 ]; then
      info "  运动选项：车体朝向（大 yaw）默认不固定（--nav-rotate → 差速转向 vy=0）；运行中可在 tune.html 的 nav_fix_yaw 热切"
    else
      info "  运动选项：车体朝向（大 yaw）默认固定（全向平移 wz=0）；运行中可在 tune.html 的 nav_fix_yaw 热切（control.json 有值时以它为准）"
    fi
    if [ -n "$NAV_SERIAL" ]; then
      info "  直发底盘 $NAV_SERIAL：shaobing rm_serial 59 B 帧头 0xA5（linear_x@45 / linear_y@49 ×8，angular_z=-wz×8，115200 8N1）"
    fi
    if [ "$NAV_PORT" -gt 0 ]; then
      info "  → C++ UDP 127.0.0.1:$NAV_PORT → /dev/gimbal 42 B 'S','Y' 全向合并帧（frame_mode=omni；未改电控可回退 merged/legacy）"
    fi
  else
    warn "底盘下发已关闭（--no-nav-send 或 --nav-port 0 且 --nav-serial 为空）：只显示建议速度，底盘不会动"
  fi
else
  info "已关闭（--no-lidar），等价功能6"
fi

if [ "$CHECK_ONLY" -eq 1 ]; then
  printf '\n%s自检完成（未启动）。%s\n' "$D" "$N"
  exit 0
fi

# =============================================================================
sec "6. 启动可视化服务"
if [ "$USE_FOXGLOVE" -eq 1 ]; then
  if [ "$USE_LIDAR" -eq 1 ]; then
    LIDAR_ARGS+=(--lidar)
  else
    LIDAR_ARGS+=(--no-lidar)
  fi
  # 地图文件夹传给可视化服务（运行中 tune.html 可在该目录下选地图导入，也可改文件夹）
  LIDAR_ARGS+=(--maps-dir "$MAPS_DIR")
  # --no-map 改为一直扫描模式：不建图/不定位/不导航，只持续推送实时点云
  [ "$USE_MAP" -eq 0 ] && LIDAR_ARGS+=(--scan-only)
  # 预建地图：加载后只做静态地图定位/导航（不写栅格）；找不到文件则跳过退回在线建图
  if [ "$USE_MAP" -eq 1 ]; then
    MAP_PATH="$MAP_FILE"
    case "$MAP_PATH" in
      /*) ;;
      *)  if [ -f "$ROOT/$MAP_PATH" ]; then MAP_PATH="$ROOT/$MAP_PATH"; else MAP_PATH="$DIR/$MAP_PATH"; fi ;;
    esac
    if [ -f "$MAP_PATH" ]; then
      LIDAR_ARGS+=(--map "$MAP_PATH")
      [ -n "$MAP_POSE" ] && LIDAR_ARGS+=(--map-pose "$MAP_POSE")
    fi
  fi
  # 导航下发参数只给可视化服务：它把 vx/vy/w 发给 C++，由 C++ 写串口
  LIDAR_ARGS+=(--nav-port "$NAV_PORT" --nav-max-vx "$NAV_MAX_VX" --nav-max-vy "$NAV_MAX_VY" --nav-max-wz "$NAV_MAX_WZ")
  # 默认只走 C++ 42 B 'S','Y'；显式 --nav-serial /dev/xxx 才额外直发 59 B
  LIDAR_ARGS+=(--nav-vx-sign "$NAV_VX_SIGN" --nav-serial "$NAV_SERIAL")
  [ "$NAV_ROTATE" -eq 1 ] && LIDAR_ARGS+=(--nav-rotate)
  [ "$USE_NAV_SEND" -eq 0 ] && LIDAR_ARGS+=(--no-nav-send)
  PJ_ARGS=()
  [ "$USE_PJ" -eq 1 ] && PJ_ARGS+=(--pj-ws-port "$PJ_WS_PORT")
  /usr/bin/python3 "$VIZ" --ws-port "$WS_PORT" --plot-port "$PLOT_PORT" \
      --img-port "$IMG_PORT" --ann-port "$ANN_PORT" \
      --control "$RUN/control.json" --config "$CFG_RUN" \
      "${PJ_ARGS[@]+"${PJ_ARGS[@]}"}" \
      "${LIDAR_ARGS[@]}" > "$RUN/viz.log" 2>&1 &
  VIZ_PID=$!
  for _ in $(seq 1 30); do
    port_busy $WS_PORT && break
    sleep 0.2
  done
  if port_busy $WS_PORT; then
    ok "可视化服务已就绪 ws://127.0.0.1:$WS_PORT (pid $VIZ_PID)"
    info "HTML 查看器（相机传输面板）: ${DIR#$ROOT/}/viewer.html?ws=ws://127.0.0.1:$WS_PORT"
    info "全参数调参页面: ${DIR#$ROOT/}/tune.html?ws=ws://127.0.0.1:$WS_PORT"
  else
    bad "可视化服务启动失败，日志尾部："
    tail -5 "$RUN/viz.log" | sed 's/^/      /'
    VIZ_PID=""
  fi
else
  info "跳过"
fi

sec "7. 启动哨兵"
ARGS=("$CFG_RUN")
# 必须与可视化服务写的是同一份 control.json，否则调参写了 C++ 读不到
ARGS+=("--control=$RUN/control.json")
[ "$USE_CAMERA" -eq 0 ] && ARGS+=(--no-camera)
[ "$USE_SERIAL" -eq 0 ] && ARGS+=(--no-serial)
# ⚠ 机器可读：C++ 的 cv::CommandLineParser 只认 --key=value，空格写法会把值丢成 0
if [ "$USE_NAV_SEND" -eq 1 ] && [ "$USE_LIDAR" -eq 1 ] && [ "$NAV_PORT" -gt 0 ]; then
  ARGS+=("--nav-port=$NAV_PORT")
else
  ARGS+=("--nav-port=0")
fi
[ ${#EXTRA[@]} -gt 0 ] && ARGS+=("${EXTRA[@]}")

if [ "$USE_FOXGLOVE" -eq 1 ] && [ -n "${DISPLAY:-}" ] && [ -n "$FG_BIN" ]; then
  # 等哨兵先产生第一帧，界面打开即有数据。
  # exec 让 foxglove-studio 顶替这个子 shell，否则 $FG_PID 只是外层 shell，
  # kill 它杀不掉真正的 Electron 进程（窗口会一直留着）。
  ( sleep 2; exec "$FG_BIN" > "$RUN/foxglove.log" 2>&1 ) &
  FG_PID=$!
  info "2 秒后打开 Foxglove；数据源 ws://127.0.0.1:$WS_PORT，布局 ${DIR#$ROOT/}/layout.json"
fi

if [ "$USE_PJ" -eq 1 ]; then
  # 后台连接：--launch 时若 PlotJuggler 没开就启动它；等哨兵出第一帧 /sentry/raw 后建 6 个页签
  ( /usr/bin/python3 "$DIR/pj_connect.py" --ws-port "$PJ_WS_PORT" --launch ) > "$RUN/pj.log" 2>&1 &
  PJ_ACTIVE=1
fi

printf '\n  %s连接：ws://127.0.0.1:%s%s\n' "$D" "$WS_PORT" "$N"
printf '  %s布局：%s/Youhua.json（Layouts → Import from file）%s\n' "$D" "${DIR#$ROOT/}" "$N"
printf '  %s查看器：file://%s/viewer.html?ws=ws://127.0.0.1:%s（相机传输面板在左侧卡片）%s\n' "$D" "$DIR" "$WS_PORT" "$N"
printf '  %s调参：file://%s/tune.html?ws=ws://127.0.0.1:%s（37 项 control + 30 项 yaml 热覆盖 + 启动项 + 卡尔曼预测）%s\n' "$D" "$DIR" "$WS_PORT" "$N"
if [ "$USE_PJ" -eq 1 ]; then
  printf '  %sPlotJuggler：ws://127.0.0.1:%s（6 个曲线页签；日志 %s/pj.log；也可单独跑 pj_connect.py --status）%s\n' "$D" "$PJ_WS_PORT" "${RUN#$ROOT/}" "$N"
else
  printf '  %sPlotJuggler：未启动（需要时随时跑 /usr/bin/python3 %s/pj_connect.py --launch，或下次加 --plotjuggler）%s\n' "$D" "${DIR#$ROOT/}" "$N"
fi
printf '  %s命令：build/sentry_noros %s%s\n' "$D" "${ARGS[*]}" "$N"
printf '  %s退出：Ctrl+C%s\n\n' "$D" "$N"

"$BIN" "${ARGS[@]}"
RC=$?

cleanup
exit $RC
