#!/usr/bin/env bash
# =============================================================================
# sp_vision_25 启动器：应用层(src) + 功能层(tasks) 统一入口
#
#   ./启动/run.sh list                     列出应用层程序与功能层驱动，附就绪状态
#   ./启动/run.sh check                    环境自检（硬件 / 构建 / 配置 / 依赖）
#   ./启动/run.sh build [target ...]       编译；不给 target 则全量
#   ./启动/run.sh app  <name> [选项]       运行应用层（src/*.cpp）
#   ./启动/run.sh task <name> [选项]       运行功能层驱动（tests/*.cpp）
#
# 选项：
#   --config=PATH   指定 yaml；写 configs/x.yaml 时会自动映射到 build/cpu_cfg/x.yaml
#   --force         缺硬件 / 缺配置键时仍然启动（默认拒绝，避免无意义卡死）
#   --  arg ...     其后的参数原样透传给程序
#
# 约定：脚本自行 cd 到项目根目录，因为 configs/ 与 assets/ 都是相对路径。
# =============================================================================
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="${SPV_ROOT:-$(cd "$HERE/.." && pwd)}"
BUILD="$ROOT/build"
CPUCFG="$BUILD/cpu_cfg"

# 同名库防护：大华 MVviewer 会把自己的 SDK 目录塞进 LD_LIBRARY_PATH 最前面，
# 而它的 libMVSDK.so 与迈德威视同名、却没有 CameraSetAeState → symbol lookup error。
# 现工程已改为「海康专用构建」（默认不编迈德威视，二进制里没有 libMVSDK.so），
# 这里只做兜底：把残留的大华路径从 LD_LIBRARY_PATH 里剔掉。
#
# ⚠ 不要前置 io/hikrobot/lib/amd64：该目录只有 libMvCameraControl.so，
#   缺配套传输层 libMvUsb3vTL.so，SDK 会返回 0x80000006，相机永远打不开。
#   海康库走 /opt/MVS/lib/64（已注册到 ldconfig，无需额外指定）。
_sp_strip_dahua() {
  local IFS=: out=() p
  for p in ${LD_LIBRARY_PATH:-}; do
    [ "${p#*DahuaTech}" = "$p" ] && out+=("$p")
  done
  LD_LIBRARY_PATH="${out[*]}"
  export LD_LIBRARY_PATH
}
_sp_strip_dahua

if [ -t 1 ]; then
  R=$'\033[31m'; G=$'\033[32m'; Y=$'\033[33m'; B=$'\033[36m'; D=$'\033[2m'; N=$'\033[0m'
else
  R=; G=; Y=; B=; D=; N=
fi
ok()   { printf '%s %s\n' "${G}[ok]${N}" "$*"; }
bad()  { printf '%s %s\n' "${R}[!!]${N}" "$*"; }
warn() { printf '%s %s\n' "${Y}[??]${N}" "$*"; }
info() { printf '%s %s\n' "${B}[..]${N}" "$*"; }
hr()   { printf '%s\n' "------------------------------------------------------------"; }

# ----------------------------------------------------------------------------
# 应用层登记表：名字 -> 需要的 IO / 说明 / 默认配置
#   cam=工业相机(海康/MindVision)  can=SocketCAN 串口下位机  serial=MicroUSB 虚拟串口云台
# ----------------------------------------------------------------------------
declare -A APP_IO APP_DESC APP_CFG
app_reg() { APP_IO[$1]="$2"; APP_DESC[$1]="$3"; APP_CFG[$1]="$4"; }

app_reg standard            "cam can"    "步兵自瞄：CBoard+CAN，Aimer/Shooter 分段决策"      configs/standard3.yaml
app_reg mt_standard         "cam can"    "步兵自瞄：多线程检测版（CommandGener 500Hz 发指令）" configs/standard3.yaml
app_reg standard_mpc        "cam serial" "步兵自瞄：MicroUSB 串口 + Planner 轨迹规划"        configs/standard3.yaml
app_reg auto_aim_debug_mpc  "cam serial" "自瞄调试：规划器 + 重投影窗口 + plot 曲线"          configs/standard3.yaml
app_reg mt_auto_aim_debug   "cam can"    "自瞄调试：多线程检测，plot 字段最全（25+ 键）"      configs/sentry.yaml
app_reg auto_buff_debug     "cam can"    "打符调试：Ceres 拟合弹道，CAN"                     configs/standard3.yaml
app_reg auto_buff_debug_mpc "cam serial" "打符调试：MicroUSB 串口"                           configs/standard3.yaml
app_reg uav                 "cam can"    "无人机自瞄（额外读 ft_angle）"                      configs/uav.yaml
app_reg uav_debug           "cam can"    "无人机自瞄调试"                                    configs/uav.yaml

# 需要 ROS2 + sp_msgs 才会被 CMake 编译出来，本机通常没有
ROS_APPS="sentry sentry_bp sentry_debug sentry_multithread"

# ----------------------------------------------------------------------------
# 小工具
# ----------------------------------------------------------------------------
parse_opts() {
  CFG_OVERRIDE=""; FORCE=0; EXTRA=()
  while [ $# -gt 0 ]; do
    case "$1" in
      --config=*) CFG_OVERRIDE="${1#*=}"; shift ;;
      --config)   CFG_OVERRIDE="${2:-}";  shift 2 ;;
      --force|-f) FORCE=1;                shift ;;
      --)         shift; EXTRA+=("$@"); break ;;
      *)          EXTRA+=("$1"); shift ;;
    esac
  done
}

abspath() { case "$1" in /*) printf '%s' "$1" ;; *) printf '%s/%s' "$ROOT" "$1" ;; esac; }

# configs/x.yaml -> build/cpu_cfg/x.yaml（已做 GPU->CPU 降级）
pick_cfg() {
  local want="${1:-}" b
  [ -n "$want" ] || { printf ''; return 0; }
  case "$want" in
    configs/*)
      b="${want#configs/}"
      if [ -f "$CPUCFG/$b" ]; then printf 'build/cpu_cfg/%s' "$b"; return 0; fi ;;
  esac
  printf '%s' "$want"
}

# 每次启动前刷新 build/cpu_cfg，避免用到旧版本配置（缺键的坑多半来自这里）
prepare_cfgs() {
  mkdir -p "$CPUCFG" || return 1
  local f b
  for f in "$ROOT"/configs/*.yaml; do
    [ -f "$f" ] || continue
    b="$(basename "$f")"
    if [ -d /dev/dri ]; then
      cp -f "$f" "$CPUCFG/$b"
    else
      sed 's/^device:[[:space:]]*GPU/device: CPU/' "$f" > "$CPUCFG/$b"
    fi
  done
}

with_extra() { [ ${#EXTRA[@]} -gt 0 ] && printf '%s' "${EXTRA[*]}"; return 0; }

has_positional() {
  local a
  for a in ${EXTRA[@]+"${EXTRA[@]}"}; do
    case "$a" in -*) : ;; *) return 0 ;; esac
  done
  return 1
}

# ----------------------------------------------------------------------------
# 硬件探测
# ----------------------------------------------------------------------------
cam_check() {
  local d f v
  for f in /sys/bus/usb/devices/*/idVendor; do
    [ -f "$f" ] || continue
    v="$(cat "$f" 2>/dev/null)"
    [ "$v" = 2bdf ] || continue
    d="$(basename "$(dirname "$f")")"
    break
  done
  if [ -n "${d:-}" ]; then
    if [ -d /dev/bus/usb ]; then
      echo "已发现 $d (2bdf) 且 /dev/bus/usb 可用"; return 0
    fi
    echo "$d (2bdf) 在总线上，但 /dev/bus/usb 未映射 -> SDK 必报 0x80000006"; return 1
  fi
  echo "未发现海康相机(idVendor 2bdf)；或相机被独占"; return 1
}

can_check() {
  local i
  i="$(ip -br link show type can 2>/dev/null | awk '{print $1}' | tr '\n' ' ')"
  [ -n "$i" ] || i="$(ls /sys/class/net 2>/dev/null | grep -E '^can' | tr '\n' ' ')"
  if [ -n "$i" ]; then echo "接口: $i"; return 0; fi
  echo "无 can 接口（USB2CAN 未插，或未 ip link up）"; return 1
}

serial_check() {
  local p=""
  [ -e /dev/gimbal ] && p="/dev/gimbal"
  [ -z "$p" ] && p="$(ls /dev/ttyACM* 2>/dev/null | head -1)"
  [ -z "$p" ] && p="$(ls /dev/ttyUSB* 2>/dev/null | head -1)"
  if [ -n "$p" ]; then echo "设备: $p"; return 0; fi
  echo "无 /dev/gimbal、/dev/ttyACMn（下位机没插或 udev 规则未生效）"; return 1
}

# 打印 IO 检查结果，返回缺失项个数
check_io() {
  local list="$1" k detail miss=0
  for k in $list; do
    case "$k" in
      cam)    if detail="$(cam_check)";    then ok "相机: $detail"; else bad "相机: $detail"; miss=$((miss+1)); fi ;;
      can)    if detail="$(can_check)";    then ok "CAN : $detail"; else bad "CAN : $detail"; miss=$((miss+1)); fi ;;
      serial) if detail="$(serial_check)"; then ok "串口: $detail"; else bad "串口: $detail"; miss=$((miss+1)); fi ;;
      uvc)    if compgen -G "/dev/video*" >/dev/null; then ok "UVC : /dev/video* 就绪"; else bad "UVC : 无 /dev/video*"; miss=$((miss+1)); fi ;;
    esac
  done
  return $miss
}

# ----------------------------------------------------------------------------
# 命令
# ----------------------------------------------------------------------------
usage() {
  cat <<'EOF'
sp_vision_25 启动器

  ./启动/run.sh list                       列出可运行项与就绪状态
  ./启动/run.sh check                      环境自检（硬件/构建/配置/依赖）
  ./启动/run.sh build [target ...]         编译（无参=全量）
  ./启动/run.sh app  <name> [选项]         运行应用层程序（src/）
  ./启动/run.sh task <name> [选项]         运行功能层驱动（tests/）

选项：
  --config=PATH    指定 yaml（configs/x.yaml 自动映射到 build/cpu_cfg/x.yaml）
  --force          缺硬件/缺配置键也启动
  -- arg ...       其后的参数原样透传给程序

例子：
  ./启动/run.sh app auto_aim_debug_mpc                       # 真机：相机 + 串口云台
  ./启动/run.sh app standard --config=configs/standard4.yaml
  ./启动/run.sh task auto_aim_test --end-index=100           # 离线视频跑全链路
  ./启动/run.sh task planner_test_offline --d=4 --w=8        # 只跑规划器
EOF
}

list_apps() {
  hr
  printf '%s\n' "应用层（src/，一个程序 = 一个兵种的一种执行逻辑）"
  hr
  printf '%-22s %-11s %-4s %s\n' "程序" "需要IO" "构建" "说明"
  local n io built
  for n in standard mt_standard standard_mpc auto_aim_debug_mpc mt_auto_aim_debug \
           auto_buff_debug auto_buff_debug_mpc uav uav_debug; do
    io="${APP_IO[$n]:-}"
    if [ -x "$BUILD/$n" ]; then built="ok"; else built="--"; fi
    printf '%-22s %-11s %-4s %s\n' "$n" "$io" "$built" "${APP_DESC[$n]:-}"
  done
}

list_tasks() {
  hr
  printf '%s\n' "功能层驱动（tests/，功能组没有自己的 main，靠这些程序驱动）"
  hr
  printf '%-24s %-11s %-4s %s\n' "程序" "需要IO" "构建" "驱动哪个功能组"
  local n io desc built
  while IFS='|' read -r n io desc; do
    [ -n "$n" ] || continue
    if [ -x "$BUILD/$n" ]; then built="ok"; else built="--"; fi
    printf '%-24s %-11s %-4s %s\n' "$n" "$io" "$built" "$desc"
  done <<'EOF'
auto_aim_test|-|识别+解算+跟踪+决策 全链路（离线视频）
detector_video_test|-|识别器 YOLO/传统（离线视频）
auto_buff_test|-|打符链路（离线视频，需 standard3 配置）
planner_test_offline|-|Planner 决策/规划（纯数学，无需硬件）
camera_test|cam|相机采图
camera_detect_test|cam|相机 + 识别器
camera_thread_test|cam|相机线程 + 对齐
handeye_test|cam|手眼标定
minimum_vision_system|cam can|最小视觉系统
cboard_test|can|CBoard 收发（CAN）
fire_test|serial|开火链路（串口 Gimbal）
gimbal_test|serial|云台串口收发
gimbal_response_test|can|云台阶跃/三角波响应（CAN CBoard）
planner_test|serial|Planner 实车闭环
dm_test|serial|达妙 IMU
usbcamera_test|uvc|USB 摄像头
usbcamera_detect_test|uvc|USB 摄像头 + 识别
multi_usbcamera_test|uvc|多 USB 摄像头
rm_aim_sim_test|-|仿真对抗（无相机）
EOF
}

cmd_list() {
  printf '%s\n' "项目根: $ROOT"
  printf '%s\n' "构建目录: $BUILD $( [ -f "$BUILD/CMakeCache.txt" ] && echo '(已 cmake)' || echo '(未 cmake)')"
  echo
  printf '%s\n' "当前硬件："
  local d
  if d="$(cam_check)";    then ok "相机  $d"; else bad "相机  $d"; fi
  if d="$(can_check)";    then ok "CAN   $d"; else bad "CAN   $d"; fi
  if d="$(serial_check)"; then ok "串口  $d"; else bad "串口  $d"; fi
  if [ -d /dev/dri ];    then ok "GPU   /dev/dri 存在"; else warn "GPU   无 /dev/dri，配置里的 device: GPU 会失败"; fi
  if [ -n "${DISPLAY:-}" ]; then ok "显示  DISPLAY=$DISPLAY"; else warn "显示  无 DISPLAY，cv::imshow 会报错"; fi
  echo
  list_apps
  echo
  printf '%s\n' "未编译（需 ROS2 humble + sp_msgs）: $ROS_APPS"
  echo
  list_tasks
  echo
  printf '%s\n' "提示：本机若无相机/CAN/串口，应用层程序只能编译不能实跑；离线功能层仍可用 task 子命令。"
}

cmd_build() {
  cd "$ROOT" || exit 1
  if [ ! -f "$BUILD/CMakeCache.txt" ]; then
    info "首次配置: cmake -B build"
    cmake -B build || { bad "cmake 配置失败"; exit 1; }
  fi
  local jobs; jobs="$(nproc 2>/dev/null || echo 4)"
  if [ $# -eq 0 ]; then
    info "全量编译 make -j$jobs"
    make -C build -j"$jobs" || { bad "编译失败"; exit 1; }
  else
    info "编译目标: $*"
    make -C build "$@" -j"$jobs" || { bad "编译失败"; exit 1; }
  fi
  ok "编译完成"
}

# 配置键体检：只对能识别的程序做
config_lint() {
  local prog="$1" cfg="$2"
  [ -x /usr/bin/python3 ] || return 0
  /usr/bin/python3 -c "import yaml" 2>/dev/null || return 0
  /usr/bin/python3 "$HERE/check_config.py" --program="$prog" --config="$(abspath "$cfg")"
}

cmd_app() {
  local name="${1:-}"
  [ -n "$name" ] || { bad "用法: run.sh app <程序名> [--config=...]"; list_apps; exit 1; }
  shift
  parse_opts "$@"

  if [ -z "${APP_IO[$name]:-}" ]; then
    bad "未登记的应用层程序: $name"
    list_apps
    exit 1
  fi
  [ -x "$BUILD/$name" ] || { bad "$BUILD/$name 不存在，先编译: ./启动/run.sh build $name"; exit 1; }

  cd "$ROOT" || exit 1
  prepare_cfgs

  local cfg; cfg="$(pick_cfg "${CFG_OVERRIDE:-${APP_CFG[$name]}}")"
  [ -f "$(abspath "$cfg")" ] || { bad "配置文件不存在: $cfg"; exit 1; }

  hr
  printf '%s\n' "启动 $name  (${APP_DESC[$name]})"
  printf '%s\n' "配置   $cfg"
  printf '%s\n' "IO     ${APP_IO[$name]}"
  hr

  local miss=0
  check_io "${APP_IO[$name]}"; miss=$?
  local lint_out=""
  lint_out="$(config_lint "$name" "$cfg" 2>&1)"
  local lint_rc=$?
  if [ $lint_rc -ne 0 ] && [ -n "$lint_out" ]; then
    printf '%s\n' "$lint_out"
  fi

  if { [ "$miss" -ne 0 ] || [ "$lint_rc" -ne 0 ]; } && [ "$FORCE" -eq 0 ]; then
    echo
    local why=()
    [ "$miss" -ne 0 ] && why+=("缺硬件 ${miss} 项")
    [ "$lint_rc" -ne 0 ] && why+=("配置缺必需键")
    bad "预检未通过（${why[*]}），已中止。加 --force 可强行启动。"
    case "${APP_IO[$name]}" in
      *cam*)
        echo "   相机: 容器需 --device=/dev/bus/usb；本机无相机时任何应用层程序都跑不起来" ;;
    esac
    case "${APP_IO[$name]}" in
      *can*)
        echo "   CAN : sudo ip link set can0 down && sudo ip link set can0 up type can bitrate 1000000" ;;
    esac
    case "${APP_IO[$name]}" in
      *serial*)
        echo "   串口: udev 规则建 /dev/gimbal，或插上下位机后确认 /dev/ttyACM0 权限(dialout)" ;;
    esac
    exit 2
  fi
  [ "$miss" -ne 0 ] && warn "缺硬件但 --force 已指定，程序可能卡住或刷警告"

  echo
  info "运行: ./build/$name $cfg $(with_extra)"
  echo
  # 应用层程序把配置声明为位置参数，必须裸传；用 --config-path= 会静默回退到默认值
  "$BUILD/$name" "$cfg" ${EXTRA[@]+"${EXTRA[@]}"}
  exit $?
}

cmd_task() {
  local name="${1:-}"
  [ -n "$name" ] || { bad "用法: run.sh task <程序名> [--config=...]"; list_tasks; exit 1; }
  shift
  parse_opts "$@"

  local bin="$BUILD/$name"
  [ -x "$bin" ] || { bad "$bin 不存在，先编译: ./启动/run.sh build $name"; exit 1; }

  local io="" style="pos" cfg="configs/standard3.yaml" input_default=""
  case "$name" in
    auto_aim_test|auto_buff_test)      style="named"; input_default="assets/demo/demo" ;;
    detector_video_test)               style="named"; input_default="assets/demo/demo.avi" ;;
    rm_aim_sim_test)                   style="named" ;;
    planner_test_offline)              style="pos" ;;
    planner_test)                      style="pos"; io="serial" ;;
    camera_test|handeye_test)          style="named"; io="cam" ;;
    camera_detect_test|camera_thread_test) style="pos"; io="cam" ;;
    cboard_test|gimbal_response_test)   style="pos"; io="can" ;;
    fire_test|gimbal_test)              style="pos"; io="serial" ;;
    minimum_vision_system)             style="pos"; io="cam can" ;;
    usbcamera_test|usbcamera_detect_test|multi_usbcamera_test) style="pos"; io="uvc" ;;
    dm_test)                           style="none"; io="serial" ;;
    *) bad "未登记的测试程序: $name"; list_tasks; exit 1 ;;
  esac

  cd "$ROOT" || exit 1
  prepare_cfgs
  local c; c="$(pick_cfg "${CFG_OVERRIDE:-$cfg}")"

  if [ -n "$io" ]; then
    hr
    printf '%s\n' "启动 $name（功能层驱动）"
    hr
    local m=0
    check_io "$io"; m=$?
    if [ "$m" -ne 0 ] && [ "$FORCE" -eq 0 ]; then
      echo; bad "缺硬件 ${m} 项。加 --force 可强行启动。"
      exit 2
    fi
  fi

  echo
  case "$style" in
    named) set -- --config-path="$c" ;;
    pos)   set -- "$c" ;;
    none)  set -- ;;
  esac

  if [ -n "$input_default" ] && ! has_positional; then
    info "运行: $bin $* ${EXTRA[*]-} $input_default"
    "$bin" "$@" ${EXTRA[@]+"${EXTRA[@]}"} "$input_default"
  else
    info "运行: $bin $* ${EXTRA[*]-}"
    "$bin" "$@" ${EXTRA[@]+"${EXTRA[@]}"}
  fi
  exit $?
}

# ----------------------------------------------------------------------------
cmd="${1:-help}"
[ $# -gt 0 ] && shift
case "$cmd" in
  list|ls)      cmd_list ;;
  check|diag)   exec "$HERE/env_check.sh" "$@" ;;
  build|make)   cmd_build "$@" ;;
  app|run)      cmd_app "$@" ;;
  task|test)    cmd_task "$@" ;;
  help|-h|--help) usage ;;
  *) bad "未知命令: $cmd"; echo; usage; exit 1 ;;
esac
