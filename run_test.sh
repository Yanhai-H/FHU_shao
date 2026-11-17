#!/usr/bin/env bash
# sp_vision_25 测试程序一键启动器
#
# 用法:
#   ./run_test.sh list                 列出全部测试及当前可运行状态
#   ./run_test.sh <name> [额外参数]    运行指定测试
#
# 例:
#   ./run_test.sh auto_aim_test --end-index=50
#   ./run_test.sh planner_test_offline
#
# 注意:
#   1. 必须在项目根目录运行，脚本会自动 cd 过去
#   2. 本机无 Intel GPU，脚本自动把 GPU 配置降级为 CPU 到 build/cpu_cfg/
#   3. OpenCV 参数必须写成 --选项=值，写成 "-e 30" 会被解析器吞掉
#   4. 启动前把项目自带的 MVSDK/MvCameraControl 放到 LD_LIBRARY_PATH 最前，
#      避免系统大华 MVviewer 的同名旧库引发 undefined symbol: CameraSetAeState

set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT" || exit 1

# 关键：系统里装有大华 MVviewer 的同名旧版 libMVSDK.so（不含 CameraSetAeState）。
# 若用户的 LD_LIBRARY_PATH 指向 /lib 或 /opt/DahuaTech，会抢在 RUNPATH 之前加载，
# 导致 symbol lookup error: undefined symbol: CameraSetAeState。
# 这里强制让项目自带的库排在最前。
export LD_LIBRARY_PATH="$ROOT/io/hikrobot/lib/amd64:$ROOT/io/mindvision/lib/amd64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

BUILD=./build
CPU=build/cpu_cfg

mkdir -p "$CPU"
for f in sentry standard3 standard4 ascento mvs; do
  if [ -f "configs/$f.yaml" ]; then
    sed 's/^device: GPU/device: CPU/' "configs/$f.yaml" > "$CPU/$f.yaml"
  fi
done

# 物理连接检测（读 sysfs，不依赖 /dev/bus/usb）
hik_devices() {
  local f base v p prod
  for f in /sys/bus/usb/devices/*/idVendor; do
    [ -f "$f" ] || continue
    v=$(cat "$f" 2>/dev/null)
    base=$(dirname "$f")
    p=$(cat "$base/idProduct" 2>/dev/null)
    prod=$(cat "$base/product" 2>/dev/null)
    case "$v" in
      2bdf) echo "${prod:-Hikrobot} [$v:$p bus$(cat "$base/busnum" 2>/dev/null) dev$(cat "$base/devnum" 2>/dev/null)]" ;;
      *) : ;;
    esac
  done
}

# usbfs 是否可用（SDK 真正打开设备的前提）
usbfs_ok() { [ -d /dev/bus/usb ] && ls /dev/bus/usb 2>/dev/null | grep -q .; }

has_hik_camera() { [ -n "$(hik_devices)" ] && usbfs_ok; }
has_uvc_camera() { compgen -G "/dev/video*" >/dev/null 2>&1; }

cam_diag() {
  local rc=0 devs
  devs=$(hik_devices)
  echo "海康相机诊断"
  echo "--------------------------------------------------"
  if [ -z "$devs" ]; then
    echo "物理连接 : 未发现海康设备 (idVendor 2bdf)"
    echo "          检查 USB 线、供电，或相机是否被别的程序占用"
    rc=1
  else
    echo "物理连接 : 已发现"
    echo "$devs" | sed 's/^/           - /'
  fi

  if usbfs_ok; then
    echo "设备节点 : /dev/bus/usb 可用"
  else
    echo "设备节点 : 不可用（容器未挂载 usbfs，或 /dev 只读）"
    echo "           这是 SDK 报 Not found camera! 的直接原因"
    rc=1
  fi

  if ls /opt/MVS/lib/64/ 2>/dev/null | grep -q MvCameraControl; then
    echo "MVS SDK  : 已安装 (/opt/MVS)"
  else
    echo "MVS SDK  : 未找到 /opt/MVS/lib/64/libMvCameraControl.so"
    rc=1
  fi

  if ldconfig -p 2>/dev/null | grep -q MvCameraControl; then
    echo "动态库   : 已注册到 ldconfig"
  else
    echo "动态库   : 未注册，需 sudo ldconfig（见 改动.md）"
  fi

  local mv="$ROOT/io/mindvision/lib/amd64/libMVSDK.so"
  if [ -f "$mv" ] && nm -D --defined-only "$mv" 2>/dev/null | grep -q CameraSetAeState; then
    echo "MVSDK    : 自带库完整（含 CameraSetAeState）"
  else
    echo "MVSDK    : 自带库缺少 CameraSetAeState"
    rc=1
  fi

  if [ -x "$BUILD/camera_test" ]; then
    local loaded
    loaded=$(ldd "$BUILD/camera_test" 2>/dev/null | awk '/libMVSDK\.so/{print $3}')
    case "$loaded" in
      "$ROOT"*) echo "实际加载 : $loaded （正确）" ;;
      "") : ;;
      *) echo "实际加载 : $loaded （错误，应为本项目自带库）" ; rc=1 ;;
    esac
  fi

  echo "--------------------------------------------------"
  [ $rc -eq 0 ] && echo "结论: 可以调用相机" || echo "结论: 当前无法调用相机"
  return $rc
}
has_serial() {
  compgen -G "/dev/ttyACM*" >/dev/null 2>&1 ||
    compgen -G "/dev/ttyUSB*" >/dev/null 2>&1 ||
    [ -e /dev/gimbal ] || compgen -G "/dev/can*" >/dev/null 2>&1
}

declare -A ARGS=(
  [auto_aim_test]="assets/demo/demo"
  [auto_buff_test]="--config-path=$CPU/standard3.yaml assets/demo/demo"
  [detector_video_test]="--config-path=configs/demo.yaml assets/demo/demo.avi"
  [planner_test_offline]="configs/standard3.yaml"
  [camera_test]="--config-path=configs/camera.yaml"
  [camera_detect_test]="$CPU/sentry.yaml"
  [camera_thread_test]="$CPU/ascento.yaml"
  [handeye_test]="--config-path=configs/handeye.yaml"
  [minimum_vision_system]="$CPU/standard3.yaml"
  [multi_usbcamera_test]="$CPU/sentry.yaml"
  [usbcamera_test]="$CPU/sentry.yaml"
  [usbcamera_detect_test]="$CPU/sentry.yaml"
  [cboard_test]="$CPU/standard3.yaml"
  [dm_test]=""
  [fire_test]="$CPU/standard3.yaml"
  [gimbal_test]="$CPU/standard3.yaml"
  [gimbal_response_test]="$CPU/sentry.yaml"
  [planner_test]="$CPU/standard3.yaml"
)

declare -A NEED=(
  [camera_test]=hik
  [camera_detect_test]=hik
  [camera_thread_test]=hik
  [handeye_test]=hik
  [minimum_vision_system]=hik+serial
  [multi_usbcamera_test]=uvc
  [usbcamera_test]=uvc
  [usbcamera_detect_test]=uvc
  [cboard_test]=serial
  [dm_test]=serial
  [fire_test]=serial
  [gimbal_test]=serial
  [gimbal_response_test]=serial
  [planner_test]=serial
)

declare -A DESC=(
  [auto_aim_test]="自瞄（录制视频）"
  [auto_buff_test]="打符（录制视频）"
  [detector_video_test]="识别器（视频）"
  [planner_test_offline]="规划器（离线仿真）"
  [planner_test]="规划器（实车，需串口）"
  [camera_test]="工业相机"
  [camera_detect_test]="识别器（工业相机）"
  [camera_thread_test]="相机线程"
  [handeye_test]="手眼标定"
  [minimum_vision_system]="最小视觉系统"
  [multi_usbcamera_test]="多USB相机"
  [usbcamera_test]="USB相机"
  [usbcamera_detect_test]="识别器（USB相机）"
  [cboard_test]="C板通信"
  [dm_test]="达妙IMU"
  [fire_test]="开火"
  [gimbal_test]="云台通信"
  [gimbal_response_test]="云台响应"
)

status_of() {
  local n=$1 need=${NEED[$1]:-}
  [ -x "$BUILD/$n" ] || { echo "未编译"; return; }
  case "$need" in
    "") echo "可运行" ;;
    hik) has_hik_camera && echo "可运行" || echo "缺相机" ;;
    uvc) has_uvc_camera && echo "可运行" || echo "缺USB相机" ;;
    serial) has_serial && echo "可运行" || echo "缺串口" ;;
    hik+serial) has_hik_camera && has_serial && echo "可运行" || echo "缺相机/串口" ;;
    *) echo "可运行" ;;
  esac
}

list_tests() {
  echo "测试程序                     状态        说明"
  echo "-------------------------------------------------------------"
  for n in $(printf '%s\n' "${!DESC[@]}" | sort); do
    printf '%-28s %-11s %s\n' "$n" "$(status_of "$n")" "${DESC[$n]}"
  done
  echo
  echo "未编译（需要 ROS2 环境）: publish_test subscribe_test topic_loop_test"
  echo
  local cam_phys="无" cam_use="否"
  [ -n "$(hik_devices)" ] && cam_phys="有"
  has_hik_camera && cam_use="是"
  echo "环境: 海康相机(物理)=$cam_phys 海康相机(可调用)=$cam_use" \
    "USB相机=$(has_uvc_camera && echo 有 || echo 无)" \
    "串口=$(has_serial && echo 有 || echo 无)"
  echo "相机自检: ./run_test.sh camera-check"
}

run_camera() {
  local mode=${1:-camera}
  shift || true

  if ! cam_diag; then
    echo
    echo "无法启动相机测试：请在上面的环境里补齐缺失项后重试。" >&2
    return 2
  fi

  echo
  case "$mode" in
    camera|test) exec ./build/camera_test --config-path=configs/camera.yaml -d "$@" ;;
    detect) exec ./build/camera_detect_test build/cpu_cfg/sentry.yaml "$@" ;;
    thread) exec ./build/camera_thread_test build/cpu_cfg/ascento.yaml "$@" ;;
    handeye) exec ./build/handeye_test --config-path=configs/handeye.yaml -d "$@" ;;
    *)
      echo "未知模式: $mode" >&2
      echo "可选: camera(默认) | detect | thread | handeye" >&2
      return 1
      ;;
  esac
}

if [ "${1:-}" = "camera-check" ]; then
  cam_diag
  exit $?
fi

if [ "${1:-}" = "camera" ]; then
  shift
  run_camera "${1:-camera}" "${@:2}"
  exit $?
fi

if [ $# -eq 0 ] || [ "$1" = "list" ] || [ "$1" = "-h" ] || [ "$1" = "--help" ]; then
  list_tests
  echo
  echo "运行: ./run_test.sh <name> [额外参数]"
  echo "例:   ./run_test.sh auto_aim_test --end-index=50"
  echo
  echo "相机: ./run_test.sh camera-check        自检当前连接的相机"
  echo "      ./run_test.sh camera              采图显示（默认）"
  echo "      ./run_test.sh camera detect       相机 + 识别器"
  echo "      ./run_test.sh camera thread       相机线程"
  exit 0
fi

name=$1
shift

if [ ! -x "$BUILD/$name" ]; then
  echo "错误: 找不到可执行文件 $BUILD/$name" >&2
  echo "先编译: make -C build $name -j\$(nproc)" >&2
  exit 1
fi

need=${NEED[$name]:-}
case "$need" in
  hik) has_hik_camera || echo "警告: 未检测到可访问的海康相机，程序会报 Not found camera!" >&2 ;;
  uvc) has_uvc_camera || echo "警告: 未检测到 /dev/video*，程序会打开失败" >&2 ;;
  serial) has_serial || echo "警告: 未检测到串口设备，程序会打开失败" >&2 ;;
  hik+serial) { has_hik_camera && has_serial; } || echo "警告: 相机或串口缺失" >&2 ;;
esac

# shellcheck disable=SC2086
exec "$BUILD/$name" ${ARGS[$name]:-} "$@"
