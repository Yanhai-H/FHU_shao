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
#   4. 本工程默认是「海康专用构建」：不编迈德威视，二进制里没有 libMVSDK.so，
#      所以系统装的大华 MVviewer（同名库、缺 CameraSetAeState）影响不到它。
#      启动前仍会顺手剔掉 LD_LIBRARY_PATH 里残留的大华路径。
#   5. 海康库不要前置 io/hikrobot/lib/amd64，否则会丢传输层，见下方注释

set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT" || exit 1

# 大华 MVviewer 会做三件事把同名库塞进所有程序的搜索路径：
#   /etc/ld.so.conf.d/MV_SDK.conf、/usr/lib/libMVSDK.so 软链、~/.bashrc 里的
#   export LD_LIBRARY_PATH=/opt/DahuaTech/MVviewer/lib:...
# 而它的 libMVSDK.so 缺 CameraSetAeState，谁加载谁报 symbol lookup error。
#
# 现在工程已改为「海康专用构建」（默认不编迈德威视）：
#   - 二进制 DT_NEEDED 里没有 libMVSDK.so，符号冲突从根上消失
#   - 这里再剔掉残留的大华路径，兼容手工调用 build/ 下其它程序
_sp_strip_dahua() {
  local IFS=: out=() p
  for p in ${LD_LIBRARY_PATH:-}; do
    [ "${p#*DahuaTech}" = "$p" ] && out+=("$p")
  done
  LD_LIBRARY_PATH="${out[*]}"
  export LD_LIBRARY_PATH
}
_sp_strip_dahua
#
# ⚠ 绝对不要把 io/hikrobot/lib/amd64 放进 LD_LIBRARY_PATH。
# 该目录只有 libMvCameraControl.so，没有配套的传输层 libMvUsb3vTL.so；
# 海康 SDK 会按自身所在目录去找传输层插件，找不到就返回
# MV_CC_EnumDevices failed: 0x80000006 (MV_E_RESOURCE)，相机永远打不开。
# 海康库必须走 /opt/MVS/lib/64（已注册到 ldconfig，无需额外指定）。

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

# 取出海康设备的 bus/dev 编号，供占用检测拼 /dev/bus/usb/BBB/DDD
hik_busdev() {
  local f base v
  for f in /sys/bus/usb/devices/*/idVendor; do
    [ -f "$f" ] || continue
    v=$(cat "$f" 2>/dev/null)
    [ "$v" = 2bdf ] || continue
    base=$(dirname "$f")
    echo "$(cat "$base/busnum" 2>/dev/null) $(cat "$base/devnum" 2>/dev/null)"
    return
  done
}

# 是否有进程正持有该设备节点（进程被强杀后未释放，会导致 SDK 枚举返回 0x80000006）
cam_holders() {
  local bus dev node p fd link
  bus=$(printf '%03d' "$1")
  dev=$(printf '%03d' "$2")
  node="/dev/bus/usb/$bus/$dev"
  for p in /proc/[0-9]*; do
    [ -d "$p/fd" ] || continue
    for fd in "$p"/fd/*; do
      link=$(readlink "$fd" 2>/dev/null) || continue
      if [ "$link" = "$node" ]; then
        echo "${p#/proc/} $(tr '\0' ' ' < "$p/cmdline" 2>/dev/null)"
        break
      fi
    done
  done
}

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

  # 关键在于"这一台设备的节点是否真的存在"。
  # 只判断 /dev/bus/usb 目录非空是不够的：容器只透传了 bus 001、
  # 而相机挂在 bus 004 时，目录非空但节点缺失，SDK 仍报 0x80000006。
  local bus dev node buses
  read -r bus dev <<< "$(hik_busdev)"
  node=""
  if [ -n "${bus:-}" ] && [ -n "${dev:-}" ]; then
    node="/dev/bus/usb/$(printf '%03d' "$bus")/$(printf '%03d' "$dev")"
  fi
  buses=$(ls /dev/bus/usb 2>/dev/null | tr '\n' ' ')

  if [ -n "$node" ] && [ -c "$node" ]; then
    echo "设备节点 : $node 存在（$(ls -l "$node" 2>/dev/null | cut -d' ' -f1)）"
  else
    echo "设备节点 : 缺失${node:+（期望 $node）}"
    [ -n "$buses" ] && echo "           已暴露总线: $buses"
    echo "           sysfs 能看到设备，但 usbfs 没把这条总线映射进来，"
    echo "           SDK 会报 EnumDevices failed: 0x80000006 (MV_E_RESOURCE)"
    rc=1
  fi

  if [ -n "$node" ] && [ -c "$node" ]; then
    local holders
    holders=$(cam_holders "$bus" "$dev")
    if [ -n "$holders" ]; then
      echo "占用情况 : 被以下进程占用，SDK 会报 0x80000006"
      echo "$holders" | sed 's/^/           - /'
      echo "           ./run_test.sh camera-fix 可一键结束并复位"
      rc=1
    else
      echo "占用情况 : 空闲"
    fi
  fi

  # 同上：避免 grep -q + pipefail 造成假阴性，统一用变量捕获后匹配
  local mvs_ls="" ldp=""
  mvs_ls=$(ls /opt/MVS/lib/64/ 2>/dev/null)
  case "$mvs_ls" in
    *MvCameraControl*) echo "MVS SDK  : 已安装 (/opt/MVS)" ;;
    *) echo "MVS SDK  : 未找到 /opt/MVS/lib/64/libMvCameraControl.so"; rc=1 ;;
  esac

  ldp=$(ldconfig -p 2>/dev/null)
  case "$ldp" in
    *MvCameraControl*) echo "动态库   : 已注册到 ldconfig" ;;
    *) echo "动态库   : 未注册，需 sudo ldconfig（见 改动.md）" ;;
  esac

  # 这是最隐蔽的一类失败：io/hikrobot/lib/amd64 里只有 libMvCameraControl.so，
  # 没有配套的传输层 libMvUsb3vTL.so。SDK 会按自身所在目录找插件，一旦这个目录
  # 出现在 LD_LIBRARY_PATH 里，枚举就永远返回 0x80000006，而权限、节点全都正常。
  case ":${LD_LIBRARY_PATH:-}:" in
    *io/hikrobot/lib/amd64*)
      echo "库搜索路径: 含 io/hikrobot/lib/amd64（缺 libMvUsb3vTL.so）"
      echo "           会让 SDK 丢传输层，必然报 0x80000006"
      echo "           处理: unset LD_LIBRARY_PATH 后重开终端，或用 ./run_test.sh 启动"
      rc=1 ;;
  esac

  # 关键检查：二进制不应再出现 libMVSDK.so（海康专用构建）。
  # 一旦出现，说明还是旧的迈德威视构建，大华同名库随时可能抢走符号。
  # 这里不用 nm ... | grep -q：set -o pipefail 下 grep -q 匹配即退出会让 nm
  # 收到 SIGPIPE(141)，整条管道被判失败，造成"符号明明存在却报缺少"的假阴性。
  if [ -x "$BUILD/camera_test" ]; then
    local need=""
    need=$(readelf -d "$BUILD/camera_test" 2>/dev/null | grep -c 'libMVSDK\.so')
    case "$need" in
      0) echo "MVSDK    : 二进制不依赖（海康专用构建，正确）" ;;
      *) echo "MVSDK    : 二进制仍依赖 libMVSDK.so（旧构建，需重新 cmake+make）"
         echo "           否则大华同名库会引发 undefined symbol: CameraSetAeState"
         rc=1 ;;
    esac
  fi

  # 大华残留检查：ld.so.cache 里还有 DahuaTech 就说明 /etc/ld.so.conf.d
  # 里的 MV_SDK.conf 没清掉（会拖累系统 ffmpeg/opencv 的库解析）。
  case "$(ldconfig -p 2>/dev/null)" in
    *DahuaTech*)
      echo "大华残留 : ldconfig 里仍有 /opt/DahuaTech 条目"
      echo "           处理: sudo bash 启动/kill_dahua.sh" ;;
    *) echo "大华残留 : 无（ldconfig 已干净）" ;;
  esac

  case ":${LD_LIBRARY_PATH:-}:" in
    *DahuaTech*) echo "库搜索路径: 曾含 /opt/DahuaTech（已被本脚本剔除）" ;;
  esac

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
  [rm_aim_sim_test]="--config-path=configs/rm_aim_sim.yaml"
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
  [rm_aim_sim_test]="自瞄接入 rm_aim_sim 仿真"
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
    echo "占用或状态异常可试: ./run_test.sh camera-fix" >&2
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

# 按需编译相机探针（只依赖 MVS SDK，不加载 OpenCV/YOLO）
ensure_probe() {
  local src="$ROOT/tools/camera_probe.cpp" bin="$BUILD/camera_probe"
  [ -f "$src" ] || { echo "缺少 $src" >&2; return 1; }
  if [ ! -x "$bin" ] || [ "$src" -nt "$bin" ]; then
    echo "      编译 camera_probe …"
    g++ -O2 -o "$bin" "$src" -I/opt/MVS/include -L/opt/MVS/lib/64 \
      -lMvCameraControl -Wl,-rpath,/opt/MVS/lib/64 || return 1
  fi
}

# 相机占用/资源问题的修复流程：杀占用 → 查节点 → 枚举 → 复位 → 再枚举
cam_fix() {
  local bus dev node holders p
  read -r bus dev <<< "$(hik_busdev)"
  node=""
  if [ -n "${bus:-}" ] && [ -n "${dev:-}" ]; then
    node="/dev/bus/usb/$(printf '%03d' "$bus")/$(printf '%03d' "$dev")"
  fi

  echo "[1/4] 结束占用相机的测试进程"
  holders=$(cam_holders "${bus:-0}" "${dev:-0}")
  if [ -n "$holders" ]; then
    while read -r p; do
      [ -n "$p" ] || continue
      echo "      kill -9 $p"
      kill -9 "$p" 2>/dev/null
    done <<< "$(echo "$holders" | awk '{print $1}')"
  else
    echo "      无占用进程"
  fi
  # 兜底：清掉可能卡在 stopped 状态的本项目相机测试
  pkill -9 -f "$BUILD/camera" 2>/dev/null
  sleep 2

  echo "[2/4] 检查设备节点"
  if [ -z "$node" ] || [ ! -c "$node" ]; then
    echo "      节点缺失${node:+（期望 $node）}"
    echo "      这是 usbfs 没有映射该总线，需要在启动容器时透传 /dev/bus/usb"
    return 2
  fi
  echo "      $node 正常"

  echo "[3/4] SDK 枚举设备"
  ensure_probe || return 3
  if "$BUILD/camera_probe" -o; then
    echo "[4/4] 无需复位，相机可直接使用"
    return 0
  fi

  echo "[3b]  枚举失败，下发 USB 端口复位"
  "$BUILD/camera_probe" -r "$node" || echo "      复位失败（需写权限），可 sudo 重试"
  sleep 3

  echo "[4/4] 复位后重新枚举"
  if "$BUILD/camera_probe" -o; then
    echo "已恢复，可以启动相机测试了"
    return 0
  fi
  echo "仍失败：请拔插相机 USB 线，或换一个 USB3 口后重试" >&2
  return 4
}

if [ "${1:-}" = "camera-fix" ]; then
  cam_fix
  exit $?
fi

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
  echo "      ./run_test.sh camera-fix          修复占用/资源异常（杀进程+复位USB）"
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
