#!/usr/bin/env bash
# =============================================================================
# sp_vision_25 环境自检：判断"这台机器现在能跑到哪一步"
#
#   ./启动/env_check.sh            普通自检，总是退出 0
#   ./启动/env_check.sh --strict   有阻塞性缺失时退出 1
# =============================================================================
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="${SPV_ROOT:-$(cd "$HERE/.." && pwd)}"
BUILD="$ROOT/build"
CPUCFG="$BUILD/cpu_cfg"
STRICT=0
[ "${1:-}" = "--strict" ] && STRICT=1

if [ -t 1 ]; then
  R=$'\033[31m'; G=$'\033[32m'; Y=$'\033[33m'; B=$'\033[36m'; D=$'\033[2m'; N=$'\033[0m'
else
  R=; G=; Y=; B=; D=; N=
fi
ok()   { printf '%s %s\n' "${G}[ok]${N}" "$*"; }
bad()  { printf '%s %s\n' "${R}[!!]${N}" "$*"; }
warn() { printf '%s %s\n' "${Y}[??]${N}" "$*"; }
info() { printf '%s %s\n' "${B}[..]${N}" "$*"; }
head2(){ printf '\n%s\n%s\n' "$1" "------------------------------------------------------------"; }

BLOCK=0     # 阻塞项
LIMIT=0     # 限制项

echo "sp_vision_25 环境自检"
echo "项目根: $ROOT"

# ---------------------------------------------------------------- 构建 ------
head2 "1. 构建"
if [ -f "$BUILD/CMakeCache.txt" ]; then
  ok "build/ 已 cmake 配置"
else
  bad "build/ 未配置，先执行 ./启动/run.sh build"
  BLOCK=$((BLOCK+1))
fi

app_have=(); app_lack=()
for n in standard mt_standard standard_mpc auto_aim_debug_mpc mt_auto_aim_debug \
         auto_buff_debug auto_buff_debug_mpc uav uav_debug; do
  if [ -x "$BUILD/$n" ]; then app_have+=("$n"); else app_lack+=("$n"); fi
done
if [ ${#app_have[@]} -gt 0 ]; then
  ok "应用层已编译 ${#app_have[@]} 个: ${app_have[*]}"
fi
if [ ${#app_lack[@]} -gt 0 ]; then
  warn "应用层未编译: ${app_lack[*]}"
fi

ros_lack=()
for n in sentry sentry_bp sentry_debug sentry_multithread; do
  [ -x "$BUILD/$n" ] || ros_lack+=("$n")
done
if [ ${#ros_lack[@]} -eq 0 ]; then
  ok "哨兵（ROS2 版）已编译"
else
  info "哨兵未编译（需 ROS2 humble + sp_msgs）: ${ros_lack[*]}"
fi

# ---------------------------------------------------------------- 硬件 ------
head2 "2. 硬件"

# 工业相机
cam_dev=""
for f in /sys/bus/usb/devices/*/idVendor; do
  [ -f "$f" ] || continue
  if [ "$(cat "$f" 2>/dev/null)" = 2bdf ]; then
    cam_dev="$(basename "$(dirname "$f")")"
    break
  fi
done
if [ -n "$cam_dev" ]; then
  if [ -d /dev/bus/usb ] && ls /dev/bus/usb >/dev/null 2>&1; then
    ok "工业相机: $cam_dev (2bdf)，/dev/bus/usb 可用"
  else
    bad "工业相机: $cam_dev 在总线上，但 /dev/bus/usb 未映射 -> MV_E_RESOURCE 0x80000006"
    echo "     容器需 --device=/dev/bus/usb，或直接在宿主机运行"
    BLOCK=$((BLOCK+1))
  fi
else
  bad "工业相机: 未发现 idVendor=2bdf 的设备"
  BLOCK=$((BLOCK+1))
fi

# CAN
can_if="$(ip -br link show type can 2>/dev/null | awk '{print $1}' | tr '\n' ' ')"
[ -n "$can_if" ] || can_if="$(ls /sys/class/net 2>/dev/null | grep -E '^can' | tr '\n' ' ')"
if [ -n "$can_if" ]; then
  bitrate=""
  for i in $can_if; do
    b="$(cat "/sys/class/net/$i/bitrate" 2>/dev/null || true)"
    bitrate="$bitrate $i:${b:-?}"
  done
  ok "CAN: $can_if (bitrate$bitrate)，需与下位机一致（通常 1000000）"
else
  bad "CAN: 无 can 接口（USB2CAN 未插 或 未 up）"
  echo "     sudo ip link set can0 down && sudo ip link set can0 up type can bitrate 1000000"
  BLOCK=$((BLOCK+1))
fi

# 串口（MicroUSB 虚拟串口云台 / 达妙 IMU）
ser=""
[ -e /dev/gimbal ] && ser="/dev/gimbal"
[ -z "$ser" ] && ser="$(ls /dev/ttyACM* 2>/dev/null | head -1)"
if [ -n "$ser" ]; then
  spd="$(stty -F "$ser" -a 2>/dev/null | grep -o 'speed [0-9]*' | awk '{print $2}')"
  ok "串口: $ser${spd:+ (${spd} bps)}"
else
  bad "串口: 无 /dev/gimbal、/dev/ttyACMn"
  BLOCK=$((BLOCK+1))
fi

# GPU / 显示
if [ -d /dev/dri ]; then
  ok "GPU: /dev/dri 存在，配置可用 device: GPU"
else
  warn "GPU: 无 /dev/dri，配置里的 device: GPU 会抛 OpenVINO 异常（脚本已自动降级到 build/cpu_cfg）"
  LIMIT=$((LIMIT+1))
fi
if [ -n "${DISPLAY:-}" ]; then
  ok "显示: DISPLAY=$DISPLAY（imshow 可用）"
else
  warn "显示: 无 DISPLAY，带窗口的 debug 程序会失败"
  LIMIT=$((LIMIT+1))
fi

# ---------------------------------------------------------------- 配置 ------
head2 "3. 配置"
shopt -s nullglob
missing_cfg=(); stale_cfg=()
for f in "$ROOT"/configs/*.yaml; do
  b="$(basename "$f")"
  if [ ! -f "$CPUCFG/$b" ]; then
    missing_cfg+=("$b")
  elif [ "$f" -nt "$CPUCFG/$b" ]; then
    stale_cfg+=("$b")
  fi
done
if [ ${#stale_cfg[@]} -gt 0 ]; then
  warn "build/cpu_cfg 有 ${#stale_cfg[@]} 个配置比 configs/ 旧: ${stale_cfg[*]}（下次启动自动刷新）"
fi
if [ ${#missing_cfg[@]} -gt 0 ]; then
  info "build/cpu_cfg 尚未生成: ${missing_cfg[*]}（下次启动自动生成）"
fi
ok "build/cpu_cfg 现有 $(ls "$CPUCFG"/*.yaml 2>/dev/null | wc -l) 个配置"

# 关键组合体检
if [ -x /usr/bin/python3 ] && /usr/bin/python3 -c "import yaml" 2>/dev/null; then
  for pair in "auto_aim_debug_mpc:build/cpu_cfg/standard3.yaml" \
              "standard:build/cpu_cfg/standard3.yaml" \
              "mt_auto_aim_debug:build/cpu_cfg/sentry.yaml" \
              "auto_buff_debug:build/cpu_cfg/standard3.yaml"; do
    prog="${pair%%:*}"; cfg="${pair#*:}"
    out="$(/usr/bin/python3 "$HERE/check_config.py" --program="$prog" --config="$ROOT/$cfg" 2>&1)"
    rc=$?
    if [ $rc -eq 0 ]; then
      echo "  $out"
    else
      echo "  $out"
      LIMIT=$((LIMIT+1))
    fi
  done
else
  warn "无 PyYAML，跳过配置键体检"
fi

# ---------------------------------------------------------------- 依赖 ------
head2 "4. 依赖"
[ -f /opt/MVS/include/MvCameraControl.h ] && ok "MVS SDK: /opt/MVS" || warn "MVS SDK: 未见 /opt/MVS"

ov_dir="$(grep '^OpenVINO_DIR:PATH=' "$BUILD/CMakeCache.txt" 2>/dev/null | cut -d= -f2)"
if [ -n "$ov_dir" ] && [ -d "$ov_dir" ]; then
  ok "OpenVINO: $ov_dir（来自 CMakeCache）"
elif compgen -G "/opt/intel/openvino*" >/dev/null; then
  ok "OpenVINO: $(ls -d /opt/intel/openvino* | head -1)"
elif compgen -G "/usr/lib/cmake/openvino*" >/dev/null; then
  ok "OpenVINO: $(ls -d /usr/lib/cmake/openvino* | head -1)（系统包）"
else
  warn "OpenVINO: 找不到 cmake 配置，cmake 配置阶段会失败"
  LIMIT=$((LIMIT+1))
fi
if ldconfig -p 2>/dev/null | grep -q "libMvCameraControl"; then
  ok "MvCameraControl: 已注册到 ldconfig"
else
  warn "MvCameraControl: 未注册（ldconfig 里找不到）"
fi
# 相机后端：默认「海康专用构建」，二进制不该再依赖 libMVSDK.so
if [ -x "$BUILD/sentry_noros" ] && readelf -d "$BUILD/sentry_noros" 2>/dev/null | grep -q 'libMVSDK\.so'; then
  warn "相机后端: 仍是含迈德威视的旧构建（依赖 libMVSDK.so），建议重新 cmake"
else
  ok "相机后端: 海康专用构建（不依赖 libMVSDK.so，与大华同名库无冲突）"
fi
if ldconfig -p 2>/dev/null | grep -q "DahuaTech"; then
  info "系统里仍有大华 SDK 注册（可用 sudo bash 启动/kill_dahua.sh 清掉，非必需）"
fi

# ---------------------------------------------------------------- 结论 ------
head2 "5. 结论"
if [ -x "$BUILD/auto_aim_test" ] || [ -x "$BUILD/detector_video_test" ]; then
  ok "功能层可离线验证: ./启动/run.sh task auto_aim_test --end-index=50"
fi
if [ -x "$BUILD/planner_test_offline" ]; then
  ok "规划器可离线验证: ./启动/run.sh task planner_test_offline --d=3 --w=5"
fi

if [ "$BLOCK" -eq 0 ]; then
  ok "应用层具备实跑条件（相机/CAN/串口齐备）"
else
  warn "应用层当前有 $BLOCK 类硬件缺失，对应程序只能编译、无法实跑"
fi
[ "$LIMIT" -gt 0 ] && info "另有 $LIMIT 项限制（GPU/显示/配置键），可用 --force 强行启动排查"

echo
if [ "$STRICT" -eq 1 ] && [ "$BLOCK" -gt 0 ]; then
  exit 1
fi
exit 0
