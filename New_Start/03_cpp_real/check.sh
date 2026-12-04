#!/usr/bin/env bash
# ============================================================================
# 功能3 体检：启动自瞄真车之前，把「差什么、差的东西会导致什么」一次说清
#
# 用法:
#   ./check.sh                          # 默认查 auto_aim_debug_mpc + configs/sentry.yaml
#   ./check.sh -c configs/standard3.yaml
#   ./check.sh -p standard_mpc
#
# 退出码:
#   0  没有致命项（可能有警告，仍可启动）
#   3  有致命项（start.sh 默认会拒绝启动；--force 可强行启动）
# ============================================================================
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=../common/env.sh
source "$HERE/../common/env.sh"

PROGRAM="auto_aim_debug_mpc"
CONFIG="configs/sentry.yaml"
TAP=0
DO_PROBE=1
for arg in "$@"; do
  case "$arg" in
    -h|--help) sed -n '2,14p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
  esac
done
while [ $# -gt 0 ]; do
  case "$1" in
    -p|--program) PROGRAM="${2:-}"; shift 2 ;;
    -c|--config)  CONFIG="${2:-}";  shift 2 ;;
    --tap)        TAP=1; shift ;;
    --no-probe)   DO_PROBE=0; shift ;;
    *)            shift ;;
  esac
done

BUILD="$PROJECT_ROOT/build"
FATAL=0
WARNS=0

pass() { printf '  %s✓%s %s\n' "$C_GRN" "$C_OFF" "$*"; }
fail() { printf '  %s✗%s %s\n' "$C_RED" "$C_OFF" "$*"; FATAL=$((FATAL+1)); }
note() { printf '  %s!%s %s\n' "$C_YEL" "$C_OFF" "$*"; WARNS=$((WARNS+1)); }
hint() { printf '    %s%s%s\n' "$C_DIM" "$*" "$C_OFF"; }
sec()  { printf '\n%s%s%s\n' "$C_BLD" "$*" "$C_OFF"; }

cfgval() {
  "$PY" -c '
import sys, yaml
try:
    d = yaml.safe_load(open(sys.argv[1], encoding="utf-8")) or {}
except Exception:
    sys.exit(1)
v = d.get(sys.argv[2], "")
print("" if isinstance(v, (dict, list)) else v)
' "$1" "$2" 2>/dev/null
}

echo
printf '%s功能3 体检%s  程序=%s  配置=%s\n' "$C_BLD" "$C_OFF" "$PROGRAM" "$CONFIG"
printf '%s项目=%s%s\n' "$C_DIM" "$PROJECT_ROOT" "$C_OFF"
hr

# ---------------------------------------------------------------- 1. 程序
sec "[1/9] 程序"
if [ -x "$BUILD/$PROGRAM" ]; then
  pass "$BUILD/$PROGRAM 存在且可执行"
  if file -b "$BUILD/$PROGRAM" 2>/dev/null | grep -q ELF; then
    pass "是原生可执行文件（C++ 编译产物）"
  else
    note "不是 ELF，可能被替换过"
  fi
else
  fail "没有 $BUILD/$PROGRAM"
  hint "可用的主程序：$(ls "$BUILD" 2>/dev/null | tr '\n' ' ')"
  hint "缺 ROS2 五包时 sentry / sentry_debug 不会被编译，这是 CMake 的门控行为"
fi

# ---------------------------------------------------------------- 2. 配置
sec "[2/9] 配置 $CONFIG"
CFG_ABS="$CONFIG"
case "$CFG_ABS" in /*) : ;; *) CFG_ABS="$PROJECT_ROOT/$CONFIG" ;; esac
if [ -f "$CFG_ABS" ]; then
  pass "文件存在"
else
  fail "找不到 $CFG_ABS"
  hint "configs/ 下可选：$(cd "$PROJECT_ROOT/configs" 2>/dev/null && ls *.yaml | tr '\n' ' ')"
fi

CAM_NAME=""; EXP=""; GAIN=""; GAMMA=""; VIDPID=""; COM=""; DEVICE=""
if [ -f "$CFG_ABS" ]; then
  if "$PY" -c 'import sys,yaml;yaml.safe_load(open(sys.argv[1],encoding="utf-8"))' "$CFG_ABS" 2>/dev/null; then
    pass "yaml 语法可解析"
    CAM_NAME="$(cfgval "$CFG_ABS" camera_name)"
    EXP="$(cfgval "$CFG_ABS" exposure_ms)"
    GAIN="$(cfgval "$CFG_ABS" gain)"
    GAMMA="$(cfgval "$CFG_ABS" gamma)"
    VIDPID="$(cfgval "$CFG_ABS" vid_pid)"
    COM="$(cfgval "$CFG_ABS" com_port)"
    DEVICE="$(cfgval "$CFG_ABS" device)"

    # io::Camera 的硬依赖：camera_name + exposure_ms + (gain|gamma) + vid_pid
    case "$CAM_NAME" in
      hikrobot|mindvision) pass "camera_name=$CAM_NAME（io::Camera 支持）" ;;
      "") fail "缺少 camera_name（io::Camera 会 exit(1)）" ;;
      *) fail "camera_name=$CAM_NAME 不被支持" ; hint "io::Camera 只认 hikrobot / mindvision，见 io/camera.cpp" ;;
    esac
    [ -n "$EXP" ] || fail "缺少 exposure_ms（io::Camera 必读）"
    if [ "$CAM_NAME" = "hikrobot" ]; then
      [ -n "$GAIN" ] || fail "缺少 gain（hikrobot 分支必读）"
    elif [ "$CAM_NAME" = "mindvision" ]; then
      [ -n "$GAMMA" ] || fail "缺少 gamma（mindvision 分支必读）"
    fi
    [ -n "$VIDPID" ] || fail "缺少 vid_pid（相机按 vid:pid 匹配）"

    # com_port 是 io::Gimbal 的硬依赖，sentry.yaml 原文没有这一项
    if [ -n "$COM" ]; then
      pass "com_port=$COM"
    else
      note "没有 com_port —— start.sh 会自动补（默认 /dev/gimbal）"
      hint "io::Gimbal 构造函数第一件事就是读它，缺了会 exit(1)"
    fi

    case "$DEVICE" in
      GPU) note "device=GPU —— start.sh 默认降级为 CPU（与 run_test.sh 一致）" ;;
      CPU) pass "device=CPU" ;;
      *)   [ -n "$DEVICE" ] && note "device=$DEVICE 不是 CPU/GPU，YOLO 可能不认" ;;
    esac
  else
    fail "yaml 解析失败"
  fi
fi

# ---------------------------------------------------------------- 3. 配置完整性
sec "[3/9] 配置完整性（mpc 自瞄链路必读键）"
REP="$("$PY" "$HERE/gen_config.py" --src "$CFG_ABS" --dst /dev/null --report --device CPU 2>&1)"
REP_RC=$?
if [ "$REP_RC" -eq 0 ]; then
  pass "构造函数要读的键齐全（com_port / 相机 / YOLO / Tracker / Planner / 标定）"
else
  fail "还缺必读键：$(printf '%s' "$REP" | grep '仍缺' | sed 's/.*必读键: //')"
  hint "start.sh 会用 gen_config.py 从 configs/standard3.yaml 借缺失键，借不到的才会卡在这里"
fi
while IFS= read -r line; do
  [ -n "$line" ] && note "$line"
done <<< "$(printf '%s' "$REP" | grep '借来')"

YOLO_NAME="$(cfgval "$CFG_ABS" yolo_name 2>/dev/null)"
MODEL_KEY="${YOLO_NAME:-yolov5}_model_path"
MODEL="$(cfgval "$CFG_ABS" "$MODEL_KEY" 2>/dev/null)"
MODEL="${MODEL:-assets/yolov5.xml}"
if [ -f "$PROJECT_ROOT/$MODEL" ]; then
  pass "$MODEL_KEY=$MODEL（$(du -h "$PROJECT_ROOT/$MODEL" 2>/dev/null | cut -f1)）"
else
  fail "模型文件不存在：$MODEL"
  hint "YOLO 构造时按 $MODEL_KEY 打开 xml，缺了直接抛异常"
  hint "assets/ 现有：$(ls "$PROJECT_ROOT/assets" 2>/dev/null | tr '\n' ' ')"
fi
CLS="$(cfgval "$CFG_ABS" classify_model 2>/dev/null)"
if [ -n "$CLS" ]; then
  if [ -f "$PROJECT_ROOT/$CLS" ]; then pass "classify_model=$CLS"
  else note "classify_model=$CLS 不存在（装甲板数字分类会失败）"; fi
fi

# ---------------------------------------------------------------- 4. 串口
sec "[4/9] MicroUSB 串口（io/gimbal/gimbal.cpp）"
SER="$(find_serial || true)"
if [ -n "$SER" ]; then
  pass "找到设备 $SER"
  if [ -r "$SER" ] && [ -w "$SER" ]; then
    pass "读写权限正常"
  else
    note "$SER 权限不足（需要 dialout 组）"
    hint "sudo usermod -aG dialout \$USER && newgrp dialout"
  fi
  HOLD="$(serial_holders "$SER")"
  if [ -n "$HOLD" ]; then
    note "已被占用：" ; printf '%s\n' "$HOLD" | sed 's/^/      /' | head -3
    hint "串口是独占的：C++ 与 gimbal_live.py 不能同时开"
  else
    pass "当前没人占用"
    # 真正的问题往往不是"串口能不能打开"，而是"打开后有没有帧"。
    # 没帧时 C++ 会毫秒级空转 5000 次触发重连，表现为满屏 PortNotOpenedException，
    # 把真正原因完全盖住。这里直读 2 秒，把结论摆在前面。
    if [ -f "$HERE/serial_probe.py" ] && [ "$DO_PROBE" = "1" ]; then
      PROBE_OUT="$("$PY" "$HERE/serial_probe.py" -p "$SER" -b 115200 -t 2 2>&1)"
      PROBE_RC=$?
      if [ "$PROBE_RC" -eq 0 ]; then
        pass "下位机在发合法帧（$(printf '%s' "$PROBE_OUT" | grep -o '[0-9.]* Hz' | head -1)）"
      elif [ "$PROBE_RC" -eq 2 ]; then
        fail "串口通但零字节：下位机没在发数据"
        hint "C++ 会满屏 Failed to write serial: PortNotOpenedException（这是重连的副产品，不是写坏了）"
        hint "查：下位机上电？TX/RX 接反？线只充电？"
      elif [ "$PROBE_RC" -eq 3 ]; then
        fail "有字节但凑不出合法帧：波特率不对（C++ 用 115200）"
        hint "查真实速率：$PY $HERE/serial_probe.py -p $SER --scan"
      else
        note "串口预检未通过（退出码 $PROBE_RC）"
      fi
    fi
  fi
  [ "$SER" = "/dev/gimbal" ] || note "没有 /dev/gimbal，用了兜底路径 $SER（udev 规则没生效？）"
else
  fail "没有任何串口设备（/dev/gimbal、/dev/serial/by-id、/dev/ttyUSB*）"
  hint "lsusb | grep 1a86   # CH340 MicroUSB 虚拟串口"
  hint "dmesg | tail -5     # 看是否识别成 ttyUSB0"
fi
if [ "$TAP" = "1" ]; then
  note "--tap 已开：C++ 会被改成连 pty，串口由 gimbal_tap.py 独占代理"
  hint "多一跳转发，会引入毫秒级延迟；自瞄开火链路请自行权衡"
fi

# ---------------------------------------------------------------- 5. 相机
sec "[5/9] 相机（$CAM_NAME）"
if [ "$CAM_NAME" = "hikrobot" ]; then
  HIK=""
  for f in /sys/bus/usb/devices/*/idVendor; do
    [ -f "$f" ] || continue
    [ "$(cat "$f" 2>/dev/null)" = "2bdf" ] || continue
    base="$(dirname "$f")"
    HIK="$(cat "$base/product" 2>/dev/null) bus$(cat "$base/busnum" 2>/dev/null) dev$(cat "$base/devnum" 2>/dev/null)"
    BUS="$(cat "$base/busnum" 2>/dev/null)"; DEV="$(cat "$base/devnum" 2>/dev/null)"
    break
  done
  if [ -n "$HIK" ]; then
    pass "海康设备已连接：$HIK"
    NODE="/dev/bus/usb/$(printf '%03d' "${BUS:-0}")/$(printf '%03d' "${DEV:-0}")"
    if [ -c "$NODE" ]; then pass "设备节点 $NODE 存在"; else
      fail "设备节点 $NODE 缺失（sysfs 看得到、usbfs 没映射）"
      hint "SDK 会报 MV_CC_EnumDevices 0x80000006 (MV_E_RESOURCE)"
    fi
  else
    fail "没发现 idVendor=2bdf 的海康相机"
    hint "lsusb | grep 2bdf；相机 USB 线/供电/被别的程序占用都查一下"
  fi
  if [ -d /opt/MVS/lib/64 ]; then pass "MVS SDK 在 /opt/MVS"; else
    fail "缺 MVS SDK（/opt/MVS/lib/64）"; hint "海康库必须走 ldconfig，见 run_test.sh 注释"
  fi
  case ":${LD_LIBRARY_PATH:-}:" in
    *io/hikrobot/lib/amd64*)
      fail "LD_LIBRARY_PATH 含 io/hikrobot/lib/amd64"
      hint "该目录缺 libMvUsb3vTL.so，会让 SDK 丢传输层，必然 0x80000006"
      hint "直接 ./start.sh 启动即可，脚本只前置迈德威视的库" ;;
    *) pass "LD_LIBRARY_PATH 没有污染海康传输层" ;;
  esac
elif [ "$CAM_NAME" = "mindvision" ]; then
  if [ -f "$PROJECT_ROOT/io/mindvision/lib/amd64/libMVSDK.so" ]; then
    if nm -D --defined-only "$PROJECT_ROOT/io/mindvision/lib/amd64/libMVSDK.so" 2>/dev/null | grep -q CameraSetAeState; then
      pass "自带 libMVSDK.so 完整"
    else
      note "自带 libMVSDK.so 缺 CameraSetAeState（系统里有大华同名旧库会抢）"
    fi
  else
    fail "缺 io/mindvision/lib/amd64/libMVSDK.so"
  fi
fi

# ---------------------------------------------------------------- 6. 显示 / 抓图
sec "[6/9] 显示与图像抓取"
if [ -n "${DISPLAY:-}" ] && command -v xdpyinfo >/dev/null 2>&1 && xdpyinfo >/dev/null 2>&1; then
  pass "X 可用（DISPLAY=$DISPLAY）"
  if command -v xwd >/dev/null 2>&1 && command -v xwininfo >/dev/null 2>&1; then
    pass "xwd / xwininfo 就位（抓 C++ 的 reprojection 窗口）"
  else
    note "缺 xwd 或 xwininfo，图像面板会空着"
    hint "sudo apt install x11-apps"
  fi
  command -v xwininfo >/dev/null 2>&1 && \
    xwininfo -name reprojection >/dev/null 2>&1 && pass "reprojection 窗口已存在" || \
    hint "reprojection 窗口由 C++ 的 cv::imshow 创建，启动后才会出现"
else
  note "没有可用的 X（无 DISPLAY）：图像面板看不了，cv::imshow 也可能直接抛异常"
  hint "真车调试需要图形界面；纯数据可用 01/02 功能"
fi

# ---------------------------------------------------------------- 7. 端口
sec "[7/9] 端口"
# 区分两种占用：自家上次没退干净的（会自动清），和别人抢端口的（真冲突）
OWN="$(ps -eo pid=,args= 2>/dev/null | awk '$2 ~ /python/ && /(foxglove_cpp|gimbal_tap)\.py/ {print $1}' | tr '\n' ' ')"
if port_in_use_udp 9870; then
  if [ -n "${OWN// /}" ]; then
    note "UDP 9870 被自家遗留进程占用（pid ${OWN% }）——start.sh 会自动清理"
    hint "立刻手动清：./stop.sh"
  else
    fail "UDP 9870 被占用，且占用者不是本方案进程"
    hint "9870 是 tools/plotter.hpp 里写死的目标端口，改不了，先停掉占用者"
    ss -lunp 2>/dev/null | grep ':9870 ' | sed 's/^/      /'
  fi
else
  pass "UDP 9870 空闲（C++ plotter → 可视化服务）"
fi
if port_in_use_udp 9871; then
  if [ -n "${OWN// /}" ]; then
    note "UDP 9871 被自家遗留进程占用（start.sh 会自动清理）"
  else
    note "UDP 9871 被占用（--tap 统计端口，可自动顺延）"
  fi
else
  pass "UDP 9871 空闲（可选：gimbal_tap）"
fi
if port_in_use_tcp 8765; then
  if [ -n "${OWN// /}" ]; then
    note "TCP 8765 被自家遗留进程占用（start.sh 会自动清理，也可复用）"
  else
    note "TCP 8765 被占用（Foxglove WebSocket，可自动顺延）"
  fi
else
  pass "TCP 8765 空闲（Foxglove WebSocket）"
fi

# ---------------------------------------------------------------- 8. 依赖
sec "[8/9] 运行依赖"
"$PY" -c 'import yaml' 2>/dev/null && pass "PyYAML（解析配置）" || fail "缺 PyYAML"
"$PY" -c 'import PIL' 2>/dev/null && pass "Pillow（XWD → JPEG）" || note "缺 Pillow，图像面板停用"
if command -v ffmpeg >/dev/null 2>&1; then
  if env -u LD_LIBRARY_PATH ffmpeg -version >/dev/null 2>&1; then
    pass "ffmpeg 可用（本方案不依赖它）"
  else
    pass "ffmpeg 存在但不可用（本方案不用它，用 xwd+Pillow）"
  fi
fi

# ---------------------------------------------------------------- 9. 冲突
sec "[9/9] 进程冲突"
other_py() { ps -eo pid=,args= 2>/dev/null | awk -v pat="$1" '$2 ~ /python/ && $0 ~ pat {print $1}'; }
CONFLICT=0
for pat in gimbal_tap.py foxglove_cpp.py gimbal_live.py sim_gimbal.py; do
  PIDS="$(other_py "$pat" | tr '\n' ' ')"
  if [ -n "${PIDS// /}" ]; then
    note "已在运行：$pat（pid $PIDS）"
    CONFLICT=1
  fi
done
if ps -eo args= 2>/dev/null | awk '$1 ~ /auto_aim_debug_mpc|standard_mpc|mt_standard/' | grep -q .; then
  note "已有视觉主程序在跑（会独占串口与相机）"
  CONFLICT=1
fi
[ "$CONFLICT" = "0" ] && pass "没有残留实例"

# ---------------------------------------------------------------- 汇总
echo
hr
if [ "$FATAL" -eq 0 ]; then
  printf '%s结论%s：%d 项致命 / %d 项警告 —— 可以启动\n' "$C_GRN" "$C_OFF" "$FATAL" "$WARNS"
  [ "$WARNS" -gt 0 ] && dim "警告项不阻塞启动，但相关面板/功能可能是空的"
  exit 0
else
  printf '%s结论%s：%d 项致命 / %d 项警告\n' "$C_RED" "$C_OFF" "$FATAL" "$WARNS"
  dim "带致命项启动 = 程序会在初始化阶段 exit(1) 或抛异常"
  dim "确实要试：./start.sh --force（会先打印缺什么，再强行启动）"
  exit 3
fi
