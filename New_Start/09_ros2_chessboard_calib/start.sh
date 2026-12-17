#!/usr/bin/env bash
# 功能 9 · ROS2 camera_calibration 方格标定（海康 → /image_raw）
#
# 默认一条命令搞定：
#   1) 后台起海康 → /image_raw 图像发布器
#   2) 前台起 ros2 run camera_calibration cameracalibrator（标定窗口）
#   3) 窗口关掉后自动停发布器，并提示转换命令
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$HERE/../common/env.sh"

SIZE="11x8"
SQUARE="0.015"
CHECK=0
NO_CALIB=0
NO_UI=0
PUB_ARGS=()

usage() {
  cat <<EOF
用法: bash New_Start/09_ros2_chessboard_calib/start.sh [选项]

默认（一条命令）：
  后台起海康相机 → /image_raw 发布器，前台直接打开 cameracalibrator 标定窗口。
  窗口里：移动棋盘格 → 进度条都变绿 → CALIBRATE → SAVE → 关窗口。
  关窗口后脚本会停掉发布器并提示转换命令。

选项:
  --size 11x8      棋盘格内角点数（默认 11x8；对应 12×9 格的板子）
  --square 0.015   格边长，单位米（默认 0.015）
  --no-ui          不起调参窗口（默认会开 "camera tuner" 窗口，可实时拖 Gain/曝光）
  --pub-scale N    发布前降采样倍数：1=满分辨率 3072x2048（默认 1），2=半分辨率
  --no-calib       只起图像发布器（不自动开标定窗口，供另开终端手动跑 ros2 run）
  --check          只做环境自检（ROS2 / rclpy / camera_calibration / MVS），不启动相机
  --image FILE     不连相机：循环发布这张图片（验证话题链路用）
  -h, --help       显示本帮助

调参窗口（默认开）：
  滑块 Gain (dB) / Exposure (ms) / Brightness（相机支持才有），拖动实时改相机；
  画面上显示当前值 + 画面均值(0-255)；s 保存到 camera_tune.json；q 关窗口（发布继续）。
  不想开窗口就加 --no-ui。只想调参不标定/不发 ROS，可单独跑同目录 camera_tuner.py。

以下参数透传给 hik_image_publisher.py:
  --topic /image_raw   --fps 10   --pub-scale 1   --exposure-ms 15   --gain 10   --camera 0

标定完成后转换结果（默认读 /tmp/calibrationdata.tar.gz）:
  /usr/bin/python3 $HERE/calib_to_sentry.py --apply ../../configs/sentry.yaml
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    -h|--help) usage; exit 0 ;;
    --check) CHECK=1; shift ;;
    --no-calib) NO_CALIB=1; shift ;;
    --no-ui) NO_UI=1; shift ;;
    --size)
      [[ $# -ge 2 ]] || { err "--size 缺值"; exit 2; }
      SIZE="$2"; shift 2 ;;
    --square)
      [[ $# -ge 2 ]] || { err "--square 缺值"; exit 2; }
      SQUARE="$2"; shift 2 ;;
    *)
      PUB_ARGS+=("$1"); shift ;;
  esac
done

UI_ARGS=(--ui)
if (( NO_UI )); then
  UI_ARGS=()
fi
CALIB_CMD="ros2 run camera_calibration cameracalibrator --size $SIZE --square $SQUARE image:=/image_raw camera:=/camera --no-service-check"
ROS_LIB_DIR="$(dirname "$ROS_SETUP")/lib"
CALIB_BIN="$ROS_LIB_DIR/camera_calibration/cameracalibrator"
MVS_LIB="/opt/MVS/lib/64/libMvCameraControl.so"

if (( CHECK )); then
  fail=0
  if [ -f "$ROS_SETUP" ]; then
    ok "ROS2: $ROS_SETUP"
    ros_source || { err "source $ROS_SETUP 失败"; fail=1; }
  else
    err "找不到 ROS2: $ROS_SETUP（可 ROS_SETUP=/opt/ros/xxx/setup.bash 覆盖）"
    fail=1
  fi
  if [ -x "$CALIB_BIN" ]; then
    ok "camera_calibration: $CALIB_BIN"
  else
    err "缺少 camera_calibration 包（$CALIB_BIN）—— sudo apt install ros-humble-camera-calibration"
    fail=1
  fi
  if ros_py_ok; then
    ok "rclpy 可用（$PY）"
  else
    err "rclpy 导入失败（必须是系统 $PY 3.10 且已 source ROS2）"
    fail=1
  fi
  if "$PY" -c 'import sensor_msgs.msg, cv2, numpy' >/dev/null 2>&1; then
    ok "sensor_msgs / cv2 / numpy 可导入"
  else
    err "sensor_msgs / cv2 / numpy 导入失败"
    fail=1
  fi
  if [ -f "$MVS_LIB" ]; then
    ok "MVS SDK: $MVS_LIB"
  else
    warn "没有 $MVS_LIB —— 真实相机取流不可用，只能 --image 自检"
  fi
  if lsusb 2>/dev/null | grep -q '2bdf:'; then
    ok "检测到海康相机（USB 2bdf:*)"
  else
    warn "没看到海康相机（USB 2bdf:*) —— 或只做 --image 自检"
  fi
  hr
  info "用法: bash New_Start/09_ros2_chessboard_calib/start.sh   （发布器 + 标定窗口一条命令）"
  info "或分终端: 本脚本加 --no-calib 只起发布器，另开终端执行:"
  printf '  source /opt/ros/humble/setup.bash\n  %s\n' "$CALIB_CMD"
  (( fail )) && { err "自检失败"; exit 1; }
  ok "自检通过"
  exit 0
fi

if ! ros_source; then
  die "找不到 ROS2（$ROS_SETUP）。先安装/设置 ROS_SETUP，或用 --check 看缺什么。"
fi
if [ ! -x "$CALIB_BIN" ]; then
  die "缺少 camera_calibration 包 —— sudo apt install ros-humble-camera-calibration"
fi

# ---------------------------------------------------------------- 只起发布器
if (( NO_CALIB )); then
  hr
  info "另开一个终端执行标定（本终端保持运行）:"
  printf '  source /opt/ros/humble/setup.bash\n  %s\n' "$CALIB_CMD"
  dim "采够样本后点 SAVE，结果保存在 /tmp/calibrationdata.tar.gz"
  hr
  exec "$PY" -u -B "$HERE/hik_image_publisher.py" --size "$SIZE" --square "$SQUARE" ${UI_ARGS[@]+"${UI_ARGS[@]}"} ${PUB_ARGS[@]+"${PUB_ARGS[@]}"}
fi

# ---------------------------------------------------------------- 一键：发布器 + 标定窗口
mkdir -p "$HERE/logs"
PUB_LOG="$HERE/logs/publisher.log"
: > "$PUB_LOG"

info "1/2 启动海康图像发布器（日志: $PUB_LOG）"
"$PY" -u -B "$HERE/hik_image_publisher.py" --size "$SIZE" --square "$SQUARE" \
    ${UI_ARGS[@]+"${UI_ARGS[@]}"} ${PUB_ARGS[@]+"${PUB_ARGS[@]}"} >"$PUB_LOG" 2>&1 &
PUB=$!

cleanup() {
  if kill -0 "$PUB" 2>/dev/null; then
    kill -TERM "$PUB" 2>/dev/null || true
    wait "$PUB" 2>/dev/null || true
  fi
}
trap cleanup EXIT

sleep 2
if ! kill -0 "$PUB" 2>/dev/null; then
  err "图像发布器启动失败（2 秒内退出），日志："
  tail -n 12 "$PUB_LOG" >&2
  exit 1
fi
head -n 4 "$PUB_LOG" | sed 's/^/  /'

hr
info "2/2 打开 cameracalibrator 标定窗口"
dim "  移动棋盘格，右侧 X / Y / Size / Skew 进度条都变绿"
dim "  点 CALIBRATE 等出结果 → 点 SAVE（写到 /tmp/calibrationdata.tar.gz）"
dim "  ★ 不要点 COMMIT：没有 set_camera_info 服务会卡住；SAVE 后直接关窗口即可"
dim "  窗口太大就拖小一点（可缩放的）"
hr

rc=0
ros2 run camera_calibration cameracalibrator \
    --size "$SIZE" --square "$SQUARE" \
    image:=/image_raw camera:=/camera --no-service-check || rc=$?

echo
if [ -f /tmp/calibrationdata.tar.gz ]; then
  ok "标定结果已保存: /tmp/calibrationdata.tar.gz"
  info "转换成 sentry.yaml 格式（先看结果）:"
  printf '  /usr/bin/python3 %s\n' "$HERE/calib_to_sentry.py"
  info "直接写回 configs/sentry.yaml（自动备份）:"
  printf '  /usr/bin/python3 %s --apply %s/configs/sentry.yaml\n' "$HERE/calib_to_sentry.py" "$PROJECT_ROOT"
else
  warn "没找到 /tmp/calibrationdata.tar.gz —— 标定时要点 SAVE（不是 COMMIT），SAVE 后不要立刻关窗口"
fi
exit $rc
