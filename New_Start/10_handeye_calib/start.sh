#!/usr/bin/env bash
# 功能 10 · 手眼标定（使用仓库自带的 calibration/calibrate_handeye）
#
# 流程：
#   1) prepare_config.py  合并 configs/calibration.yaml + configs/sentry.yaml 内参
#   2) 采集  <n>.jpg + <n>.txt(w x y z)
#        默认自动：有串口设备走 capture_serial.py（海康 + /dev/gimbal）
#                  否则有 can0 走官方 build/capture（CBoard CAN）
#   3) 标定  build/calibrate_handeye <data-dir> -c=<合并配置>
#        每张图会弹窗 waitKey(0)，默认自动按回车（--manual 可自己按）
#   4) 校验  verify.py（板子世界位姿离散度）
#   5) 写回  apply_result.py --apply（--apply 时；先备份，只改 3 行）
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$HERE/../common/env.sh"

STAGE=all
SOURCE=auto
DATA_DIR="$HERE/_run/img_with_q"
CONFIG="$PROJECT_ROOT/configs/calibration.yaml"
SENTRY="$PROJECT_ROOT/configs/sentry.yaml"
INTRINSICS=""
COLS=""
ROWS=""
CENTER=""
COM_PORT=""
EXPOSURE_MS=""
GAIN=""
METHOD=handeye
MANUAL=0
APPLY=0
NO_VERIFY=0
CHECK=0

usage() {
  cat <<EOF
用法: bash New_Start/10_handeye_calib/start.sh [选项]

默认（一条命令）：生成配置 → 采集 → 手眼标定 → 质量校验 → 打印结果
（不自动改 sentry.yaml；要直接写入加 --apply）

选项:
  --stage STAGE        all(默认) | capture | calib | apply
                         capture 只采集；calib 用已有数据重新标定；apply 只写配置
  --source SRC         auto(默认) | serial | can
                         serial: 海康相机 + 串口云台四元数（capture_serial.py）
                         can   : 官方 build/capture（SocketCAN can0 + CBoard IMU）
  --data-dir DIR       采集数据目录（默认 $HERE/_run/img_with_q）
  --config FILE        基础配置（默认 configs/calibration.yaml）
  --sentry FILE        内参/目标配置（默认 configs/sentry.yaml）
  --intrinsics FILE    用功能9 的 calibration_result.yaml 覆盖内参
  --cols N             圆点板列数（默认取 configs/calibration.yaml: 10）
  --rows N             圆点板行数（默认 7）
  --center-distance-mm X  圆点间距 mm（默认 40）
  --com-port DEV       串口云台设备（默认 sentry.yaml 的 com_port，否则 /dev/gimbal）
  --exposure-ms MS     相机曝光初始值 ms（采集窗口里拖 Exposure 滑块可再实时调）
  --gain DB            相机增益初始值 dB（采集窗口里拖 Gain 滑块可再实时调）
  --method METHOD      handeye(默认) | robotworld
                         robotworld 用 calibrate_robotworld_handeye（交叉验证）
  --manual             标定时逐张弹窗显示识别结果（默认批量无窗口自动跑）
  --apply              标定完直接写入 --sentry（先备份 .bak.<时间戳>）
  --no-verify          跳过标定后的板子位姿离散度校验
  --check              只做环境/前置自检
  -h, --help           显示本帮助

标定板：对称圆点板（findCirclesGrid），默认 10×7 个圆点、间距 40 mm。
内参：先跑功能9 标定并把 camera_matrix / distort_coeffs 写进 configs/sentry.yaml。
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    -h|--help) usage; exit 0 ;;
    --check) CHECK=1; shift ;;
    --stage) [[ $# -ge 2 ]] || die "--stage 缺值"; STAGE="$2"; shift 2 ;;
    --source) [[ $# -ge 2 ]] || die "--source 缺值"; SOURCE="$2"; shift 2 ;;
    --data-dir) [[ $# -ge 2 ]] || die "--data-dir 缺值"; DATA_DIR="$2"; shift 2 ;;
    --config) [[ $# -ge 2 ]] || die "--config 缺值"; CONFIG="$2"; shift 2 ;;
    --sentry) [[ $# -ge 2 ]] || die "--sentry 缺值"; SENTRY="$2"; shift 2 ;;
    --intrinsics) [[ $# -ge 2 ]] || die "--intrinsics 缺值"; INTRINSICS="$2"; shift 2 ;;
    --cols) [[ $# -ge 2 ]] || die "--cols 缺值"; COLS="$2"; shift 2 ;;
    --rows) [[ $# -ge 2 ]] || die "--rows 缺值"; ROWS="$2"; shift 2 ;;
    --center-distance-mm) [[ $# -ge 2 ]] || die "--center-distance-mm 缺值"; CENTER="$2"; shift 2 ;;
    --com-port) [[ $# -ge 2 ]] || die "--com-port 缺值"; COM_PORT="$2"; shift 2 ;;
    --exposure-ms) [[ $# -ge 2 ]] || die "--exposure-ms 缺值"; EXPOSURE_MS="$2"; shift 2 ;;
    --gain) [[ $# -ge 2 ]] || die "--gain 缺值"; GAIN="$2"; shift 2 ;;
    --method) [[ $# -ge 2 ]] || die "--method 缺值"; METHOD="$2"; shift 2 ;;
    --manual) MANUAL=1; shift ;;
    --apply) APPLY=1; shift ;;
    --no-verify) NO_VERIFY=1; shift ;;
    *) die "未知参数: $1（--help 查看用法）" ;;
  esac
done

if (( CHECK )); then
  exec bash "$HERE/check.sh"
fi

case "$METHOD" in handeye|robotworld) ;; *) die "--method 只支持 handeye | robotworld" ;; esac

RUN_DIR="$HERE/_run"
CFG="$RUN_DIR/calibration_handeye.yaml"
STDOUT_LOG="$RUN_DIR/calib_stdout.log"
STDERR_LOG="$RUN_DIR/calib_stderr.log"
RESULT="$RUN_DIR/handeye_result.yaml"

get_cfg_val() {
  "$PY" -c 'import sys,yaml
d = yaml.safe_load(open(sys.argv[1], encoding="utf-8")) or {}
print(d.get(sys.argv[2], ""))' "$CFG" "$1" 2>/dev/null || true
}

count_pairs() {
  "$PY" -c 'import glob, os, sys
d = sys.argv[1]
print(sum(1 for f in glob.glob(os.path.join(d, "*.jpg")) if os.path.exists(f[:-4] + ".txt")))' "$1"
}

check_data_dir() {
  "$PY" - "$DATA_DIR" <<'PYEOF'
import os, sys
d = sys.argv[1]
if not os.path.isdir(d):
    sys.exit(0)
js, ts = set(), set()
for n in os.listdir(d):
    stem, ext = os.path.splitext(n)
    if not stem.isdigit():
        continue
    if ext.lower() == ".jpg":
        js.add(int(stem))
    elif ext.lower() == ".txt":
        ts.add(int(stem))
only_j = sorted(js - ts)
only_t = sorted(ts - js)
if only_j:
    print("[warn] 只有 jpg 没有 txt（标定会读到无效四元数）: %s" % only_j[:10])
if only_t:
    print("[warn] 只有 txt 没有 jpg: %s" % only_t[:10])
mx = max(js | ts) if (js or ts) else 0
missing = [i for i in range(1, mx + 1) if i not in js or i not in ts]
if missing:
    print("[warn] 编号不连续，缺 %s —— calibrate_handeye 遇到第一个缺号就停止读取后面的帧，"
          "请补上或把编号重新排连续" % missing[:10])
PYEOF
}

prepare_cfg() {
  mkdir -p "$RUN_DIR"
  local a=(--base "$CONFIG" --sentry "$SENTRY" --out "$CFG")
  [ -n "$INTRINSICS" ] && a+=(--intrinsics "$INTRINSICS")
  [ -n "$COLS" ] && a+=(--cols "$COLS")
  [ -n "$ROWS" ] && a+=(--rows "$ROWS")
  [ -n "$CENTER" ] && a+=(--center-distance-mm "$CENTER")
  [ -n "$COM_PORT" ] && a+=(--com-port "$COM_PORT")
  [ -n "$EXPOSURE_MS" ] && a+=(--exposure-ms "$EXPOSURE_MS")
  [ -n "$GAIN" ] && a+=(--gain "$GAIN")
  hr
  info "1) 生成合并配置"
  "$PY" "$HERE/prepare_config.py" "${a[@]}"
}

do_capture() {
  mkdir -p "$DATA_DIR"
  local port can_if
  port="$(get_cfg_val com_port)"; [ -n "$port" ] || port="/dev/gimbal"
  can_if="$(get_cfg_val can_interface)"; [ -n "$can_if" ] || can_if="can0"

  if [ "$SOURCE" = auto ]; then
    if [ -e "$port" ]; then
      SOURCE=serial
    elif [ -e "/sys/class/net/$can_if" ]; then
      SOURCE=can
    else
      err "自动检测失败：既没有串口设备 $port，也没有 CAN 接口 $can_if"
      dim "  串口：检查下位机接线/udev（ls -l /dev/gimbal）；或用 --com-port 指定"
      dim "  CAN ：sudo ip link set $can_if up type can bitrate 1000000"
      dim "  也可显式指定 --source serial | can"
      exit 1
    fi
  fi

  hr
  if [ "$SOURCE" = can ]; then
    if [ ! -e "/sys/class/net/$can_if" ]; then
      die "CAN 接口 $can_if 不存在（ip link show 查看；sudo ip link set $can_if up type can bitrate 1000000）"
    fi
    if [ ! -x "$PROJECT_ROOT/build/capture" ]; then die "缺少 build/capture"; fi
    info "2) 采集（CAN，官方 build/capture）→ $DATA_DIR"
    dim "  按 s 保存当前画面+四元数，按 q 退出"
    dim "  注意：官方 capture 每次从 1 开始编号，会覆盖同名旧文件；预览固定按 10×7 画框"
    dim "        （板子不同只影响预览，保存数据照常）"
    ( cd "$PROJECT_ROOT" && ./build/capture -c="$CFG" -o="$DATA_DIR" ) || die "capture 退出码非 0"
  elif [ "$SOURCE" = serial ]; then
    if [ ! -e "$port" ]; then die "串口设备 $port 不存在（检查接线/udev，或 --com-port 指定）"; fi
    local holders
    holders="$(serial_holders "$port" 2>/dev/null || true)"
    if [ -n "$holders" ]; then
      warn "串口 $port 正被占用（采集会抢不到字节），建议先停掉："
      printf '%s\n' "$holders" | sed 's/^/        /'
      dim "  例：bash New_Start/09_ros2_chessboard_calib/stop.sh；或停掉 sentry_noros"
    fi
    info "2) 采集（海康相机 + 串口云台 $port）→ $DATA_DIR"
    dim "  默认读相机当前曝光/增益；云台转到不同姿态、停稳后按 s 保存；按 q 退出"
    local cap_args=(--config "$CFG" --out "$DATA_DIR")
    [ -n "$EXPOSURE_MS" ] && cap_args+=(--exposure-ms "$EXPOSURE_MS")
    [ -n "$GAIN" ] && cap_args+=(--gain "$GAIN")
    "$PY" -u "$HERE/capture_serial.py" "${cap_args[@]}" \
      || die "capture_serial.py 退出码非 0"
  else
    die "未知 --source: $SOURCE（可选 auto | serial | can）"
  fi

  local n
  n="$(count_pairs "$DATA_DIR")"
  info "数据目录 $DATA_DIR 现有 $n 组 (jpg+txt)"
  if [ "$n" -lt 3 ]; then
    err "有效样本不足 3 组（手眼标定至少 3 组，建议 10~20 组不同姿态）"
    exit 1
  fi
  if [ "$n" -lt 6 ]; then
    warn "样本只有 $n 组，建议补到 10~20 组，且 yaw/pitch/roll 都有变化"
  fi
}

do_calib() {
  local n
  n="$(count_pairs "$DATA_DIR")"
  if [ "$n" -lt 3 ]; then
    die "数据目录 $DATA_DIR 只有 $n 组样本（至少 3 组；先跑 --stage capture）"
  fi
  check_data_dir
  local bin="$PROJECT_ROOT/build/calibrate_handeye"
  if [ "$METHOD" = robotworld ]; then
    bin="$PROJECT_ROOT/build/calibrate_robotworld_handeye"
  fi
  [ -x "$bin" ] || die "缺少可执行文件 $bin"
  if (( MANUAL )) && [ -z "${DISPLAY:-}" ]; then
    warn "DISPLAY 为空：--manual 要弹窗逐张显示，没有图形界面会失败（去掉 --manual 可无窗口批量标定）"
  fi

  mkdir -p "$RUN_DIR"
  : > "$STDOUT_LOG"
  : > "$STDERR_LOG"

  local adv="" show_args=()
  cleanup_adv() {
    if [ -n "${adv:-}" ] && kill -0 "$adv" 2>/dev/null; then
      kill "$adv" 2>/dev/null || true
      wait "$adv" 2>/dev/null || true
    fi
  }
  trap cleanup_adv EXIT
  if (( MANUAL )); then
    dim "逐张弹窗显示识别结果，每张按任意键继续"
  else
    show_args+=(--no-show)
    dim "批量模式：不弹窗（想逐张看识别结果加 --manual）"
  fi

  hr
  info "3) 手眼标定（$METHOD）: $bin $DATA_DIR -c=$CFG ${show_args[*]:-}"
  local rc=0
  "$bin" "$DATA_DIR" -c="$CFG" ${show_args[@]+"${show_args[@]}"} >"$STDOUT_LOG" 2>"$STDERR_LOG" || rc=$?
  cleanup_adv
  adv=""
  trap - EXIT

  echo "--- 标定输出 ---"
  cat "$STDOUT_LOG"
  if (( rc != 0 )); then
    err "标定程序退出码 $rc"
    if grep -q "At least 3 measurements" "$STDERR_LOG" 2>/dev/null; then
      err "有效识别帧不足 3 张：看上面 [failure] 的行，删掉识别失败的图+txt 或补拍"
    fi
    echo "--- stderr 末尾 ---" >&2
    tail -n 12 "$STDERR_LOG" >&2
    exit "$rc"
  fi
  if [ ! -s "$STDOUT_LOG" ]; then
    die "标定程序没有输出（看 $STDERR_LOG）"
  fi

  "$PY" "$HERE/apply_result.py" "$STDOUT_LOG" -o "$RESULT" || die "解析标定结果失败"

  if (( ! NO_VERIFY )); then
    hr
    info "4) 质量校验（标定板世界位姿离散度）"
    "$PY" "$HERE/verify.py" --data-dir "$DATA_DIR" --config "$CFG" --result "$RESULT" \
      || warn "校验判定不理想（结果已保存；可补拍后重跑 --stage calib）"
  fi

  if (( APPLY )); then
    hr
    "$PY" "$HERE/apply_result.py" "$RESULT" --quiet --apply "$SENTRY"
  else
    hr
    info "结果已保存: $RESULT"
    info "写回 configs/sentry.yaml（自动备份，只改 3 行）:"
    printf '  /usr/bin/python3 %s %s --apply %s\n' "$HERE/apply_result.py" "$RESULT" "$SENTRY"
  fi
}

do_apply() {
  local res="$RESULT"
  if [ ! -f "$res" ]; then
    if [ -s "$STDOUT_LOG" ]; then
      res="$STDOUT_LOG"
    else
      die "找不到 $RESULT 和 $STDOUT_LOG：先跑 --stage calib"
    fi
  fi
  "$PY" "$HERE/apply_result.py" "$res" --apply "$SENTRY"
}

case "$STAGE" in
  all)
    prepare_cfg
    do_capture
    do_calib
    ;;
  capture)
    prepare_cfg
    do_capture
    ;;
  calib)
    prepare_cfg
    do_calib
    ;;
  apply)
    do_apply
    ;;
  *)
    die "未知 --stage: $STAGE（可选 all | capture | calib | apply）"
    ;;
esac
