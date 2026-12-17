#!/usr/bin/env bash
# 功能 10 · 手眼标定环境/前置自检
set -uo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$HERE/../common/env.sh"

fail=0
hr
info "功能 10 · 手眼标定 自检"
hr

# ---------------------------------------------------------------- 1) 标定程序
for b in calibrate_handeye calibrate_robotworld_handeye capture; do
  if [ -x "$PROJECT_ROOT/build/$b" ]; then
    ok "可执行文件 build/$b"
  else
    err "缺少 build/$b（编译：make -C build $b -j4）"
    fail=1
  fi
done

# ---------------------------------------------------------------- 2) 配置文件
if [ -f "$PROJECT_ROOT/configs/sentry.yaml" ]; then
  "$PY" - "$PROJECT_ROOT/configs/sentry.yaml" <<'PYEOF'
import sys, yaml
p = sys.argv[1]
try:
    d = yaml.safe_load(open(p, encoding="utf-8"))
except Exception as e:
    print("[fail] 读 %s 失败: %s" % (p, e)); sys.exit(1)
K, D = d.get("camera_matrix"), d.get("distort_coeffs")
bad = False
if not isinstance(K, list) or len(K) != 9:
    print("[fail] %s 缺 camera_matrix(9 个数) —— 先跑功能9 标内参" % p); bad = True
if not isinstance(D, list) or len(D) < 4:
    print("[fail] %s 缺 distort_coeffs(>=4 个数) —— 先跑功能9 标内参" % p); bad = True
if not bad:
    fx, fy, cx, cy = [float(v) for v in (K[0], K[4], K[2], K[5])]
    print("[ ok ] sentry.yaml 内参: fx=%.2f fy=%.2f cx=%.2f cy=%.2f  畸变 %d 项"
          % (fx, fy, cx, cy, len(D)))
    w, h = d.get("image_width"), d.get("image_height")
    if w and h:
        dx, dy = cx - float(w) / 2.0, cy - float(h) / 2.0
        print("[info] 分辨率 %sx%s，主点偏离中心 dx=%+.1f dy=%+.1f px" % (w, h, dx, dy))
        if abs(dx) > 0.15 * float(w) or abs(dy) > 0.15 * float(h):
            print("[warn] 主点偏离画面中心 >15%%：内参可能与当前分辨率不匹配（先用功能9重标）")
sys.exit(1 if bad else 0)
PYEOF
  [ $? -eq 0 ] || fail=1
else
  err "找不到 $PROJECT_ROOT/configs/sentry.yaml"
  fail=1
fi

if [ -f "$PROJECT_ROOT/configs/calibration.yaml" ]; then
  "$PY" - "$PROJECT_ROOT/configs/calibration.yaml" <<'PYEOF'
import sys, yaml
d = yaml.safe_load(open(sys.argv[1], encoding="utf-8")) or {}
need = ("pattern_cols", "pattern_rows", "center_distance_mm")
miss = [k for k in need if k not in d]
if miss:
    print("[fail] calibration.yaml 缺 %s" % ", ".join(miss)); sys.exit(1)
print("[ ok ] calibration.yaml 标定板: %s×%s 圆点，间距 %s mm（findCirclesGrid 用的对称圆点板）"
      % (d["pattern_cols"], d["pattern_rows"], d["center_distance_mm"]))
PYEOF
  [ $? -eq 0 ] || fail=1
else
  err "找不到 $PROJECT_ROOT/configs/calibration.yaml"
  fail=1
fi

# ---------------------------------------------------------------- 3) 图形界面
if [ -n "${DISPLAY:-}" ]; then
  if "$PY" -c 'import ctypes,sys; X=ctypes.CDLL("libX11.so.6"); X.XOpenDisplay.argtypes=[ctypes.c_char_p]; X.XOpenDisplay.restype=ctypes.c_void_p; sys.exit(0 if X.XOpenDisplay(None) else 1)' 2>/dev/null; then
    ok "图形界面可用（DISPLAY=$DISPLAY）"
  else
    err "DISPLAY=$DISPLAY 但打不开 X 显示：请在图形桌面终端运行"
    fail=1
  fi
else
  err "DISPLAY 未设置：采集和标定都要弹 OpenCV 窗口，必须在图形桌面终端运行"
  fail=1
fi

# ---------------------------------------------------------------- 4) 硬件
usb_list="$(lsusb 2>/dev/null || true)"
case "$usb_list" in
  *2bdf:*) ok "检测到海康相机（USB 2bdf:*）" ;;
  *) warn "没看到海康相机（USB 2bdf:*）—— 真机采集需要相机；仅预览/离线标定可忽略" ;;
esac

if [ -f /opt/MVS/lib/64/libMvCameraControl.so ]; then
  ok "MVS SDK: /opt/MVS/lib/64/libMvCameraControl.so"
else
  warn "没有 /opt/MVS/lib/64/libMvCameraControl.so —— 海康相机取流不可用"
fi

port=""
if [ -f "$PROJECT_ROOT/configs/sentry.yaml" ]; then
  port="$("$PY" -c 'import sys,yaml; d=yaml.safe_load(open(sys.argv[1],encoding="utf-8")) or {}; print(d.get("com_port","") or "")' "$PROJECT_ROOT/configs/sentry.yaml" 2>/dev/null || true)"
fi
[ -n "$port" ] || port="/dev/gimbal"
if [ -e "$port" ]; then
  ok "串口云台设备: $port"
  holders="$(serial_holders "$port" 2>/dev/null || true)"
  if [ -n "$holders" ]; then
    warn "串口 $port 正被占用（先关掉 sentry_noros 等程序）:"
    printf '%s\n' "$holders" | sed 's/^/        /'
  fi
else
  dim "未发现串口设备 $port（若下位机走 CAN 可忽略；否则检查接线/udev）"
fi

can_if="can0"
if [ -f "$PROJECT_ROOT/configs/calibration.yaml" ]; then
  ci="$("$PY" -c 'import sys,yaml; d=yaml.safe_load(open(sys.argv[1],encoding="utf-8")) or {}; print(d.get("can_interface","") or "")' "$PROJECT_ROOT/configs/calibration.yaml" 2>/dev/null || true)"
  [ -n "$ci" ] && can_if="$ci"
fi
if [ -e "/sys/class/net/$can_if" ]; then
  ok "CAN 接口 $can_if 存在（可用 --source can 走官方 capture）"
else
  dim "未发现 CAN 接口 $can_if（默认自动检测会走串口 capture_serial.py）"
fi

# ---------------------------------------------------------------- 5) Python 依赖
if "$PY" -c 'import cv2, numpy, yaml' >/dev/null 2>&1; then
  ok "Python 依赖 cv2 / numpy / yaml 可导入（$PY）"
else
  err "Python 依赖缺失（cv2 / numpy / yaml），请用 $PY 检查"
  fail=1
fi
if "$PY" -c 'import ctypes; ctypes.CDLL("libXtst.so.6")' >/dev/null 2>&1; then
  ok "libXtst 可用（标定自动推进）"
else
  warn "libXtst 不可用 —— 标定时需加 --manual 手动按任意键"
fi
if "$PY" - "$HERE/../09_ros2_chessboard_calib" <<'PYEOF' >/dev/null 2>&1
import sys
sys.path.insert(0, sys.argv[1])
import hik_image_publisher  # noqa: F401
PYEOF
then
  ok "可复用功能9 的海康取流模块（09_ros2_chessboard_calib/hik_image_publisher.py）"
else
  err "导入 09 的 hik_image_publisher.py 失败（串口采集需要它取图）"
  fail=1
fi
if "$PY" "$HERE/capture_serial.py" --self-test; then
  ok "串口帧解析自检通过"
else
  err "capture_serial.py --self-test 失败"
  fail=1
fi

hr
if (( fail )); then
  err "自检未通过：先解决上面 [fail] 项"
  exit 1
fi
ok "自检通过"
info "用法: bash New_Start/10_handeye_calib/start.sh"
exit 0
