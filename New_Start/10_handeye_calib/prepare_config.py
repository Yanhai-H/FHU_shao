#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""生成手眼标定用的合并配置（给 calibrate_handeye / capture 用）

为什么需要这一步
----------------
仓库自带的 configs/calibration.yaml 里没有 camera_matrix / distort_coeffs，
而 calibrate_handeye.cpp 在 load() 里会直接读这两个键 —— 直接拿它跑会抛
YAML::InvalidNode 崩掉。本脚本把：
  * 板子/相机/CAN 参数      ← configs/calibration.yaml
  * camera_matrix / distort_coeffs / R_gimbal2imubody ← configs/sentry.yaml
    （或 --intrinsics 指定的功能9 产物 calibration_result.yaml）
合并成 _run/calibration_handeye.yaml，两边都不改。
"""

import argparse
import os
import sys
import time

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))


def load_yaml(path, must_exist=False):
    if not os.path.exists(path):
        if must_exist:
            print("[错误] 配置文件不存在: %s" % path)
            sys.exit(2)
        return {}
    with open(path, "r", encoding="utf-8") as fh:
        doc = yaml.safe_load(fh)
    return doc if isinstance(doc, dict) else {}


def check_numbers(vals, name, allowed):
    if not isinstance(vals, list):
        print("[错误] %s 不是列表（来自配置）" % name)
        sys.exit(2)
    try:
        out = [float(v) for v in vals]
    except (TypeError, ValueError):
        print("[错误] %s 里有非数字: %r" % (name, vals))
        sys.exit(2)
    if len(out) not in allowed:
        print("[错误] %s 有 %d 个数，应为 %s 之一" % (name, len(out), sorted(allowed)))
        sys.exit(2)
    return out


def fmt_num(v):
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, int):
        return str(v)
    if isinstance(v, float):
        if v == 0.0:
            return "0.0"
        return repr(v)
    return None


def fmt_val(v):
    if isinstance(v, (list, tuple)):
        return "[%s]" % ", ".join(fmt_num(float(x)) or repr(float(x)) for x in v)
    n = fmt_num(v)
    if n is not None:
        return n
    # 字符串：YAML 里双引号包起来最稳（/dev/gimbal、2bdf:0001、can0 等）
    s = str(v)
    return '"%s"' % s.replace("\\", "\\\\").replace('"', '\\"')


def main(argv=None):
    ap = argparse.ArgumentParser(description="合并生成手眼标定用 yaml 配置")
    ap.add_argument("--base", default=os.path.join(PROJECT_ROOT, "configs/calibration.yaml"),
                    help="基础配置（板子/相机/CAN 参数）")
    ap.add_argument("--sentry", default=os.path.join(PROJECT_ROOT, "configs/sentry.yaml"),
                    help="提供 camera_matrix / distort_coeffs / R_gimbal2imubody 的配置")
    ap.add_argument("--intrinsics", default=None,
                    help="可选：功能9 生成的 calibration_result.yaml（含 camera_matrix/distort_coeffs）")
    ap.add_argument("--cols", type=int, default=None, help="圆点板列数（覆盖 base 的 pattern_cols）")
    ap.add_argument("--rows", type=int, default=None, help="圆点板行数（覆盖 base 的 pattern_rows）")
    ap.add_argument("--center-distance-mm", type=float, default=None,
                    help="圆点间距 mm（覆盖 base 的 center_distance_mm）")
    ap.add_argument("--com-port", default=None,
                    help="串口云台设备（默认取 sentry.yaml 的 com_port，没有则 /dev/gimbal）")
    ap.add_argument("--exposure-ms", type=float, default=None,
                    help="覆盖当前相机曝光 ms（默认取 sentry.yaml 的 exposure_ms）")
    ap.add_argument("--gain", type=float, default=None,
                    help="覆盖当前相机增益 dB（默认取 sentry.yaml 的 gain）")
    ap.add_argument("--out", default=os.path.join(HERE, "_run", "calibration_handeye.yaml"),
                    help="输出配置文件路径")
    ap.add_argument("--data-dir", default=os.path.join(HERE, "_run", "img_with_q"),
                    help="采集数据目录（有图时检查内参主点与图像分辨率是否匹配）")
    args = ap.parse_args(argv)

    base = load_yaml(args.base, must_exist=True)
    sentry = load_yaml(args.sentry)
    intr = load_yaml(args.intrinsics) if args.intrinsics else {}

    cols = args.cols if args.cols is not None else base.get("pattern_cols")
    rows = args.rows if args.rows is not None else base.get("pattern_rows")
    dist = (args.center_distance_mm if args.center_distance_mm is not None
            else base.get("center_distance_mm"))
    if cols is None or rows is None or dist is None:
        print("[错误] 缺少板子参数：pattern_cols / pattern_rows / center_distance_mm"
              "（在 %s 里补，或用 --cols/--rows/--center-distance-mm 传）" % args.base)
        return 2
    cols, rows, dist = int(cols), int(rows), float(dist)
    if cols < 3 or rows < 3 or dist <= 0:
        print("[错误] 板子参数非法: %dx%d 间距 %g mm" % (cols, rows, dist))
        return 2

    K_src = "intrinsics"
    K = intr.get("camera_matrix") if args.intrinsics else None
    D = intr.get("distort_coeffs") if args.intrinsics else None
    if K is None:
        K = sentry.get("camera_matrix")
        D = sentry.get("distort_coeffs")
        K_src = args.sentry
    if K is None or D is None:
        print("[错误] 找不到 camera_matrix / distort_coeffs：")
        print("       先跑功能9（ROS2 方格标定）把内参写进 %s，或用 --intrinsics 指定" % args.sentry)
        return 2
    K = check_numbers(K, "camera_matrix", {9})
    D = check_numbers(D, "distort_coeffs", {4, 5, 8})

    R_g2ib = sentry.get("R_gimbal2imubody")
    if R_g2ib is None:
        R_g2ib = base.get("R_gimbal2imubody", [1, 0, 0, 0, 1, 0, 0, 0, 1])
    R_g2ib = check_numbers(R_g2ib, "R_gimbal2imubody", {9})

    com_port = (args.com_port or sentry.get("com_port") or "/dev/gimbal")
    cam_name = base.get("camera_name", "hikrobot")
    out_map = {
        "pattern_cols": cols,
        "pattern_rows": rows,
        "center_distance_mm": dist,
        "R_gimbal2imubody": R_g2ib,
        "camera_matrix": K,
        "distort_coeffs": D,
    }
    # 手眼标定单帧重投影误差上限（px）：超过的帧会被标定程序丢弃
    out_map["max_reproj_px"] = float(base.get("max_reproj_px", 5.0))
    # 供 capture / capture_serial 使用
    for key in ("image_width", "image_height", "vid_pid",
                "quaternion_canid", "bullet_speed_canid", "send_canid", "can_interface"):
        if key in base:
            out_map[key] = base[key]
    # 当前相机参数：优先取 sentry.yaml（现场正在用的配置），没有再用 calibration.yaml 兜底
    cam_src = []
    for key in ("exposure_ms", "gain"):
        if key in sentry:
            out_map[key] = sentry[key]
            cam_src.append(key)
        elif key in base:
            out_map[key] = base[key]
    out_map["camera_name"] = cam_name
    out_map["com_port"] = com_port
    cam_note = "sentry.yaml" if cam_src else "calibration.yaml"
    if args.exposure_ms is not None:
        out_map["exposure_ms"] = float(args.exposure_ms)
        cam_note = "命令行覆盖"
    if args.gain is not None:
        out_map["gain"] = float(args.gain)
        cam_note = "命令行覆盖"

    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    lines = [
        "# 由 prepare_config.py 生成  %s" % time.strftime("%Y-%m-%d %H:%M:%S"),
        "# 来源: base=%s" % args.base,
        "#       内参=%s" % K_src,
        "# 手眼标定直接读本文件；不要手改，改完重新跑 start.sh 即可。",
    ]
    for k, v in out_map.items():
        lines.append("%s: %s" % (k, fmt_val(v)))
    with open(args.out, "w", encoding="utf-8", newline="\n") as fh:
        fh.write("\n".join(lines) + "\n")

    print("[配置] 板子: %d×%d 圆点，间距 %g mm" % (cols, rows, dist))
    print("[配置] 内参来源: %s" % K_src)
    print("[配置] 相机参数: exposure_ms=%s gain=%s（来源: %s）"
          % (out_map.get("exposure_ms", "-"), out_map.get("gain", "-"), cam_note))
    print("[配置] fx=%.3f fy=%.3f cx=%.3f cy=%.3f  畸变 %d 项"
          % (K[0], K[4], K[2], K[5], len(D)))
    # 内参主点 vs 采集图实际分辨率：不匹配先警告（旧内参/旧相机/旧分辨率最常见坑）
    try:
        import glob
        import cv2
        jpgs = sorted(glob.glob(os.path.join(args.data_dir, "*.jpg")))
        if jpgs:
            img = cv2.imread(jpgs[0], cv2.IMREAD_GRAYSCALE)
            if img is not None:
                h, w = img.shape[:2]
                dx, dy = K[2] - w / 2.0, K[5] - h / 2.0
                print("[配置] 采集图分辨率 %dx%d，内参主点偏离中心 dx=%+.1f dy=%+.1f px"
                      % (w, h, dx, dy))
                if abs(dx) > 0.1 * w or abs(dy) > 0.1 * h:
                    print("[警告] 内参主点与采集图分辨率严重不匹配：内参可能不是这台相机/"
                          "当前分辨率标出来的 → 先用功能9重标内参")
    except Exception:
        pass
    if "image_width" in out_map and "image_height" in out_map:
        w, h = float(out_map["image_width"]), float(out_map["image_height"])
        dx, dy = K[2] - w / 2.0, K[5] - h / 2.0
        print("[配置] 分辨率 %g×%g，主点偏离中心 dx=%+.1f dy=%+.1f px" % (w, h, dx, dy))
        if abs(dx) > 0.15 * w or abs(dy) > 0.15 * h:
            print("[警告] 主点偏离画面中心 >15%：内参可能和当前分辨率不匹配"
                  "（先用功能9重标内参）")
    print("[保存] %s" % args.out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
