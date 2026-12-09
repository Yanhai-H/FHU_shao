#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""cfg_diff.py —— 对比 configs/ 下各配置，判断"能不能直接切"

切换配置不只是换一个 yaml：相机内参（camera_matrix）和安装外参
（R_camera2gimbal / t_camera2gimbal）是**跟着物理安装位走的**。
用 A 车的标定跑 B 车的相机，代码不报错，但解算出来的世界坐标会系统性地偏，
表现为"打靶总是偏左/偏上，调 offset 也调不平"。

用法：
  ./cfg_diff.py                    # 以 sentry.yaml 为基准，列出所有配置差异
  ./cfg_diff.py -b standard3       # 换基准
  ./cfg_diff.py -c demo -c uav     # 只看指定几个
  ./cfg_diff.py --check demo       # 只判断某一套是否完整可跑（退出码 0/1）
"""

import argparse
import os
import sys

try:
    import yaml
except ImportError:
    sys.exit("[FAIL] 需要 PyYAML：/usr/bin/python3 -m pip install pyyaml")

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
CFG_DIR = os.path.join(ROOT, "configs")

# 跑 sentry_noros 所需的最小键集合（相机 / 标定 / YOLO / 跟踪 / 决策）
REQUIRED = [
    # 识别
    "enemy_color", "yolo_name", "device", "min_confidence",
    # 相机（驱动专属键见 CAM_KEYS）
    "camera_name", "exposure_ms", "vid_pid",
    # 跟踪
    "min_detect_count", "max_temp_lost_count", "outpost_max_temp_lost_count",
    # 决策与开火
    "yaw_offset", "pitch_offset", "comming_angle", "leaving_angle",
    "decision_speed", "high_speed_delay_time", "low_speed_delay_time",
    "first_tolerance", "second_tolerance", "judge_distance", "auto_fire",
    # 标定（缺了直接 exit(1)）
    "R_gimbal2imubody", "camera_matrix", "distort_coeffs",
    "R_camera2gimbal", "t_camera2gimbal",
]

# io/camera.cpp 按 camera_name 分发，两个驱动要的键不同：
#   hikrobot   -> gain
#   mindvision -> gamma
CAM_KEYS = {"hikrobot": ["gain"], "mindvision": ["gamma"]}

SHOW = ["camera_name", "vid_pid", "exposure_ms", "gain", "device",
        "yolo_name", "min_confidence", "enemy_color", "com_port"]


def load(path):
    try:
        with open(path, "r", encoding="utf-8") as f:
            return yaml.safe_load(f) or {}
    except Exception as e:
        return {"__error__": str(e)}


def find(name):
    """接受 demo / demo.yaml / configs/demo.yaml / 绝对路径。"""
    if os.path.isabs(name):
        return name if os.path.exists(name) else None
    if name.startswith("configs" + os.sep) or name.startswith("configs/"):
        p = os.path.join(ROOT, name)
        return p if os.path.exists(p) else None
    if not os.path.splitext(name)[1]:
        name += ".yaml"
    p = os.path.join(CFG_DIR, name)
    return p if os.path.exists(p) else None


def fmt_matrix(m):
    if not m or not isinstance(m, list):
        return "-"
    # 内参按行优先的 9 个数；OpenCV 常见 3x3 展平，也可能写成 [[...]]
    flat = []
    for v in m:
        if isinstance(v, list):
            flat.extend(v)
        else:
            flat.append(v)
    if len(flat) >= 6:
        return "fx=%.1f fy=%.1f cx=%.1f cy=%.1f" % (flat[0], flat[4], flat[2], flat[5])
    return "-"


def fmt_vec(v, n=3):
    if not v:
        return "-"
    return "(" + ", ".join("%.3f" % x for x in v[:n]) + ")"


def missing_of(cfg):
    keys = list(REQUIRED)
    cam = str(cfg.get("camera_name", ""))
    keys += CAM_KEYS.get(cam, [])
    return [k for k in keys if k not in cfg]


def check_one(name):
    p = find(name)
    if not p:
        print("[FAIL] 找不到配置: %s" % name)
        return 1
    cfg = load(p)
    if "__error__" in cfg:
        print("[FAIL] %s 解析失败: %s" % (name, cfg["__error__"]))
        return 1
    miss = missing_of(cfg)
    print("%-14s %s" % (os.path.basename(p) + ":", "可跑" if not miss else "缺 %d 个键" % len(miss)))
    for k in SHOW:
        if k in cfg:
            print("    %-16s = %s" % (k, cfg[k]))
    print("    %-16s = %s" % ("camera_matrix", fmt_matrix(cfg.get("camera_matrix"))))
    print("    %-16s = %s" % ("t_camera2gimbal", fmt_vec(cfg.get("t_camera2gimbal"))))
    if miss:
        print("    缺失: %s" % " ".join(miss))
        print("    → 这套多半不是完整运行配置（片段/标定文件），不能直接 -c 切过去")
        return 1
    return 0


def main():
    ap = argparse.ArgumentParser(description="对比 configs/ 各配置，判断能否直接切换")
    ap.add_argument("-b", "--base", default="sentry.yaml", help="基准配置，默认 sentry.yaml")
    ap.add_argument("-c", "--config", action="append", default=[], help="只对比指定配置，可重复")
    ap.add_argument("--check", metavar="NAME", default="", help="只检查某套配置是否完整")
    args = ap.parse_args()

    if args.check:
        return check_one(args.check)

    names = args.config or sorted(
        os.path.splitext(f)[0] for f in os.listdir(CFG_DIR) if f.endswith((".yaml", ".yml")))

    base_p = find(args.base)
    if not base_p:
        sys.exit("[FAIL] 找不到基准配置: %s" % args.base)
    base = load(base_p)

    print("基准: %s  (fx: %s, t: %s)" % (
        os.path.basename(base_p), fmt_matrix(base.get("camera_matrix")),
        fmt_vec(base.get("t_camera2gimbal"))))
    print()
    hdr = "%-14s %-9s %-9s %-4s %-8s %-6s %-22s %-8s"
    print(hdr % ("配置", "相机", "device", "conf", "yolo", "完整", "内参(fx)", "t_z"))
    print("-" * 100)

    rows = []
    for n in names:
        p = find(n)
        if not p:
            continue
        cfg = load(p)
        if "__error__" in cfg:
            print("%-14s 解析失败" % n)
            continue
        miss = missing_of(cfg)
        cm = cfg.get("camera_matrix") or []
        fx = cm[0] if cm and not isinstance(cm[0], list) else (cm[0][0] if cm else None)
        t = cfg.get("t_camera2gimbal") or []
        tz = t[2] if len(t) > 2 else None
        mark = "是" if not miss else "否(%d)" % len(miss)
        print(hdr % (n + ".yaml", str(cfg.get("camera_name", "-")), str(cfg.get("device", "-")),
                     str(cfg.get("min_confidence", "-")), str(cfg.get("yolo_name", "-")),
                     mark, ("%.0f" % fx) if fx else "-", ("%.3f" % tz) if tz is not None else "-"))
        rows.append((n, cfg, miss, fx))

    # ---- 差异警告：只对"完整可跑"的配置提示，避免拿片段文件吓人
    print()
    bfx = base.get("camera_matrix")
    bfx = (bfx[0] if bfx and not isinstance(bfx[0], list) else (bfx[0][0] if bfx else None))
    for n, cfg, miss, fx in rows:
        if miss or n == os.path.splitext(args.base)[0]:
            continue
        notes = []
        if cfg.get("camera_name") != base.get("camera_name"):
            notes.append("相机不同(%s→%s)，驱动都不一样" % (base.get("camera_name"), cfg.get("camera_name")))
        if bfx and fx and abs(fx - bfx) / bfx > 0.02:
            notes.append("内参 fx 差 %.0f%%（%.0f→%.0f），必须用该车自己的标定" % (
                100 * (fx - bfx) / bfx, bfx, fx))
        if cfg.get("t_camera2gimbal") != base.get("t_camera2gimbal"):
            notes.append("安装外参 t 不同 %s→%s" % (
                fmt_vec(base.get("t_camera2gimbal")), fmt_vec(cfg.get("t_camera2gimbal"))))
        if cfg.get("enemy_color") != base.get("enemy_color"):
            notes.append("敌方颜色 %s→%s（配反了不会报错，只是一直 0 目标）" % (
                base.get("enemy_color"), cfg.get("enemy_color")))
        if cfg.get("device") != base.get("device"):
            notes.append("device %s→%s（gen_config 默认统一改成 CPU）" % (base.get("device"), cfg.get("device")))
        if notes:
            print("! %s:" % n)
            for x in notes:
                print("    - %s" % x)

    print()
    print("提示：完整列用 --check <name>；切换用 ./start.sh -c <name>")
    return 0


if __name__ == "__main__":
    sys.exit(main())
