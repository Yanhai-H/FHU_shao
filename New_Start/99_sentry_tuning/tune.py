#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""
tune.py —— 功能99 命令行热调参（不经过 WebSocket，原子写 control.json）

C++ 每 200ms 轮询 control.json，写下去 0.2s 内生效、无需重启。

用法：
  /usr/bin/python3 New_Start/99_sentry_tuning/tune.py --show
  /usr/bin/python3 New_Start/99_sentry_tuning/tune.py ekf_accel_var=200 ekf_meas_scale=0.8
  /usr/bin/python3 New_Start/99_sentry_tuning/tune.py fire_enable=false camera.exposure_ms=2.0
  /usr/bin/python3 New_Start/99_sentry_tuning/tune.py mode_override=1 camera.roi_w=1920 camera.roi_h=1080
  /usr/bin/python3 New_Start/99_sentry_tuning/tune.py --reset        # 清空成 {}（回到 Control 默认值）
  /usr/bin/python3 New_Start/99_sentry_tuning/tune.py --dry-run ...  # 只打印将写入什么

说明：
  · 每次只把命令行给的键合并进现有 control.json，不会重置其他字段。
  · 数值按 src/sentry_ros2.cpp apply_control 的 clamp 范围夹紧；bool 写 true/false；
    frame_mode 写 auto/merged/legacy；未知键直接丢弃并告警。
  · 默认操作 _run/99_tune/control.json，可 --control 指定（功能12 是 _run/12_ros2/control.json）。
"""

import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import tune_schema as ts  # noqa: E402

DEFAULT_CONTROL = os.path.join(ROOT, "_run", "99_tune", "control.json")


def parse_val(s):
    """优先按 JSON 解析（数字/true/false/null），失败当字符串"""
    try:
        return json.loads(s)
    except ValueError:
        return s


def main():
    ap = argparse.ArgumentParser(
        description="功能99 命令行热调参：写 control.json，C++ 200ms 内生效",
        epilog="示例：tune.py ekf_accel_var=200 fire_enable=false camera.exposure_ms=2.0",
    )
    ap.add_argument("--control", default=DEFAULT_CONTROL, help="control.json 路径（默认 _run/99_tune/control.json）")
    ap.add_argument("--show", action="store_true", help="显示当前 control.json")
    ap.add_argument("--reset", action="store_true", help="清空 control.json（恢复 Control 结构体默认值）")
    ap.add_argument("--dry-run", action="store_true", help="只打印将写入的内容，不落盘")
    ap.add_argument("kv", nargs="*", help="key=value 列表；相机字段写 camera.exposure_ms=2.0")
    args = ap.parse_args()

    cur = ts.read_control(args.control)

    if args.show or (not args.kv and not args.reset):
        print("# %s" % args.control)
        print(json.dumps(cur, ensure_ascii=False, indent=2))
        if not args.kv and not args.reset:
            return 0

    if args.reset:
        if args.dry_run:
            print("将清空:", args.control)
            return 0
        ts.write_control(args.control, {})
        print("已清空:", args.control)
        return 0

    patch = {}
    for item in args.kv:
        if "=" not in item:
            print("格式错误（需要 key=value）:", item, file=sys.stderr)
            return 2
        k, v = item.split("=", 1)
        k = k.strip()
        v = parse_val(v.strip())
        if k.startswith("camera."):
            sub = k.split(".", 1)[1]
            patch.setdefault("camera", {})[sub] = v
        else:
            patch[k] = v

    clean, warns = ts.sanitize(patch)
    for w in warns:
        print("[警告]", w)
    if not clean:
        print("没有有效字段，未写入", file=sys.stderr)
        return 2

    new = ts.deep_merge(cur, clean)
    # 打印旧 → 新（没写过的显示 (未设置)）
    for k, v in clean.items():
        if k == "camera":
            old_cam = cur.get("camera") if isinstance(cur.get("camera"), dict) else {}
            for ck, cv in v.items():
                print("camera.%s: %s → %s" % (ck, old_cam.get(ck, "(未设置)"), cv))
        else:
            print("%s: %s → %s" % (k, cur.get(k, "(未设置)"), v))

    if args.dry_run:
        print("(--dry-run，未写入)")
        return 0

    ts.write_control(args.control, new)
    print("已写入:", args.control, "（C++ 200ms 内热加载生效）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
