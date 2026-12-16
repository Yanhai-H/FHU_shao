#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""camera_calibration 标定结果 → sp_vision_25 的 sentry.yaml 内参格式

输入（位置参数，可省略）
-----------------------
  * 省略          → 自动读 /tmp/calibrationdata.tar.gz
                    （cameracalibrator 点 SAVE 时写的那份）
  * xxx.tar.gz    → 自动找包里的 ost.yaml
  * ost.yaml      → 直接读（从 tar 里解出来的文件）

输出（默认打到 stdout）
-----------------------
  image_width: 1440
  image_height: 1080
  camera_matrix: [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
  distort_coeffs: [k1, k2, p1, p2, k3]

用法
----
  /usr/bin/python3 calib_to_sentry.py                       # 打印片段
  /usr/bin/python3 calib_to_sentry.py -o calib.yaml         # 存成文件
  /usr/bin/python3 calib_to_sentry.py --apply ../../configs/sentry.yaml
                                                            # 就地替换 4 个键（先备份）

注意
----
  * 只有 5 参数模型 (plumb_bob: k1,k2,p1,p2,k3) 与 sp_vision_25 的
    distort_coeffs 语义完全一致。若标定时用了 --k-coefficients 3（8 参数
    rational_polynomial），前 5 个相同、后 3 个（k4,k5,k6）会被丢弃并告警。
  * 标定分辨率 = 发布给 cameracalibrator 的图像分辨率。image_width/height
    必须和它一致，否则 solver.cpp 按内参解算会整体偏移。
"""

import argparse
import os
import re
import shutil
import sys
import tarfile
import time

import yaml

DEFAULT_TAR = "/tmp/calibrationdata.tar.gz"


# ---------------------------------------------------------------- 输入

def read_calibration_text(path):
    """返回 (文本, 来源描述)。支持 tar.gz / tgz / 文本 yaml。"""
    if path is None:
        if not os.path.exists(DEFAULT_TAR):
            print("[错误] 没找到 %s。" % DEFAULT_TAR)
            print("       先在 cameracalibrator 里采样并点 SAVE；或把 tar.gz / ost.yaml 路径传进来。")
            sys.exit(2)
        path = DEFAULT_TAR

    if not os.path.exists(path):
        print("[错误] 文件不存在: %s" % path)
        sys.exit(2)

    lower = path.lower()
    if lower.endswith((".tar.gz", ".tgz", ".tar")):
        with tarfile.open(path, "r:*") as tf:
            names = [m.name for m in tf.getmembers() if m.isfile()]
            pick = None
            for cand in ("ost.yaml", "./ost.yaml", "ost.yml"):
                if cand in names:
                    pick = cand
                    break
            if pick is None:
                cands = [n for n in names if n.lower().endswith((".yaml", ".yml"))]
                if cands:
                    pick = cands[0]
            if pick is None:
                print("[错误] %s 里没有 yaml/yml（含: %s）" % (path, ", ".join(names[:8])))
                sys.exit(2)
            text = tf.extractfile(pick).read().decode("utf-8", "replace")
            return text, "%s:%s" % (path, pick)

    with open(path, "r", encoding="utf-8", errors="replace") as fh:
        return fh.read(), path


def _numbers(node, name):
    """camera_matrix / distortion_coefficients 可能是 {rows,cols,data} 或裸 list。"""
    vals = node.get("data") if isinstance(node, dict) else node
    if not isinstance(vals, list):
        raise ValueError("%s 找不到数值列表 data" % name)
    out = [float(v) for v in vals]
    return out


def parse_calibration(text):
    doc = yaml.safe_load(text)
    if not isinstance(doc, dict):
        raise ValueError("YAML 顶层不是映射（不是 camera_calibration 的 ost.yaml？）")

    for key in ("camera_matrix", "distortion_coefficients", "image_width", "image_height"):
        if key not in doc:
            raise ValueError("缺少键 %s（不是 camera_calibration 的 ost.yaml？）" % key)

    K = _numbers(doc["camera_matrix"], "camera_matrix")
    if len(K) != 9:
        raise ValueError("camera_matrix 有 %d 个数，应为 9" % len(K))
    D = _numbers(doc["distortion_coefficients"], "distortion_coefficients")

    w = int(doc["image_width"])
    h = int(doc["image_height"])
    if w <= 0 or h <= 0:
        raise ValueError("image_width/height 非法: %s x %s" % (w, h))

    model = str(doc.get("distortion_model", "plumb_bob"))
    notes = []
    if len(D) == 4:
        D = D + [0.0]
        notes.append("原畸变系数只有 4 个，补 k3=0")
    elif len(D) < 4:
        raise ValueError("distortion_coefficients 只有 %d 个，至少要 4 个" % len(D))
    elif len(D) > 5:
        notes.append(
            "畸变系数 %d 个（模型 %s）：sp_vision_25 只用 OpenCV 5 参数 "
            "k1,k2,p1,p2,k3，丢弃后 %d 个（k4,k5,k6）"
            % (len(D), model, len(D) - 5))
        D = D[:5]
    elif len(D) == 5 and model not in ("plumb_bob", "rational_polynomial", ""):
        notes.append("畸变模型是 %s，按 OpenCV 5 参数顺序 [k1,k2,p1,p2,k3] 处理，请确认" % model)

    return {
        "K": K, "D": D[:5], "w": w, "h": h,
        "model": model, "name": str(doc.get("camera_name", "")),
        "notes": notes,
    }


# ---------------------------------------------------------------- 输出

def fmt(x):
    """保留双精度、去掉多余尾巴：0.0 写 0.0，2414.935… 原样保留。"""
    x = float(x)
    if x == 0.0:
        return "0.0"
    return repr(x)


def fmt_list(vals):
    return "[%s]" % ", ".join(fmt(v) for v in vals)


def main_point_report(cal):
    K, w, h = cal["K"], cal["w"], cal["h"]
    fx, fy, cx, cy = K[0], K[4], K[2], K[5]
    dx, dy = cx - w / 2.0, cy - h / 2.0
    lines = [
        "[结果] 分辨率 %dx%d，模型 %s%s"
        % (w, h, cal["model"], ("，camera_name=%s" % cal["name"]) if cal["name"] else ""),
        "[结果] fx=%.3f  fy=%.3f  cx=%.3f  cy=%.3f" % (fx, fy, cx, cy),
        "[结果] 主点相对画面中心: dx=%+.2f px, dy=%+.2f px" % (dx, dy),
    ]
    if abs(dx) > 0.15 * w or abs(dy) > 0.15 * h:
        lines.append("[警告] 主点偏离画面中心超过 15%：标定时是否用了别的分辨率 / 裁剪过图像？")
    if not (0.2 * w <= fx <= 30 * w) or not (0.2 * h <= fy <= 30 * h):
        lines.append("[警告] fx/fy 与图像尺寸不匹配，检查标定图分辨率与 --size/--square。")
    return lines


def render_block(cal, src_desc):
    K, D, w, h = cal["K"], cal["D"], cal["w"], cal["h"]
    out = [
        "# 由 calib_to_sentry.py 生成  %s" % time.strftime("%Y-%m-%d %H:%M:%S"),
        "# 来源: %s" % src_desc,
        "# 标定分辨率 %dx%d, 畸变模型 %s" % (w, h, cal["model"]),
        "image_width: %d" % w,
        "image_height: %d" % h,
        "camera_matrix: %s" % fmt_list(K),
        "distort_coeffs: %s" % fmt_list(D),
    ]
    return "\n".join(out) + "\n"


def apply_to_config(path, cal):
    """就地替换 yaml 里 4 个键，保留其它内容/注释/行尾（sentry.yaml 是 CRLF）。"""
    if not os.path.exists(path):
        print("[错误] 配置文件不存在: %s" % path)
        sys.exit(2)
    with open(path, "r", encoding="utf-8", newline="") as fh:
        raw = fh.read()
    eol_default = "\r\n" if "\r\n" in raw else "\n"
    lines = raw.splitlines(keepends=True)

    wanted = [
        ("image_width", str(cal["w"])),
        ("image_height", str(cal["h"])),
        ("camera_matrix", fmt_list(cal["K"])),
        ("distort_coeffs", fmt_list(cal["D"])),
    ]
    summary = []
    for key, val in wanted:
        pat = re.compile(r"^(\s*)%s\s*:" % re.escape(key))
        hit = -1
        for i, line in enumerate(lines):
            body = line.rstrip("\r\n")
            if body.lstrip().startswith("#"):
                continue
            if pat.match(body):
                hit = i
                break
        if hit >= 0:
            body = lines[hit].rstrip("\r\n")
            eol = lines[hit][len(body):] or eol_default
            indent = pat.match(body).group(1)
            old = body.split(":", 1)[1].strip()
            lines[hit] = "%s%s: %s%s" % (indent, key, val, eol)
            summary.append("  第 %d 行 %s: %s -> %s" % (hit + 1, key, _short(old), _short(val)))
        else:
            lines.append("%s: %s%s" % (key, val, eol_default))
            summary.append("  [追加] %s: %s（原文件没有这个键）" % (key, _short(val)))

    backup = "%s.bak.%s" % (path, time.strftime("%Y%m%d-%H%M%S"))
    shutil.copy2(path, backup)
    with open(path, "w", encoding="utf-8", newline="") as fh:
        fh.write("".join(lines))
    return backup, summary


def _short(text, n=48):
    text = " ".join(str(text).split())
    return text if len(text) <= n else text[:n - 3] + "..."


# ---------------------------------------------------------------- 入口

def main(argv=None):
    ap = argparse.ArgumentParser(
        description="camera_calibration 标定结果 → sentry.yaml 内参格式")
    ap.add_argument("input", nargs="?", default=None,
                    help="标定结果：tar.gz 或 ost.yaml（省略 → /tmp/calibrationdata.tar.gz）")
    ap.add_argument("-o", "--output", default=None, help="把片段写到文件（默认打印）")
    ap.add_argument("--apply", metavar="CONFIG", default=None,
                    help="就地替换该 yaml 的 image_width/image_height/camera_matrix/distort_coeffs（先备份）")
    args = ap.parse_args(argv)

    text, src_desc = read_calibration_text(args.input)
    try:
        cal = parse_calibration(text)
    except Exception as exc:
        print("[错误] 解析失败: %s" % exc)
        return 2

    for line in main_point_report(cal):
        print(line)
    for note in cal["notes"]:
        print("[提示] %s" % note)

    block = render_block(cal, src_desc)
    if args.output:
        with open(args.output, "w", encoding="utf-8") as fh:
            fh.write(block)
        print("[保存] %s" % args.output)
    else:
        print("\n" + block)

    if args.apply:
        backup, summary = apply_to_config(args.apply, cal)
        print("[改写] %s" % args.apply)
        for line in summary:
            print(line)
        print("[备份] %s" % backup)
        print("[提醒] 重启使用该配置的程序才会生效；image_width/height 必须和实际取流分辨率一致。")

    return 0


if __name__ == "__main__":
    sys.exit(main())
