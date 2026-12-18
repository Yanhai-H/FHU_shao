#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""手眼标定结果 → sentry.yaml 格式，并可就地写回配置

输入（位置参数，可省略）
-----------------------
  * 省略                       → 读同目录 _run/handeye_result.yaml
  * handeye_result.yaml        → calibrate_handeye 输出（干净 YAML）
  * calib_stdout.log           → calibrate_handeye 的标准输出日志
                                  （含 [success]/[failure] 行，会自动截取 YAML 段）

输出（默认打印到 stdout）
------------------------
  R_gimbal2imubody: [...]
  R_camera2gimbal: [...]
  t_camera2gimbal: [...]       # 单位：米

用法
----
  /usr/bin/python3 apply_result.py                          # 打印片段 + 合理性检查
  /usr/bin/python3 apply_result.py -o out.yaml              # 存成干净文件
  /usr/bin/python3 apply_result.py --apply ../../configs/sentry.yaml
                                                            # 就地替换 3 个键（先备份）

注意
----
  * R_gimbal2imubody 只是标定程序从输入配置原样抄回来的，手眼标定本身不估计它；
    这里照抄输出，正常情况下与 sentry.yaml 现有值一致（prepare_config.py 就是从
    sentry.yaml 借的）。
  * sentry.yaml 里 t_camera2gimbal 目前有被手改过的痕迹，--apply 会替换生效行；
    被注释掉的历史行保持原样不动。
"""

import argparse
import os
import re
import shutil
import sys
import time

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
DEFAULT_RESULT = os.path.join(HERE, "_run", "handeye_result.yaml")
DEFAULT_SENTRY = os.path.join(PROJECT_ROOT, "configs", "sentry.yaml")


def parse_result_text(text):
    """从日志/YAML 文本里截出 3 个键并校验。返回 (dict, source_note)。"""
    # 找第一行形如 R_gimbal2imubody: ... 的位置（允许前导空白）
    m = re.search(r"^\s*R_gimbal2imubody\s*:", text, re.M)
    if not m:
        raise ValueError("文本里找不到 R_gimbal2imubody 键（不是手眼标定输出？）")
    body = text[m.start():]
    doc = yaml.safe_load(body)
    if not isinstance(doc, dict):
        raise ValueError("截出的 YAML 不是映射")
    for key, n in (("R_gimbal2imubody", 9), ("R_camera2gimbal", 9), ("t_camera2gimbal", 3)):
        if key not in doc:
            raise ValueError("结果里缺少键 %s" % key)
        vals = doc[key]
        if not isinstance(vals, list) or len(vals) != n:
            raise ValueError("%s 应有 %d 个数，实际 %r" % (key, n, vals))
        doc[key] = [float(v) for v in vals]
    return doc, "stdout" if m.start() > 0 else "yaml"


def read_result(path):
    if path is None:
        path = DEFAULT_RESULT
    if not os.path.exists(path):
        print("[错误] 找不到标定结果: %s" % path)
        print("       先跑: bash New_Start/10_handeye_calib/start.sh --stage calib")
        sys.exit(2)
    with open(path, "r", encoding="utf-8", errors="replace") as fh:
        text = fh.read()
    try:
        doc, _ = parse_result_text(text)
    except Exception as exc:
        print("[错误] 解析 %s 失败: %s" % (path, exc))
        sys.exit(2)
    return doc, path


def fmt(x):
    x = float(x)
    if x == 0.0:
        return "0.0"
    return repr(x)


def fmt_list(vals):
    return "[%s]" % ", ".join(fmt(v) for v in vals)


def sanity_report(res):
    """返回 (lines, problems)。"""
    lines, problems = [], []
    R = np.array(res["R_camera2gimbal"], dtype=float).reshape(3, 3)
    t = np.array(res["t_camera2gimbal"], dtype=float).reshape(3)
    orth = float(np.max(np.abs(R.T @ R - np.eye(3))))
    det = float(np.linalg.det(R))
    lines.append("[结果] R_camera2gimbal 正交性 max|R^T R - I| = %.2e，det = %.6f" % (orth, det))
    if orth > 1e-3 or abs(det - 1.0) > 1e-3:
        problems.append("R_camera2gimbal 不是合格旋转矩阵（正交误差 %.2e, det=%.4f）" % (orth, det))

    # 与理想安装的偏角：R_gimbal2ideal * R_camera2gimbal 的旋转角（与 C++ 打印口径一致）
    R_g2ideal = np.array([[0.0, -1.0, 0.0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]])
    R_dev = R_g2ideal @ R
    cosang = max(-1.0, min(1.0, (np.trace(R_dev) - 1.0) / 2.0))
    ang = float(np.degrees(np.arccos(cosang)))
    lines.append("[结果] 相机与理想安装方向的夹角: %.2f°" % ang)
    tnorm = float(np.linalg.norm(t))
    lines.append("[结果] t_camera2gimbal = [%.4f, %.4f, %.4f] m，模长 %.4f m"
                 % (t[0], t[1], t[2], tnorm))
    if not (0.001 <= tnorm <= 0.6):
        problems.append("平移模长 %.4f m 超出常见范围 1 mm~60 cm（可能姿态变化太小或内参不对）" % tnorm)
    # 偏角只做展示：相机装成什么朝向都能标定成功，不是判错依据
    Rg = np.array(res["R_gimbal2imubody"], dtype=float).reshape(3, 3)
    orth_g = float(np.max(np.abs(Rg.T @ Rg - np.eye(3))))
    if orth_g > 1e-3 or abs(np.linalg.det(Rg) - 1.0) > 1e-3:
        problems.append("R_gimbal2imubody 不是合格旋转矩阵")
    return lines, problems


def render_block(res, src_desc):
    out = [
        "# 手眼标定结果（apply_result.py 生成  %s）" % time.strftime("%Y-%m-%d %H:%M:%S"),
        "# 来源: %s" % src_desc,
        "# R_gimbal2imubody: 云台系→IMU 体旋转（输入假设，原样抄回）",
        "# R_camera2gimbal: 相机系→云台系旋转（行主序 9 个数）",
        "# t_camera2gimbal: 相机光心在云台系下的平移（米）",
        "R_gimbal2imubody: %s" % fmt_list(res["R_gimbal2imubody"]),
        "R_camera2gimbal: %s" % fmt_list(res["R_camera2gimbal"]),
        "t_camera2gimbal: %s" % fmt_list(res["t_camera2gimbal"]),
    ]
    return "\n".join(out) + "\n"


def _short(text, n=52):
    text = " ".join(str(text).split())
    return text if len(text) <= n else text[:n - 3] + "..."


def apply_to_config(path, res):
    """就地替换 3 个键，保留注释/其它内容/行尾（sentry.yaml 是 CRLF）。"""
    if not os.path.exists(path):
        print("[错误] 配置文件不存在: %s" % path)
        sys.exit(2)
    with open(path, "r", encoding="utf-8", newline="") as fh:
        raw = fh.read()
    eol_default = "\r\n" if "\r\n" in raw else "\n"
    lines = raw.splitlines(keepends=True)

    wanted = [
        ("R_gimbal2imubody", fmt_list(res["R_gimbal2imubody"])),
        ("R_camera2gimbal", fmt_list(res["R_camera2gimbal"])),
        ("t_camera2gimbal", fmt_list(res["t_camera2gimbal"])),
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
            summary.append("  [追加] %s: %s（原文件没有生效的同名键）" % (key, _short(val)))

    backup = "%s.bak.%s" % (path, time.strftime("%Y%m%d-%H%M%S"))
    shutil.copy2(path, backup)
    with open(path, "w", encoding="utf-8", newline="") as fh:
        fh.write("".join(lines))
    return backup, summary


def main(argv=None):
    ap = argparse.ArgumentParser(description="手眼标定结果 → sentry.yaml 格式")
    ap.add_argument("input", nargs="?", default=None,
                    help="标定结果文件（默认 _run/handeye_result.yaml；也可传 stdout 日志）")
    ap.add_argument("-o", "--output", default=None, help="把干净 YAML 片段写到文件")
    ap.add_argument("--apply", metavar="CONFIG", nargs="?", const=DEFAULT_SENTRY, default=None,
                    help="就地替换该 yaml 的 R_gimbal2imubody/R_camera2gimbal/t_camera2gimbal"
                         "（先备份；不写路径时默认 configs/sentry.yaml）")
    ap.add_argument("--quiet", action="store_true", help="只打印写回摘要（配合 --apply）")
    args = ap.parse_args(argv)

    res, src = read_result(args.input)
    lines, problems = sanity_report(res)
    if not args.quiet:
        for line in lines:
            print(line)
        for p in problems:
            print("[警告] %s" % p)

    block = render_block(res, src)
    if args.output:
        os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
        with open(args.output, "w", encoding="utf-8") as fh:
            fh.write(block)
        print("[保存] %s" % args.output)
    elif not args.quiet:
        print("\n" + block)

    if args.apply:
        backup, summary = apply_to_config(args.apply, res)
        print("[改写] %s" % args.apply)
        for line in summary:
            print(line)
        print("[备份] %s" % backup)
        print("[提醒] 重启使用该配置的程序（如 sentry_noros）才会生效。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
