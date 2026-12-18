#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""gen_config.py —— 从 configs/*.yaml 生成一份能直接跑的运行配置

只做三件不改语义的事：
  1. 补 com_port（哨兵走串口，sentry.yaml 是 CBoard 时代的，没有这个键）
  2. device: GPU → CPU（本机 OpenVINO 没有 GPU 插件时会直接抛 ov::Exception）
  3. 记录来源与生成时间，方便回看
  4. 功能13：默认写入海康 USB 传输最大化参数（usb_throughput_limit_mbs=0 关闭限制、
     usb_max_fps=0 最大帧率、usb_pixel_format=BayerRG8 1 字节/像素、
     usb_roi_width/height=0 全幅；--usb-roi 1920x1080 可缩 ROI 提帧率）；
     加 --no-usb-max 可完全不写这些键（等价功能7行为）

用法：
  ./gen_config.py                            # sentry.yaml -> _run/sentry.run.yaml
  ./gen_config.py -c standard3               # 扩展名可省
  ./gen_config.py -c sentry.yaml -o _run/x.yaml
  ./gen_config.py --device CPU --com-port /dev/ttyACM0
  ./gen_config.py --usb-roi 1920x1080        # ROI 裁切到 1920x1080（帧率 59.6→113fps）
"""

import argparse
import datetime
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

try:
    import yaml
except ImportError:
    sys.exit("[FAIL] 需要 PyYAML：/usr/bin/python3 -m pip install pyyaml")


def main():
    ap = argparse.ArgumentParser(description="生成哨兵运行配置")
    ap.add_argument("-c", "--config", default="sentry.yaml", help="configs/ 下的文件名或完整路径")
    ap.add_argument("-o", "--out", default="", help="输出路径，默认 _run/<name>.run.yaml")
    ap.add_argument("--device", default="CPU", help="OpenVINO 设备，默认 CPU（GPU 需插件可用）")
    ap.add_argument("--com-port", default="/dev/gimbal", help="串口设备，默认 /dev/gimbal")
    ap.add_argument("--keep-device", action="store_true", help="保留原 yaml 的 device 不覆盖")
    ap.add_argument("--no-usb-max", action="store_true",
                    help="不写 usb_* 传输参数（相机沿用自身当前设置）")
    ap.add_argument("--usb-throughput", type=float, default=0.0,
                    help="USB 吞吐上限 MB/s；0 = 关闭限制(最大带宽)，默认 0")
    ap.add_argument("--usb-fps", type=float, default=0.0,
                    help="相机帧率上限 fps；0 = 最大帧率，默认 0")
    ap.add_argument("--usb-pixel-format", default="BayerRG8",
                    help="像素格式（BayerRG8=1字节/像素最省带宽；空=不改），默认 BayerRG8")
    ap.add_argument("--usb-roi", default="0x0",
                    help="ROI 分辨率 WxH（如 1920x1080 / 1280x720，居中裁切、缩小视场换帧率）；"
                         "0x0 = 全幅（3072x2048），默认 0x0")
    ap.add_argument("--overrides", default="",
                    help="功能13.1：启动项覆盖 yaml（tune.html 启动项卡片写入的 startup_overrides.yaml）；"
                         "合并进运行配置，下次启动生效")
    args = ap.parse_args()

    src = args.config
    if not os.path.isabs(src):
        if not src.startswith("configs" + os.sep) and not src.startswith("configs/"):
            src = os.path.join("configs", src)
        if not os.path.splitext(src)[1]:
            src += ".yaml"
        # 相对路径一律相对仓库根，避免 cwd 不同时找不到
        src = os.path.join(ROOT, src)
    if not os.path.exists(src):
        alt = os.path.join(ROOT, "configs", os.path.basename(src))
        if os.path.exists(alt):
            src = alt
        else:
            sys.exit("[FAIL] 找不到配置: %s" % src)

    with open(src, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f) or {}

    changes = []

    if not cfg.get("com_port"):
        cfg["com_port"] = args.com_port
        changes.append("com_port=%s" % args.com_port)
    elif args.com_port != "/dev/gimbal":
        cfg["com_port"] = args.com_port
        changes.append("com_port=%s(覆盖)" % args.com_port)

    if not args.keep_device:
        old = cfg.get("device", "")
        if old.upper() != args.device.upper():
            cfg["device"] = args.device
            changes.append("device=%s→%s" % (old or "(无)", args.device))

    # ---- 功能13：USB 传输最大化参数（写进运行配置，io::Camera 读这些键）
    if not args.no_usb_max:
        try:
            roi_w, roi_h = [int(v) for v in args.usb_roi.lower().replace("×", "x").split("x")]
        except ValueError:
            sys.exit("[FAIL] --usb-roi 格式应为 WxH，例如 1920x1080（0x0 = 全幅）")
        cfg["usb_throughput_limit_mbs"] = float(args.usb_throughput)
        cfg["usb_max_fps"] = float(args.usb_fps)
        cfg["usb_pixel_format"] = str(args.usb_pixel_format or "")
        cfg["usb_roi_width"] = int(roi_w)
        cfg["usb_roi_height"] = int(roi_h)
        changes.append("usb: limit=%gMB/s fps=%g pix=%s roi=%dx%d" % (
            args.usb_throughput, args.usb_fps, args.usb_pixel_format or "(不改)", roi_w, roi_h))

    # ---- 功能13.1：启动项覆盖（tune.html 的启动项卡片 → startup_overrides.yaml）
    if args.overrides:
        ov_path = args.overrides
        if not os.path.isabs(ov_path):
            ov_path = os.path.join(ROOT, ov_path)
        if os.path.exists(ov_path):
            try:
                with open(ov_path, "r", encoding="utf-8") as f:
                    ov = yaml.safe_load(f) or {}
                if isinstance(ov, dict):
                    n = 0
                    for k, v in ov.items():
                        if v is None:
                            continue
                        if isinstance(v, dict) and isinstance(cfg.get(k), dict):
                            merged = dict(cfg[k])
                            merged.update(v)
                            cfg[k] = merged
                        else:
                            cfg[k] = v
                        n += 1
                    changes.append("启动覆盖=%s(%d项)" % (os.path.basename(ov_path), n))
            except Exception as e:
                print("[cfg] 警告: 读取启动覆盖失败 %s: %s（已忽略）" % (ov_path, e))

    out = args.out or os.path.join("_run", os.path.splitext(os.path.basename(src))[0] + ".run.yaml")
    if not os.path.isabs(out):
        out = os.path.join(ROOT, out)
    os.makedirs(os.path.dirname(out) or ".", exist_ok=True)

    header = (
        "# 由 gen_config.py 生成，请勿手改（改 configs/ 下的源文件）\n"
        "# 源文件: %s\n# 生成时间: %s\n# 变更: %s\n\n"
        % (src, datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"), "，".join(changes) or "无")
    )
    with open(out, "w", encoding="utf-8") as f:
        f.write(header)
        yaml.safe_dump(cfg, f, allow_unicode=True, sort_keys=False)

    print("[cfg] %s -> %s" % (src, out))
    print("[cfg] 变更: %s" % ("，".join(changes) or "无"))
    # 打印关键项，便于和电控/相机对表
    for k in ("camera_name", "exposure_ms", "gain", "vid_pid", "device", "yolo_name", "com_port",
              "enemy_color", "usb_throughput_limit_mbs", "usb_max_fps", "usb_pixel_format",
              "usb_roi_width", "usb_roi_height"):
        if k in cfg:
            print("[cfg]   %-14s = %s" % (k, cfg[k]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
