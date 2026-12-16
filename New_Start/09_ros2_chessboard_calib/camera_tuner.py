#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""海康相机调参窗口（独立程序：只预览+调参，不发布 ROS、不用 source ROS）

什么时候用它：
  * 标定时：直接 `bash start.sh` 就已经自带同一个调参窗口（发布器带 --ui），不用单独跑。
  * 平时只想调增益/曝光看画面：跑这个程序即可，不开 ROS、不占话题、不依赖 cameracalibrator。

用法:
  /usr/bin/python3 camera_tuner.py                    # 用相机当前参数
  /usr/bin/python3 camera_tuner.py --exposure-ms 15 --gain 8
  /usr/bin/python3 camera_tuner.py --preview-width 1280 --camera 0

窗口里：
  * 三条滑块：Gain (dB)、Exposure (ms)、Brightness（相机支持才有）
      - Exposure 用对数刻度（曝光范围常是几十 us ~ 1 s）
      - 拖动立即写相机（MV_CC_SetFloatValue / SetIntValue）
  * 左上角叠加当前数值 + 画面均值 mean x/255（判断过曝/过暗）
  * s：把当前参数存到同目录 camera_tune.json（可以照着填进 start.sh 参数）
  * q 或 Esc：退出

注意：相机是独占的，MVS 客户端 / 别的发布器开着时本程序打不开设备。
"""

import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import hik_image_publisher as hik  # noqa: E402


def main(argv=None):
    ap = argparse.ArgumentParser(description="海康相机调参窗口（不发布 ROS）")
    ap.add_argument("--camera", type=int, default=0, help="相机索引（默认 0）")
    ap.add_argument("--exposure-ms", type=float, default=0.0,
                    help="初始曝光 ms；0 = 用相机当前值")
    ap.add_argument("--gain", type=float, default=None, help="初始增益 dB；缺省 = 用相机当前值")
    ap.add_argument("--preview-width", type=int, default=1280, help="预览图宽度（默认 1280）")
    args = ap.parse_args(argv)

    try:
        src = hik.HikSource(args.camera,
                            exposure_us=args.exposure_ms * 1000.0 if args.exposure_ms > 0 else 0,
                            gain=args.gain)
    except Exception as exc:
        print("[错误] %s" % exc)
        return 1

    print("[信息] 已连接 %s —— 拖动滑块调 Gain/曝光，s 保存，q/Esc 退出" % src.model)
    tuner = None
    try:
        tuner = hik.CameraTuner(src.cam, src.mvs, args.preview_width)
        while True:
            bgr = src.read()
            if bgr is None:
                print("[警告] 取帧超时")
                continue
            if not tuner.tick(bgr):
                break
    except KeyboardInterrupt:
        pass
    finally:
        if tuner is not None:
            tuner.close()
        src.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
