#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""drive_x_only.py —— 台架测试：直接通过 /dev/gimbal 让底盘只沿车体 x 轴走

用于 4 轮全向轮（轮轴指向圆心、滚向沿切线，45°/135°/225°/315° 布局）底盘：
本脚本只发 **x 轴速度**，vy 恒 0、wz 恒 0（y 轴不动、不旋转）。

  帧格式：
    --frame merged (默认) → 38 B 'S','X'：帧里只有 vx/wz，没有 vy 字段；
                            电控按自己的 45° 全向轮混速把 vx 分到四个轮子。
    --frame omni          → 42 B 'S','Y'：vx=v, vy=0, wz=0（电控已支持 'S','Y' 时用）。

注意：本脚本独占 /dev/gimbal，运行前必须先停掉 start.sh / sentry_noros！
     先 --print-only 看将发送的字节/轮速，再实跑；先小速度（0.10~0.15 m/s）。

用法：
  /usr/bin/python3 drive_x_only.py --print-only --vx 0.15
  /usr/bin/python3 drive_x_only.py --vx 0.15 --sec 3
  /usr/bin/python3 drive_x_only.py --frame omni --vx 0.10 --sec 2
"""
import argparse
import math
import os
import select
import struct
import sys
import termios
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import elec_protocol as ep  # noqa: E402

# 45° 全向轮（4 轮位于圆周 45°/135°/225°/315°，轮轴指向圆心 → 驱动/滚向沿切线）
# 轮 i 的切向单位向量 t_i = (-sinθ, cosθ)；纯 x 前进需要的轮面线速度 ∝ -sinθ * vx
#   45°(左前) 与 135°(左后)：-0.707*vx（一侧两轮反转）
#   225°(右后) 与 315°(右前)：+0.707*vx（另一侧两轮正转）
# 若某些电机接线极性相反，电控里对该轮取反即可；wz 会给四轮叠加同号项。
WHEEL_ANGLES_DEG = (45.0, 135.0, 225.0, 315.0)


def wheel_speeds_mps(vx, vy, wz, wheel_radius=0.06, track_radius=0.20):
    """45° 切向全向轮：返回四个轮子的轮面线速度参考 (m/s)，仅用于打印对照。"""
    out = []
    for deg in WHEEL_ANGLES_DEG:
        th = math.radians(deg)
        # 接触点速度沿切向 t=(-sinθ, cosθ) 的分量 + 自转项 R*wz
        out.append(-math.sin(th) * vx + math.cos(th) * vy + track_radius * wz)
    return out


def encode_frame(frame, vx, vy, wz, nav_mode):
    """只打包；云台段全 0（不控制云台）。"""
    if frame == "omni":
        return ep.encode_combined_omni(0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                                       nav_mode, vx, vy, wz)
    return ep.encode_combined(0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                              nav_mode, vx, wz)


def open_serial(port):
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attr = termios.tcgetattr(fd)
    iflag, oflag, cflag, lflag = attr[0], attr[1], attr[2], attr[3]
    iflag &= ~(termios.IGNBRK | termios.BRKINT | termios.PARMRK | termios.ISTRIP |
               termios.INLCR | termios.IGNCR | termios.ICRNL | termios.IXON | termios.IXOFF)
    oflag &= ~termios.OPOST
    lflag &= ~(termios.ECHO | termios.ECHONL | termios.ICANON | termios.ISIG | termios.IEXTEN)
    cflag &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB)
    cflag |= termios.CS8 | termios.CLOCAL | termios.CREAD
    attr[0], attr[1], attr[2], attr[3] = iflag, oflag, cflag, lflag
    attr[4] = termios.B115200
    attr[5] = termios.B115200
    attr[6][termios.VMIN] = 0
    attr[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attr)
    return fd


def main():
    ap = argparse.ArgumentParser(description="只发 x 轴速度的底盘台架测试")
    ap.add_argument("--port", default="/dev/gimbal", help="串口设备（默认 /dev/gimbal）")
    ap.add_argument("--frame", choices=("merged", "omni"), default="merged",
                    help="merged=38B 'S','X'（无 vy 字段，默认）；omni=42B 'S','Y'（vy=0）")
    ap.add_argument("--vx", type=float, default=0.15, help="x 轴速度 m/s（默认 0.15，正=车体前）")
    ap.add_argument("--sec", type=float, default=3.0, help="运行秒数（默认 3；结束自动发停车）")
    ap.add_argument("--rate", type=float, default=20.0, help="下发频率 Hz（默认 20）")
    ap.add_argument("--print-only", action="store_true", help="不打开串口，只打印帧和轮速参考")
    a = ap.parse_args()

    vx, vy, wz = float(a.vx), 0.0, 0.0
    f_go = encode_frame(a.frame, vx, vy, wz, 1)
    f_stop = encode_frame(a.frame, 0.0, 0.0, 0.0, 0)
    ws = wheel_speeds_mps(vx, vy, wz)
    print("帧=%s 长度=%d 运行 %.1fs @ %.0fHz  vx=%+.3f vy=%+.3f wz=%+.3f"
          % (a.frame, len(f_go), a.sec, a.rate, vx, vy, wz))
    print("45° 全向轮轮速参考 (m/s，按 45/135/225/315° 顺序，接线反向的轮子取相反号):")
    print("  " + ", ".join("%+.3f" % w for w in ws))
    print("go  :", f_go.hex())
    print("stop:", f_stop.hex())
    if a.print_only:
        print("[print-only] 未打开串口 / 未发送")
        return 0

    if not os.path.exists(a.port):
        print("[错误] 串口 %s 不存在（先检查 udev / USB 线；或先停掉 start.sh）" % a.port)
        return 2
    try:
        fd = open_serial(a.port)
    except Exception as e:
        print("[错误] 打开 %s 失败: %s" % (a.port, e))
        return 2

    period = 1.0 / max(1.0, a.rate)
    sent = 0
    try:
        t0 = time.monotonic()
        nxt = t0
        while True:
            now = time.monotonic()
            if now - t0 >= a.sec:
                break
            # 顺手把上行 47 B 读掉，避免串口接收缓冲堆满
            try:
                r, _, _ = select.select([fd], [], [], 0)
                if r:
                    os.read(fd, 4096)
            except OSError:
                pass
            if now >= nxt:
                os.write(fd, f_go)
                sent += 1
                nxt = now + period
            else:
                time.sleep(min(0.005, nxt - now))
        # 停车帧连发 0.4 s，确保电控收到 nav_mode=0
        t_stop = time.monotonic()
        while time.monotonic() - t_stop < 0.4:
            os.write(fd, f_stop)
            time.sleep(period)
        print("已发送 %d 帧 x 速度，随后 0.4s 停车帧，退出" % sent)
    finally:
        try:
            os.close(fd)
        except OSError:
            pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
