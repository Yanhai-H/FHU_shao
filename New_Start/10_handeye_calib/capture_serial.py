#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""手眼标定采集（海康相机 + 串口云台四元数）

官方 calibration/capture.cpp 走 io::CBoard（SocketCAN），本机没有 can0 或
下位机走串口时用不了。本脚本采集出的数据与官方 capture 完全同格式：

    <out>/1.jpg   <out>/1.txt     # txt 一行：w x y z（四元数）
    <out>/2.jpg   <out>/2.txt
    ...

采集完交给官方 build/calibrate_handeye 做手眼标定（start.sh 自动串起来）。

按键
----
  s   保存当前画面 + 当前四元数（云台先停稳再按）
  q / Esc / 关窗口   退出

串口协议（io/gimbal/gimbal.hpp，43 字节小端，帧头 'S','P'）
-----------------------------------------------------------
  [0:2] 'SP'  [2] mode  [3:19] q wxyz(4f)  [19:39] yaw..bullet_speed(5f)
  [39:41] bullet_count(u16)  [41:43] crc16（CRC-16/MCRF4XX，覆盖 0..40）

自检（不需要相机和串口）
------------------------
  /usr/bin/python3 capture_serial.py --self-test
"""

import argparse
import math
import os
import struct
import sys
import threading
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
HIK_DIR = os.path.abspath(os.path.join(HERE, "..", "09_ros2_chessboard_calib"))

FRAME_LEN = 43
HEAD = b"SP"


def crc16(data):
    """与 tools/crc.cpp get_crc16 一致：反射 0x8408，初值 0xFFFF，无最终异或。"""
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
    return crc


class FrameParser:
    """累积缓冲 + 找 'SP' 帧头 + CRC 失败滑 1 字节重同步。"""

    def __init__(self):
        self.buf = bytearray()
        self.bad_crc = 0
        self.ok = 0

    def feed(self, chunk):
        """喂入原始字节，返回本次解析出的四元数列表 [(w,x,y,z), ...]。"""
        out = []
        if chunk:
            self.buf.extend(chunk)
        while True:
            idx = self.buf.find(HEAD)
            if idx < 0:
                # 末尾可能是下一帧帧头的前半个 'S'，留着
                if self.buf and self.buf[-1] == HEAD[0]:
                    del self.buf[:-1]
                else:
                    self.buf.clear()
                break
            if idx > 0:
                del self.buf[:idx]
            if len(self.buf) < FRAME_LEN:
                break
            frame = bytes(self.buf[:FRAME_LEN])
            want = struct.unpack_from("<H", frame, 41)[0]
            if crc16(frame[:41]) == want:
                q = struct.unpack_from("<4f", frame, 3)
                n = math.sqrt(sum(float(v) * v for v in q))
                if n > 1e-6 and all(math.isfinite(v) for v in q):
                    out.append(tuple(float(v) / n for v in q))
                self.ok += 1
                del self.buf[:FRAME_LEN]
            else:
                self.bad_crc += 1
                del self.buf[:1]
        return out


def open_serial(port, baud):
    """termios 原始模式 8N1 打开串口；失败抛异常。"""
    import termios

    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        attr = termios.tcgetattr(fd)
        iflag, oflag, cflag, lflag = attr[0], attr[1], attr[2], attr[3]
        iflag &= ~(termios.IGNBRK | termios.BRKINT | termios.PARMRK | termios.ISTRIP |
                   termios.INLCR | termios.IGNCR | termios.ICRNL | termios.IXON)
        oflag &= ~termios.OPOST
        lflag &= ~(termios.ECHO | termios.ECHONL | termios.ICANON | termios.ISIG |
                   termios.IEXTEN)
        cflag &= ~(termios.CSIZE | termios.PARENB)
        cflag |= termios.CS8 | termios.CREAD | termios.CLOCAL
        baud_const = getattr(termios, "B%d" % int(baud))
        cc = attr[6]
        cc[termios.VMIN] = 0
        cc[termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW,
                          [iflag, oflag, cflag, lflag, baud_const, baud_const, cc])
        termios.tcflush(fd, termios.TCIOFLUSH)
    except Exception:
        os.close(fd)
        raise
    return fd


class SerialQuatReader:
    """后台线程读串口，保存最新四元数与时间戳。"""

    def __init__(self, port, baud):
        self.port = port
        self.fd = open_serial(port, baud)
        self.parser = FrameParser()
        self.lock = threading.Lock()
        self.q = None
        self.q_t = 0.0
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        while not self.stop_event.is_set():
            try:
                chunk = os.read(self.fd, 256)
            except BlockingIOError:
                chunk = b""
            except OSError:
                break
            if chunk:
                for q in self.parser.feed(chunk):
                    with self.lock:
                        self.q = q
                        self.q_t = time.monotonic()
            else:
                time.sleep(0.005)

    def latest(self, max_age=0.5):
        """返回 (q, age)；没有或过期返回 (None, age/None)。"""
        with self.lock:
            if self.q is None:
                return None, None
            age = time.monotonic() - self.q_t
            return self.q, age

    def close(self):
        self.stop_event.set()
        if self.thread.is_alive():
            self.thread.join(timeout=0.5)
        try:
            os.close(self.fd)
        except OSError:
            pass


def next_index(out_dir):
    mx = 0
    try:
        for name in os.listdir(out_dir):
            stem, ext = os.path.splitext(name)
            if ext.lower() in (".jpg", ".txt") and stem.isdigit():
                mx = max(mx, int(stem))
    except OSError:
        pass
    return mx + 1


def quat_to_ypr_deg(q):
    w, x, y, z = q
    yaw = math.degrees(math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))
    s = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.degrees(math.asin(s))
    roll = math.degrees(math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y)))
    return yaw, pitch, roll


def make_frame(q, mode=1):
    """构造一帧 43 字节（自检用）。"""
    buf = bytearray(FRAME_LEN)
    buf[0:2] = HEAD
    buf[2] = mode
    struct.pack_into("<4f", buf, 3, *q)
    struct.pack_into("<5f", buf, 19, 0.0, 0.0, 0.0, 0.0, 15.0)
    struct.pack_into("<H", buf, 39, 0)
    struct.pack_into("<H", buf, 41, crc16(bytes(buf[:41])))
    return bytes(buf)


def self_test():
    q = (0.9238795, 0.0, 0.0, 0.3826834)  # 绕 z 45°
    good = make_frame(q)
    bad = bytearray(good)
    bad[10] ^= 0xFF  # 破坏 payload，CRC 应失败
    p = FrameParser()
    # 垃圾 + 半帧 + 好帧 + 坏帧 + 好帧，测试重同步
    res = []
    res += p.feed(b"\x00\x01garbage")
    res += p.feed(good[:17])
    res += p.feed(good[17:])
    res += p.feed(bytes(bad))
    res += p.feed(good)
    assert len(res) == 2, "期望解析出 2 帧，实际 %d" % len(res)
    for w, x, y, z in res:
        assert abs(w - q[0]) < 1e-5 and abs(z - q[3]) < 1e-5, "四元数不对: %r" % ((w, x, y, z),)
    assert p.ok == 2 and p.bad_crc >= 1, "统计不对 ok=%d bad=%d" % (p.ok, p.bad_crc)
    y, pt, r = quat_to_ypr_deg(res[0])
    assert abs(y - 45.0) < 1e-3 and abs(pt) < 1e-3 and abs(r) < 1e-3, (y, pt, r)
    print("[自检] 串口帧解析/CRC/重同步/四元数反解 通过")
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description="手眼标定采集（海康相机 + 串口云台四元数）")
    ap.add_argument("--config", default=os.path.join(HERE, "_run", "calibration_handeye.yaml"),
                    help="合并配置（start.sh 生成的 _run/calibration_handeye.yaml）")
    ap.add_argument("--out", default=os.path.join(HERE, "_run", "img_with_q"),
                    help="输出目录（默认 _run/img_with_q）")
    ap.add_argument("--cols", type=int, default=None, help="圆点板列数（默认取配置）")
    ap.add_argument("--rows", type=int, default=None, help="圆点板行数（默认取配置）")
    ap.add_argument("--camera", type=int, default=0, help="海康相机索引（默认 0）")
    ap.add_argument("--exposure-ms", type=float, default=None,
                    help="曝光 ms（默认取配置 exposure_ms；太暗就加大，如 10 或 15）")
    ap.add_argument("--gain", type=float, default=None,
                    help="增益 dB（默认取配置 gain；太暗可加到 16~24）")
    ap.add_argument("--com-port", default=None, help="串口设备（默认取配置 com_port）")
    ap.add_argument("--baud", type=int, default=115200, help="串口波特率（默认 115200）")
    ap.add_argument("--preview-width", type=int, default=1280, help="预览图最大宽度（默认 1280）")
    ap.add_argument("--self-test", action="store_true", help="只做解析器自检（不需要硬件）")
    args = ap.parse_args(argv)

    if args.self_test:
        return self_test()

    try:
        import yaml
        with open(args.config, "r", encoding="utf-8") as fh:
            cfg = yaml.safe_load(fh) or {}
    except Exception as exc:
        print("[错误] 读配置失败 %s: %s" % (args.config, exc))
        print("       先跑 start.sh（会自动生成合并配置）")
        return 2

    cols = int(args.cols if args.cols is not None else cfg.get("pattern_cols", 10))
    rows = int(args.rows if args.rows is not None else cfg.get("pattern_rows", 7))
    port = args.com_port or cfg.get("com_port") or "/dev/gimbal"
    exposure_ms = float(args.exposure_ms if args.exposure_ms is not None
                        else cfg.get("exposure_ms", 3.0))
    gain = args.gain
    if gain is None:
        g = cfg.get("gain")
        gain = float(g) if g is not None else None

    if not os.path.exists(port):
        print("[错误] 串口设备不存在: %s" % port)
        print("       检查下位机接线 / udev 规则；或改用 CAN 采集: start.sh --source can")
        return 2
    try:
        reader = SerialQuatReader(port, args.baud)
    except Exception as exc:
        print("[错误] 打开串口 %s 失败: %s" % (port, exc))
        return 2

    os.makedirs(args.out, exist_ok=True)
    count = next_index(args.out)
    saved = 0
    last_saved_q = None
    q_ok, q_age = reader.latest()
    if q_ok is None:
        print("[警告] 串口 %s 暂时没收到四元数帧（检查波特率/下位机是否上电发帧）；"
              "仍会打开预览，但保存前需要收到 q" % port, flush=True)
    else:
        print("[信息] 串口 %s 已收到四元数帧" % port, flush=True)

    try:
        import cv2
        if HIK_DIR not in sys.path:
            sys.path.insert(0, HIK_DIR)
        try:
            from hik_image_publisher import HikSource
        except Exception as exc:
            print("[错误] 无法导入 09 的海康取流模块（%s）: %s" % (HIK_DIR, exc))
            reader.close()
            return 2
        try:
            src = HikSource(index=args.camera, exposure_us=exposure_ms * 1000.0, gain=gain)
        except Exception as exc:
            print("[错误] 打开海康相机失败: %s" % exc)
            print("       先关掉 MVS 客户端；确认相机已插好（lsusb | grep 2bdf:）")
            reader.close()
            return 2

        win = "handeye capture (s=save, q=quit)"
        cv2.namedWindow(win, cv2.WINDOW_NORMAL)
        print("[信息] 相机已开，输出目录: %s（从编号 %d 开始）" % (args.out, count), flush=True)
        print("[信息] 曝光 %.1f ms  增益 %s dB（画面太暗可加 --exposure-ms 10 --gain 16）"
              % (exposure_ms, ("%.1f" % gain) if gain is not None else "-"),
              flush=True)
        print("[操作] 云台转到不同姿态停稳后按 s 保存；按 q 退出", flush=True)

        try:
            while True:
                bgr = src.read()
                if bgr is None:
                    time.sleep(0.02)
                    continue
                h, w = bgr.shape[:2]
                scale = min(1.0, float(args.preview_width) / float(w))
                if scale < 1.0:
                    prev = cv2.resize(bgr, (int(round(w * scale)), int(round(h * scale))),
                                      interpolation=cv2.INTER_AREA)
                else:
                    prev = bgr.copy()

                gray = cv2.cvtColor(prev, cv2.COLOR_BGR2GRAY)
                found, centers = cv2.findCirclesGrid(gray, (cols, rows), None)
                if found and centers is not None and len(centers) == cols * rows:
                    cv2.drawChessboardCorners(prev, (cols, rows), centers, True)

                q, age = reader.latest()
                if q is not None and age is not None and age < 0.6:
                    yaw, pitch, roll = quat_to_ypr_deg(q)
                    status = "q OK  %.2fs  yaw %.1f pitch %.1f roll %.1f" % (age, yaw, pitch, roll)
                    color = (0, 200, 0)
                else:
                    status = "NO QUATERNION" + ("" if age is None else "  %.1fs" % age)
                    color = (0, 0, 255)
                lines = [
                    "board %dx%d: %s" % (cols, rows, "FOUND" if found else "not found"),
                    status,
                    "mean %.0f/255  exp %.1fms gain %s" % (
                        float(gray.mean()), exposure_ms,
                        ("%.1f" % gain) if gain is not None else "-"),
                    "saved: %d   next: %d   [s]=save [q]=quit" % (saved, count),
                ]
                for i, text in enumerate(lines):
                    tc = color if i == 1 else ((0, 255, 255) if i == 2 else (255, 255, 255))
                    cv2.putText(prev, text, (12, 26 + 26 * i), cv2.FONT_HERSHEY_SIMPLEX,
                                0.7, (0, 0, 0), 3, cv2.LINE_AA)
                    cv2.putText(prev, text, (12, 26 + 26 * i), cv2.FONT_HERSHEY_SIMPLEX,
                                0.7, tc, 1, cv2.LINE_AA)

                cv2.imshow(win, prev)
                key = cv2.waitKey(30)
                if cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1:
                    break
                if key in (ord("q"), ord("Q"), 27):
                    break
                if key in (ord("s"), ord("S")):
                    q, age = reader.latest()
                    deadline = time.time() + 1.0
                    while (q is None or age is None or age > 0.5) and time.time() < deadline:
                        time.sleep(0.05)
                        q, age = reader.latest()
                    if q is None or age is None or age > 0.8:
                        print("[跳过] 没收到新的四元数帧（检查串口/波特率/下位机）", flush=True)
                        continue
                    img_path = os.path.join(args.out, "%d.jpg" % count)
                    q_path = os.path.join(args.out, "%d.txt" % count)
                    ok_img = cv2.imwrite(img_path, bgr)
                    if not ok_img:
                        print("[错误] 写图片失败: %s" % img_path, flush=True)
                        continue
                    with open(q_path, "w", encoding="utf-8") as fh:
                        fh.write("%.10f %.10f %.10f %.10f\n" % q)
                    # 顺手检查这张图能不能识别圆点板：识别不到就提示，避免白拍
                    try:
                        g_full = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
                        cb_ok, _cb_c = cv2.findCirclesGrid(g_full, (cols, rows), None)
                    except Exception:
                        cb_ok = False
                    # 姿态变化提示：云台没动就按 s 等于白拍（手眼标定要云台姿态有变化）
                    if last_saved_q is not None:
                        dot = abs(sum(float(a) * float(b) for a, b in zip(q, last_saved_q)))
                        d_deg = math.degrees(2.0 * math.acos(min(1.0, dot)))
                        if d_deg < 2.0:
                            print("[警告] 第 %d 张和上一张云台姿态只差 %.2f°（几乎没动）；"
                                  "转云台到新姿态停稳再按 s" % (count, d_deg), flush=True)
                    last_saved_q = q
                    if cb_ok:
                        print("[保存] %d  q=(%.4f, %.4f, %.4f, %.4f)  %.1fs 前  圆点板=识别到"
                              % (count, q[0], q[1], q[2], q[3], age), flush=True)
                    else:
                        print("[警告] 第 %d 张没识别到圆点板（保存了但标定会判失败）；"
                              "请让板子完整入画/对焦/调亮后再按 s" % count, flush=True)
                        print("[保存] %d  q=(%.4f, %.4f, %.4f, %.4f)  %.1fs 前  圆点板=未识别"
                              % (count, q[0], q[1], q[2], q[3], age), flush=True)
                    count += 1
                    saved += 1
        finally:
            try:
                src.close()
            except Exception:
                pass
            cv2.destroyAllWindows()
    except KeyboardInterrupt:
        pass
    finally:
        reader.close()

    print("[完成] 本次保存 %d 组，目录: %s" % (saved, args.out), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
