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
  预览窗口底部滑块   实时调 Gain (dB) / Exposure (ms)（拖动立即写相机，
                     保存的图用当时参数；--exposure-ms/--gain 只是初始值）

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


def find_circles_robust(cv2, gray, cols, rows):
    """先原图找圆点板，失败再用 CLAHE / 自适应阈值兜底（暗图、低对比度很常见）。"""
    ok, centers = cv2.findCirclesGrid(gray, (cols, rows), None)
    if ok and centers is not None:
        return ok, centers
    clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
    enhanced = clahe.apply(gray)
    ok, centers = cv2.findCirclesGrid(enhanced, (cols, rows), None)
    if ok and centers is not None:
        return ok, centers
    th = cv2.adaptiveThreshold(enhanced, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
                               cv2.THRESH_BINARY, 101, 5)
    return cv2.findCirclesGrid(th, (cols, rows), None)


def read_camera_params(src):
    """从海康 SDK 读相机当前参数（曝光 ms / 增益 dB / 分辨率）；读不到的项为 None。"""
    out = {"exposure_ms": None, "gain": None, "width": None, "height": None}
    try:
        m, cam = src.mvs, src.cam
    except AttributeError:
        return out
    for key, node, scale in (("exposure_ms", "ExposureTime", 1.0 / 1000.0),
                             ("gain", "Gain", 1.0)):
        try:
            st = m.MVCC_FLOATVALUE()
            m.memset(m.byref(st), 0, m.sizeof(st))
            if cam.MV_CC_GetFloatValue(node, st) == 0:
                out[key] = float(st.fCurValue) * scale
        except Exception:
            pass
    for key, node in (("width", "Width"), ("height", "Height")):
        try:
            st = m.MVCC_INTVALUE()
            m.memset(m.byref(st), 0, m.sizeof(st))
            if cam.MV_CC_GetIntValue(node, st) == 0:
                out[key] = int(st.nCurValue)
        except Exception:
            pass
    return out


class CameraTrackbars:
    """主预览窗口上的 Exposure / Gain 滑块：拖动立即写相机（采集时热调）。

    * 范围取自相机节点（get_float_range → [min, max, cur]）；曝光单位 µs、
      滑块显示 ms，用对数刻度（曝光跨度可达 15µs~1s，线性拖不动）。
    * 相机不支持/范围读不到就不建对应滑块；创建失败只在调用处警告，采集照常。
    """

    N = 1000

    def __init__(self, cv2, win, src, exposure_ms, gain):
        self.cv2 = cv2
        self.win = win
        self.src = src
        self.exposure_ms = exposure_ms
        self.gain = gain
        self.exp_rng = None
        self.gain_rng = None
        self.s_exp = -1
        self.s_gain = -1
        self.status = ""

        q = getattr(src, "get_float_range", None)
        if callable(q):
            try:
                self.exp_rng = q("ExposureTime")   # µs
            except Exception:
                self.exp_rng = None
            try:
                self.gain_rng = q("Gain")          # dB
            except Exception:
                self.gain_rng = None

        if self.exp_rng:
            lo, hi, cur = self.exp_rng
            if self.exposure_ms is None:
                self.exposure_ms = cur / 1000.0
            us = max(lo, min(hi, self.exposure_ms * 1000.0))
            self.exposure_ms = us / 1000.0
            s = self._log(us, lo, hi)
            cv2.createTrackbar("Exposure (ms)", win, s, self.N, lambda x: None)
            self.s_exp = s
        if self.gain_rng:
            lo, hi, cur = self.gain_rng
            if self.gain is None:
                self.gain = cur
            self.gain = max(lo, min(hi, float(self.gain)))
            s = self._lin(self.gain, lo, hi)
            cv2.createTrackbar("Gain (dB)", win, s, self.N, lambda x: None)
            self.s_gain = s

    def _lin(self, v, lo, hi):
        if hi <= lo:
            return 0
        return max(0, min(self.N, int(round((v - lo) / (hi - lo) * self.N))))

    def _unlin(self, s, lo, hi):
        return lo + (hi - lo) * s / self.N

    def _log(self, v, lo, hi):
        lo = max(lo, 1e-6)
        if hi <= lo or v <= 0:
            return 0
        return max(0, min(self.N, int(round(
            math.log(max(v, lo) / lo) / math.log(hi / lo) * self.N))))

    def _unlog(self, s, lo, hi):
        lo = max(lo, 1e-6)
        return lo * (hi / lo) ** (s / self.N)

    def tick(self):
        """轮询滑块变化 → 写相机；返回 (exposure_ms, gain, status)。"""
        cv2 = self.cv2
        if self.s_exp >= 0:
            try:
                s = cv2.getTrackbarPos("Exposure (ms)", self.win)
            except cv2.error:
                s = -1
            if s >= 0 and s != self.s_exp:
                lo, hi, _ = self.exp_rng
                us = self._unlog(s, lo, hi)
                ret = self.src.set_exposure_us(us)
                if ret == 0:
                    self.s_exp = s
                    self.exposure_ms = us / 1000.0
                    self.status = ""
                else:
                    self.status = "Exposure set failed ret=0x%x" % ret
        if self.s_gain >= 0:
            try:
                s = cv2.getTrackbarPos("Gain (dB)", self.win)
            except cv2.error:
                s = -1
            if s >= 0 and s != self.s_gain:
                lo, hi, _ = self.gain_rng
                db = self._unlin(s, lo, hi)
                ret = self.src.set_gain(db)
                if ret == 0:
                    self.s_gain = s
                    self.gain = db
                    self.status = ""
                else:
                    self.status = "Gain set failed ret=0x%x" % ret
        return self.exposure_ms, self.gain, self.status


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

    # 曝光/增益滑块：映射可逆 + tick 写相机
    tb = CameraTrackbars.__new__(CameraTrackbars)
    for v in (20.0, 500.0, 15000.0, 300000.0):
        s = tb._log(v, 15.0, 1000000.0)
        back = tb._unlog(s, 15.0, 1000000.0)
        assert abs(math.log(back / v)) < 0.02, (v, s, back)
    for v in (0.0, 12.5, 24.0):
        s = tb._lin(v, 0.0, 24.0)
        back = tb._unlin(s, 0.0, 24.0)
        assert abs(back - v) < 0.05, (v, s, back)

    class _FakeCv:
        def __init__(self, pos):
            self.pos = pos

        def getTrackbarPos(self, name, win):
            return self.pos[name]

    class _FakeSrc:
        def __init__(self):
            self.calls = []

        def set_exposure_us(self, us):
            self.calls.append(("exp", us))
            return 0

        def set_gain(self, db):
            self.calls.append(("gain", db))
            return 0

    fsrc = _FakeSrc()
    tb2 = CameraTrackbars.__new__(CameraTrackbars)
    tb2.cv2 = _FakeCv({"Exposure (ms)": 500, "Gain (dB)": 250})
    tb2.win = "w"
    tb2.src = fsrc
    tb2.exp_rng = [15.0, 1000000.0, 15000.0]
    tb2.gain_rng = [0.0, 24.0, 10.0]
    tb2.s_exp = 0
    tb2.s_gain = 0
    tb2.exposure_ms = 0.015
    tb2.gain = 0.0
    tb2.status = ""
    exp, g, st = tb2.tick()
    assert len(fsrc.calls) == 2 and st == "", (fsrc.calls, st)
    assert abs(exp - tb2._unlog(500, 15.0, 1000000.0) / 1000.0) < 1e-9, exp
    assert abs(g - tb2._unlin(250, 0.0, 24.0)) < 1e-6, g
    assert tb2.s_exp == 500 and tb2.s_gain == 250
    # 滑块没动 → 不重复写相机
    tb2.tick()
    assert len(fsrc.calls) == 2, fsrc.calls
    print("[自检] 曝光/增益滑块映射与写入 通过")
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
                    help="相机曝光初始值 ms（窗口里可拖 Exposure 滑块再实时改；默认不改）")
    ap.add_argument("--gain", type=float, default=None,
                    help="相机增益初始值 dB（窗口里可拖 Gain 滑块再实时改；默认不改）")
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
    cfg_exp = cfg.get("exposure_ms")
    cfg_exp = float(cfg_exp) if cfg_exp is not None else None
    cfg_gain = cfg.get("gain")
    cfg_gain = float(cfg_gain) if cfg_gain is not None else None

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
            # 默认不改相机曝光/增益：读相机当前生效的参数（与 sentry 运行时一致）；
            # 传了 --exposure-ms / --gain 才写入相机覆盖
            src = HikSource(
                index=args.camera,
                exposure_us=(args.exposure_ms * 1000.0) if args.exposure_ms is not None else None,
                gain=args.gain)
        except Exception as exc:
            print("[错误] 打开海康相机失败: %s" % exc)
            print("       先关掉 MVS 客户端；确认相机已插好（lsusb | grep 2bdf:）")
            reader.close()
            return 2

        cam_params = read_camera_params(src)
        exposure_ms = cam_params["exposure_ms"]
        if exposure_ms is None:
            exposure_ms = (args.exposure_ms if args.exposure_ms is not None
                           else (cfg_exp if cfg_exp is not None else 3.0))
        gain = cam_params["gain"]
        if gain is None:
            gain = args.gain if args.gain is not None else cfg_gain

        win = "handeye capture (s=save, q=quit)"
        cv2.namedWindow(win, cv2.WINDOW_NORMAL)
        print("[信息] 相机已开，输出目录: %s（从编号 %d 开始）" % (args.out, count), flush=True)
        print("[信息] 当前相机参数（SDK 读回）: 曝光 %.2f ms  增益 %s dB  分辨率 %s×%s"
              % (exposure_ms, ("%.2f" % gain) if gain is not None else "-",
                 cam_params["width"] if cam_params["width"] else "-",
                 cam_params["height"] if cam_params["height"] else "-"),
              flush=True)
        print("[信息] 默认用相机当前值；画面太暗/太亮可在预览窗口拖 Exposure / Gain 滑块"
              "（实时生效，保存按当时值），或用 --exposure-ms 15 --gain 16 设初始值",
              flush=True)
        # 内参主点 vs 相机分辨率：不匹配先警告（手眼标定会整体偏）
        try:
            K = cfg.get("camera_matrix")
            if K and cam_params["width"] and cam_params["height"]:
                w, h = int(cam_params["width"]), int(cam_params["height"])
                cx, cy = float(K[2]), float(K[5])
                dx, dy = cx - w / 2.0, cy - h / 2.0
                if abs(dx) > 0.1 * w or abs(dy) > 0.1 * h:
                    print("[警告] 内参主点 cx=%.1f cy=%.1f 与相机分辨率 %dx%d 中心偏差 "
                          "(%+.0f, %+.0f) px：内参可能不是这台相机/当前分辨率的 → "
                          "先用功能9重标内参，否则手眼标定结果会错" % (cx, cy, w, h, dx, dy),
                          flush=True)
                else:
                    print("[信息] 内参主点与相机分辨率匹配: cx=%.1f cy=%.1f（%dx%d）"
                          % (cx, cy, w, h), flush=True)
        except (TypeError, ValueError, IndexError):
            pass
        print("[操作] 云台转到不同姿态停稳后按 s 保存；按 q 退出", flush=True)
        # 标定采集时热调曝光/增益：在主预览窗口挂两条滑块（拖动立即写相机）
        trackbar = None
        tb_status = ""
        try:
            trackbar = CameraTrackbars(cv2, win, src, exposure_ms, gain)
            if trackbar.s_exp >= 0 or trackbar.s_gain >= 0:
                parts = []
                if trackbar.s_exp >= 0:
                    parts.append("Exposure")
                if trackbar.s_gain >= 0:
                    parts.append("Gain")
                print("[信息] 预览窗口底部滑块可实时调 %s（拖动立即写相机；"
                      "保存的图用当时参数；--exposure-ms/--gain 只是初始值）"
                      % " / ".join(parts), flush=True)
            else:
                print("[警告] 相机不返回曝光/增益范围（GetFloatValue 失败），未建滑块；"
                      "仍可用 --exposure-ms/--gain 设初值", flush=True)
        except Exception as exc:
            print("[警告] 曝光/增益滑块创建失败: %s（采集继续；仍可用 --exposure-ms/--gain）"
                  % exc, flush=True)
            trackbar = None

        try:
            while True:
                bgr = src.read()
                if bgr is None:
                    time.sleep(0.02)
                    continue
                if trackbar is not None:
                    try:
                        exposure_ms, gain, tb_status = trackbar.tick()
                    except Exception as exc:
                        print("[警告] 滑块应用失败，已停用滑块: %s" % exc, flush=True)
                        trackbar = None
                        tb_status = ""
                h, w = bgr.shape[:2]
                scale = min(1.0, float(args.preview_width) / float(w))
                if scale < 1.0:
                    prev = cv2.resize(bgr, (int(round(w * scale)), int(round(h * scale))),
                                      interpolation=cv2.INTER_AREA)
                else:
                    prev = bgr.copy()

                gray = cv2.cvtColor(prev, cv2.COLOR_BGR2GRAY)
                found, centers = find_circles_robust(cv2, gray, cols, rows)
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
                    "mean %.0f/255  exp %.2fms gain %s" % (
                        float(gray.mean()), exposure_ms,
                        ("%.2f" % gain) if gain is not None else "-"),
                    "saved: %d   next: %d   [s]=save [q]=quit" % (saved, count),
                ]
                if trackbar is not None:
                    lines.append("sliders: Exposure / Gain = live (drag to tune)")
                if tb_status:
                    lines.append(tb_status)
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
                        cb_ok, _cb_c = find_circles_robust(cv2, g_full, cols, rows)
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
                    exp_txt = "exp %.2fms gain %s" % (
                        exposure_ms, ("%.2f" % gain) if gain is not None else "-")
                    if cb_ok:
                        print("[保存] %d  q=(%.4f, %.4f, %.4f, %.4f)  %.1fs 前  圆点板=识别到  %s"
                              % (count, q[0], q[1], q[2], q[3], age, exp_txt), flush=True)
                    else:
                        print("[警告] 第 %d 张没识别到圆点板（保存了但标定会判失败）；"
                              "请让板子完整入画/对焦/调亮后再按 s" % count, flush=True)
                        print("[保存] %d  q=(%.4f, %.4f, %.4f, %.4f)  %.1fs 前  圆点板=未识别  %s"
                              % (count, q[0], q[1], q[2], q[3], age, exp_txt), flush=True)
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
