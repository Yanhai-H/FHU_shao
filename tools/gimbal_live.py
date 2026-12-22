#!/usr/bin/python3
"""读取真实 MicroUSB 虚拟串口数据（/dev/gimbal -> /dev/ttyUSB0），转发给 Foxglove。

与 tools/sim_gimbal.py 的本质区别：
    sim_gimbal.py   自己造帧写进串口（模拟下位机）
    gimbal_live.py  只读真实串口，解析下位机实际发出的字节，绝不写入

协议（与 io/gimbal/gimbal.hpp 的 GimbalToVision 逐字节一致，packed 47 字节）：
    偏移  长度  字段
    0     2     head[2] = 'S','P'
    2     1     mode            0 空闲 / 1 自瞄 / 2 小符 / 3 大符
    3     16    q[4] float32    w,x,y,z
    19    4     yaw             float32，单位由下位机决定
    23    4     yaw_vel         float32
    27    4     pitch           float32
    31    4     pitch_vel       float32
    35    4     bullet_speed    float32
    39    2     bullet_count    uint16
    41    4     timestamp_us    uint32 小端，MCU DWT 单调微秒时间戳（71.6min 回绕）
    45    2     crc16           uint16 小端，覆盖前 45 字节

CRC16: 反射多项式 0x8408，初值 0xFFFF（与 tools/crc.cpp 逐位一致，已做过 4 组基准比对）。

典型用法：
    # 1) 先探波特率（不确定下位机发多快时）
    /usr/bin/python3 tools/gimbal_live.py --port /dev/gimbal --probe

    # 2) 正式监听（另一个终端起桥 + foxglove_bridge）
    /usr/bin/python3 tools/gimbal_live.py --port /dev/gimbal --baud 115200 --verbose

    # 3) 可视化
    source /opt/ros/humble/setup.bash
    /usr/bin/python3 tools/plotter_bridge.py --port 9871 --prefix /gimbal --raw &
    ros2 run foxglove_bridge foxglove_bridge &

    Foxglove 连 ws://localhost:8765，导入 真机哨兵布局.json

重要限制：
    串口是独占资源。若 C++ 程序（standard_mpc / auto_aim_debug_mpc 等）正在运行，
    它会与本脚本瓜分同一路字节流，双方都收不全。两者只能二选一：
        看下位机原始数据  -> 停掉 C++，跑本脚本
        看视觉侧计算结果  -> 停掉本脚本，跑 auto_aim_debug_mpc（它自己 plot 到 9870）
"""

import argparse
import math
import os
import select
import socket
import struct
import sys
import time

# ---------------------------------------------------------------- 协议常量

FRAME_LEN = 47
HEAD = b"SP"

# 常见波特率。termios 里 Bxxx 常量与数值同名，用 getattr 取
BAUD_CANDIDATES = [921600, 460800, 230400, 115200, 57600, 38400, 19200, 9600]

MODE_NAME = {0: "IDLE", 1: "AUTO_AIM", 2: "SMALL_BUFF", 3: "BIG_BUFF"}


def crc16(data: bytes) -> int:
    """与 tools/crc.cpp 的 get_crc16 完全一致：反射 0x8408，初值 0xFFFF。"""
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
    return crc


def parse_frame(buf: bytes):
    """解析一帧 47 字节，返回 dict；CRC 不通过返回 None。"""
    if len(buf) != FRAME_LEN:
        return None
    if crc16(buf[:45]) != struct.unpack_from("<H", buf, 45)[0]:
        return None
    q = struct.unpack_from("<4f", buf, 3)
    yaw, yaw_vel, pitch, pitch_vel, bullet_speed = struct.unpack_from("<5f", buf, 19)
    bullet_count = struct.unpack_from("<H", buf, 39)[0]
    timestamp_us = struct.unpack_from("<I", buf, 41)[0]
    return {
        "mode": buf[2],
        "q": q,
        "yaw": yaw,
        "yaw_vel": yaw_vel,
        "pitch": pitch,
        "pitch_vel": pitch_vel,
        "bullet_speed": bullet_speed,
        "bullet_count": bullet_count,
        "timestamp_us": timestamp_us,
    }


def quat_to_deg(q):
    """四元数 (w,x,y,z) 反解 yaw/pitch/roll，单位度。与 Eigen eulerAngles(2,1,0) 同序。

    这一步很关键：下位机的 yaw/pitch 字段用什么单位不可知（度或弧度都可能），
    但四元数是标准定义，反解出来的角度一定是度，可以用来交叉验证。
    """
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n < 1e-9:
        return 0.0, 0.0, 0.0
    w, x, y, z = w / n, x / n, y / n, z / n

    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    s = 2.0 * (w * y - z * x)
    s = max(-1.0, min(1.0, s))
    pitch = math.asin(s)
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    return math.degrees(yaw), math.degrees(pitch), math.degrees(roll)


# ---------------------------------------------------------------- 串口封装


def _baud_const(baud: int):
    """把 115200 映射成 termios.B115200；不支持则返回 None。"""
    import termios

    return getattr(termios, f"B{baud}", None)


class SerialPort:
    """最小 termios 封装：raw 8N1、无流控、非阻塞。只负责打开/读/设置速率。"""

    def __init__(self, path: str, baud: int):
        import termios

        self.path = path
        self.fd = None
        self._termios = termios

        # O_RDWR 是为了确保能改 termios（某些驱动上 O_RDONLY 会 ENOTTY）。
        # 本类没有任何 write() 方法 —— 语义上仍是纯监听。
        try:
            self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        except FileNotFoundError:
            raise SystemExit(f"[live] 设备不存在: {path}")
        except PermissionError:
            raise SystemExit(f"[live] 无权限打开 {path}（试试 sudo 或加成 dialout 组）")
        except OSError as e:
            raise SystemExit(f"[live] 打开 {path} 失败: {e}")

        self.set_baud(baud)

    def set_baud(self, baud: int):
        import termios

        const = _baud_const(baud)
        if const is None:
            raise SystemExit(f"[live] 本机 termios 不支持波特率 {baud}")

        attrs = termios.tcgetattr(self.fd)
        # iflag: 关掉所有输入加工（软/硬件流控、CR 转换、奇偶校验）
        attrs[0] &= ~(
            termios.IGNBRK
            | termios.BRKINT
            | termios.PARMRK
            | termios.ISTRIP
            | termios.INLCR
            | termios.IGNCR
            | termios.ICRNL
            | termios.IXON
            | termios.IXOFF
            | termios.IXANY
        )
        # oflag: 关掉输出加工
        attrs[1] &= ~termios.OPOST
        # lflag: 非规范模式、不回显、不产生信号
        attrs[3] &= ~(
            termios.ECHO | termios.ECHONL | termios.ICANON | termios.ISIG | termios.IEXTEN
        )
        # cflag: 8N1、无流控、接收使能
        attrs[2] &= ~(
            termios.CSIZE
            | termios.PARENB
            | termios.CSTOPB
            | termios.CRTSCTS
        )
        attrs[2] |= termios.CS8 | termios.CREAD | termios.CLOCAL

        attrs[4] = const  # ispeed
        attrs[5] = const  # ospeed
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0

        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        termios.tcflush(self.fd, termios.TCIFLUSH)
        self.baud = baud

    def read_available(self, max_bytes: int = 4096) -> bytes:
        try:
            return os.read(self.fd, max_bytes)
        except BlockingIOError:
            return b""
        except OSError:
            return b""

    def close(self):
        if self.fd is not None:
            try:
                os.close(self.fd)
            finally:
                self.fd = None


def find_occupants(path: str):
    """在 /proc 里找出打开了这个串口的其他进程，用于提示"已被占用"。"""
    real = os.path.realpath(path)
    holders = []
    mypid = os.getpid()
    for pid in os.listdir("/proc"):
        if not pid.isdigit() or int(pid) == mypid:
            continue
        fd_dir = f"/proc/{pid}/fd"
        try:
            for fd in os.listdir(fd_dir):
                try:
                    if os.path.realpath(f"{fd_dir}/{fd}") == real:
                        with open(f"/proc/{pid}/comm") as f:
                            comm = f.read().strip()
                        holders.append((int(pid), comm))
                        break
                except OSError:
                    continue
        except OSError:
            continue
    return holders


# ---------------------------------------------------------------- UDP 输出


class UdpSink:
    def __init__(self, host: str, port: int):
        self.addr = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def send(self, obj: dict):
        import json

        try:
            self.sock.sendto(json.dumps(obj, separators=(",", ":")).encode(), self.addr)
        except OSError:
            pass

    def close(self):
        self.sock.close()


# ---------------------------------------------------------------- 主逻辑


class LiveReader:
    def __init__(self, args):
        self.args = args
        self.sp = SerialPort(args.port, args.baud)
        self.sink = None if args.no_udp else UdpSink(args.udp_host, args.udp_port)

        self.buf = b""
        self.t0 = time.monotonic()
        self.t_last_stat = self.t0
        self.t_last_emit = 0.0
        self.hz = 0.0

        self.n_frames = 0
        self.n_crc_bad = 0
        self.n_head_seen = 0
        self.n_last_frames = 0
        self.bytes_total = 0

        self.last = None
        self.last_ts_us = 0
        self.dump_fp = open(args.dump, "wb") if args.dump else None

    # ---- 解析累积缓冲，返回本次新解出的帧 ----
    def feed(self, chunk: bytes):
        self.bytes_total += len(chunk)
        if self.dump_fp:
            self.dump_fp.write(chunk)
            self.dump_fp.flush()

        self.buf += chunk
        frames = []

        while True:
            i = self.buf.find(HEAD)
            if i < 0:
                # 没有帧头：只留最后 1 字节（可能是被截断的 'S'）
                if len(self.buf) > 1:
                    self.buf = self.buf[-1:]
                break
            if i > 0:
                self.buf = self.buf[i:]  # 丢掉帧头前的垃圾字节
                self.n_head_seen += 1
            if len(self.buf) < FRAME_LEN:
                break

            cand = self.buf[:FRAME_LEN]
            f = parse_frame(cand)
            if f is None:
                self.n_crc_bad += 1
                self.buf = self.buf[1:]  # 帧头是巧合，跳过 1 字节重新找
                continue

            frames.append(f)
            self.buf = self.buf[FRAME_LEN:]

        # 防止异常数据把缓冲撑大
        if len(self.buf) > FRAME_LEN * 8:
            self.buf = self.buf[-FRAME_LEN:]
        return frames

    def emit(self, f):
        q = f["q"]
        yaw_deg, pitch_deg, roll_deg = quat_to_deg(q)
        now = time.monotonic()
        ts_us = int(f.get("timestamp_us", 0))
        gap_ms = 0.0
        if self.last_ts_us and ts_us:
            d = (ts_us - self.last_ts_us) & 0xFFFFFFFF
            if 0 < d < 5000000:
                gap_ms = d / 1000.0
        self.last_ts_us = ts_us

        msg = {
            # 四元数（标准定义，可直接喂 3D 面板）
            "g_qw": round(q[0], 6), "g_qx": round(q[1], 6),
            "g_qy": round(q[2], 6), "g_qz": round(q[3], 6),
            # 由四元数反解的角度，一定是度 —— 用来判断下位机 raw 字段的单位
            "g_yaw_deg": round(yaw_deg, 3),
            "g_pitch_deg": round(pitch_deg, 3),
            "g_roll_deg": round(roll_deg, 3),
            # 下位机原始字段，单位未知，原样透传
            "g_yaw_raw": round(f["yaw"], 5),
            "g_pitch_raw": round(f["pitch"], 5),
            "g_yaw_vel": round(f["yaw_vel"], 4),
            "g_pitch_vel": round(f["pitch_vel"], 4),
            # 弹道
            "g_bullet_speed": round(f["bullet_speed"], 3),
            "g_bullet_count": int(f["bullet_count"]),
            # 上行 47B 的 MCU 时间戳：原始微秒值 + 相邻帧差值（重复帧/回绕=0）
            "g_ts_us": ts_us,
            "g_ts_gap_ms": round(gap_ms, 3),
            # 模式（同时给数值和布尔，Indicator 用布尔）
            "g_mode": int(f["mode"]),
            "g_mode_name": MODE_NAME.get(f["mode"], f"UNKNOWN({f['mode']})"),
            "g_control": f["mode"] != 0,
            "g_fire": f["mode"] == 2,
            # 链路
            "s_rx_hz": round(self.hz, 2),
            "s_rx_total": self.n_frames,
            "s_crc_err": self.n_crc_bad,
            "s_head_err": self.n_head_seen,
            "s_uptime": round(now - self.t0, 1),
            "s_baud": self.sp.baud,
            "s_t": round(now - self.t0, 4),
        }
        self.last = msg
        if self.sink:
            self.sink.send(msg)

    def run(self, duration: float):
        deadline = self.t0 + duration if duration > 0 else None
        self.hz = 0.0

        while True:
            now = time.monotonic()
            if deadline and now >= deadline:
                break

            r, _, _ = select.select([self.sp.fd], [], [], 0.02)
            if r:
                chunk = self.sp.read_available()
                for f in self.feed(chunk):
                    self.n_frames += 1
                    self.emit(f)

            # 统计（每 1 秒）
            if now - self.t_last_stat >= 1.0:
                dt = now - self.t_last_stat
                self.hz = (self.n_frames - self.n_last_frames) / dt
                self.n_last_frames = self.n_frames
                self.t_last_stat = now
                if self.args.verbose:
                    self.print_stat()
                # 统计帧不管有没有新数据都发一次，保证曲线连续
                if self.last is not None and self.sink:
                    stat = dict(self.last)
                    stat["s_rx_hz"] = round(self.hz, 2)
                    stat["s_rx_total"] = self.n_frames
                    stat["s_crc_err"] = self.n_crc_bad
                    stat["s_head_err"] = self.n_head_seen
                    stat["s_uptime"] = round(now - self.t0, 1)
                    self.sink.send(stat)

    def print_stat(self):
        alive = self.n_frames > 0
        line = (
            f"[{time.monotonic() - self.t0:6.1f}s] "
            f"rx={self.hz:6.2f}Hz total={self.n_frames:6d} "
            f"crc_err={self.n_crc_bad:5d} head_err={self.n_head_seen:5d}"
        )
        if alive and self.last:
            line += (
                f" | mode={self.last['g_mode']}({self.last['g_mode_name']}) "
                f"q_yaw={self.last['g_yaw_deg']:+7.2f}° "
                f"q_pitch={self.last['g_pitch_deg']:+6.2f}° "
                f"v={self.last['g_bullet_speed']:5.2f} n={self.last['g_bullet_count']}"
            )
        print(line, flush=True)
        if not alive:
            print(
                f"[live] 1 秒内没收到任何有效帧（{self.sp.baud} 8N1）。"
                "常见原因：波特率不对 / 下位机未发 / TX-RX 接反。"
                "用 --probe 自动扫一遍波特率。",
                flush=True,
            )

    def close(self):
        if self.dump_fp:
            self.dump_fp.close()
        self.sp.close()
        if self.sink:
            self.sink.close()


def probe(args):
    """依次切换波特率，统计每种速率下能解析出的有效帧，给出推荐值。"""
    sp = SerialPort(args.port, BAUD_CANDIDATES[0])
    print(f"[probe] 设备 {args.port}，每个速率采集 {args.probe_time}s\n")
    print(f"{'baud':>8} {'bytes':>8} {'SP对':>6} {'CRC通过':>8} {'Hz':>7}  结论")

    results = []
    for baud in BAUD_CANDIDATES:
        try:
            sp.set_baud(baud)
        except SystemExit as e:
            print(f"{baud:>8}  {e}")
            continue

        buf = b""
        n_ok = n_sp = n_bytes = 0
        t_end = time.monotonic() + args.probe_time
        while time.monotonic() < t_end:
            r, _, _ = select.select([sp.fd], [], [], 0.02)
            if not r:
                continue
            chunk = sp.read_available()
            n_bytes += len(chunk)
            buf += chunk
            while True:
                i = buf.find(HEAD)
                if i < 0:
                    if len(buf) > 1:
                        buf = buf[-1:]
                    break
                if i > 0:
                    buf = buf[i:]
                    n_sp += 1
                if len(buf) < FRAME_LEN:
                    break
                if parse_frame(buf[:FRAME_LEN]) is not None:
                    n_ok += 1
                    buf = buf[FRAME_LEN:]
                else:
                    buf = buf[1:]

        hz = n_ok / args.probe_time
        verdict = ""
        if n_ok > 0:
            verdict = f"✔ 有效帧 {n_ok}"
        elif n_sp > 0:
            verdict = "有帧头但 CRC 全错（速率接近但不对？）"
        elif n_bytes > 0:
            verdict = "有字节但无帧头"
        else:
            verdict = "无数据"
        print(f"{baud:>8} {n_bytes:>8} {n_sp:>6} {n_ok:>8} {hz:>7.1f}  {verdict}")
        results.append((n_ok, baud))

    sp.close()

    results.sort(reverse=True)
    print()
    if results and results[0][0] > 0:
        best = results[0][1]
        print(f"[probe] 推荐波特率: {best}")
        print(f"        /usr/bin/python3 tools/gimbal_live.py --port {args.port} "
              f"--baud {best} --verbose")
    else:
        print("[probe] 所有候选速率都没解出有效帧。")
        print("        检查：下位机是否在上电发帧 / TX-RX 是否交叉 / 是否被其他进程占用")


def main():
    p = argparse.ArgumentParser(
        description="读取真实 MicroUSB 虚拟串口的下位机数据并转发给 Foxglove（只读，不发送）")
    p.add_argument("--port", default="/dev/gimbal", help="串口设备，默认 /dev/gimbal")
    p.add_argument("--baud", type=int, default=115200,
                   help="波特率，默认 115200（当前 io/serial/include/serial/serial.h 的默认值）")
    p.add_argument("--udp-host", default="127.0.0.1", help="UDP 目标地址，默认 127.0.0.1")
    p.add_argument("--udp-port", type=int, default=9871,
                   help="UDP 端口，默认 9871（9870 留给 C++ 自己的 Plotter）")
    p.add_argument("--duration", type=float, default=0.0, help="运行秒数，0 表示一直跑")
    p.add_argument("--verbose", action="store_true", help="每秒打印一行真实统计")
    p.add_argument("--no-udp", action="store_true", help="只打印，不转发 UDP")
    p.add_argument("--dump", default=None, help="把原始字节另存为文件，便于离线复核")
    p.add_argument("--probe", action="store_true", help="扫描波特率后退出")
    p.add_argument("--probe-time", type=float, default=1.2, help="每个速率采集时长，默认 1.2s")
    args = p.parse_args()

    if args.probe:
        probe(args)
        return

    if not os.path.exists(args.port):
        print(f"[live] 设备不存在: {args.port}", file=sys.stderr)
        print("[live] 先确认 /dev/gimbal 是否存在：ls -l /dev/gimbal", file=sys.stderr)
        sys.exit(1)

    holders = find_occupants(args.port)
    if holders:
        print("[live] ⚠ 该串口已被以下进程打开：")
        for pid, comm in holders:
            print(f"        pid={pid} {comm}")
        print("[live] 两个读者会瓜分字节流，双方都收不全。建议先停掉对方。\n")

    reader = LiveReader(args)
    print(f"[live] 监听 {args.port} @ {args.baud} 8N1（只读，不会向串口写任何字节）")
    if reader.sink:
        print(f"[live] UDP -> {args.udp_host}:{args.udp_port}"
              f"（桥以 --prefix /gimbal --port {args.udp_port} 起来）")
    print("[live] 等待第一帧...\n")

    try:
        reader.run(args.duration)
    except KeyboardInterrupt:
        pass
    finally:
        reader.close()

    print(f"\n[live] 结束：共 {reader.n_frames} 帧，CRC 失败 {reader.n_crc_bad} 次，"
          f"收到 {reader.bytes_total} 字节")
    if reader.n_frames == 0:
        sys.exit(2)


if __name__ == "__main__":
    main()
