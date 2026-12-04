#!/usr/bin/python3
"""MicroUSB 串口旁路：让 C++ 程序照常跑，同时把双向原始帧解出来发到 Foxglove。

为什么需要它
    auto_aim_debug_mpc 用 io::Gimbal 独占 /dev/gimbal，另一路 Python 直接去读会把
    字节流瓜分掉，两边都收不全。所以这里不抢串口，而是插一个 pty 代理：

        /dev/gimbal ──tap 打开──▶ 转发 ──▶ /dev/pts/N（C++ 的 com_port）
                  ◀──tap 写回──      ◀──
        每个字节在转发的同时喂给帧解析器，得到 mode / 四元数 / 弹速 / CRC 统计。

协议（与 io/gimbal/gimbal.hpp packed 结构逐字节一致）
    下位机→视觉 GimbalToVision 43 字节
        0  2  'S','P'   2  mode   3  16 q[4] wxyz（float，非 4 字节对齐）
        19 20 yaw,yaw_vel,pitch,pitch_vel,bullet_speed   39 2 bullet_count   41 2 crc16
    视觉→下位机 VisionToGimbal 29 字节
        0  2  'S','P'   2  mode   3  24 yaw,yaw_vel,yaw_acc,pitch,pitch_vel,pitch_acc
        27 2 crc16
    CRC16 反射多项式 0x8408，初值 0xFFFF，帧尾小端，覆盖前面所有字节。

代价（务必知情）
    字节现在多走一跳用户态转发，多了几十微秒到一两毫秒的延迟与抖动。
    自瞄开火链路上任何额外延迟都影响命中，所以默认不开 --tap；
    只在需要看 mode / CRC / 弹速 / 弹数这些 plotter 里没有的字段时打开。
"""

import argparse
import errno
import json
import math
import os
import select
import socket
import struct
import time

HEAD = b"SP"
LEN_RX = 43          # GimbalToVision
LEN_TX = 29          # VisionToGimbal
MODE_NAME = {0: "IDLE", 1: "AUTO_AIM", 2: "SMALL_BUFF", 3: "BIG_BUFF"}
RAD2DEG = 57.29577951308232

VERBOSE = False


def log(*a):
    print("[tap]", *a, flush=True)


def crc16(data):
    """与 tools/crc.cpp 的 get_crc16 逐位一致。"""
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
    return crc


class FrameParser:
    """滑窗找帧头 + 长度 + CRC。坏字节靠重新找 'SP' 自愈，不会永久失步。"""

    def __init__(self, length):
        self.length = length
        self.buf = bytearray()
        self.ok = 0
        self.crc_err = 0
        self.head_err = 0
        self.last = None

    def feed(self, data):
        self.buf += data
        out = []
        while True:
            i = self.buf.find(HEAD)
            if i < 0:
                # 没有帧头：只保留最后一个字节，防止 'S' 被丢掉
                if len(self.buf) > 1:
                    self.head_err += 1
                    self.buf = self.buf[-1:]
                break
            if i > 0:
                self.head_err += 1
                del self.buf[:i]
            if len(self.buf) < self.length:
                break
            frame = bytes(self.buf[:self.length])
            want = struct.unpack_from("<H", frame, self.length - 2)[0]
            if crc16(frame[:self.length - 2]) != want:
                self.crc_err += 1
                del self.buf[:1]          # 假帧头，跳过这个 'S' 继续找
                continue
            del self.buf[:self.length]
            self.ok += 1
            self.last = frame
            out.append(frame)
        return out


def parse_rx(frame):
    q = struct.unpack_from("<4f", frame, 3)
    yaw, yaw_vel, pitch, pitch_vel, bullet_speed = struct.unpack_from("<5f", frame, 19)
    bullet_count = struct.unpack_from("<H", frame, 39)[0]
    return {
        "mode": frame[2],
        "mode_name": MODE_NAME.get(frame[2], "INVALID"),
        "q_w": q[0], "q_x": q[1], "q_y": q[2], "q_z": q[3],
        "yaw": yaw, "yaw_vel": yaw_vel, "pitch": pitch, "pitch_vel": pitch_vel,
        "bullet_speed": bullet_speed, "bullet_count": bullet_count,
        "quat_yaw_deg": quat_to_deg(q)[0], "quat_pitch_deg": quat_to_deg(q)[1],
    }


def parse_tx(frame):
    mode = frame[2]
    yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc = struct.unpack_from("<6f", frame, 3)
    return {
        "tx_mode": mode,
        "tx_yaw": yaw, "tx_yaw_vel": yaw_vel, "tx_yaw_acc": yaw_acc,
        "tx_pitch": pitch, "tx_pitch_vel": pitch_vel, "tx_pitch_acc": pitch_acc,
        "tx_yaw_deg": yaw * RAD2DEG, "tx_pitch_deg": pitch * RAD2DEG,
    }


def quat_to_deg(q):
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n < 1e-9:
        return 0.0, 0.0, 0.0
    w, x, y, z = w / n, x / n, y / n, z / n
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    s = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(s)
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    return math.degrees(yaw), math.degrees(pitch), math.degrees(roll)


def open_serial(path, baud):
    """raw 8N1、无流控、非阻塞。返回 fd。"""
    import termios

    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    b = getattr(termios, f"B{baud}", None)
    if b is None:
        raise SystemExit(f"[tap] termios 不支持 {baud}")
    a = termios.tcgetattr(fd)
    a[0] = 0                                     # iflag
    a[1] = 0                                     # oflag
    a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    a[3] = 0                                     # lflag：关掉 ECHO/ICANON
    a[4] = b
    a[5] = b
    a[6][termios.VMIN] = 0
    a[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, a)
    return fd


def write_some(fd, buf):
    """非阻塞写，返回没写出去的剩余部分。"""
    if not buf:
        return b""
    try:
        n = os.write(fd, buf)
        return buf[n:]
    except BlockingIOError:
        return buf
    except OSError as e:
        if e.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
            return buf
        return b""                               # 对端关了，丢弃


class Tap:
    def __init__(self, dev, baud, udp_port, slave_file, emit_hz):
        self.dev = dev
        self.baud = baud
        self.udp_port = udp_port
        self.slave_file = slave_file
        self.period = 1.0 / emit_hz
        self.rx = FrameParser(LEN_RX)
        self.tx = FrameParser(LEN_TX)
        self.rx_vals = {}
        self.tx_vals = {}
        self.to_master = b""
        self.to_real = b""
        self.rx_bytes = 0
        self.tx_bytes = 0
        self.t0 = time.time()
        self.last_emit = 0.0
        self.win_t = time.time()
        self.win_rx = 0
        self.win_tx = 0
        self.rx_hz = 0.0
        self.tx_hz = 0.0
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.slave_path = None
        self.stop = False

    def setup(self):
        self.real_fd = open_serial(self.dev, self.baud)
        log(f"真实串口已打开 {self.dev} @ {self.baud}（读+写，双向代理）")

        import pty
        import tty

        self.master_fd, slave_fd = pty.openpty()
        self.slave_path = os.ttyname(slave_fd)
        # 必须先把 pty 从端设成 raw：默认开了 ECHO 的话，C++ 写进来的字节会被
        # 回显给 slave，再被我们转发给真实串口 —— 等于把下行帧原样发回去。
        tty.setraw(slave_fd)
        self.hold_slave_fd = slave_fd            # 保持打开，避免 master 读 EIO 抖动
        os.set_blocking(self.master_fd, False)
        log(f"pty 就绪：C++ 的 com_port 应指向 {self.slave_path}")
        if self.slave_file:
            tmp = self.slave_file + ".tmp"
            with open(tmp, "w") as f:
                f.write(self.slave_path)
            os.replace(tmp, self.slave_file)
            log(f"从端路径已写入 {self.slave_file}")

    def loop(self, end_time=None):
        base_ppid = os.getppid()
        t_ppid = time.time()
        while not self.stop:
            if end_time and time.time() >= end_time:
                break
            # 看门狗：start.sh 不在了就自己退，别留着占串口和 UDP 端口
            # 判据用「ppid 变了」——孤儿不一定被 pid 1 收养（有 subreaper 的环境）
            if time.time() - t_ppid > 2.0:
                t_ppid = time.time()
                if base_ppid != 1 and os.getppid() != base_ppid:
                    break
            try:
                r, _, _ = select.select([self.real_fd, self.master_fd], [], [], 0.02)
            except (OSError, ValueError):
                break
            for fd in r:
                if fd == self.real_fd:
                    try:
                        data = os.read(self.real_fd, 4096)
                    except BlockingIOError:
                        continue
                    except OSError:
                        continue
                    if not data:
                        continue
                    self.rx_bytes += len(data)
                    for f in self.rx.feed(data):
                        self.win_rx += 1
                        self.rx_vals = parse_rx(f)
                    self.to_master += data
                else:
                    try:
                        data = os.read(self.master_fd, 4096)
                    except BlockingIOError:
                        continue
                    except OSError as e:
                        # C++ 还没打开或已退出时 master 会 EIO，不用报警
                        if e.errno == errno.EIO:
                            continue
                        continue
                    if not data:
                        continue
                    self.tx_bytes += len(data)
                    for f in self.tx.feed(data):
                        self.win_tx += 1
                        self.tx_vals = parse_tx(f)
                    self.to_real += data

            self.to_master = write_some(self.master_fd, self.to_master)
            self.to_real = write_some(self.real_fd, self.to_real)

            now = time.time()
            if now - self.last_emit >= self.period:
                self.last_emit = now
                self.emit(now)

    def emit(self, now):
        dt = now - self.win_t
        if dt >= 1.0:
            self.rx_hz = self.win_rx / dt
            self.tx_hz = self.win_tx / dt
            self.win_rx = self.win_tx = 0
            self.win_t = now
        data = dict(self.rx_vals)
        data.update(self.tx_vals)
        data.update({
            "rx_hz": round(self.rx_hz, 1),
            "tx_hz": round(self.tx_hz, 1),
            "rx_crc_err": self.rx.crc_err,
            "rx_head_err": self.rx.head_err,
            "tx_crc_err": self.tx.crc_err,
            "crc_err": self.rx.crc_err + self.tx.crc_err,
            "rx_bytes": self.rx_bytes,
            "tx_bytes": self.tx_bytes,
            "uptime": round(now - self.t0, 1),
            "tap_alive": 1,
        })
        try:
            self.udp.sendto(json.dumps(data).encode(),
                            ("127.0.0.1", self.udp_port))
        except OSError:
            pass
        if VERBOSE:
            log(f"rx={self.rx_hz:6.1f}Hz tx={self.tx_hz:6.1f}Hz "
                f"crc={self.rx.crc_err}/{self.tx.crc_err} "
                f"mode={data.get('mode_name')} "
                f"yaw={data.get('quat_yaw_deg', 0):7.2f}° "
                f"pitch={data.get('quat_pitch_deg', 0):6.2f}° "
                f"v={data.get('bullet_speed', 0):5.2f} n={data.get('bullet_count', 0)}")

    def close(self):
        self.stop = True
        for fd in (getattr(self, "real_fd", None), getattr(self, "master_fd", None),
                   getattr(self, "hold_slave_fd", None)):
            if fd is not None:
                try:
                    os.close(fd)
                except OSError:
                    pass


def main():
    global VERBOSE
    ap = argparse.ArgumentParser(description="MicroUSB 串口双向旁路 → Foxglove")
    ap.add_argument("--port", default="/dev/gimbal", help="真实串口设备")
    ap.add_argument("--baud", type=int, default=115200, help="波特率（与 C++ 一致）")
    ap.add_argument("--udp-port", type=int, default=9871, help="统计发往的 UDP 端口")
    ap.add_argument("--slave-file", default="", help="把 pty 从端路径写到此文件供 start.sh 读取")
    ap.add_argument("--emit-hz", type=float, default=10.0)
    ap.add_argument("--duration", type=float, default=0.0, help="跑多少秒，0=一直跑")
    ap.add_argument("--verbose", action="store_true")
    args = ap.parse_args()
    VERBOSE = args.verbose

    tap = Tap(args.port, args.baud, args.udp_port, args.slave_file, args.emit_hz)
    try:
        tap.setup()
    except FileNotFoundError:
        raise SystemExit(f"[tap] 设备不存在: {args.port}")
    except PermissionError:
        raise SystemExit(f"[tap] 没有权限打开 {args.port}（加入 dialout 组或用 sudo）")

    t_end = time.time() + args.duration if args.duration > 0 else None
    try:
        tap.loop(t_end)
    except KeyboardInterrupt:
        log("收到 Ctrl-C")
    finally:
        tap.close()
        log(f"统计: rx {tap.rx.ok} 帧 / crc 错 {tap.rx.crc_err}，"
            f"tx {tap.tx.ok} 帧 / crc 错 {tap.tx.crc_err}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
