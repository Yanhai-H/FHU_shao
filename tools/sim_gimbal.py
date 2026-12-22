#!/usr/bin/python3
"""MicroUSB 虚拟串口下位机模拟器（哨兵 / io::Gimbal 协议）。

它扮演「下位机 C 板」这一侧：通过 /dev/gimbal（或任意串口、pty）给视觉程序
发 GimbalToVision 帧，同时接收视觉程序回的 VisionToGimbal 帧，并把双向数据
转成 Plotter JSON 发到 UDP，供 plotter_bridge -> ROS2 -> Foxglove 可视化。

协议（io/gimbal/gimbal.hpp，__attribute__((packed))，小端）：

  GimbalToVision  47 字节（下位机 -> 视觉）
    off  0  char[2]  head = 'S','P'
    off  2  uint8    mode      0 空闲 1 自瞄 2 小符 3 大符
    off  3  float[4] q          w x y z
    off 19  float    yaw        度
    off 23  float    yaw_vel    度/秒
    off 27  float    pitch      度
    off 31  float    pitch_vel  度/秒
    off 35  float    bullet_speed
    off 39  uint16   bullet_count
    off 41  uint32   timestamp_us  MCU DWT 单调微秒时间戳（约 71.6min 回绕）
    off 45  uint16   crc16      CRC-16/0x8408 init 0xFFFF，小端

  VisionToGimbal  29 字节（视觉 -> 下位机）
    off  0  char[2]  head = 'S','P'
    off  2  uint8    mode      0 不控制 1 控云台 2 控云台且开火
    off  3  float    yaw
    off  7  float    yaw_vel
    off 11  float    yaw_acc
    off 15  float    pitch
    off 19  float    pitch_vel
    off 23  float    pitch_acc
    off 27  uint16   crc16

  与 CBoard(CAN) 不同，这条路 **校验 CRC16**：io::Gimbal::read_thread 里
  tools::check_crc16 不通过会直接丢帧，所以本脚本必须算对校验和。

串口参数：io::Gimbal 只调用 setPort()/open()，从未调用 setBaudrate()，所以波特率
取 serial 库 Serial 构造函数的默认值。**注意**：本仓库工作区里这个默认值已经被改成
115200（io/serial/include/serial/serial.h:186，与 HEAD 的 9600 不同），21:20 编出的
build/gimbal_test 用的就是 115200。接真机前请先实测：

    stty -F /dev/gimbal -a | grep -o 'speed [0-9]*'

带宽参考：47 字节约 4.1 ms(115200) / 49 ms(9600)，双向合计随之差 12 倍。
115200 下 --hz 可以到 100+，9600 下不要超过 13。

用法：

  # 0) 先看设备在不在
  ls -l /dev/gimbal

  # 1) 真实串口（本机自测最常用）
  /usr/bin/python3 tools/sim_gimbal.py --port /dev/gimbal

  # 2) 没有硬件时，自动造一对 pty 当虚拟串口
  /usr/bin/python3 tools/sim_gimbal.py --pair --wait 6
  #    会打印 slave 路径（如 /dev/pts/5）并写入 build/gimbal_pty_path，
  #    把该路径填进 yaml 的 com_port，再启动 C++ 程序即可

  # 3) 只想先看布局长什么样（完全不碰串口）
  /usr/bin/python3 tools/sim_gimbal.py --udp-only

  # 4) 配可视化
  /usr/bin/python3 tools/plotter_bridge.py --port 9870 --prefix /plotter --raw &
  ros2 run foxglove_bridge foxglove_bridge &

参数全部有默认值，不带任何参数就跑 --port /dev/gimbal --hz 10 --mode 1。

注意：
  * 模拟器只能占一端。真机上下位机已经在发帧时，**不要**再跑本脚本到同一个
    串口，两个进程同时 open 会瓜分字节流，双方都收不全。
  * 下发给 C++ 的四元数由 Rz(yaw)·Ry(pitch) 构造，与 tools::eulers(q,2,1,0)
    自洽；gimbal_test 的 q_yaw/q_pitch 可直接与 g_yaw/g_pitch 对照验证。
"""

import argparse
import json
import math
import os
import select
import socket
import struct
import sys
import termios
import time

G2V_SIZE = 47
V2G_SIZE = 29
HEAD = b"SP"

# ---------------------------------------------------------------- CRC-16

def _build_crc_table():
    table = []
    for i in range(256):
        crc = i
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
        table.append(crc)
    return table


_CRC_TABLE = _build_crc_table()


def crc16(data):
    """与 tools::get_crc16 逐位一致（已用 4 组样本与 C++ 比对通过）。"""
    crc = 0xFFFF
    for b in data:
        crc = (crc >> 8) ^ _CRC_TABLE[(crc ^ b) & 0xFF]
    return crc


# ---------------------------------------------------------------- 帧编解码

def pack_g2v(mode, q, yaw, yaw_vel, pitch, pitch_vel, bullet_speed, bullet_count,
             timestamp_us=0):
    body = struct.pack(
        "<2sB4f5fHI",
        HEAD, mode & 0xFF,
        q[0], q[1], q[2], q[3],
        yaw, yaw_vel, pitch, pitch_vel, bullet_speed,
        bullet_count & 0xFFFF,
        timestamp_us & 0xFFFFFFFF,
    )
    assert len(body) == G2V_SIZE - 2, len(body)
    return body + struct.pack("<H", crc16(body))


def parse_v2g(buf):
    """解析出若干 VisionToGimbal。返回 (帧列表, 剩余 buffer, 坏帧计数)。"""
    frames = []
    bad = 0
    while True:
        i = buf.find(HEAD)
        if i < 0:
            buf = b""
            break
        if i:
            buf = buf[i:]
        if len(buf) < V2G_SIZE:
            break
        raw = buf[:V2G_SIZE]
        crc_rx = struct.unpack("<H", raw[-2:])[0]
        if crc16(raw[:-2]) != crc_rx:
            bad += 1
            buf = buf[1:]
            continue
        (mode,) = struct.unpack_from("<B", raw, 2)
        yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc = struct.unpack_from("<6f", raw, 3)
        frames.append({
            "mode": mode,
            "yaw": yaw, "yaw_vel": yaw_vel, "yaw_acc": yaw_acc,
            "pitch": pitch, "pitch_vel": pitch_vel, "pitch_acc": pitch_acc,
        })
        buf = buf[V2G_SIZE:]
    return frames, buf, bad


def quat_from_ypr(yaw_deg, pitch_deg):
    """Rz(yaw)·Ry(pitch) 的四元数，wxyz 顺序。"""
    hy = math.radians(yaw_deg) * 0.5
    hp = math.radians(pitch_deg) * 0.5
    cy, sy = math.cos(hy), math.sin(hy)
    cp, sp = math.cos(hp), math.sin(hp)
    return (cy * cp, -sy * sp, cy * sp, cp * sy)


# ---------------------------------------------------------------- 串口

def open_serial(port, baud):
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    iflag, oflag, cflag, lflag, ispeed, ospeed, cc = termios.tcgetattr(fd)

    iflag &= ~(termios.IGNBRK | termios.BRKINT | termios.PARMRK | termios.ISTRIP |
               termios.INLCR | termios.IGNCR | termios.ICRNL | termios.IXON | termios.IXOFF)
    oflag &= ~termios.OPOST
    lflag &= ~(termios.ECHO | termios.ECHONL | termios.ICANON | termios.ISIG | termios.IEXTEN)
    cflag &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB)
    cflag |= termios.CS8 | termios.CLOCAL | termios.CREAD

    cc = list(cc)
    cc[termios.VMIN] = 0
    cc[termios.VTIME] = 0

    speed = getattr(termios, "B%d" % baud)
    termios.tcsetattr(fd, termios.TCSANOW,
                      [iflag, oflag, cflag, lflag, speed, speed, cc])
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd


def open_pair(wait_s, path_file):
    """造一对 pty 当虚拟串口：返回 (master_fd, slave_path)。"""
    master_fd, slave_fd = os.openpty()
    slave_path = os.ttyname(slave_fd)
    # slave_fd 保持打开：否则 master 写入会 EIO。
    # 数据进入共享输入队列，C++ 进程打开同一路径即可读到。
    open_serial(slave_path, 9600)
    print("[pair] 虚拟串口已就绪")
    print("[pair]   下位机端(master) = 本脚本持有")
    print("[pair]   视觉端(slave)    = %s" % slave_path)
    print("[pair]   把 yaml 里 com_port 改成 %s 再启动 C++（不要改代码）" % slave_path)
    try:
        with open(path_file, "w") as f:
            f.write(slave_path + "\n")
        print("[pair]   路径已写入 %s" % path_file)
    except OSError as e:
        print("[pair]   写 %s 失败: %s" % (path_file, e))
    if wait_s > 0:
        print("[pair]   %.0f 秒后开始发帧，请在这期间启动 C++ 程序..." % wait_s)
        time.sleep(wait_s)
    return master_fd, slave_path


# ---------------------------------------------------------------- 主逻辑

class Sim:
    def __init__(self, args):
        self.args = args
        self.t0 = time.monotonic()
        self.t = 0.0

        self.yaw = 0.0
        self.yaw_vel = 0.0
        self.pitch = 0.0
        self.pitch_vel = 0.0
        self.bullet_speed = 15.0
        self.bullet_count = 0

        self.c_mode = 0
        self.c_yaw = 0.0
        self.c_pitch = 0.0
        self.c_yaw_vel = 0.0
        self.c_pitch_vel = 0.0
        self._prev_c_mode = 0
        self._fire = False
        self._fire_prev = False

        self.n_tx = 0
        self.n_rx = 0
        self.n_crc_bad = 0
        self.n_last_tx = 0
        self.n_last_rx = 0
        self._stat_t = 0.0

        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp_addr = ("127.0.0.1", args.udp_port)

        self.buf = b""
        self.dead = False
        self.udp_only = args.udp_only

    # --- 物理模型 -------------------------------------------------
    def advance(self, dt):
        if self.args.follow and self.c_mode != 0:
            # 视觉接管时，云台去追视觉下发的绝对角（一阶惯性）
            k = min(1.0, dt / 0.08)
            self.yaw += (self.c_yaw - self.yaw) * k
            self.pitch += (self.c_pitch - self.pitch) * k
            self.yaw_vel = (self.c_yaw - self.yaw) * 12.5
            self.pitch_vel = (self.c_pitch - self.pitch) * 12.5
        else:
            # 自主扫视：模拟哨兵来回搜索
            w1 = 2 * math.pi * 0.15
            w2 = 2 * math.pi * 0.23
            self.yaw = 30.0 * math.sin(w1 * self.t)
            self.yaw_vel = 30.0 * w1 * math.cos(w1 * self.t)
            self.pitch = 10.0 * math.sin(w2 * self.t + 1.0)
            self.pitch_vel = 10.0 * w2 * math.cos(w2 * self.t + 1.0)

        self.bullet_speed = self.args.bullet_speed + 0.03 * math.sin(7.0 * self.t)

    # --- 收发 -----------------------------------------------------
    def poll_rx(self, fd):
        if fd is None:
            return
        try:
            chunk = os.read(fd, 4096)
        except BlockingIOError:
            return
        except OSError as e:
            if e.errno == 5:  # EIO：pty 对端未打开
                return
            self.dead = True
            return
        if not chunk:
            return
        self.buf += chunk
        frames, self.buf, bad = parse_v2g(self.buf)
        self.n_crc_bad += bad
        if len(self.buf) > 4096:
            self.buf = self.buf[-V2G_SIZE:]
        for f in frames:
            self.n_rx += 1
            self.c_mode = f["mode"]
            self.c_yaw = f["yaw"]
            self.c_pitch = f["pitch"]
            self.c_yaw_vel = f["yaw_vel"]
            self.c_pitch_vel = f["pitch_vel"]
            self._fire = (f["mode"] == 2)
            if self._fire and not self._fire_prev:
                self.bullet_count = (self.bullet_count + 1) & 0xFFFF
            self._fire_prev = self._fire
            self._prev_c_mode = f["mode"]

    def send_tx(self, fd):
        q = quat_from_ypr(self.yaw, self.pitch)
        ts_us = int(self.t * 1e6) & 0xFFFFFFFF  # 模拟 MCU DWT 微秒时间戳
        self._ts_us = ts_us
        frame = pack_g2v(
            self.args.mode, q, self.yaw, self.yaw_vel,
            self.pitch, self.pitch_vel, self.bullet_speed, self.bullet_count,
            ts_us)
        if fd is None:
            self.n_tx += 1
            return
        try:
            os.write(fd, frame)
            self.n_tx += 1
        except BlockingIOError:
            pass
        except OSError as e:
            if e.errno != 5:
                self.dead = True
            else:
                pass

    def fake_cmd(self):
        """--udp-only 模式：伪造视觉侧回传，让 c_* 字段也有数据。"""
        self.c_mode = self.args.mode
        self.c_yaw = self.yaw + 2.0 * math.sin(0.7 * self.t)
        self.c_pitch = self.pitch + 1.0 * math.sin(1.1 * self.t)
        self.c_yaw_vel = 2.0 * 0.7 * math.cos(0.7 * self.t)
        self.c_pitch_vel = 1.0 * 1.1 * math.cos(1.1 * self.t)
        self.n_rx += 1
        fire = (self.t % 1.1) < 0.18 and self.c_mode == 2
        self._fire = fire
        if fire and not self._fire_prev:
            self.bullet_count = (self.bullet_count + 1) & 0xFFFF
        self._fire_prev = fire

    # --- 输出 -----------------------------------------------------
    def _send(self, obj):
        obj["t"] = round(self.t, 4)
        try:
            self.udp.sendto(json.dumps(obj).encode(), self.udp_addr)
        except OSError:
            pass

    def emit_state(self):
        q = quat_from_ypr(self.yaw, self.pitch)
        self._send({
            "g_yaw": round(self.yaw, 3),
            "g_pitch": round(self.pitch, 3),
            "g_yaw_vel": round(self.yaw_vel, 2),
            "g_pitch_vel": round(self.pitch_vel, 2),
            "g_qw": round(q[0], 5), "g_qx": round(q[1], 5),
            "g_qy": round(q[2], 5), "g_qz": round(q[3], 5),
            "g_bullet_speed": round(self.bullet_speed, 3),
            "g_bullet_count": self.bullet_count,
            "g_ts_us": getattr(self, "_ts_us", 0),
            "g_mode": self.args.mode,
        })

    def emit_cmd(self):
        self._send({
            "c_mode": self.c_mode,
            "c_control": self.c_mode != 0,
            "c_fire": bool(self._fire),
            "c_yaw": round(self.c_yaw, 3),
            "c_pitch": round(self.c_pitch, 3),
            "c_yaw_vel": round(self.c_yaw_vel, 2),
            "c_pitch_vel": round(self.c_pitch_vel, 2),
            "c_yaw_err": round(self.c_yaw - self.yaw, 3),
            "c_pitch_err": round(self.c_pitch - self.pitch, 3),
        })

    def emit_stats(self):
        tx_hz = self.n_tx - self.n_last_tx
        rx_hz = self.n_rx - self.n_last_rx
        self._send({
            "s_tx_hz": round(tx_hz, 2),
            "s_rx_hz": round(rx_hz, 2),
            "s_tx_total": self.n_tx,
            "s_rx_total": self.n_rx,
            "s_crc_err": self.n_crc_bad,
            "s_uptime": round(self.t, 1),
        })
        self.n_last_tx = self.n_tx
        self.n_last_rx = self.n_rx
        return tx_hz, rx_hz

    # --- 主循环 ---------------------------------------------------
    def run(self, fd):
        dt_nom = 1.0 / self.args.hz
        next_tx = time.monotonic()
        last = time.monotonic()
        next_emit = last

        while True:
            if self.dead:
                print("[sim] 串口已断开，退出")
                return
            if self.args.duration > 0 and self.t >= self.args.duration:
                return

            now = time.monotonic()
            dt = now - last
            last = now
            self.t = now - self.t0

            self.poll_rx(fd)
            self.advance(dt)

            if now >= next_tx:
                self.send_tx(fd)
                # 严格按周期推进，丢帧后不补发
                next_tx = max(next_tx + dt_nom, now)

            if now >= next_emit:
                if self.udp_only:
                    self.fake_cmd()
                self.emit_state()
                self.emit_cmd()
                next_emit = now + 1.0 / self.args.hz

            if self.t - self._stat_t >= 1.0:
                self._stat_t = self.t
                tx_hz, rx_hz = self.emit_stats()
                if self.args.verbose:
                    print("[%6.1fs] tx=%.1fHz(%d) rx=%.1fHz(%d) crc_err=%d "
                          "yaw=%+.1f pitch=%+.1f mode=%d c_mode=%d cs=%d" % (
                              self.t, tx_hz, self.n_tx, rx_hz, self.n_rx,
                              self.n_crc_bad, self.yaw, self.pitch,
                              self.args.mode, self.c_mode, self.bullet_count))
                    sys.stdout.flush()

            time.sleep(0.002)

        # 收尾
        self.send_tx(fd)

    def summary(self):
        print("[sim] 结束统计")
        print("[sim]   发出 %d 帧（每帧 %d 字节）" % (self.n_tx, G2V_SIZE))
        print("[sim]   收到 %d 帧（每帧 %d 字节）" % (self.n_rx, V2G_SIZE))
        print("[sim]   CRC 错帧 %d" % self.n_crc_bad)
        print("[sim]   弹量 %d" % self.bullet_count)
        if self.n_rx == 0:
            print("[sim]   警告：一帧都没收到 —— C++ 侧没在发，或端口/波特率不对")


def main():
    try:
        sys.stdout.reconfigure(line_buffering=True)
    except Exception:
        pass
    p = argparse.ArgumentParser(
        description="MicroUSB 虚拟串口下位机模拟器（io::Gimbal 47/29 字节帧）",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="示例：\n"
               "  /usr/bin/python3 tools/sim_gimbal.py --port /dev/gimbal\n"
               "  /usr/bin/python3 tools/sim_gimbal.py --pair --wait 6\n")
    p.add_argument("--port", default="/dev/gimbal", help="串口设备，默认 /dev/gimbal")
    p.add_argument("--baud", type=int, default=115200,
                   help="波特率，默认 115200（当前 serial.h 的默认值）；接真机前用 stty 核对")
    p.add_argument("--hz", type=float, default=10.0,
                   help="发帧频率，默认 10；9600 下上限约 13Hz，115200 下可到 100+")
    p.add_argument("--mode", type=int, default=1, choices=[0, 1, 2, 3],
                   help="下发给视觉的 mode：0空闲 1自瞄 2小符 3大符，默认 1")
    p.add_argument("--bullet-speed", type=float, default=15.0, help="弹速，默认 15.0")
    p.add_argument("--follow", action="store_true",
                   help="视觉接管时云台跟随其下发角度（默认自主扫视）")
    p.add_argument("--pair", action="store_true",
                   help="自动创建 pty 虚拟串口对（无硬件时用）")
    p.add_argument("--wait", type=float, default=0.0,
                   help="--pair 模式下延迟多少秒开始发帧，默认 0")
    p.add_argument("--pair-file", default="/home/feihu/sp_vision_25/build/gimbal_pty_path",
                   help="--pair 模式下把 slave 路径写到这个文件")
    p.add_argument("--udp-port", type=int, default=9871,
                   help="本脚本的 UDP 端口，默认 9871（9870 留给 C++ 自己的 Plotter）")
    p.add_argument("--duration", type=float, default=0.0, help="运行秒数，0 表示不限")
    p.add_argument("--verbose", action="store_true", help="每秒打印一行统计")
    p.add_argument("--udp-only", action="store_true",
                   help="完全不碰串口，只往 UDP 灌数据（用来先看布局效果）")
    args = p.parse_args()

    hz_cap = 13.0 if args.baud <= 9600 else 120.0
    if args.hz > hz_cap:
        print("[sim] 警告：--hz %.1f 超过 %d 波特率的双向能力上限（约 %.0fHz），"
              "实际会丢帧" % (args.hz, args.baud, hz_cap))

    if args.udp_only:
        fd = None
        print("[sim] --udp-only：不打开任何串口，视觉指令为内部伪造")
    elif args.pair:
        fd, slave = open_pair(args.wait, args.pair_file)
    else:
        if not os.path.exists(args.port):
            print("[sim] 错误：%s 不存在" % args.port)
            print("[sim]   检查：ls -l /dev/gimbal")
            print("[sim]   无硬件时改用：--pair")
            return 1
        try:
            fd = open_serial(args.port, args.baud)
        except Exception as e:
            print("[sim] 打开 %s 失败：%s" % (args.port, e))
            return 1
        print("[sim] 已打开 %s @ %d 8N1" % (args.port, args.baud))

    sim = Sim(args)
    print("[sim] mode=%d hz=%.1f follow=%s udp=127.0.0.1:%d"
          % (args.mode, args.hz, args.follow, args.udp_port))
    print("[sim] 发送 GimbalToVision %d 字节 / 接收 VisionToGimbal %d 字节"
          % (G2V_SIZE, V2G_SIZE))
    try:
        sim.run(fd)
    except KeyboardInterrupt:
        pass
    sim.summary()
    return 0


if __name__ == "__main__":
    sys.exit(main())
