#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""sim_cboard.py —— 模拟 RoboMaster C 板下位机通信，并把链路数据推到 Foxglove

协议依据（只读，未改动任何原始代码）
--------------------------------------------------------------------
io/cboard.cpp :: callback()      下行：C 板 -> 视觉
  can_id == quaternion_canid   (configs/*.yaml，默认 0x01)
      data[0:2] x   int16 大端 / 1e4
      data[2:4] y   int16 大端 / 1e4
      data[4:6] z   int16 大端 / 1e4
      data[6:8] w   int16 大端 / 1e4
      约束：|x²+y²+z²+w² - 1| > 1e-2 会被丢弃并告警
  can_id == bullet_speed_canid (默认 0x110)
      data[0:2] 弹速 int16 大端 / 1e2
      data[2]   模式  0=idle 1=auto_aim 2=small_buff 3=big_buff 4=outpost
      data[3]   射击模式 0=left 1=right 2=both
      data[4:6] ft_angle int16 大端 / 1e4

io/cboard.cpp :: send()          上行：视觉 -> C 板（本脚本只监听解码）
  can_id == send_canid (默认 0xff)
      data[0] 控制使能 0/1
      data[1] 开火     0/1
      data[2:4] yaw   int16 大端 / 1e4
      data[4:6] pitch int16 大端 / 1e4
      data[6:8] horizon_distance int16 大端 / 1e4

注意：CBoard::callback 里没有任何 CRC 校验，所以模拟帧无需 CRC8/CRC16。

用法
--------------------------------------------------------------------
  1) 造虚拟 CAN（需要 root + CAP_NET_ADMIN，容器里通常没有）
       sudo ip link add dev can0 type vcan && sudo ip link set can0 up

  2) 起 Foxglove 链路（/sim 前缀，避开程序自身的 /plotter）
       source /opt/ros/humble/setup.bash
       /usr/bin/python3 tools/plotter_bridge.py --port 9871 --prefix /sim &
       ros2 run foxglove_bridge foxglove_bridge &

  3) 灌数据
       /usr/bin/python3 tools/sim_cboard.py --iface can0

  4) Foxglove Studio -> Open connection -> ws://localhost:8765
     -> 右侧 Layout -> Import from file -> 模拟ROS布局.json

没有 vcan 时（比如本机容器）脚本会自动进入纯 Foxglove 模式：
上行指令改为本地伪造（--fake-uplink），曲线照样能看，只是看不到真实闭环。
"""

import argparse
import json
import math
import os
import socket
import struct
import sys
import time

# ---------------------------------------------------------------- 常量

MODE_NAMES = ["idle", "auto_aim", "small_buff", "big_buff", "outpost"]
SHOOT_NAMES = ["left_shoot", "right_shoot", "both_shoot"]

Q_RATE = 100.0   # 四元数帧率 Hz
B_RATE = 50.0    # 弹速帧率 Hz
JSON_RATE = 20.0  # 推给 Foxglove 的 JSON 帧率 Hz


def i16(v):
    """转 int16，越界截断。"""
    return max(-32768, min(32767, int(round(v))))


def quat_from_gimbal(yaw, pitch):
    """Rz(yaw) * Ry(pitch) 的四元数 (w, x, y, z)。"""
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    return cy * cp, -sy * sp, cy * sp, cp * sy


class CanLink:
    """SocketCAN 收发封装；打不开就退化成 None（纯 Foxglove 模式）。"""

    def __init__(self, iface, quaternion_id, bullet_id, send_id):
        self.iface = iface
        self.qid = quaternion_id
        self.bid = bullet_id
        self.sid = send_id
        self.sock = None
        self.online = False
        try:
            self.sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            self.sock.bind((iface,))
            self.sock.setblocking(False)
            self.online = True
        except Exception as e:  # noqa: BLE001
            print(f"[CAN] 无法打开 {iface}: {e}", file=sys.stderr)
            self.sock = None

    def send(self, can_id, payload):
        if not self.sock:
            return False
        data = bytes(payload).ljust(8, b"\x00")[:8]
        # Linux struct can_frame: can_id(4) dlc(1) pad(1) res0(1) len8_dlc(1) data(8)
        frame = struct.pack("<IBBBB8s", can_id, len(payload), 0, 0, 0, data)
        try:
            self.sock.send(frame)
            return True
        except Exception as e:  # noqa: BLE001
            print(f"[CAN] 发送失败: {e}", file=sys.stderr)
            return False

    def recv_all(self):
        """非阻塞地把缓冲区里的帧全部取出。"""
        frames = []
        if not self.sock:
            return frames
        while True:
            try:
                buf = self.sock.recv(16)
            except BlockingIOError:
                break
            except Exception:  # noqa: BLE001
                break
            if len(buf) < 16:
                continue
            can_id, dlc = struct.unpack("<IB", buf[:5])
            frames.append((can_id & 0x1FFFFFFF, buf[8:8 + dlc]))
        return frames


class Simulator:
    def __init__(self, args):
        self.args = args
        self.link = CanLink(args.iface, args.quaternion_id, args.bullet_id, args.send_canid)
        self.fake_uplink = args.fake_uplink or not self.link.online

        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp_addr = ("127.0.0.1", args.foxglove_port)

        self.t0 = time.monotonic()
        self.tx_q = 0
        self.tx_b = 0
        self.rx_cmd = 0
        self.last_rx = 0.0
        self.tx_hz = 0.0
        self.rx_hz = 0.0

        # 最近一次上行指令（真实或伪造）
        self.cmd = {"control": 0, "shoot": 0, "yaw": 0.0, "pitch": 0.0, "horizon": 0.0}

    # ------------------------------------------------------------ 姿态模型
    def attitude(self, t):
        """模拟云台小幅度摆动：yaw ±30°，pitch ±3°，0.5Hz / 0.7Hz。"""
        yaw = math.radians(30.0) * math.sin(2 * math.pi * 0.5 * t)
        pitch = math.radians(3.0) * math.sin(2 * math.pi * 0.7 * t + 0.6)
        return yaw, pitch

    # ------------------------------------------------------------ 组帧发送
    def send_quaternion(self, t):
        yaw, pitch = self.attitude(t)
        w, x, y, z = quat_from_gimbal(yaw, pitch)
        payload = struct.pack(">hhhh", i16(x * 1e4), i16(y * 1e4), i16(z * 1e4), i16(w * 1e4))
        if self.link.send(self.link.qid, payload):
            self.tx_q += 1
        return yaw, pitch, (w, x, y, z)

    def send_bullet(self):
        payload = struct.pack(
            ">hBBh",
            i16(self.args.bullet_speed * 1e2),
            self.args.mode & 0xFF,
            self.args.shoot_mode & 0xFF,
            i16(self.args.ft_angle * 1e4),
        )
        if self.link.send(self.link.bid, payload):
            self.tx_b += 1

    # ------------------------------------------------------------ 收帧解码
    def poll_rx(self, now):
        for can_id, data in self.link.recv_all():
            if can_id == self.link.sid and len(data) >= 8:
                self.cmd = {
                    "control": data[0] & 1,
                    "shoot": data[1] & 1,
                    "yaw": struct.unpack(">h", data[2:4])[0] / 1e4,
                    "pitch": struct.unpack(">h", data[4:6])[0] / 1e4,
                    "horizon": struct.unpack(">h", data[6:8])[0] / 1e4,
                }
                self.rx_cmd += 1
                self.last_rx = now

    def poll_fake(self, now, yaw, pitch):
        """没有真实 CAN 时，伪造一份看起来像样的上行指令。"""
        self.cmd = {
            "control": 1,
            "shoot": 1 if math.sin(2 * math.pi * 0.3 * now) > 0.55 else 0,
            "yaw": yaw * 0.98 - math.radians(0.4),
            "pitch": pitch * 0.95 + math.radians(0.2),
            "horizon": 3.0,
        }
        self.rx_cmd += 1

    # ------------------------------------------------------------ Foxglove
    def push_json(self, yaw, pitch, q):
        w, x, y, z = q
        payload = {
            "sim_yaw_deg": math.degrees(yaw),
            "sim_pitch_deg": math.degrees(pitch),
            "sim_qw": w,
            "sim_qx": x,
            "sim_qy": y,
            "sim_qz": z,
            "sim_bullet_speed": self.args.bullet_speed,
            "sim_mode": self.args.mode,
            "sim_shoot_mode": self.args.shoot_mode,
            "sim_ft_angle": self.args.ft_angle,
            "cmd_control": bool(self.cmd["control"]),
            "cmd_shoot": bool(self.cmd["shoot"]),
            "cmd_yaw_deg": math.degrees(self.cmd["yaw"]),
            "cmd_pitch_deg": math.degrees(self.cmd["pitch"]),
            "cmd_horizon": self.cmd["horizon"],
            "tx_hz": round(self.tx_hz, 1),
            "rx_hz": round(self.rx_hz, 1),
            "can_online": self.link.online,
            "uplink": "can" if self.link.online and not self.args.fake_uplink else "fake",
        }
        try:
            self.udp.sendto(json.dumps(payload).encode(), self.udp_addr)
        except Exception:  # noqa: BLE001
            pass

    # ------------------------------------------------------------ 主循环
    def run(self):
        a = self.args
        mode = "真实 CAN" if self.link.online else "无 CAN（仅 Foxglove）"
        print(f"[sim] 接口={a.iface} 模式={mode} 上行={'伪造' if self.fake_uplink else '监听 0x%02x' % a.send_canid}")
        print(f"[sim] 下行 0x{a.quaternion_id:02x}@{Q_RATE:.0f}Hz 0x{a.bullet_id:03x}@{B_RATE:.0f}Hz"
              f" -> Foxglove UDP 127.0.0.1:{a.foxglove_port}/sim/*")

        n_q = n_b = n_j = 0
        t_next_q = t_next_b = t_next_j = time.monotonic()
        t_next_fake = time.monotonic()
        q = (1.0, 0.0, 0.0, 0.0)
        yaw = pitch = 0.0
        stat_at = time.monotonic()
        stat_q = stat_b = stat_r = 0

        try:
            while a.duration <= 0 or (time.monotonic() - self.t0) < a.duration:
                now = time.monotonic()
                t = now - self.t0

                if now >= t_next_q:
                    yaw, pitch, q = self.send_quaternion(t)
                    n_q += 1
                    stat_q += 1
                    t_next_q += 1.0 / Q_RATE
                    if t_next_q < now:          # 落后太多就重新对齐，别追帧
                        t_next_q = now + 1.0 / Q_RATE

                if now >= t_next_b:
                    self.send_bullet()
                    n_b += 1
                    stat_b += 1
                    t_next_b += 1.0 / B_RATE
                    if t_next_b < now:
                        t_next_b = now + 1.0 / B_RATE

                self.poll_rx(now)
                # 伪造上行也按 50Hz 节拍来，才和真实 C 板频率可比
                if self.fake_uplink and now >= t_next_fake:
                    self.poll_fake(now, yaw, pitch)
                    stat_r += 1
                    t_next_fake += 1.0 / B_RATE
                    if t_next_fake < now:
                        t_next_fake = now + 1.0 / B_RATE

                if now >= t_next_j:
                    self.push_json(yaw, pitch, q)
                    n_j += 1
                    t_next_j += 1.0 / JSON_RATE
                    if t_next_j < now:
                        t_next_j = now + 1.0 / JSON_RATE

                if now - stat_at >= 1.0:
                    dt = now - stat_at
                    self.tx_hz = (stat_q + stat_b) / dt
                    self.rx_hz = stat_r / dt
                    print(
                        f"[sim] yaw={math.degrees(yaw):+7.2f}° pitch={math.degrees(pitch):+6.2f}° "
                        f"| 下行 {stat_q + stat_b:4d} 帧 | 上行 {stat_r:3d} 帧 | "
                        f"cmd yaw={math.degrees(self.cmd['yaw']):+7.2f}° "
                        f"shoot={self.cmd['shoot']}"
                    )
                    stat_at = now
                    stat_q = stat_b = 0
                    stat_r = 0

                time.sleep(a.tick)

        except KeyboardInterrupt:
            pass
        finally:
            print(f"\n[sim] 结束：四元数 {n_q} 帧，弹速 {n_b} 帧，JSON {n_j} 帧，收到上行 {self.rx_cmd} 帧")
            if self.link.sock:
                self.link.sock.close()


def main():
    p = argparse.ArgumentParser(
        description="模拟 CBoard 下位机通信并推送 Foxglove（/sim/*）",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    p.add_argument("--iface", default="can0", help="SocketCAN 接口名")
    p.add_argument("--quaternion-id", type=lambda s: int(s, 0), default=0x01, help="四元数 CAN ID")
    p.add_argument("--bullet-id", type=lambda s: int(s, 0), default=0x110, help="弹速 CAN ID")
    p.add_argument("--send-canid", type=lambda s: int(s, 0), default=0xFF, help="视觉上行 CAN ID")
    p.add_argument("--bullet-speed", type=float, default=15.0, help="模拟弹速 m/s")
    p.add_argument("--mode", type=int, default=1, choices=range(5),
                   help="模式 0=idle 1=auto_aim 2=small_buff 3=big_buff 4=outpost")
    p.add_argument("--shoot-mode", type=int, default=0, choices=range(3),
                   help="射击模式 0=left 1=right 2=both")
    p.add_argument("--ft-angle", type=float, default=0.0, help="飞镖角度 rad")
    p.add_argument("--foxglove-port", type=int, default=9871, help="推给 plotter_bridge 的 UDP 端口")
    p.add_argument("--fake-uplink", action="store_true", help="强制伪造上行指令")
    p.add_argument("--duration", type=float, default=0.0, help="运行秒数，0 为一直跑")
    p.add_argument("--tick", type=float, default=0.002, help="主循环 tick 秒")
    args = p.parse_args()
    Simulator(args).run()


if __name__ == "__main__":
    main()
