#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""livox_mid360.py —— 功能7 的雷达接入层（Livox Mid-360S，纯 UDP，不需要 ROS）

来源：/home/feihu/FHU_26.12LeiDa/FHU/livox.py（同一套发现/配置/收包协议），
在它的基础上只做了三件事，协议本身一个字节都没改：

  1. 每一帧带上**真实收包时刻** stamp_ns（recvfrom 返回的那一瞬间取 time.time_ns()），
     后面所有 Foxglove 消息的 header.timestamp 都用它，不用"发布时刻"冒充测量时刻。
  2. 同时保留 3D 点云（z 在 [z_min, z_max] 内的原始 xyz），给 3D 面板用；
     2D 投影像原来一样只留 xy，给建图用。
  3. psutil 变成可选依赖：没装就退回 `ip -o -4 addr` 解析网卡广播地址。

协议要点（Livox 官方 Mid-360 以太网协议）：
  本机 56000 收设备发现应答，56101 收命令应答，56301 收点云（设备发到 56300 之外的目标端口由探测包指定）
  点云包：header 36B（len@1(u16) / version@9 / 数据类型@10=1 笛卡尔 int32） + count * 14B
         每点 = int32 x,y,z（单位 mm） + uint8 reflectivity + uint8 tag
  CRC：packet[24:28] 是 packet[28:] 的 zlib.crc32
"""
import binascii
import ipaddress
import math
import queue
import random
import select
import socket
import struct
import subprocess
import sys
import threading
import time
import zlib
from contextlib import ExitStack

import numpy as np

from robot_model import SELF_FILTER_MARGIN, self_point_mask

try:  # psutil 只是用来枚举网卡广播地址，没有也能跑
    import psutil
except ImportError:  # pragma: no cover
    psutil = None

DISCOVERY_PORT = 56000      # 本机 <- 设备发现应答
COMMAND_PORT = 56101        # 本机 <- 命令应答（配置点云目标地址等）
POINT_PORT = 56301          # 本机 <- 点云
DEVICE_TARGET_PORT = 56300  # 设备侧点云发送端口（由配置命令指定）
XYZ = np.dtype([("xyz", "<i4", 3), ("reflectivity", "u1"), ("tag", "u1")])


# --------------------------------------------------------------------- 点云过滤
def convert_cloud_frame(cloud_mm, flip="yz", yaw_deg=0.0):
    """设备系 int32 mm 点云 → 机器人系（x 前 / y 左 / z 上）。

    本机 Mid-360S 是**倒装**（绕 x 轴 180°）：实测地板在设备系 z = +0.50 m
    （雷达高 511.9 mm），且 y 方向左右相反。所以默认对 y、z 取反（flip="yz"）：
        x 前不变，y 右→左，z 下→上
    之后高度带 z ∈ [-0.25, 0.65]（雷达系，z 上）才能正确排除地面：
    地面在 z ≈ -0.512 m（< -0.25 被滤掉），障碍物在世界高度 0.262~1.162 m 内保留。
    flip 可写任意子集如 "y"、"z"、"xyz"；"" / "none" = 不翻转。
    yaw_deg：翻转后再绕 z 轴旋转（度，+90/-90 修正雷达 x 轴与车头差 90°；默认 0）。
    修正雷达装偏 90°：例如命令前进却实际向右，则 x 轴指向了车右侧，
    --lidar-yaw 90 可把车头转回 +x。
    """
    do_flip = bool(flip) and str(flip).lower() != "none"
    yaw = float(yaw_deg or 0.0)
    if not do_flip and abs(yaw) < 1e-9:
        return cloud_mm
    if abs(yaw) < 1e-9:
        out = cloud_mm.copy()
        f = str(flip).lower()
        if "x" in f:
            out[:, 0] = -out[:, 0]
        if "y" in f:
            out[:, 1] = -out[:, 1]
        if "z" in f:
            out[:, 2] = -out[:, 2]
        return out
    out = cloud_mm.astype(np.float32)
    if do_flip:
        f = str(flip).lower()
        if "x" in f:
            out[:, 0] = -out[:, 0]
        if "y" in f:
            out[:, 1] = -out[:, 1]
        if "z" in f:
            out[:, 2] = -out[:, 2]
    a = math.radians(yaw)
    c, sn = math.cos(a), math.sin(a)
    x = out[:, 0].copy(); y = out[:, 1].copy()
    out[:, 0] = x * c - y * sn
    out[:, 1] = x * sn + y * c
    return out


def keep_cloud_points(cloud_mm, z_min, z_max, self_margin=SELF_FILTER_MARGIN):
    """int32 mm 点云 (N,3) → 保留掩码。

    1) 只在安装高度带 [z_min, z_max] 内（雷达系 z，米；排除地面/天花板）；
    2) 剔除车体自身回波（实测外廓 + self_margin，雷达系；否则高度带内会扫到
       机身上沿/云台，在地图与 3D 点云里形成围住机器人的一圈“障碍”）；
       self_margin < 0 关闭该过滤。
    """
    keep = (cloud_mm[:, 2] >= 1000 * z_min) & (cloud_mm[:, 2] <= 1000 * z_max)
    if self_margin is not None and self_margin >= 0:
        keep &= ~self_point_mask(cloud_mm[:, 0] * 0.001, cloud_mm[:, 1] * 0.001, self_margin)
    return keep


# --------------------------------------------------------------------- 协议打包
def command(seq, cmd, payload=b"", kind=0, sender=0):
    """构造一条命令包（发现/配置都用它）。"""
    header = struct.pack("<BBHIHBB6x", 170, 0, 24 + len(payload), seq, cmd, kind, sender)
    return header + struct.pack("<HI", binascii.crc_hqx(header, 65535), zlib.crc32(payload)) + payload


def ack(packet, seq, cmd):
    """校验一条应答包，字段全对才返回 payload，否则 None。"""
    if len(packet) < 24:
        return None
    payload = packet[24:]
    fields = struct.unpack_from("<BBHIHBB", packet)
    checks = struct.unpack_from("<HI", packet, 18)
    if (fields == (170, 0, len(packet), seq, cmd, 1, 1) and
            checks == (binascii.crc_hqx(packet[:18], 65535), zlib.crc32(payload))):
        return payload
    return None


def point_packet(packet):
    """校验点云包并返回 int32 mm 坐标 (N,3)；不是点云包返回 None。

    注意：本机这台 Mid-360S（SN 47MDL9Q0020043）**不回填 crc32 字段**，
    packet[24:28] 恒为 0。老代码无条件比对 `crc32(pkt[28:]) == stored`，
    于是每一个包都被判成坏包丢掉 —— 现象就是"雷达在发、接口统计有流量、
    但 packets 恒 0、8 秒后报点云超时"。所以只有**设备真的填了非零 CRC**
    才做校验；填 0 视为该固件未启用点云 CRC。
    """
    if len(packet) < 36 or packet[0] != 0 or packet[10] != 1:
        return None
    length, _, count = struct.unpack_from("<HHH", packet, 1)
    if length != len(packet) or length != 36 + count * XYZ.itemsize or not count:
        return None
    stored = struct.unpack_from("<I", packet, 24)[0]
    if stored and zlib.crc32(packet[28:]) != stored:
        return None
    return np.frombuffer(packet, XYZ, count, 36)["xyz"]


def _netif_addrs():
    """[(地址, 掩码)]；优先 psutil，没有就解析 ip 命令（容器里常见没装 psutil）。"""
    if psutil is not None:
        out = []
        for addresses in psutil.net_if_addrs().values():
            for a in addresses:
                if a.family == socket.AF_INET and a.netmask:
                    out.append((a.address, a.netmask))
        if out:
            return out
    try:
        txt = subprocess.run(["ip", "-o", "-4", "addr", "show"], capture_output=True,
                             text=True, timeout=2).stdout
    except (OSError, subprocess.SubprocessError):
        return []
    out = []
    for line in txt.splitlines():
        parts = line.split()
        if "inet" not in parts:
            continue
        i = parts.index("inet")
        if i + 1 < len(parts):
            cidr = parts[i + 1]
            try:
                out.append((str(ipaddress.ip_interface(cidr).ip), str(ipaddress.ip_interface(cidr).netmask)))
            except ValueError:
                continue
    return out


def broadcasts(host):
    """要发发现包的广播地址集合；host 给了就只留那张网卡。"""
    destinations = set()
    for address, netmask in _netif_addrs():
        if not netmask or (host and address != host):
            continue
        try:
            interface = ipaddress.IPv4Interface("%s/%s" % (address, netmask))
        except ValueError:
            continue
        if not interface.ip.is_loopback and interface.network.prefixlen < 31:
            destinations.add(str(interface.network.broadcast_address))
    return destinations or {"255.255.255.255"}


def parameters(host):
    """配置命令的 payload：告诉设备把点云发到 host:56301、用 32 位笛卡尔格式、正常工作模式。"""
    values = [(0, b"\x01"),
              (6, socket.inet_aton(host) + struct.pack("<HH", POINT_PORT, DEVICE_TARGET_PORT)),
              (0x1a, b"\x01")]
    return struct.pack("<HH", len(values), 0) + b"".join(
        struct.pack("<HH", key, len(value)) + value for key, value in values)


# --------------------------------------------------------------------- 收包线程
class Receiver(threading.Thread):
    """发现设备 → 配置点云地址 → 持续收包，按 ~8Hz 切帧放进 frames 队列。

    产出帧（dict）：
      gen       设备代数，重新发现设备会 +1（说明地图要重建）
      stamp_ns  该帧最后一个点云包的**真实到达时刻**（time.time_ns）
      pts2d     (N,2) 米，xy 平面，已按 z 高度过滤，建图用
      pts3d     (N,3) 米，xyz 原始（同一套高度过滤），3D 面板用
      raw_n     未过滤前的点数
    """

    def __init__(self, host=None, lidar=None, z_min=-0.25, z_max=0.65,
                 self_margin=SELF_FILTER_MARGIN, flip="yz", yaw_deg=0.0):
        super().__init__(daemon=True)
        self.host, self.lidar = host, lidar
        self.z_min, self.z_max = z_min, z_max
        # 车体自身反射过滤边距（米）；<0 关闭，0=仅按实测车体外廓
        self.self_margin = self_margin
        # 倒装坐标变换（绕 x 180° → y,z 取反）；设备系 → 机器人系（x前/y左/z上）
        self.flip = flip
        self.yaw_deg = float(yaw_deg or 0.0)
        self.frames = queue.Queue(maxsize=1)
        self.stop_event = threading.Event()
        self.status = "正在探测网口"
        self.generation = 0
        # 真实计数（给自检/日志看，不进 Foxglove 的假数据）
        self.packets = 0
        self.points_raw = 0

    def run(self):
        while not self.stop_event.is_set():
            try:
                self.receive()
            except OSError as exc:
                self.status = "网口等待重试 · %s" % exc
                self.stop_event.wait(2)

    def receive(self):
        with ExitStack() as stack:
            def udp(port, bind_host=""):
                s = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
                s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                s.bind((bind_host, port))
                return s

            discovery = udp(DISCOVERY_PORT)
            discovery.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            control = udp(COMMAND_PORT, self.host or "")
            data = udp(POINT_PORT, self.host or "")
            data.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 2 ** 20)
            seq = random.randrange(65536)
            device = None
            local_ip = self.host or ""      # 配置命令里的"点云发到哪台主机"，发现后才有值
            config_seq = -1
            probes = []
            last_probe = last_config = frame_time = last_valid = 0
            chunks = []           # 原始设备系 int32 mm 点，帧末一次翻转/过滤
            raw_in_frame = 0
            stamp_ns = 0
            while not self.stop_event.is_set():
                now = time.monotonic()
                if device and now - last_valid > 8:
                    device = None
                    chunks.clear()
                    self.status = "点云超时，重新探测"
                if not device and now - last_probe >= 1:
                    seq = (seq + 1) % 65536
                    probes = (probes + [seq])[-3:]
                    for dest in ([self.lidar] if self.lidar else broadcasts(self.host)):
                        try:
                            discovery.sendto(command(seq, 0), (dest, DISCOVERY_PORT))
                        except OSError as exc:
                            self.status = "网口 %s 探测失败 · %s" % (dest, exc)
                    last_probe = now
                if device and now - last_config >= 1 and now - frame_time > 0.8:
                    seq = (seq + 1) % 65536
                    config_seq = seq
                    control.sendto(command(seq, 0x100, parameters(local_ip)), device)
                    last_config = now
                for sock in select.select([discovery, control, data], [], [], 0.05)[0]:
                    packet, addr = sock.recvfrom(65535)
                    if sock is discovery and not device and addr[1] == DISCOVERY_PORT:
                        for probe in probes:
                            info = ack(packet, probe, 0)
                            if not info or len(info) < 24:
                                continue
                            # payload 头两个字节是 dev_type（实测 Mid-360S = 00 09）。
                            # 老代码写死 bytes([0, 35])，对 Mid-360S 永远不等 →
                            # 雷达明明回了包却被当垃圾丢掉，现象是"线接好了但一直未发现雷达"。
                            # 所以这里只记录、不拦截，身份靠"应答里的 IP == 源 IP"判。
                            dev_type = (info[0] << 8) | info[1]
                            ip = socket.inet_ntoa(info[18:22])
                            if ip != addr[0] or (self.lidar and self.lidar != ip):
                                continue
                            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as route:
                                route.connect((ip, 56100))
                                local_ip = self.host or route.getsockname()[0]
                            device = (ip, struct.unpack_from("<H", info, 22)[0])
                            last_valid = now
                            self.generation += 1
                            sn = info[2:17].split(b"\x00")[0].decode("ascii", "replace")
                            self.status = "发现 %s（SN %s，dev_type=%d），等待点云" % (ip, sn, dev_type)
                            break
                    elif sock is control and device == addr:
                        reply = ack(packet, config_seq, 0x100)
                        if reply and reply[0]:
                            self.status = "设备配置返回错误 %s" % reply.hex()
                    elif sock is data and device and addr == (device[0], DEVICE_TARGET_PORT):
                        cloud = point_packet(packet)
                        if cloud is None:
                            continue
                        last_valid = now
                        self.packets += 1
                        self.points_raw += len(cloud)
                        # 原始包先攒起来：帧末一次性倒装翻转/高度带过滤/车体自反射过滤
                        # （每包做 numpy 过滤在这台机器上会拖慢 2 kHz 收包循环 → 扫描变慢）
                        raw_in_frame += len(cloud)      # 过滤前点数，成帧时一并报出去
                        chunks.append(cloud)
                        stamp_ns = time.time_ns()   # ← 真实收包时刻，不做任何加工
                        if now - frame_time >= 0.12:
                            if chunks:
                                conv = convert_cloud_frame(np.concatenate(chunks), self.flip,
                                                           self.yaw_deg)
                                keep = keep_cloud_points(conv, self.z_min, self.z_max,
                                                         self.self_margin)
                                pts3 = (conv[keep].astype(np.float32) * 0.001)
                            else:
                                pts3 = np.empty((0, 3), np.float32)
                            pts2 = pts3[:, :2].astype(np.float32) if len(pts3) else \
                                np.empty((0, 2), np.float32)
                            raw_n = raw_in_frame
                            chunks.clear()
                            raw_in_frame = 0
                            frame_time = now
                            self.status = "点云在线 · %s" % device[0]
                            try:
                                self.frames.get_nowait()
                            except queue.Empty:
                                pass
                            self.frames.put_nowait({
                                "gen": self.generation,
                                "stamp_ns": stamp_ns,
                                "pts2d": pts2,
                                "pts3d": pts3,
                                "raw_n": raw_n,      # 过滤前，真实值
                            })

    def stop(self):
        self.stop_event.set()


# --------------------------------------------------------------------- 自检 / 探测
def probe(seconds=3.0, host="", lidar=""):
    """只做发现，不收点云：给启动脚本判断"线上有没有雷达"。返回 0=发现，1=没有。"""
    r = Receiver(host=host or None, lidar=lidar or None)
    r.start()
    t0 = time.time()
    found = False
    while time.time() - t0 < seconds:
        if r.generation:
            found = True
            break
        time.sleep(0.1)
    status = r.status
    r.stop()
    print("%s  %s" % ("发现雷达" if found else "未发现雷达", status), flush=True)
    return 0 if found else 1


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser(description="Mid-360S 发现/收包自检")
    ap.add_argument("--probe", type=float, default=0.0, help="只探测 N 秒，不建图")
    ap.add_argument("--host", default="")
    ap.add_argument("--lidar", default="")
    a = ap.parse_args()
    if a.probe > 0:
        sys.exit(probe(a.probe, a.host, a.lidar))
    ap.print_help()
