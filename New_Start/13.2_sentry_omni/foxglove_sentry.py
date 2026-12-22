#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""功能7 可视化服务：功能6（视觉）+ 功能7（雷达建图/导航）→ 同一个 Foxglove WebSocket

零 ROS。输入各自独立，缺哪路哪路不出数（不补假值）：

  UDP 9870  ← tools::Plotter（全量字段，含装甲板 3D / 距离 / 四元数 / 通信统计 / 下发记账 / 47B MCU 时间戳）
  UDP 9874  ← 原图 JPEG 分片
  UDP 9875  ← 标注图 JPEG 分片
  yaml      ← 相机内参与安装矩阵，用于 3D 里的相机位姿
  UDP 56301 ← Livox Mid-360S 点云（--lidar 开启；设备不在就什么都不发）

功能7 新增（全部真实值，时间戳一律用点云帧到达时刻）：
  /lidar/points     PointCloud     map 系点云
  /map/cells        PointCloud     命中的障碍栅格
  /map/image        CompressedImage 占据栅格 + A* 路径 + 位姿（PNG）
  /nav/scene        SceneUpdate    机器人方块/朝向、路径、轨迹、目标
  /nav/status       JSON           stamp/age_ms/state/位姿/路径长度/建议速度
  /lidar/* /slam/* /nav/*           数值曲线

发布的内容：
  /camera/raw, /camera/annotated   foxglove.CompressedImage
  /camera/pose                     foxglove.PoseInFrame（3D 面板跟随它，云台转视角就转）
  /scene                           foxglove.SceneUpdate（装甲板立方体 + 姿态、目标中心、
                                   瞄准点、弹道线、地面投影、云台坐标轴）
  /sentry/*                        Plot / Indicator 用的标量通道
  /sentry/raw                      全量 JSON，RawMessages 面板看

反向控制（Foxglove 的 Publish 面板 → 写 _run/control.json → C++ 200ms 内热加载）：
  topic 用 /tuning 或 /cmd，data 就是 control.json 的那套字段，只写你改的那几个键。

用法：
  ./start.sh                 # 推荐，由 start.sh 编排端口与进程
  python3 foxglove_sentry.py --control ../_run/control.json
  python3 foxglove_sentry.py --selftest     # 没有硬件时自检协议与 3D 打包
"""

import argparse
import base64
import hashlib
import json
import math
import os
import select
import socket
import struct
import sys
import threading
import time

from scene3d import SceneBuilder  # noqa: E402

# 功能7：雷达/建图/导航。放在顶层导入，是为了让 /lidar/* 通道在预注册时就能带对 schema
# （Hub.ensure 只在首次创建时记录 schema，之后再传全部丢弃）。
import lidar_bridge  # noqa: E402

LIDAR = [None]   # LidarPublisher 实例，供 on_publish 转目标点用

GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
SUBPROTOCOL = "foxglove.websocket.v1"
RAD2DEG = 57.29577951308232

VERBOSE = False


def log(*a):
    print("[v7]", *a, flush=True)


def vlog(*a):
    if VERBOSE:
        print("[v7]", *a, flush=True)


# ---------------------------------------------------------------- WS 协议

def ws_encode(opcode, payload=b""):
    n = len(payload)
    head = bytearray([0x80 | opcode])
    if n < 126:
        head.append(n)
    elif n < 65536:
        head.append(126)
        head += struct.pack(">H", n)
    else:
        head.append(127)
        head += struct.pack(">Q", n)
    return bytes(head) + payload


def ws_decode(buf):
    frames = []
    while True:
        if len(buf) < 2:
            break
        b0, b1 = buf[0], buf[1]
        opcode = b0 & 0x0F
        fin = bool(b0 & 0x80)
        masked = bool(b1 & 0x80)
        ln = b1 & 0x7F
        idx = 2
        if ln == 126:
            if len(buf) < 4:
                break
            ln = struct.unpack_from(">H", buf, 2)[0]
            idx = 4
        elif ln == 127:
            if len(buf) < 10:
                break
            ln = struct.unpack_from(">Q", buf, 2)[0]
            idx = 10
        mask = None
        if masked:
            if len(buf) < idx + 4:
                break
            mask = buf[idx:idx + 4]
            idx += 4
        if len(buf) < idx + ln:
            break
        payload = bytearray(buf[idx:idx + ln])
        if mask:
            for i in range(len(payload)):
                payload[i] ^= mask[i & 3]
        frames.append((opcode, fin, bytes(payload)))
        buf = buf[idx + ln:]
    return frames, buf


# Image 面板会订阅的通道；用于在日志里明确指出"面板确实订到图了"
IMAGE_TOPICS = ("/camera/raw", "/camera/annotated")


class Channel:
    __slots__ = ("id", "topic", "schema_name", "schema_text", "schema_enc")

    def __init__(self, cid, topic, schema_name="", schema_obj=None):
        self.id = cid
        self.topic = topic
        self.schema_name = schema_name
        self.schema_text = ""
        self.schema_enc = ""
        if schema_obj is not None:
            # ⚠⚠ schema 字段对**文本类** schema 要求**明文**，不能 base64！
            # Foxglove 收到后走 JSON.parse(TextDecoder.decode(schema))，
            # 传 base64 就会报 `Unexpected token 'e', "eyJ0eXBlIj"... is not valid JSON`
            # （eyJ0eXBlIj 正是 '{"type"' 的 base64）。
            # base64 只用于**二进制** schema（如 protobuf FileDescriptorSet）。
            self.schema_text = json.dumps(schema_obj, separators=(",", ":"))
            self.schema_enc = "jsonschema"

    def wire(self):
        w = {"id": self.id, "topic": self.topic, "encoding": "json",
             "schemaName": self.schema_name, "schema": self.schema_text}
        if self.schema_enc:
            w["schemaEncoding"] = self.schema_enc
        return w


class Client:
    def __init__(self, sock, addr):
        self.sock = sock
        self.addr = addr
        self.buf = b""
        self.subs = {}
        self.alive = True
        # publish 会被 4 个线程同时调用（plot / raw / ann / lidar-pub），
        # 而 sendall 在缓冲区满时可能分多次写；不加锁就可能把两帧的字节交错，
        # 客户端解帧直接崩（症状：偶发"面板卡住/整条流断"）。一把锁就够，
        # 因为写本来就在同一个 socket 上串行化。
        self.lock = threading.Lock()

    def send_text(self, obj):
        self._send(ws_encode(0x1, json.dumps(obj, separators=(",", ":")).encode()))

    def send_binary(self, data):
        self._send(ws_encode(0x2, data))

    def _send(self, data):
        if not self.alive:
            return
        try:
            with self.lock:
                if not self.alive:
                    return
                self.sock.sendall(data)
        except OSError:
            self.alive = False

    def feed(self, chunk, on_text, on_binary):
        self.buf += chunk
        frames, self.buf = ws_decode(self.buf)
        for opcode, _fin, payload in frames:
            if opcode == 0x1:
                on_text(self, payload.decode("utf-8", "replace"))
            elif opcode == 0x2:
                on_binary(self, payload)
            elif opcode == 0x8:
                self.alive = False

    def close(self):
        self.alive = False
        try:
            self.sock.close()
        except OSError:
            pass


# ---------------------------------------------------------------- schema

# ⚠⚠⚠ 这是整条链路里最关键的一个 schema，不能省、不能写错。
#
# Foxglove 2.42 的解码器选择逻辑（app.asar 里 getDeserializer 那段）：
#
#   if (channel.schema == null)              → 用 JSON.parse，**不做 base64 转换**
#   else if (schema.encoding === "jsonschema") → 按 schema 逐字段解码
#
# 而 jsonschema 解码器里只有这一条路能把 base64 变成字节数组：
#
#   case "string":
#     switch (field.contentEncoding) {
#       case undefined: return {type:"string"}
#       case "base64":  return {type:"uint8", isArray:true}   ← 就是这里
#       default: throw ...
#     }
#
# 所以：只给 schemaName、不给 schema 时，data 到面板里还是 base64 **字符串**，
# Image 面板拿它 new Blob([字符串]) 当 jpeg 加载 → 必然失败 → 黑底红叉。
# （这正是 2026-12-07 20:51 用户截图里的现象：面板已订阅、服务端 img=809/809
#   在推、界面上却一个红叉，曲线却全正常 —— 因为曲线通道没有 bytes 字段。）
#
# 反过来，schema 写错也会炸：Studio 是一个 subscribe 消息里带全部订阅的，
# 处理到某个 schema 解析失败的通道就抛异常，**后面的通道一个都订阅不上**。
# 这就是之前「四个带 schema 的通道全部没被订阅」的原因：POSE_SCHEMA / SCENE_SCHEMA
# 当时是 {"type":"object"} 这种空壳（没有 properties），解析器认不出来。
# 因此现在只给两路图像加 schema（它们才有 bytes），pose/scene 保持无 schema，
# 由 JSON.parse 直接给出普通对象，反而最稳。
IMAGE_SCHEMA = {
    "type": "object",
    "properties": {
        "timestamp": {
            "type": "object",
            "properties": {"sec": {"type": "integer"}, "nsec": {"type": "integer"}},
        },
        "frame_id": {"type": "string"},
        "data": {"type": "string", "contentEncoding": "base64"},
        "format": {"type": "string"},
    },
}

POSE_SCHEMA = {
    "type": "object",
    "properties": {
        "timestamp": {"type": "object"},
        "frame_id": {"type": "string"},
        "pose": {
            "type": "object",
            "properties": {
                "position": {"type": "object"},
                "orientation": {"type": "object"},
            },
        },
    },
}

SCENE_SCHEMA = {
    "type": "object",
    "properties": {
        "deletions": {"type": "array"},
        "entities": {"type": "array"},
    },
}


class Hub:
    def __init__(self):
        self.channels = {}
        self.by_id = {}
        self.clients = []
        self.next_id = 1
        self.lsock = None

    def ensure(self, topic, schema_name="", schema_obj=None):
        ch = self.channels.get(topic)
        if ch is not None:
            return ch
        ch = Channel(self.next_id, topic, schema_name, schema_obj)
        self.next_id += 1
        self.channels[topic] = ch
        self.by_id[ch.id] = ch
        adv = {"op": "advertise", "channels": [ch.wire()]}
        for c in self.clients:
            c.send_text(adv)
        return ch

    def publish(self, topic, payload, ts_ns=None, schema_name="", schema_obj=None):
        ch = self.ensure(topic, schema_name, schema_obj)
        if not self.clients:
            return
        if ts_ns is None:
            ts_ns = time.time_ns()
        body = json.dumps(payload, separators=(",", ":")).encode()
        for c in self.clients:
            if not c.alive or not c.subs:
                continue
            for sid, cid in c.subs.items():
                if cid == ch.id:
                    c.send_binary(b"\x01" + struct.pack("<I", sid) + struct.pack("<Q", ts_ns) + body)

    def push(self, topic, value, ts_ns=None):
        self.publish(topic, {"data": value}, ts_ns)

    def push_image(self, topic, jpeg, frame_id, ts_ns=None):
        ts_ns = ts_ns or time.time_ns()
        self.publish(topic, {
            "timestamp": {"sec": ts_ns // 1_000_000_000, "nsec": ts_ns % 1_000_000_000},
            "frame_id": frame_id,
            "format": "jpeg",
            "data": base64.b64encode(jpeg).decode(),
        # ⚠ 必须给 schema_obj=IMAGE_SCHEMA（schemaEncoding=jsonschema + 完整 JSON Schema）。
        # 只给 schemaName 不够：Foxglove 走 JSON.parse，data 是 base64 字符串，
        # 面板 new Blob([字符串]) 当 jpeg 解码必然失败（黑底红叉）。
        # 有了 schema 里 "contentEncoding":"base64"，才会转成 Uint8Array。
        }, ts_ns=ts_ns, schema_name="foxglove.CompressedImage", schema_obj=IMAGE_SCHEMA)


class WsServer:
    def __init__(self, hub, host, port, on_publish=None):
        self.hub = hub
        self.on_publish = on_publish
        self.lsock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.lsock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.lsock.bind((host, port))
        self.lsock.listen(8)
        self.lsock.setblocking(False)
        hub.lsock = self.lsock
        self.host, self.port = host, port
        log("Foxglove WebSocket: ws://%s:%d" % (host, port))

    def accept(self):
        try:
            csock, addr = self.lsock.accept()
        except OSError:
            return
        csock.settimeout(2.0)
        try:
            req = b""
            while b"\r\n\r\n" not in req:
                chunk = csock.recv(4096)
                if not chunk:
                    csock.close()
                    return
                req += chunk
                if len(req) > 16384:
                    csock.close()
                    return
            if not self._handshake(csock, req):
                csock.close()
                return
            csock.setblocking(False)
            c = Client(csock, addr)
            self.hub.clients.append(c)
            self._server_info(c)
            log("+ 客户端 %s:%s（共 %d）" % (addr[0], addr[1], len(self.hub.clients)))
        except OSError:
            try:
                csock.close()
            except OSError:
                pass

    def _handshake(self, csock, req):
        headers = {}
        for line in req.decode("latin-1").split("\r\n")[1:]:
            if ":" in line:
                k, v = line.split(":", 1)
                headers[k.strip().lower()] = v.strip()
        key = headers.get("sec-websocket-key")
        if not key:
            return False
        accept = base64.b64encode(hashlib.sha1((key + GUID).encode()).digest()).decode()
        resp = ["HTTP/1.1 101 Switching Protocols", "Upgrade: websocket", "Connection: Upgrade",
                "Sec-WebSocket-Accept: %s" % accept]
        if SUBPROTOCOL in headers.get("sec-websocket-protocol", ""):
            resp.append("Sec-WebSocket-Protocol: %s" % SUBPROTOCOL)
        resp += ["", ""]
        csock.sendall("\r\n".join(resp).encode())
        return True

    def _server_info(self, c):
        c.send_text({"op": "serverInfo", "name": "sentry-noros",
                     "capabilities": ["clientPublish", "time"],
                     "supportedEncodings": ["json"]})
        if self.hub.channels:
            c.send_text({"op": "advertise",
                         "channels": [ch.wire() for ch in self.hub.channels.values()]})

    def on_text(self, c, text):
        try:
            msg = json.loads(text)
        except ValueError:
            return
        op = msg.get("op")
        if op == "subscribe":
            added = []
            for sub in msg.get("subscriptions", []):
                sid, cid = sub.get("id"), sub.get("channelId")
                if isinstance(sid, int) and isinstance(cid, int):
                    if sid not in c.subs:
                        ch = self.hub.by_id.get(cid)
                        added.append(ch.topic if ch is not None else "#%d" % cid)
                    c.subs[sid] = cid
            if added:
                # 打印 topic 名而不是只打条数：面板到底订没订图像，一眼就能看出来
                log("  %s 订阅 %d 路（新增 %d）：%s"
                    % (c.addr[0], len(c.subs), len(added), ", ".join(added)))
                seen = getattr(c, "img_seen", None)
                if seen is None:
                    seen = c.img_seen = set()
                for t in added:
                    if t in IMAGE_TOPICS and t not in seen:
                        seen.add(t)
                        log("  → Image 面板已订阅 %s（服务端从现在起会推流）" % t)
        elif op == "unsubscribe":
            for sid in msg.get("subscriptionIds", []):
                c.subs.pop(sid, None)
        elif op == "getParameters":
            c.send_text({"op": "parameters", "id": msg.get("id"), "parameters": []})
        elif op == "time":
            c.send_text({"op": "time", "id": msg.get("id"), "now": time.time_ns() / 1e9})
        elif op == "publish":
            topic = msg.get("topic", "")
            data = msg.get("data")
            if data is not None and self.on_publish:
                self.on_publish(topic, data)
        elif op == "advertise":
            for ch in msg.get("channels", []):
                vlog("客户端声明要发", ch.get("topic"))

    def poll(self, timeout=0.01):
        socks = [self.lsock] + [c.sock for c in self.hub.clients if c.alive]
        try:
            r, _, _ = select.select(socks, [], [], timeout)
        except (OSError, ValueError):
            self.hub.clients = [c for c in self.hub.clients if c.alive]
            return
        for s in r:
            if s is self.lsock:
                self.accept()
                continue
            c = next((x for x in self.hub.clients if x.sock is s), None)
            if c is None:
                continue
            try:
                chunk = s.recv(65536)
            except OSError:
                chunk = b""
            if not chunk:
                c.close()
                self.hub.clients.remove(c)
                log("- 客户端断开（剩 %d）" % len(self.hub.clients))
                continue
            c.feed(chunk, self.on_text, lambda cc, _p: None)


# ---------------------------------------------------------------- JPEG 重组

class JpegAssembler:
    """按 frame_id 收齐 UDP 分片；超时或换帧就丢弃旧的，避免内存泄漏。"""

    def __init__(self, name):
        self.name = name
        self.frames = {}      # fid -> [total, {seq: bytes}, t0]
        self.done = 0
        self.dropped = 0

    def feed(self, pkt):
        if len(pkt) < 12 or pkt[0:4] != b"IMG1":
            return None
        fid = struct.unpack_from(">I", pkt, 4)[0]
        seq, total = struct.unpack_from(">HH", pkt, 8)
        payload = pkt[12:]

        if total <= 0 or total > 4096:
            return None
        ent = self.frames.get(fid)
        if ent is None:
            ent = [total, {}, time.time()]
            self.frames[fid] = ent
            # 只保留最近 8 帧，防止断流后堆积
            if len(self.frames) > 8:
                oldest = min(self.frames, key=lambda k: self.frames[k][2])
                self.frames.pop(oldest, None)
                self.dropped += 1
        ent[1][seq] = payload
        if len(ent[1]) >= ent[0]:
            data = b"".join(ent[1][i] for i in range(ent[0]) if i in ent[1])
            self.frames.pop(fid, None)
            self.done += 1
            return data
        return None


# ---------------------------------------------------------------- 3D 场景

def quat_z(yaw):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


def pose(x, y, z, quat=(0.0, 0.0, 0.0, 1.0)):
    return {"position": {"x": float(x), "y": float(y), "z": float(z)},
            "orientation": {"x": quat[0], "y": quat[1], "z": quat[2], "w": quat[3]}}


def color(r, g, b, a=1.0):
    return {"r": r, "g": g, "b": b, "a": a}


# ---- 3D 场景构建已拆到 scene3d.py（功能6 重写版） ----


# ---------------------------------------------------------------- 主程序

PLOT_TOPICS = [
    # (JSON 键, topic, 说明)
    ("mode", "/sentry/mode", "0=IDLE 1=AUTO_AIM"),
    ("serial_ok", "/sentry/serial_ok", "串口是否在出帧"),
    ("camera_ok", "/sentry/camera_ok", "相机是否出图"),
    ("rx_hz", "/sentry/rx_hz", "下位机上行帧率（47B 帧，Gimbal 滑窗实测）"),
    # ---- 上行 47B 的 MCU 时间戳与图像-IMU 时间对齐
    ("imu_ts_valid", "/sentry/imu_ts_valid", "47B 时间戳有效（电控已填=1）"),
    ("imu_ts_us", "/sentry/imu_ts_us", "MCU DWT 微秒时间戳（32 位，71.6min 回绕）"),
    ("imu_ts_ms", "/sentry/imu_ts_ms", "MCU 时间戳换算 ms"),
    ("imu_ts_gap_ms", "/sentry/imu_ts_gap_ms", "相邻上行帧 MCU 时间戳差 ms（重复帧=0）"),
    ("imu_age_ms", "/sentry/imu_age_ms", "最近合法上行帧年龄 ms（-1=未收到）"),
    ("q_img_sync", "/sentry/q_img_sync", "query_q(img_t) 命中=1 / 回退最新帧=0"),
    ("fps", "/sentry/fps", "主循环帧率"),
    # 只在出图时 ++（img_fps≈15Hz），阶梯上升。它走平 = 出图停了，
    # 这时候 tx_seq 平就不是下发的问题，别去看错地方。
    ("frame_id", "/sentry/frame_id", "出图计数，看时间有没有在走"),
    ("yolo_ms", "/sentry/yolo_ms", "YOLO 推理耗时"),
    ("loop_ms", "/sentry/loop_ms", "单帧总耗时"),
    ("cmd_yaw_deg", "/sentry/cmd_yaw_deg", "指令 yaw"),
    ("gimbal_yaw_deg", "/sentry/gimbal_yaw_deg", "云台 yaw"),
    ("err_yaw_deg", "/sentry/err_yaw_deg", "yaw 跟随误差"),
    ("cmd_pitch_deg", "/sentry/cmd_pitch_deg", "指令 pitch"),
    ("gimbal_pitch_deg", "/sentry/gimbal_pitch_deg", "云台 pitch"),
    ("err_pitch_deg", "/sentry/err_pitch_deg", "pitch 跟随误差"),
    ("target_num", "/sentry/target_num", "跟踪目标数"),
    ("target_lock", "/sentry/target_lock", "是否锁定"),
    ("tg_dist", "/sentry/dist", "到装甲板中心距离 m"),
    # ---- PnP 原始解算距离（不经过 EKF；用于核对内参/手眼标定）
    ("pnp_dist", "/sentry/pnp_dist", "PnP 装甲板中心距离：相机光心→中心 m"),
    ("pnp_gimbal_dist", "/sentry/pnp_gimbal_dist", "PnP 装甲板中心距离：云台原点→中心 m"),
    ("pnp_count", "/sentry/pnp_count", "PnP 解算到的装甲板数量"),
    ("tg_w", "/sentry/tg_w", "目标旋转角速度"),
    ("bullet_speed", "/sentry/bullet_speed", "弹速"),
    ("bullet_count", "/sentry/bullet_count", "累计发弹"),
    ("cmd_fire", "/sentry/cmd_fire", "开火指令"),
    # ---- 下发记账（只在本机记录，不进串口包）
    ("tx_seq", "/sentry/tx_seq", "下发包序号，跳号=丢包或该帧未发"),
    ("tx_ts_ms", "/sentry/tx_ts_ms", "本帧图像采集时刻，相对启动的 ms"),
    ("tx_age_ms", "/sentry/tx_age_ms", "帧年龄 = 现在 - 采集时刻，看卡顿"),
    ("tx_sent", "/sentry/tx_sent", "本帧是否真的发了串口"),
    ("tx_mode", "/sentry/tx_mode", "真正下发的 mode（0/1/2）"),
    # ---- 导航帧（13 B 'S','N'）的记账，值来自 C++，是"真的写进串口"的那一份
    ("nav_sent", "/sentry/nav_sent", "本帧是否发了导航帧"),
    ("nav_mode", "/sentry/nav_mode", "导航帧 mode（0 停 / 1 走 / 2 急停）"),
    ("nav_vx", "/sentry/nav_vx", "实际下发的 vx m/s（前进）"),
    ("nav_vy", "/sentry/nav_vy", "实际下发的 vy m/s（全向横移，左为正）"),
    ("nav_wz", "/sentry/nav_wz", "实际下发的 wz rad/s"),
    ("nav_age_ms", "/sentry/nav_age_ms", "指令年龄 ms（-1=从未收到）"),
    ("nav_tx_seq", "/sentry/nav_tx_seq", "导航帧累计包数"),
    ("nav_packets", "/sentry/nav_packets", "UDP 收到的指令条数"),
    # ---- 收到的原始指令（未限幅、未做超时判定）。
    # nav_* 是"发出去的值"，nav_rx_* 是"收到的值"：没有串口时前者恒 0 而后者有数，
    # 排查"到底是谁没干活"就看这一对，别只看 nav_mode。
    ("nav_rx_mode", "/sentry/nav_rx_mode", "收到的 mode（-1=没收到过）"),
    ("nav_rx_vx", "/sentry/nav_rx_vx", "收到的 vx m/s（未限幅）"),
    ("nav_rx_vy", "/sentry/nav_rx_vy", "收到的 vy m/s（未限幅）"),
    ("nav_rx_wz", "/sentry/nav_rx_wz", "收到的 wz rad/s（未限幅）"),
    # ---- 功能13：相机 USB 链路 / 吞吐 / 帧率（viewer.html 相机面板与 Foxglove 曲线用）
    ("cam_usb_mbps", "/cam/usb_mbps", "USB 协商速率 Mbps（sysfs）"),
    ("cam_link_mbps", "/cam/link_mbps", "DeviceLinkSpeed Mbps"),
    ("cam_tp_limit", "/cam/tp_limit_mbs", "设备链路吞吐上限当前值 MB/s"),
    ("cam_fps_result", "/cam/fps_result", "相机实际生效帧率上限 fps"),
    ("cam_capture_fps", "/cam/capture_fps", "采集线程实测帧率 fps"),
    ("cam_bandwidth_mbs", "/cam/bandwidth_mbs", "实测采集带宽 MB/s"),
]


class Bridge:
    def __init__(self, hub, ws, control_path, cfg_path):
        self.hub = hub
        self.ws = ws
        self.control_path = control_path
        self.cfg_path = cfg_path
        self.scene = SceneBuilder()
        self.latest = {}
        self.raw_a = JpegAssembler("raw")
        self.raw_b = JpegAssembler("ann")
        self.counts = {"plot": 0, "img_a": 0, "img_b": 0}
        self.last_scene = 0.0
        # 3D 用：目标中心轨迹（最多 80 点）与上一帧实体 id 集合。
        # id 集合用来产出 deletions —— SceneUpdate 是**增量**更新，
        # 不发某个 id 不等于删掉它，目标一消失就会在场景里留一坨残影。
        self.trail = []
        self.last_ids = set()
        self.control = self._load_control()

    # ---- 控制文件
    def _load_control(self):
        try:
            with open(self.control_path, "r", encoding="utf-8") as f:
                return json.load(f)
        except (OSError, ValueError):
            return {}

    def _write_control(self):
        try:
            d = os.path.dirname(self.control_path) or "."
            os.makedirs(d, exist_ok=True)
            tmp = self.control_path + ".tmp"
            with open(tmp, "w", encoding="utf-8") as f:
                json.dump(self.control, f, ensure_ascii=False, indent=2)
            os.replace(tmp, self.control_path)
            return True
        except OSError as e:
            log("写 control.json 失败:", e)
            return False

    def on_publish(self, topic, data):
        # 功能7：目的地导航的目标点。Foxglove 里用 Publish 面板发
        #   /nav/goal   {"x": 1.5, "y": -0.4}      （map 系，米；等于点地图上哪就去哪）
        #   /nav/goal   {"clear": true}            取消目标
        if topic in ("/nav/goal", "/nav/target"):
            if LIDAR[0] is not None:
                LIDAR[0].set_goal_text(data)
            else:
                log("雷达未启用，目标被忽略")
            return
        # 运行时地图管理：导入预建地图 / 更改地图文件夹 / 清除地图
        #   /map/control  {"action":"list"|"set_dir"|"load"|"clear", ...}
        #   /map/load     {"file":"my_map.yaml","pose":"x,y,yaw_deg"}
        #   /map/clear    {}（清除地图，回到在线建图）
        if topic in ("/map/control", "/map/cmd", "/map/load", "/map/clear"):
            if LIDAR[0] is None:
                log("雷达/地图未启用，地图命令被忽略")
                return
            if not isinstance(data, dict):
                log("地图命令必须是 JSON 对象:", topic)
                return
            cmd = dict(data)
            if topic == "/map/load":
                cmd.setdefault("action", "load")
            elif topic == "/map/clear":
                cmd = {"action": "clear"}
            res = LIDAR[0].handle_map_command(cmd)
            log("地图命令 %s → %s" % (topic, res.get("message", "")))
            return
        if not isinstance(data, dict):
            log("忽略非对象 publish:", topic)
            return
        # 功能13：相机传输调参（viewer.html 面板 / Foxglove Publish 面板）
        #   /camera/tune {"camera": {"throughput_mbs": 0, "max_fps": 0}}
        #   或直接 {"throughput_mbs": 0, "max_fps": 0}（0 = 最大/不限）
        #   ROI：{"camera": {"roi_w": 1920, "roi_h": 1080}}（0/0 = 全幅；居中裁切，帧率随行数减少提高）
        if topic in ("/camera/tune", "/camera/usb"):
            cam = data.get("camera") if isinstance(data.get("camera"), dict) else data
            allowed = ("throughput_mbs", "max_fps", "exposure_ms", "gain", "roi_w", "roi_h")
            patch = {}
            for k in allowed:
                v = cam.get(k)
                if isinstance(v, (int, float)) and not isinstance(v, bool):
                    patch[k] = int(v) if k in ("roi_w", "roi_h") else float(v)
            if not patch:
                log("相机调参 %s 无有效字段（可用: %s）" % (topic, ", ".join(allowed)))
                return
            self.control.setdefault("camera", {}).update(patch)
            ok = self._write_control()
            log("相机调参 %s ← %s %s" % ("已写入" if ok else "失败", topic,
                                        " ".join("%s=%g" % kv for kv in patch.items())))
            return
        if not isinstance(data, dict):
            log("忽略非对象 publish:", topic)
            return
        if "camera" in data and isinstance(data["camera"], dict):
            self.control.setdefault("camera", {}).update(data.pop("camera"))
        self.control.update(data)
        # 运动选项：车体朝向（大 yaw）是否固定 → Python 导航器即时热切（不等 C++，C++ 也不读这个键）
        if isinstance(data.get("nav_fix_yaw"), bool) and LIDAR[0] is not None:
            LIDAR[0].set_nav_fix_yaw(data["nav_fix_yaw"])
        if data.get("nav_vx_sign") in (-1, 1) and LIDAR[0] is not None:
            LIDAR[0].set_nav_vx_sign(data["nav_vx_sign"])
        ok = self._write_control()
        keys = ", ".join(list(data.keys())[:6]) or "(camera)"
        log("调参 %s ← %s%s" % ("已写入" if ok else "失败", topic, " [" + keys + "]"))

    # ---- 输入
    def on_plot(self, j, ts):
        self.latest = j
        self.counts["plot"] += 1
        for key, topic, _ in PLOT_TOPICS:
            if key in j:
                self.hub.push(topic, j[key], ts)
        self.hub.publish("/sentry/raw", j, ts_ns=ts)

        # ---- 功能13：相机 USB 链路 / 吞吐 / 帧率汇总（RawMessages / viewer.html 用）
        if "cam_valid" in j:
            self.hub.publish("/cam/stats", {
                "valid": j.get("cam_valid", False),
                "usb_mbps": j.get("cam_usb_mbps", 0),
                "usb_gen": j.get("cam_usb_gen", ""),
                "link_mbps": j.get("cam_link_mbps", 0),
                "tp_limit_mbs": j.get("cam_tp_limit", 0.0),
                "tp_min_mbs": j.get("cam_tp_min", 0.0),
                "tp_max_mbs": j.get("cam_tp_max", 0.0),
                "tp_mode": j.get("cam_tp_mode_str", ""),
                "tp_unit": j.get("cam_tp_unit", ""),
                "fps_set": j.get("cam_fps_set", 0.0),
                "fps_max": j.get("cam_fps_max", 0.0),
                "fps_result": j.get("cam_fps_result", 0.0),
                "fps_enable": j.get("cam_fps_enable", 0),
                "payload_bytes": j.get("cam_payload", 0),
                "payload_mb": j.get("cam_payload_mb", 0.0),
                "pixfmt": j.get("cam_pixfmt", 0),
                "width": j.get("cam_width", 0),
                "height": j.get("cam_height", 0),
                "capture_fps": j.get("cam_capture_fps", 0.0),
                "bandwidth_mbs": j.get("cam_bandwidth_mbs", 0.0),
            }, ts_ns=ts)

        # ---- PnP 距离汇总（RawMessages / HTML 查看器直接看这个对象）----
        if "pnp_dist" in j:
            self.hub.publish("/sentry/pnp", {
                "count": j.get("pnp_count", 0),
                "dist_cam": j.get("pnp_dist", 0.0),
                "dist_gimbal": j.get("pnp_gimbal_dist", 0.0),
                "gimbal_xyz": [j.get("pnp_gimbal_x", 0.0),
                               j.get("pnp_gimbal_y", 0.0),
                               j.get("pnp_gimbal_z", 0.0)],
                "world_xyz": [j.get("pnp_world_x", 0.0),
                              j.get("pnp_world_y", 0.0),
                              j.get("pnp_world_z", 0.0)],
                "ekf_dist": j.get("tg_dist", 0.0),
                "target_lock": j.get("target_lock", 0),
                "armors": j.get("pnp_armors", []),
            }, ts_ns=ts)

        # ---- 目标中心轨迹，给 3D 画拖尾 ----
        # 丢失目标就清空，否则下一次锁定会跟上次的坐标连成一条穿墙的直线。
        if j.get("target_lock") and "tg_x" in j:
            try:
                p = (float(j["tg_x"]), float(j["tg_y"]), float(j["tg_z"]))
            except (TypeError, ValueError):
                p = None
            if p is not None and (not self.trail or math.dist(p, self.trail[-1]) > 0.02):
                self.trail.append(p)
                if len(self.trail) > 80:
                    self.trail.pop(0)
        elif self.trail:
            self.trail.clear()

        # 相机位姿：3D 面板跟随它
        if all(k in j for k in ("cqw", "cqx", "cqy", "cqz")):
            self.hub.publish("/camera/pose", {
                "timestamp": {"sec": ts // 1_000_000_000, "nsec": ts % 1_000_000_000},
                "frame_id": "world",
                "pose": pose(j.get("cam_x", 0), j.get("cam_y", 0), j.get("cam_z", 0),
                             (j["cqx"], j["cqy"], j["cqz"], j["cqw"])),
            }, ts_ns=ts, schema_name="foxglove.PoseInFrame")

        # 3D 限 30Hz，别让 100Hz 的 plot 把带宽吃光
        now = time.time()
        if now - self.last_scene >= 1.0 / 30:
            self.last_scene = now
            self.push_tf(j, ts)          # world -> camera，3D 才能摆图像/视锥
            scene = self.scene.build(j, self.trail)
            # SceneUpdate 是增量语义：不发的实体不会被清掉，必须显式给 deletions。
            ids = {e["id"] for e in scene["entities"]}
            scene["deletions"] = sorted(self.last_ids - ids)
            self.last_ids = ids
            self.hub.publish("/scene", scene, ts_ns=ts,
                             schema_name="foxglove.SceneUpdate")

    def on_jpeg(self, which, data):
        ts = time.time_ns()
        if which == "raw":
            self.counts["img_a"] += 1
            self.hub.push_image("/camera/raw", data, "camera", ts)
        else:
            self.counts["img_b"] += 1
            self.hub.push_image("/camera/annotated", data, "camera", ts)

    # ---- 相机内参（3D 里做视锥用，也能让 Image 面板显示焦距）
    def push_calibration(self):
        try:
            import yaml
            with open(self.cfg_path, "r", encoding="utf-8") as f:
                cfg = yaml.safe_load(f) or {}
            K = cfg.get("camera_matrix")
            if not K or len(K) != 9:
                return
            w = int(cfg.get("image_width", 1280))
            h = int(cfg.get("image_height", 720))
            # 3D 里画 FOV 视锥要用同一套内参，顺手存进 SceneBuilder
            self.scene.set_intrinsics(K, w, h)
            self.hub.publish("/camera/calib", {
                "timestamp": {"sec": int(time.time()), "nsec": 0},
                "frame_id": "camera",
                "width": w, "height": h,
                "distortion_model": "plumb_bob",
                "D": cfg.get("distort_coeffs", [0, 0, 0, 0, 0]),
                "K": K,
                "R": [1, 0, 0, 0, 1, 0, 0, 0, 1],
                "P": [K[0], 0, K[2], 0, 0, K[4], K[5], 0, 0, 0, 1, 0],
            }, schema_name="foxglove.CameraCalibration")
            # 只给 schemaName、不给 schema：消息里没有 bytes 字段，Foxglove 用
            # JSON.parse 就能正确解出 K/P/D。（注意：schema 字段本身若传，
            # 必须是**明文 JSON**，不能 base64，否则报 Unexpected token 'e'。）
        except Exception as e:  # yaml 缺失/字段不全都不该影响主流程
            vlog("内参发布跳过:", e)

    def push_tf(self, j, ts):
        """world -> camera 与 world -> gimbal_link 的坐标变换。

        3D 面板要把 frame_id="camera" 的图像/视锥摆到世界系，**必须有这条 tf**；
        只发 PoseInFrame 是不够的（那个只是画一个姿态箭头，不建立父子关系）。
        另外补一条 world -> gimbal_link（旋转 = 云台四元数 q），
        布局里 3D!vision 面板 followTf="gimbal_link"（仿 tracker_part 的 3D）靠它跟随云台。
        """
        try:
            qw, qx, qy, qz = (float(j["qw"]), float(j["qx"]),
                              float(j["qy"]), float(j["qz"]))
        except (KeyError, TypeError, ValueError):
            pass
        else:
            self.hub.publish("/tf", {
                "timestamp": {"sec": ts // 1_000_000_000, "nsec": ts % 1_000_000_000},
                "parent_frame_id": "world",
                "child_frame_id": "gimbal_link",
                "translation": {"x": 0.0, "y": 0.0, "z": 0.0},
                "rotation": {"x": qx, "y": qy, "z": qz, "w": qw},
            }, ts_ns=ts, schema_name="foxglove.FrameTransform")
        try:
            qw, qx, qy, qz = (float(j["cqw"]), float(j["cqx"]),
                              float(j["cqy"]), float(j["cqz"]))
        except (KeyError, TypeError, ValueError):
            return
        self.hub.publish("/tf", {
            "timestamp": {"sec": ts // 1_000_000_000, "nsec": ts % 1_000_000_000},
            "parent_frame_id": "world",
            "child_frame_id": "camera",
            "translation": {"x": float(j.get("cam_x", 0)),
                            "y": float(j.get("cam_y", 0)),
                            "z": float(j.get("cam_z", 0))},
            "rotation": {"x": qx, "y": qy, "z": qz, "w": qw},
        }, ts_ns=ts, schema_name="foxglove.FrameTransform")


def udp_reader(hub_bridge, port, kind, stop):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        s.bind(("127.0.0.1", port))
    except OSError as e:
        log("绑定 UDP %d 失败: %s（该端口已被别的进程占用？）" % (port, e))
        return
    s.settimeout(0.5)
    log("UDP %d 已绑定（%s）" % (port, kind))
    while not stop.is_set():
        try:
            data, _ = s.recvfrom(65535)
        except socket.timeout:
            continue
        except OSError:
            break
        if kind == "plot":
            try:
                hub_bridge.on_plot(json.loads(data), time.time_ns())
            except (ValueError, TypeError):
                pass
        elif kind == "raw":
            jpg = hub_bridge.raw_a.feed(data)
            if jpg:
                hub_bridge.on_jpeg("raw", jpg)
        elif kind == "ann":
            jpg = hub_bridge.raw_b.feed(data)
            if jpg:
                hub_bridge.on_jpeg("ann", jpg)


def main():
    global VERBOSE
    ap = argparse.ArgumentParser(description="功能7 可视化服务（视觉 + 雷达建图/导航）")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--ws-port", type=int, default=8765)
    ap.add_argument("--plot-port", type=int, default=9870)
    ap.add_argument("--img-port", type=int, default=9874)
    ap.add_argument("--ann-port", type=int, default=9875)
    ap.add_argument("--control", default="_run/control.json")
    ap.add_argument("--config", default="_run/sentry.run.yaml")
    # ---- 功能7：Mid-360S 雷达 / 建图 / 导航
    ap.add_argument("--lidar", dest="lidar", action="store_true", default=True,
                    help="接入 Livox Mid-360S（默认开）")
    ap.add_argument("--no-lidar", dest="lidar", action="store_false",
                    help="只跑视觉部分（与功能6 行为一致）")
    ap.add_argument("--lidar-host", default="", help="强制本机网卡 IP（多网卡时指定）")
    ap.add_argument("--lidar-ip", default="", help="强制雷达 IP，跳过广播发现")
    ap.add_argument("--z-min", type=float, default=-0.25, help="障碍点高度下限（雷达系，米）")
    ap.add_argument("--z-max", type=float, default=0.65, help="障碍点高度上限（雷达系，米）")
    ap.add_argument("--lidar-flip", default="yz",
                    help="雷达倒装坐标取反轴（设备系→机器人系 x前/y左/z上）；默认 yz=绕 x 轴 180° 倒装；none=不翻转")
    ap.add_argument("--lidar-yaw", type=float, default=0.0,
                    help="翻转后绕 z 轴旋转角度（度），修正雷达 x 轴与车头差 90°/180°；"
                         "车往右走说明 x 轴指右，填 90（仍不对试 -90）")
    ap.add_argument("--self-margin", type=float, default=0.05,
                    help="剔除车体自身反射的外扩边距 m（按实测车体外廓+边距；"
                         "0=仅外廓；<0 关闭；默认 0.05）")
    ap.add_argument("--clearance", type=float, default=0.0,
                    help="A* 净空半径（米）；0=按车体水平外接圆半径（0.392 m，以底盘中心为圆心）；"
                         "显式小于 0.392 会告警（窄走廊调试用）")
    ap.add_argument("--goal-port", type=int, default=9876, help="UDP 目标点端口（0=关闭）")
    ap.add_argument("--goal-host", default="127.0.0.1")
    # ---- 导航下发：速度指令发给 C++（UDP），由 C++ 转成 13 B 'S','N' 帧
    ap.add_argument("--nav-port", type=int, default=9877, help="导航速度指令 UDP 端口（0=关闭）")
    ap.add_argument("--nav-send", dest="nav_send", action="store_true", default=True,
                    help="把 A* 的 vx/w 下发给底盘（默认开）")
    ap.add_argument("--no-nav-send", dest="nav_send", action="store_false",
                    help="只显示建议速度，不下发（调试/安全演练用）")
    ap.add_argument("--nav-rate", type=float, default=20.0, help="导航指令下发频率 Hz")
    ap.add_argument("--nav-vx-sign", type=int, choices=(-1, 1), default=-1,
                    help="底盘前后轴映射：-1=反发（当前实车，默认），1=正发；只影响 vx")
    ap.add_argument("--nav-serial", default="",
                    help="可选直发底盘串口（shaobing rm_serial_driver 59 B 0xA5）；"
                         "默认空=关闭，13.2 只走 UDP→C++→/dev/gimbal 42 B 'S','Y'")
    ap.add_argument("--nav-proto", default="rm", choices=("rm",),
                    help="直发底盘协议：rm=rm_serial_driver SendPacketVision 59 B（默认）")
    ap.add_argument("--nav-max-vx", type=float, default=0.8, help="前进速度上限 m/s")
    ap.add_argument("--nav-max-wz", type=float, default=1.5, help="转向角速度上限 rad/s")
    ap.add_argument("--nav-max-vy", type=float, default=0.8,
                    help="全向横移速度上限 m/s（车体左为正；默认 0.8）")
    ap.add_argument("--nav-rotate", action="store_true", default=False,
                    help="回退 13.1 差速转向模式（车体转向路径方向、vy=0）；"
                         "默认不转：4 轮全向轮底盘纯平移（vx/vy），wz 恒 0")
    ap.add_argument("--nav-arrive", type=float, default=0.35, help="离目标这么近就停车 m")
    ap.add_argument("--cloud-fps", type=float, default=6.0, help="点云发布上限频率")
    ap.add_argument("--cloud-max", type=int, default=8000, help="单帧点云最多发多少点（等间隔抽稀）")
    ap.add_argument("--map-fps", type=float, default=2.0, help="占据栅格图刷新频率")
    ap.add_argument("--map-scale", type=int, default=2, help="栅格图放大倍数（600 格 ×2 = 1200px）")
    # ---- 预建地图（ROS map_server 的 .yaml/.pgm）：加载后静态地图定位/导航，不再在线建图
    ap.add_argument("--map", default="",
                    help="预建栅格地图 .yaml 或 .pgm（如 New_Start/13.2_sentry_omni/maps/my_map.yaml）；"
                         "加载后不写栅格、只对地图 ICP 定位；空=在线建图")
    ap.add_argument("--map-pose", default="",
                    help="地图系初始位姿 x,y,yaw_deg（不填=首帧自动全局定位；对称走廊建议给定初值）")
    ap.add_argument("--maps-dir", default="",
                    help="地图文件夹（默认 New_Start/13.2_sentry_omni/maps；运行中也可在 tune.html 更改）")
    ap.add_argument("--scan-only", "--no-map", dest="scan_only", action="store_true",
                    help="一直扫描模式（start.sh --no-map）：只持续采集并推送实时点云，不建图/不定位/不导航")
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--verbose", action="store_true")
    args = ap.parse_args()
    VERBOSE = args.verbose

    hub = Hub()
    # 先建通道，Foxglove 连上来立刻能看到有哪些 topic。
    #
    # ⚠⚠ 带 schema 的通道**必须在预注册时就把 schemaName 写全**。
    # 原因：Hub.ensure() 只在**首次创建**通道时记录 schema_name，通道已存在就直接
    # return，后面 publish 传的 schema_name 全被丢掉。而 Foxglove 是按 schemaName
    # 把通道分桶的（app.asar 里 `new Set; S(set,"foxglove.CompressedImage")` 这一串），
    # 分不到桶里的通道，对应的面板根本不会订阅 —— 界面空白、零报错。
    # 实测佐证（20:40 那次运行）：26 路通道里只有 16 路被订阅，全是 Plot/Indicator/
    # RawMessages 这些不需要 schema 的；/camera/raw、/camera/annotated、/scene、
    # /camera/pose 一路没订（图像订阅=0、3D 也黑）——正是 schemaName 为空导致的。
    #
    # ⚠ 两路图像**必须**在预注册时就把 schema 一起交上去：ensure() 首次创建时就定死
    # schemaName 和 schema，之后再 publish 传什么都不生效。
    # pose/scene 故意不给 schema（它们的字段里没有 bytes，JSON.parse 直接就对）。
    PREREG = (
        ("/sentry/raw", "", None),
        ("/sentry/pnp", "", None),
        ("/cam/stats", "", None),
        ("/camera/pose", "foxglove.PoseInFrame", None),
        ("/camera/raw", "foxglove.CompressedImage", IMAGE_SCHEMA),
        ("/camera/annotated", "foxglove.CompressedImage", IMAGE_SCHEMA),
        ("/scene", "foxglove.SceneUpdate", None),
        # ---- 功能7：雷达/建图/导航。点云与栅格点**必须**在预注册时带上 schema：
        # data 是 base64 的 float32 数组，没有 "contentEncoding":"base64" 就解不出来。
        ("/lidar/points", "foxglove.PointCloud", lidar_bridge.POINT_SCHEMA),
        ("/map/cells", "foxglove.PointCloud", lidar_bridge.POINT_SCHEMA),
        ("/map/image", "foxglove.CompressedImage", IMAGE_SCHEMA),
        ("/nav/scene", "foxglove.SceneUpdate", None),
        # /nav/status 本身没 schema（纯 JSON），但必须在预注册里：否则它要等第一帧
        # 状态发布才存在，客户端若在之前连上（如 go.py 定点工具），advertise 里
        # 找不到它 → 订阅不上 → "连上了却什么都收不到"。
        ("/nav/status", "", None),
        ("/map/status", "", None),
    )
    # 功能7 的数值通道（Plot / Indicator 用，不需要 schema）
    for _t in ("/lidar/pts", "/lidar/matched", "/lidar/icp_iters", "/lidar/icp_ms",
               "/lidar/icp_res", "/lidar/hz", "/lidar/online",
               "/slam/x", "/slam/y", "/slam/yaw_deg", "/slam/step_m",
               "/nav/dist_m", "/nav/path_m", "/nav/vx", "/nav/vy", "/nav/w"):
        hub.ensure(_t)
    for _k, topic, _d in PLOT_TOPICS:
        hub.ensure(topic)
    for _t, _sn, _so in PREREG:
        hub.ensure(_t, _sn, _so)

    # 开机自证：schemaName 或 schema 缺一个，图像面板就必然黑屏，直接喊出来
    for _t, _sn, _so in PREREG:
        _ch = hub.channels[_t]
        if _sn and _ch.schema_name != _sn:
            log("[!] 通道 %s 的 schemaName 丢了（期望 %s）→ 该面板必然空白" % (_t, _sn))
        if _so is not None and not _ch.schema_text:
            log("[!] 通道 %s 缺 schema → Image 面板会把 base64 当 jpeg 解码，红叉" % _t)
    log("通道描述：" + "，".join(
        "%s=%s%s" % (t, hub.channels[t].schema_name or "(空)",
                     "(+schema %dB)" % len(hub.channels[t].schema_text)
                     if hub.channels[t].schema_text else "")
        for t, _, _ in PREREG if t in hub.channels))

    ws = WsServer(hub, args.host, args.ws_port)
    bridge = Bridge(hub, ws, args.control, args.config)
    ws.on_publish = bridge.on_publish
    bridge.push_calibration()

    # ---- 功能7：雷达/建图/导航（同进程、同一个 WS 服务，不额外占端口）
    lidar_bridge.set_image_schema(IMAGE_SCHEMA)
    if args.lidar or args.map:
        LIDAR[0] = lidar_bridge.LidarPublisher(hub, args).start()
        if not args.lidar:
            log("雷达已关闭（--no-lidar）：已加载地图只显示/规划用（无雷达点云 → 无定位/导航）")
    else:
        log("雷达已关闭（--no-lidar），只跑视觉部分")

    if args.selftest:
        return selftest(bridge, hub)

    stop = threading.Event()
    for port, kind in ((args.plot_port, "plot"), (args.img_port, "raw"), (args.ann_port, "ann")):
        threading.Thread(target=udp_reader, args=(bridge, port, kind, stop), daemon=True).start()

    log("就绪：Foxglove 打开 ws://%s:%d" % (args.host, ws.port))
    log("雷达: %s（目标点 UDP %s，Publish 面板发 /nav/goal）" % (
        "开启" if args.lidar else "关闭", args.goal_port))
    log("控制文件: %s（Publish 面板发 /tuning 即可热调参）" % os.path.abspath(args.control))
    log("判定出图：统计行里的【图像订阅】必须 ≥1，否则是界面上没选中 topic")
    t_last = time.time()
    t_calib = time.time()
    t_client0 = 0.0        # 首个客户端连上的时刻
    checked_img = False    # 是否已经做过一次"界面有没有订图"的判定
    try:
        while True:
            ws.poll(0.01)
            # 标定只有几百字节，周期性重发：Foxglove 晚连或重连都能拿到，
            # 而不是只在服务端启动那一瞬间发一次（那样基本必然错过）
            if time.time() - t_calib >= 2.0:
                t_calib = time.time()
                bridge.push_calibration()
            # 连上 8 秒后判定一次：到底有没有面板订阅图像。
            # 这一步能把"服务端在发"和"界面没订"彻底分开，不用再猜。
            if hub.clients:
                if t_client0 == 0.0:
                    t_client0 = time.time()
                elif not checked_img and time.time() - t_client0 >= 8:
                    checked_img = True
                    img_ids = {ch.id for t, ch in hub.channels.items() if t in IMAGE_TOPICS}
                    subs = sum(1 for c in hub.clients for cid in c.subs.values()
                               if cid in img_ids)
                    got = bridge.counts["img_a"] + bridge.counts["img_b"]
                    cam_ok = bridge.latest.get("camera_ok")
                    lay = os.path.join(os.path.dirname(os.path.abspath(__file__)), "layout.json")
                    # 三种断法分开报，因为修法完全不同：
                    #   ① 一帧都没收到 → 断在 C++ 那一侧（没跑 / 端口不对 / publish_images=false）
                    #   ② 有帧但 camera_ok=0 → 链路通，画面是**占位图**，相机没出帧
                    #   ③ 有帧有图但 subs=0 → 界面没订阅，是布局/下拉框的问题
                    if got == 0:
                        log("[!] 服务端一帧图都没收到（img=0/0）→ 断在 C++ 侧，不是界面问题")
                        log("[!]   ① C++ 没在跑，或 --img-port/--ann-port 不是 9874/9875")
                        log("[!]   ② _run/control.json 里 publish_images=false")
                        log("[!]   验：ss -lun | grep -E '9874|9875' 看端口在不在；")
                        log("[!]       或 python3 ws_probe.py -d 3 看 /camera/raw 有没有消息")
                    elif cam_ok == 0:
                        log("[!] 链路是通的（已收到 %d 帧），但 C++ 报 camera_ok=0" % got)
                        log("[!]   → 画面是**占位图**（深色底 + 'NO CAMERA' / 'NO FRAME' 文字），")
                        log("[!]     不是相机画面。占位图也会按 img_fps 正常推送，所以面板不空但没内容。")
                        log("[!]   修：插好相机后看 C++ 日志里 'Not found camera!' 是否消失；")
                        log("[!]       或者按相机型号用 start_hik.sh（海康）/ 改 configs 的 camera_name")
                    elif subs == 0:
                        log("[!] 图在发（%d 帧），但没有任何 Image 面板订阅图像通道 → 界面必然空白" % got)
                        log("[!]   原因：当前布局里的 Image 面板没带 imageTopic（多半是旧布局）")
                        log("[!]   修法1：Foxglove → 左上 Layouts → Import from file → 选 %s" % lay)
                        log("[!]   修法2：点 Image 面板左上角的下拉框，手动选 /camera/raw、/camera/annotated")
                    else:
                        log("图像正常：已发 %d 帧、界面订阅 %d 路；若还是看不到，"
                            "就是面板太小/被折叠，或客户端解码报错（贴这段日志）" % (got, subs))
            if time.time() - t_last >= 10:
                t_last = time.time()
                img_ids = [ch.id for t, ch in hub.channels.items() if t in IMAGE_TOPICS]
                img_subs = sum(1 for c in hub.clients for cid in c.subs.values()
                               if cid in img_ids)
                log("统计: plot=%d img=%d/%d 客户端=%d 通道=%d 图像订阅=%d" % (
                    bridge.counts["plot"], bridge.counts["img_a"], bridge.counts["img_b"],
                    len(hub.clients), len(hub.channels), img_subs))
    except KeyboardInterrupt:
        log("退出")
    finally:
        stop.set()
    return 0


def selftest(bridge, hub):
    """不需要硬件和 Foxglove：构造一帧数据，验证 3D 与图像打包不抛异常。"""
    log("自检：构造一帧含 4 块装甲板的数据")
    demo = {
        "t": 1.0, "mode": 1, "mode_str": "AUTO_AIM", "serial_ok": True, "camera_ok": True,
        "rx_hz": 100.0, "bullet_speed": 22.0, "bullet_count": 12,
        "imu_ts_valid": 1, "imu_ts_us": 1234567, "imu_ts_ms": 1234.567,
        "imu_ts_gap_ms": 100.0, "imu_age_ms": 8.5, "q_img_sync": 1,
        "qw": 1.0, "qx": 0.0, "qy": 0.0, "qz": 0.0,
        "cqw": 1.0, "cqx": 0.0, "cqy": 0.0, "cqz": 0.0,
        "cam_x": 0.13, "cam_y": 0.0, "cam_z": 0.09,
        "gimbal_yaw": 0.1, "gimbal_pitch": 0.02,
        "gimbal_yaw_deg": 5.7, "gimbal_pitch_deg": 1.1,
        "target_num": 1, "target_lock": 1, "tg_name": 3,
        "tg_x": 3.0, "tg_y": 0.2, "tg_z": 0.15, "tg_dist": 3.01,
        "tg_vx": 0.1, "tg_vy": 0.0, "tg_vz": 0.0, "tg_yaw": 0.3, "tg_w": 1.2, "tg_r": 0.25,
        "armor_count": 4, "aim_valid": 1, "aim_x": 2.9, "aim_y": 0.1, "aim_z": 0.15,
        "cmd_control": 1, "cmd_fire": 1, "cmd_yaw": 0.12, "cmd_pitch": 0.01,
        "cmd_yaw_deg": 6.9, "cmd_pitch_deg": 0.6, "err_yaw_deg": 1.2, "err_pitch_deg": 0.3,
        "yolo_ms": 8.1, "loop_ms": 12.0, "fps": 62.0, "frame_id": 42, "img_w": 1440, "img_h": 1080,
    }
    for i in range(4):
        a = demo["tg_yaw"] + i * math.pi / 2
        demo["a%d_x" % i] = demo["tg_x"] - 0.25 * math.cos(a)
        demo["a%d_y" % i] = demo["tg_y"] - 0.25 * math.sin(a)
        demo["a%d_z" % i] = demo["tg_z"]
        demo["a%d_yaw" % i] = a
        demo["a%d_big" % i] = 0

    bridge.on_plot(demo, time.time_ns())
    sc = bridge.scene.build(demo)
    log("  SceneUpdate: %d 个实体" % len(sc["entities"]))
    for e in sc["entities"]:
        kinds = [k for k in ("cubes", "spheres", "lines", "texts", "arrows") if k in e]
        print("    %-18s %s" % (e["id"], ",".join(kinds)))
    # 造一个 2 分片的假 JPEG
    fake = b"\xff\xd8" + b"\x00" * 3000 + b"\xff\xd9"
    total = (len(fake) + 1199) // 1200
    for i in range(total):
        pkt = b"IMG1" + struct.pack(">IHH", 1, i, total) + fake[i * 1200:(i + 1) * 1200]
        out = bridge.raw_a.feed(pkt)
        if out:
            log("  JPEG 重组: %d 字节，%d 片" % (len(out), total))
    log("自检通过：3D 打包、图像重组、通道注册都正常")
    return 0


if __name__ == "__main__":
    sys.exit(main())
