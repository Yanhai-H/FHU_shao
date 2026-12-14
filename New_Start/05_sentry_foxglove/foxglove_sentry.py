#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""功能5 可视化服务：sentry_noros 的 plotter 数据 + 两路 JPEG → Foxglove WebSocket

零 ROS。四路输入各自独立，缺哪路哪路不出数：

  UDP 9870  ← tools::Plotter（44 个字段，含装甲板 3D / 距离 / 四元数 / 通信统计）
  UDP 9874  ← 原图 JPEG 分片
  UDP 9875  ← 标注图 JPEG 分片
  yaml      ← 相机内参与安装矩阵，用于 3D 里的相机位姿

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

GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
SUBPROTOCOL = "foxglove.websocket.v1"
RAD2DEG = 57.29577951308232

VERBOSE = False


def log(*a):
    print("[v5]", *a, flush=True)


def vlog(*a):
    if VERBOSE:
        print("[v5]", *a, flush=True)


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

    def send_text(self, obj):
        self._send(ws_encode(0x1, json.dumps(obj, separators=(",", ":")).encode()))

    def send_binary(self, data):
        self._send(ws_encode(0x2, data))

    def _send(self, data):
        if not self.alive:
            return
        try:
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


class SceneBuilder:
    """把一帧 plotter 数据变成 SceneUpdate 实体列表。坐标系与项目一致：
    世界系 x 前 / y 左 / z 上（右手），Foxglove 3D 默认也是 z-up，不用转。"""

    def __init__(self):
        self.t = 0
        # 相机内参（来自 push_calibration），用来在 3D 里画真实 FOV 视锥
        self.fx = self.fy = self.cx = self.cy = None
        self.cam_w = self.cam_h = 0

    def set_intrinsics(self, K, w, h):
        """K = [fx,0,cx, 0,fy,cy, 0,0,1]（行优先，与 yaml 一致）。"""
        try:
            self.fx, self.cx = float(K[0]), float(K[2])
            self.fy, self.cy = float(K[4]), float(K[5])
            self.cam_w, self.cam_h = int(w), int(h)
        except (IndexError, TypeError, ValueError):
            self.fx = None

    def build(self, j):
        ts = time.time_ns()
        sec, nsec = ts // 1_000_000_000, ts % 1_000_000_000
        ents = []

        def ent(eid, **kw):
            e = {"id": eid, "frame_id": "world",
                 "timestamp": {"sec": sec, "nsec": nsec}, "frame_locked": False}
            e.update(kw)
            ents.append(e)
            return e

        dist = float(j.get("tg_dist", 0) or 0)
        has_target = bool(j.get("target_lock", 0))

        # ---- 装甲板：立方体，绕 z 转 yaw，厚度方向即法线
        n = int(j.get("armor_count", 0) or 0)
        for i in range(min(n, 4)):
            try:
                x, y, z = float(j["a%d_x" % i]), float(j["a%d_y" % i]), float(j["a%d_z" % i])
                yaw = float(j["a%d_yaw" % i])
                big = int(j.get("a%d_big" % i, 0) or 0)
            except (KeyError, TypeError, ValueError):
                continue
            w = 0.225 if big else 0.135
            ent("armor%d" % i, cubes=[{
                "pose": pose(x, y, z, quat_z(yaw)),
                "size": {"x": 0.03, "y": w, "z": 0.125},
                "color": color(0.95, 0.25 + 0.15 * i, 0.25, 0.95),
            }], texts=[{
                "pose": pose(x, y, z + 0.12),
                "billboard": True, "font_size": 13, "scale_invariant": True,
                "color": color(1, 0.85, 0.4),
                "text": "A%d %s" % (i, "big" if big else "small"),
            }])

        # ---- 目标中心（旋转中心）
        if has_target:
            try:
                tx, ty, tz = float(j["tg_x"]), float(j["tg_y"]), float(j["tg_z"])
            except (KeyError, TypeError, ValueError):
                tx = ty = tz = 0.0
            # 用细线十字代替球体：球在 3D 里是不透明实心块，会挡住整个视野
            d = 0.09
            ent("target_center", lines=[{
                "type": 0, "pose": pose(0, 0, 0), "thickness": 2.0,
                "scale_invariant": False, "color": color(0.25, 0.7, 1.0, 0.95),
                "points": [
                    {"x": tx - d, "y": ty, "z": tz}, {"x": tx + d, "y": ty, "z": tz},
                    {"x": tx, "y": ty - d, "z": tz}, {"x": tx, "y": ty + d, "z": tz},
                    {"x": tx, "y": ty, "z": tz - d}, {"x": tx, "y": ty, "z": tz + d},
                ],
            }], texts=[{
                "pose": pose(tx, ty, tz + 0.25),
                "billboard": True, "font_size": 14, "scale_invariant": True,
                "color": color(0.4, 0.85, 1.0),
                "text": "%.2f m" % dist,
            }])

            # 地面投影：目标 -> 地面，直观看出俯仰
            ent("target_drop", lines=[{
                "type": 1, "pose": pose(0, 0, 0), "thickness": 1.0,
                "scale_invariant": False, "color": color(0.4, 0.7, 1.0, 0.5),
                "points": [{"x": tx, "y": ty, "z": tz}, {"x": tx, "y": ty, "z": 0.0}],
            }])

        # ---- 瞄准点
        if j.get("aim_valid", 0):
            try:
                ax, ay, az = float(j["aim_x"]), float(j["aim_y"]), float(j["aim_z"])
            except (KeyError, TypeError, ValueError):
                ax = ay = az = 0.0
            d = 0.06
            ent("aim_point", lines=[{
                "type": 0, "pose": pose(0, 0, 0), "thickness": 2.0,
                "scale_invariant": False, "color": color(1.0, 0.85, 0.2, 0.95),
                "points": [
                    {"x": ax - d, "y": ay, "z": az}, {"x": ax + d, "y": ay, "z": az},
                    {"x": ax, "y": ay - d, "z": az}, {"x": ax, "y": ay + d, "z": az},
                    {"x": ax, "y": ay, "z": az - d}, {"x": ax, "y": ay, "z": az + d},
                ],
            }])
            # 相机 -> 瞄准点的弹道线
            ent("shot_line", lines=[{
                "type": 1, "pose": pose(0, 0, 0), "thickness": 2.0,
                "scale_invariant": False, "color": color(1.0, 0.8, 0.2, 0.6),
                "points": [{"x": float(j.get("cam_x", 0)), "y": float(j.get("cam_y", 0)),
                            "z": float(j.get("cam_z", 0))},
                           {"x": ax, "y": ay, "z": az}],
            }])

        # ---- 云台坐标轴（长度 0.35，看朝向对不对）
        # ⚠ 只用细线，不用 arrows：箭头是实心锥体，多个叠在原点会把视野糊掉
        try:
            qw, qx, qy, qz = (float(j["qw"]), float(j["qx"]),
                              float(j["qy"]), float(j["qz"]))
            axes = self._axes(qw, qx, qy, qz, 0.35)
            for name, col in zip(("X", "Y", "Z"),
                                 (color(0.9, 0.3, 0.3), color(0.3, 0.9, 0.4),
                                  color(0.35, 0.55, 1.0))):
                end = axes[name]
                ent("gimbal_axis_%s" % name, lines=[{
                    "type": 1, "pose": pose(0, 0, 0), "thickness": 2.0,
                    "scale_invariant": False, "color": col,
                    "points": [{"x": 0, "y": 0, "z": 0},
                               {"x": end[0], "y": end[1], "z": end[2]}],
                }])
        except (KeyError, TypeError, ValueError):
            pass

        # ---- 相机视野（FOV 视锥）：从光心沿光轴张开，直观看出能看见多大范围
        # 只用细线画边框，不填面：既能看到范围，又不会挡住后面的装甲板
        try:
            qw, qx, qy, qz = (float(j["cqw"]), float(j["cqx"]),
                              float(j["cqy"]), float(j["cqz"]))
            cam = (float(j.get("cam_x", 0)), float(j.get("cam_y", 0)),
                   float(j.get("cam_z", 0)))
            seg = self._frustum(qw, qx, qy, qz, cam, dist if dist > 0 else 3.0)
            if seg:
                ent("camera_fov", lines=[{
                    "type": 0, "pose": pose(0, 0, 0), "thickness": 1.5,
                    "scale_invariant": False, "color": color(0.15, 0.95, 0.95, 0.9),
                    "points": [{"x": p[0], "y": p[1], "z": p[2]} for p in seg],
                }])
        except (KeyError, TypeError, ValueError):
            pass

        # ---- 地面参考棋盘（1m 一格，5m x 5m），给 3D 一个尺度感
        ent("ground", cubes=[{
            "pose": pose(2.0, 0.0, -0.02),
            "size": {"x": 10.0, "y": 10.0, "z": 0.01},
            "color": color(0.16, 0.18, 0.22, 0.85),
        }])
        return {"deletions": [], "entities": ents}

    def _frustum(self, qw, qx, qy, qz, cam, L):
        """返回组成视锥的线段端点对（光心→4 角、远端矩形、光轴）。

        远端距离跟随目标距离并夹在 1.5~6 m：太短看不出张角，太长会糊满整个 3D 视图。
        """
        if self.fx is None or self.cam_w <= 0 or self.cam_h <= 0:
            return []
        w, h = float(self.cam_w), float(self.cam_h)
        L = max(1.5, min(6.0, float(L)))
        corners = ((0.0, 0.0), (w, 0.0), (w, h), (0.0, h))
        far = []
        for (u, v) in corners:
            dx, dy = (u - self.cx) / self.fx, (v - self.cy) / self.fy
            n = (dx * dx + dy * dy + 1.0) ** 0.5
            r = self._rot(qw, qx, qy, qz, (dx / n, dy / n, 1.0 / n))
            far.append(tuple(cam[i] + r[i] * L for i in range(3)))
        seg = []
        for p in far:
            seg.extend([cam, p])
        for i in range(4):
            seg.extend([far[i], far[(i + 1) % 4]])
        axis = self._rot(qw, qx, qy, qz, (0.0, 0.0, 1.0))
        seg.extend([cam, tuple(cam[i] + axis[i] * L for i in range(3))])
        return seg

    @staticmethod
    def _rot(qw, qx, qy, qz, v):
        """四元数旋转向量。v' = q v q*"""
        x, y, z = v
        tx = 2 * (qy * z - qz * y)
        ty = 2 * (qz * x - qx * z)
        tz = 2 * (qx * y - qy * x)
        return (x + qw * tx + (qy * tz - qz * ty),
                y + qw * ty + (qz * tx - qx * tz),
                z + qw * tz + (qx * ty - qy * tx))

    @staticmethod
    def _axes(qw, qx, qy, qz, L):
        """四元数旋转三个单位轴，再按 L 缩放。v' = q v q*"""
        out = {}
        for name, v in (("X", (1.0, 0.0, 0.0)),
                        ("Y", (0.0, 1.0, 0.0)),
                        ("Z", (0.0, 0.0, 1.0))):
            out[name] = tuple(c * L for c in SceneBuilder._rot(qw, qx, qy, qz, v))
        return out


# ---------------------------------------------------------------- 主程序

PLOT_TOPICS = [
    # (JSON 键, topic, 说明)
    ("mode", "/sentry/mode", "0=IDLE 1=AUTO_AIM"),
    ("serial_ok", "/sentry/serial_ok", "串口是否在出帧"),
    ("camera_ok", "/sentry/camera_ok", "相机是否出图"),
    ("rx_hz", "/sentry/rx_hz", "下行帧率"),
    ("fps", "/sentry/fps", "主循环帧率"),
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
    ("tg_w", "/sentry/tg_w", "目标旋转角速度"),
    ("bullet_speed", "/sentry/bullet_speed", "弹速"),
    ("bullet_count", "/sentry/bullet_count", "累计发弹"),
    ("cmd_fire", "/sentry/cmd_fire", "开火指令"),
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
        if not isinstance(data, dict):
            log("忽略非对象 publish:", topic)
            return
        if "camera" in data and isinstance(data["camera"], dict):
            self.control.setdefault("camera", {}).update(data.pop("camera"))
        self.control.update(data)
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
            self.hub.publish("/scene", self.scene.build(j), ts_ns=ts,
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
        """world -> camera 的坐标变换。

        3D 面板要把 frame_id="camera" 的图像/视锥摆到世界系，**必须有这条 tf**；
        只发 PoseInFrame 是不够的（那个只是画一个姿态箭头，不建立父子关系）。
        """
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
    ap = argparse.ArgumentParser(description="功能5 可视化服务")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--ws-port", type=int, default=8765)
    ap.add_argument("--plot-port", type=int, default=9870)
    ap.add_argument("--img-port", type=int, default=9874)
    ap.add_argument("--ann-port", type=int, default=9875)
    ap.add_argument("--control", default="_run/control.json")
    ap.add_argument("--config", default="_run/sentry.run.yaml")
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
        ("/camera/pose", "foxglove.PoseInFrame", None),
        ("/camera/raw", "foxglove.CompressedImage", IMAGE_SCHEMA),
        ("/camera/annotated", "foxglove.CompressedImage", IMAGE_SCHEMA),
        ("/scene", "foxglove.SceneUpdate", None),
    )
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

    if args.selftest:
        return selftest(bridge, hub)

    stop = threading.Event()
    for port, kind in ((args.plot_port, "plot"), (args.img_port, "raw"), (args.ann_port, "ann")):
        threading.Thread(target=udp_reader, args=(bridge, port, kind, stop), daemon=True).start()

    log("就绪：Foxglove 打开 ws://%s:%d" % (args.host, ws.port))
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
                    if subs == 0:
                        lay = os.path.join(os.path.dirname(os.path.abspath(__file__)), "layout.json")
                        log("[!] Foxglove 已连上 8 秒，但没有任何 Image 面板订阅图像通道 → 界面必然空白")
                        log("[!]   原因：当前布局里的 Image 面板没带 imageTopic（多半是旧布局）")
                        log("[!]   修法1：Foxglove → 左上 Layouts → Import from file → 选 %s" % lay)
                        log("[!]   修法2：点 Image 面板左上角的下拉框，手动选 /camera/raw、/camera/annotated")
                    else:
                        log("图像通道已订阅 %d 路；若界面仍空白，就是客户端解码问题，请贴这段日志" % subs)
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
