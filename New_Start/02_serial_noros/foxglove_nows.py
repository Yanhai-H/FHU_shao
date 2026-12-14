#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""不依赖 ROS 的 Foxglove 实时可视化：自己实现 Foxglove WebSocket 协议。

为什么可以不用 ROS
------------------
foxglove_bridge 的本质是「Foxglove WebSocket 协议 → ROS2 话题」的翻译器。
协议本身是公开的、很薄的一层 JSON 帧，所以完全可以直接讲这门语言：

    MicroUSB 串口 ──只读──> 本脚本（解析 43 字节帧）
                                │
                                ├─ WebSocket 服务端 @127.0.0.1:8765
                                │   advertise  → 声明 /gimbal/xxx 频道
                                │   subscribe  ← 客户端订阅
                                │   messageData→ 推送 {"data": 值}
                                ▼
                          Foxglove Studio（Open connection → ws://localhost:8765）

没有 ROS2、没有 rclpy、没有 colcon、没有 foxglove_bridge，只要 python3 标准库。

协议要点（foxglove.websocket.v1）
-------------------------------
握手    : 普通 HTTP Upgrade，Sec-WebSocket-Accept = b64(sha1(key + GUID))
         回 Sec-WebSocket-Protocol: foxglove.websocket.v1 才被认
服务端发: {"op":"serverInfo", "capabilities":["time"], "supportedEncodings":["json"]}
          {"op":"advertise","channels":[{"id":1,"topic":"/gimbal/g_yaw_deg",
                                         "encoding":"json","schemaName":"","schema":""}]}
          binary 帧: 0x01 | subId(u32 LE) | timestamp(u64 LE 纳秒) | JSON payload
客户端发: {"op":"subscribe","subscriptions":[{"id":1,"channelId":3}]}
          {"op":"unsubscribe","subscriptionIds":[1]}
          {"op":"advertise", ...} / {"op":"time",...} 等，未知 op 一律忽略

payload 约定 {"data": 值}，所以 Foxglove 里写路径 /gimbal/g_yaw_deg.data 就能取到数，
与 foxglove_bridge + ROS 版的布局写法完全一致 —— 布局可以直接沿用。

典型用法
--------
    # 正常：读真实串口（只读，不向下位机写任何字节）
    ./foxglove_nows.py --port /dev/gimbal --baud 115200 --verbose

    # 不确定波特率：先扫
    ./foxglove_nows.py --port /dev/gimbal --probe

    # 无硬件时验证「协议 + 布局」这条链路能否通（合成数据，不碰串口）
    ./foxglove_nows.py --selftest

⚠ 串口独占：本脚本与 C++ 主程序（standard_mpc / auto_aim_debug_mpc / gimbal_test）
   不能同时打开同一个串口，两个读者会瓜分字节流，双方都收不全。
"""

import argparse
import base64
import hashlib
import importlib.util
import json
import math
import os
import select
import socket
import struct
import sys
import time

GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
SUBPROTOCOL = "foxglove.websocket.v1"

# ------------------------------------------------------------------ 复用协议层
# 帧长 43、CRC16、四元数反解这些是与 C++ 逐字节对齐过的，绝不能在这里重写一遍
# （重写就等于有了两份会各自漂移的协议定义）。直接按路径加载 tools/gimbal_live.py。
# 该模块有 `if __name__ == "__main__"` 保护，import 不会触发它的 main()。


def load_protocol():
    here = os.path.dirname(os.path.abspath(__file__))
    path = os.path.join(here, "..", "..", "tools", "gimbal_live.py")
    path = os.path.normpath(path)
    if not os.path.isfile(path):
        sys.exit(f"[nows] 找不到协议实现 {path}")
    spec = importlib.util.spec_from_file_location("gimbal_live", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


GL = load_protocol()

FRAME_LEN = GL.FRAME_LEN
HEAD = GL.HEAD
parse_frame = GL.parse_frame
quat_to_deg = GL.quat_to_deg
SerialPort = GL.SerialPort
MODE_NAME = GL.MODE_NAME

# ---------------------------------------------------------------- 频道定义
# 顺序即 channelId，改动会导致布局里的 topic 对不上，只能在末尾追加
FIELDS = [
    "g_qw", "g_qx", "g_qy", "g_qz",
    "g_yaw_deg", "g_pitch_deg", "g_roll_deg",
    "g_yaw_raw", "g_pitch_raw", "g_yaw_vel", "g_pitch_vel",
    "g_bullet_speed", "g_bullet_count",
    "g_mode", "g_mode_name", "g_control", "g_fire",
    "s_rx_hz", "s_rx_total", "s_crc_err", "s_head_err", "s_uptime",
]
CHANNELS = [
    {"id": i + 1, "topic": "/gimbal/" + f, "encoding": "json",
     "schemaName": "", "schema": ""}
    for i, f in enumerate(FIELDS)
]
CH_BY_FIELD = {f: i + 1 for i, f in enumerate(FIELDS)}
FIELD_BY_CH = {i + 1: f for i, f in enumerate(FIELDS)}


# ---------------------------------------------------------------- WebSocket 帧
def ws_encode(opcode, payload=b""):
    """服务端 → 客户端：不加掩码。"""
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
    """客户端 → 服务端：必须带掩码。返回 (frames, 剩余buf)，frame=(opcode, fin, payload)。"""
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


# ---------------------------------------------------------------- 客户端
class Client:
    def __init__(self, sock, addr):
        self.sock = sock
        self.addr = addr
        self.inbuf = b""
        self.subs = {}            # subId -> channelId
        self.alive = True
        self.frag_op = None       # 分片重组
        self.frag_buf = b""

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

    def feed(self, chunk, on_text):
        """喂入原始字节，把完整文本消息交给 on_text。"""
        self.inbuf += chunk
        frames, self.inbuf = ws_decode(self.inbuf)
        for opcode, fin, payload in frames:
            if opcode == 0x8:                      # close
                self.close()
                return
            if opcode == 0x9:                      # ping → pong
                self._send(ws_encode(0xA, payload))
                continue
            if opcode == 0xA:                      # pong
                continue

            # 分片：opcode 0 = continuation
            if opcode in (0x1, 0x2):
                self.frag_op = opcode
                self.frag_buf = payload
            elif opcode == 0x0:
                self.frag_buf += payload

            if not fin:
                continue

            whole, op = self.frag_buf, self.frag_op
            self.frag_buf, self.frag_op = b"", None
            if op == 0x1 and whole:
                on_text(self, whole.decode("utf-8", "replace"))

    def close(self):
        self.alive = False
        try:
            self.sock.close()
        except OSError:
            pass


# ---------------------------------------------------------------- 服务端
class FoxgloveServer:
    def __init__(self, host, port):
        self.clients = []
        self.lsock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.lsock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.lsock.bind((host, port))
        self.lsock.listen(8)
        self.lsock.setblocking(False)
        self.host, self.port = host, port

    # ---- 握手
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
                if len(req) > 16384:            # 防脏数据撑爆
                    csock.close()
                    return
            ok = self._handshake(csock, req)
            if not ok:
                csock.close()
                return
            csock.settimeout(None)
            csock.setblocking(False)
            c = Client(csock, addr)
            self.clients.append(c)
            self._send_server_info(c)
            # 连接事件无条件打印：用户判断「Foxglove 到底连上没有」全靠这一行
            print(f"[nows] + 客户端 {addr[0]}:{addr[1]}（共 {len(self.clients)} 个）")
        except OSError:
            try:
                csock.close()
            except OSError:
                pass

    def _handshake(self, csock, req):
        text = req.decode("latin-1")
        headers = {}
        for line in text.split("\r\n")[1:]:
            if ":" in line:
                k, v = line.split(":", 1)
                headers[k.strip().lower()] = v.strip()
        key = headers.get("sec-websocket-key")
        if not key:
            return False

        accept = base64.b64encode(
            hashlib.sha1((key + GUID).encode()).digest()).decode()
        proto = headers.get("sec-websocket-protocol", "")
        resp = [
            "HTTP/1.1 101 Switching Protocols",
            "Upgrade: websocket",
            "Connection: Upgrade",
            f"Sec-WebSocket-Accept: {accept}",
        ]
        # 客户端请求了子协议就必须回，否则 Foxglove 会拒绝连接
        if SUBPROTOCOL in proto:
            resp.append(f"Sec-WebSocket-Protocol: {SUBPROTOCOL}")
        resp.append("")
        resp.append("")
        csock.sendall("\r\n".join(resp).encode())
        return True

    def _send_server_info(self, c):
        c.send_text({
            "op": "serverInfo",
            "name": "gimbal-nows",
            "capabilities": ["time"],
            "supportedEncodings": ["json"],
        })
        c.send_text({"op": "advertise", "channels": CHANNELS})

    # ---- 收消息
    def on_readable(self, c):
        try:
            chunk = c.sock.recv(65536)
        except (BlockingIOError, InterruptedError):
            return
        except OSError:
            c.close()
            return
        if not chunk:
            c.close()
            return
        c.feed(chunk, self.on_text)

    def on_text(self, c, text):
        try:
            msg = json.loads(text)
        except ValueError:
            return
        op = msg.get("op")

        if op == "subscribe":
            for sub in msg.get("subscriptions", []):
                sid, cid = sub.get("id"), sub.get("channelId")
                if isinstance(sid, int) and isinstance(cid, int):
                    c.subs[sid] = cid
            print(f"[nows]   {c.addr[0]} 已订阅 {len(c.subs)} 路")
        elif op == "unsubscribe":
            for sid in msg.get("subscriptionIds", []):
                c.subs.pop(sid, None)
            print(f"[nows]   {c.addr[0]} 剩余订阅 {len(c.subs)} 路")
        elif op == "getParameters":
            # 本实现没有参数服务，但必须回一个（哪怕是空表），否则 Foxglove 的
            # 参数面板会一直转圈等响应
            c.send_text({"op": "parameters", "id": msg.get("id"), "parameters": []})
        elif op == "time":
            c.send_text({"op": "time", "id": msg.get("id"),
                         "now": time.time_ns() / 1e9})
        # 其余 op（advertise / setParameters / …）本实现不需要，静默忽略

    # ---- 广播
    def broadcast(self, values, ts_ns):
        if not self.clients:
            return
        # 每个字段只序列化一次，再按订阅关系拼帧头
        payloads = {
            CH_BY_FIELD[f]: json.dumps({"data": v}, separators=(",", ":")).encode()
            for f, v in values.items() if f in CH_BY_FIELD
        }
        ts = struct.pack("<Q", ts_ns)
        for c in self.clients:
            if not c.alive or not c.subs:
                continue
            for sid, cid in c.subs.items():
                p = payloads.get(cid)
                if p is None:
                    continue
                body = b"\x01" + struct.pack("<I", sid) + ts + p
                c.send_binary(body)

    def poll(self, timeout=0.01):
        socks = [self.lsock] + [c.sock for c in self.clients if c.alive]
        try:
            r, _, _ = select.select(socks, [], [], timeout)
        except (OSError, ValueError):
            for c in list(self.clients):
                if not c.alive:
                    self.clients.remove(c)
            return
        for s in r:
            if s is self.lsock:
                self.accept()
            else:
                for c in self.clients:
                    if c.sock is s and c.alive:
                        self.on_readable(c)
                        break
        before = len(self.clients)
        self.clients = [c for c in self.clients if c.alive]
        if len(self.clients) < before:
            print(f"[nows] - 客户端断开，剩 {len(self.clients)} 个")

    def close(self):
        for c in list(self.clients):
            c.close()
        try:
            self.lsock.close()
        except OSError:
            pass


# ---------------------------------------------------------------- 串口读取
class Reader:
    """只读串口，滑窗找 'SP' + CRC 校验，产出 values dict。"""

    def __init__(self, port, baud):
        self.sp = SerialPort(port, baud)
        self.buf = b""
        self.n_frames = 0
        self.n_crc = 0
        self.n_head = 0
        self.bytes_total = 0
        self.hz = 0.0
        self.t0 = time.monotonic()
        self.t_stat = self.t0
        self.n_last = 0
        self.last = None

    @property
    def fd(self):
        return self.sp.fd

    def read_available(self):
        chunk = self.sp.read_available()
        self.bytes_total += len(chunk)
        return chunk

    def feed(self, chunk):
        self.buf += chunk
        out = []
        while True:
            i = self.buf.find(HEAD)
            if i < 0:
                if len(self.buf) > 1:
                    self.buf = self.buf[-1:]
                break
            if i > 0:
                self.buf = self.buf[i:]
                self.n_head += 1
            if len(self.buf) < FRAME_LEN:
                break
            f = parse_frame(self.buf[:FRAME_LEN])
            if f is None:
                self.n_crc += 1
                self.buf = self.buf[1:]
                continue
            out.append(f)
            self.buf = self.buf[FRAME_LEN:]
        if len(self.buf) > FRAME_LEN * 8:
            self.buf = self.buf[-FRAME_LEN:]
        return out

    def values(self, f):
        """一帧 → 扁平 values（与 FIELDS 同名）。"""
        q = f["q"]
        yaw, pitch, roll = quat_to_deg(q)
        v = {
            "g_qw": round(q[0], 6), "g_qx": round(q[1], 6),
            "g_qy": round(q[2], 6), "g_qz": round(q[3], 6),
            "g_yaw_deg": round(yaw, 3), "g_pitch_deg": round(pitch, 3),
            "g_roll_deg": round(roll, 3),
            "g_yaw_raw": round(f["yaw"], 5), "g_pitch_raw": round(f["pitch"], 5),
            "g_yaw_vel": round(f["yaw_vel"], 4),
            "g_pitch_vel": round(f["pitch_vel"], 4),
            "g_bullet_speed": round(f["bullet_speed"], 3),
            "g_bullet_count": int(f["bullet_count"]),
            "g_mode": int(f["mode"]),
            "g_mode_name": MODE_NAME.get(f["mode"], f"UNKNOWN({f['mode']})"),
            "g_control": f["mode"] != 0,
            "g_fire": f["mode"] == 2,
        }
        v.update(self.stats())
        self.last = v
        return v

    def stats(self):
        now = time.monotonic()
        return {
            "s_rx_hz": round(self.hz, 2),
            "s_rx_total": self.n_frames,
            "s_crc_err": self.n_crc,
            "s_head_err": self.n_head,
            "s_uptime": round(now - self.t0, 1),
        }

    def tick(self):
        """每满 1 秒更新一次速率，返回 True 表示该发统计帧了。"""
        now = time.monotonic()
        if now - self.t_stat < 1.0:
            return False
        dt = now - self.t_stat
        self.hz = (self.n_frames - self.n_last) / dt
        self.n_last = self.n_frames
        self.t_stat = now
        return True

    def print_stat(self):
        line = (f"[{time.monotonic() - self.t0:6.1f}s] "
                f"rx={self.hz:6.2f}Hz total={self.n_frames:6d} "
                f"crc={self.n_crc:4d} head={self.n_head:4d}")
        if self.last:
            line += (f" | {self.last['g_mode_name']:<10}"
                     f" yaw={self.last['g_yaw_deg']:+7.2f}°"
                     f" pitch={self.last['g_pitch_deg']:+6.2f}°"
                     f" v={self.last['g_bullet_speed']:5.2f}")
        print(line + f" | ws clients={len(SERVER.clients)}")

    def close(self):
        self.sp.close()


# ---------------------------------------------------------------- 自检数据源
class SimSource:
    """合成数据，仅用于 `--selftest`：验证 WebSocket 协议与布局能否走通，不碰串口。"""

    def __init__(self):
        self.t0 = time.monotonic()
        self.n_frames = 0
        self.t_stat = self.t0
        self.n_last = 0
        self.hz = 0.0
        self.n_crc = 0
        self.n_head = 0
        self.last = None

    def frame_at(self, t):
        yaw = 30.0 * math.sin(t * 0.7)
        pitch = 12.0 * math.sin(t * 1.3 + 0.4)
        mode = 1 if (int(t) % 10) < 6 else 2
        w = math.cos(math.radians(yaw) / 2) * math.cos(math.radians(pitch) / 2)
        x = math.sin(math.radians(yaw) / 2) * math.cos(math.radians(pitch) / 2)
        y = math.cos(math.radians(yaw) / 2) * math.sin(math.radians(pitch) / 2)
        z = -math.sin(math.radians(yaw) / 2) * math.sin(math.radians(pitch) / 2)
        return {
            "mode": mode, "q": (w, x, y, z),
            "yaw": yaw, "yaw_vel": 30.0 * 0.7 * math.cos(t * 0.7),
            "pitch": pitch, "pitch_vel": 12.0 * 1.3 * math.cos(t * 1.3 + 0.4),
            "bullet_speed": 15.0 + 0.3 * math.sin(t * 0.2),
            "bullet_count": 100 + int(t) % 20,
        }

    def tick(self):
        now = time.monotonic()
        if now - self.t_stat < 1.0:
            return False
        dt = now - self.t_stat
        self.hz = (self.n_frames - self.n_last) / dt
        self.n_last = self.n_frames
        self.t_stat = now
        return True

    def stats(self):
        return {
            "s_rx_hz": round(self.hz, 2), "s_rx_total": self.n_frames,
            "s_crc_err": 0, "s_head_err": 0,
            "s_uptime": round(time.monotonic() - self.t0, 1),
        }

    def values(self, f):
        q = f["q"]
        yaw, pitch, roll = quat_to_deg(q)
        v = {
            "g_qw": round(q[0], 6), "g_qx": round(q[1], 6),
            "g_qy": round(q[2], 6), "g_qz": round(q[3], 6),
            "g_yaw_deg": round(yaw, 3), "g_pitch_deg": round(pitch, 3),
            "g_roll_deg": round(roll, 3),
            "g_yaw_raw": round(f["yaw"], 5), "g_pitch_raw": round(f["pitch"], 5),
            "g_yaw_vel": round(f["yaw_vel"], 4),
            "g_pitch_vel": round(f["pitch_vel"], 4),
            "g_bullet_speed": round(f["bullet_speed"], 3),
            "g_bullet_count": int(f["bullet_count"]),
            "g_mode": int(f["mode"]),
            "g_mode_name": MODE_NAME.get(f["mode"], "UNKNOWN"),
            "g_control": f["mode"] != 0,
            "g_fire": f["mode"] == 2,
        }
        v.update(self.stats())
        self.last = v
        return v

    def close(self):
        pass


# ---------------------------------------------------------------- 主流程
VERBOSE = False
SERVER = None


def run_loop(src, server, duration=0.0, sim=False):
    deadline = time.monotonic() + duration if duration > 0 else None
    last_sim = 0.0

    while True:
        now = time.monotonic()
        if deadline and now >= deadline:
            break

        # 1) 数据源
        if sim:
            if now - last_sim >= 0.01:                 # 100Hz
                last_sim = now
                src.n_frames += 1
                _emit(server, src, src.values(src.frame_at(now - src.t0)))
        else:
            try:
                r, _, _ = select.select([src.fd], [], [], 0.01)
            except (OSError, ValueError):
                r = []
            if r:
                for f in src.feed(src.read_available()):
                    src.n_frames += 1
                    _emit(server, src, src.values(f))

        # 2) WebSocket 收发
        server.poll(0.001)

        # 3) 每秒统计（保证曲线在没新帧时也不断）
        if src.tick():
            if VERBOSE:
                if hasattr(src, "print_stat"):
                    src.print_stat()
                else:
                    print(f"[selftest] {src.hz:6.2f}Hz total={src.n_frames} "
                          f"ws clients={len(server.clients)}")
            if src.last is not None:
                _emit(server, src, src.last)


def _emit(server, src, values):
    ts = time.time_ns()
    server.broadcast(values, ts)


def probe(port, probe_time=1.2):
    """扫波特率：与 gimbal_live 判定口径一致（帧头 + CRC 双校验）。"""
    candidates = [921600, 460800, 230400, 115200, 57600, 38400, 19200, 9600]
    print(f"{'baud':>8} {'bytes':>8} {'SP':>6} {'frames':>8} {'Hz':>7}  verdict")
    results = []
    for baud in candidates:
        try:
            sp = SerialPort(port, baud)
        except Exception as e:                          # noqa: BLE001
            print(f"{baud:>8} 打开失败: {e}")
            continue
        n_bytes = n_sp = n_ok = 0
        buf = b""
        t_end = time.monotonic() + probe_time
        while time.monotonic() < t_end:
            try:
                r, _, _ = select.select([sp.fd], [], [], 0.02)
            except (OSError, ValueError):
                break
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
        sp.close()
        hz = n_ok / probe_time
        if n_ok:
            verdict = f"✔ 有效帧 {n_ok}"
        elif n_sp:
            verdict = "有帧头但 CRC 全错"
        elif n_bytes:
            verdict = "有字节但无帧头"
        else:
            verdict = "无数据"
        print(f"{baud:>8} {n_bytes:>8} {n_sp:>6} {n_ok:>8} {hz:>7.1f}  {verdict}")
        results.append((n_ok, baud))

    results.sort(reverse=True)
    print()
    if results and results[0][0] > 0:
        print(f"[probe] 推荐波特率: {results[0][1]}")
        print(f"        ./foxglove_nows.py --port {port} --baud {results[0][1]} --verbose")
    else:
        print("[probe] 所有候选速率都没解出有效帧。")
        print("        检查：下位机是否上电发帧 / TX-RX 是否交叉 / 是否被其他进程占用")


def main():
    global VERBOSE

    # 重定向到文件时 Python 默认块缓冲，日志要等进程退出才落盘 —— 启动脚本
    # 恰恰是把输出重定向到 logs/ 的，所以这里强制按行刷新。
    try:
        sys.stdout.reconfigure(line_buffering=True)
        sys.stderr.reconfigure(line_buffering=True)
    except (AttributeError, ValueError):
        pass

    p = argparse.ArgumentParser(
        description="不依赖 ROS 的 Foxglove 实时可视化（只读串口）",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""示例:
  ./foxglove_nows.py --port /dev/gimbal                    # 自动扫速率后开始推流
  ./foxglove_nows.py --port /dev/gimbal --baud 115200      # 已知速率
  ./foxglove_nows.py --port /dev/gimbal --probe            # 只扫速率
  ./foxglove_nows.py --selftest                            # 无硬件验证协议链路
""")
    p.add_argument("--port", default="/dev/gimbal", help="串口设备，默认 /dev/gimbal")
    p.add_argument("--baud", type=int, default=0,
                   help="波特率；0 = 自动扫描（默认）")
    p.add_argument("--host", default="127.0.0.1",
                   help="WebSocket 监听地址，默认 127.0.0.1；远程查看用 0.0.0.0")
    p.add_argument("--ws-port", type=int, default=8765, help="WebSocket 端口，默认 8765")
    p.add_argument("--duration", type=float, default=0.0, help="运行秒数，0 = 一直跑")
    p.add_argument("--verbose", action="store_true", help="每秒打印一行统计")
    p.add_argument("--probe", action="store_true", help="只扫波特率后退出")
    p.add_argument("--probe-time", type=float, default=1.2, help="每档采集时长，默认 1.2s")
    p.add_argument("--selftest", action="store_true",
                   help="合成数据自检（不碰串口，验证协议与布局）")
    args = p.parse_args()

    VERBOSE = args.verbose

    if args.probe:
        if not os.path.exists(args.port):
            sys.exit(f"[probe] 设备不存在: {args.port}")
        probe(args.port, args.probe_time)
        return

    # ---- 数据源
    if args.selftest:
        src = SimSource()
        sim = True
        print("[nows] 自检模式：合成数据，不打开任何串口")
    else:
        sim = False
        if not os.path.exists(args.port):
            print(f"[nows] 设备不存在: {args.port}", file=sys.stderr)
            print("[nows] 确认: ls -l /dev/gimbal /dev/ttyUSB*", file=sys.stderr)
            print("[nows] 没有硬件可先跑 --selftest 验证协议链路", file=sys.stderr)
            sys.exit(1)

        holders = GL.find_occupants(args.port)
        if holders:
            print("[nows] ⚠ 串口已被以下进程打开（两个读者会瓜分字节流）：")
            for pid, comm in holders:
                print(f"        pid={pid} {comm}")

        baud = args.baud
        if baud == 0:
            print("[nows] 未指定波特率，开始扫描 ...")
            out = []
            import io
            import contextlib
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                probe(args.port, args.probe_time)
            text = buf.getvalue()
            for line in text.splitlines():
                print("        " + line)
            for line in text.splitlines():
                if "推荐波特率:" in line:
                    baud = int(line.split(":")[-1].strip())
            if not baud:
                print("[nows] 扫不到有效帧，退出。先用 --probe 单独看每档字节数", file=sys.stderr)
                sys.exit(2)

        src = Reader(args.port, baud)
        print(f"[nows] 监听 {args.port} @ {baud} 8N1（只读，不写串口）")

    # ---- 服务端
    global SERVER
    try:
        SERVER = FoxgloveServer(args.host, args.ws_port)
    except OSError as e:
        src.close()
        sys.exit(f"[nows] 无法监听 {args.host}:{args.ws_port} — {e}\n"
                 f"        端口被占？换一个：--ws-port 8766")

    print(f"[nows] Foxglove WebSocket: ws://{args.host}:{args.ws_port}")
    print(f"[nows] 频道 {len(CHANNELS)} 个，前缀 /gimbal/，encoding=json")
    print("[nows] Foxglove → Open connection → 上面的地址 → Import layout")
    print("[nows] 等待客户端连接 ...\n")

    try:
        run_loop(src, SERVER, args.duration, sim)
    except KeyboardInterrupt:
        pass
    finally:
        SERVER.close()
        src.close()

    n = getattr(src, "n_frames", 0)
    print(f"\n[nows] 结束：{n} 帧")
    if not sim and n == 0:
        sys.exit(2)


if __name__ == "__main__":
    main()
