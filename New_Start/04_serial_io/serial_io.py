#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""功能4：串口收发台 —— 只回答两个问题：能不能收？能不能主动发？

它和功能2/3 的分工
------------------
    功能2  foxglove_nows.py   只读监听，一个字节都不往下位机写
    功能3  foxglove_cpp.py    跑 C++ 主程序，看的是视觉侧算出来的结果
    功能4  本文件             自己独占串口：收 43 字节上行帧，按需写 29 字节下行帧

所以本功能是唯一会 **向下位机写字节** 的一个。写的时候会很小心：

  · 默认 mode=1（控制云台、不开火），mode=2 必须显式 --fire 才发得出去
  · 停发时补一帧 mode=0（放行），避免云台卡在最后一条指令上
  · --read-only 一键退回纯只读，用于"只想确认收得到"

三个下发入口（用顺手的那个，都走同一套校验）
------------------------------------------
  1) 终端   ./tx.py --mode 1 --yaw 0 --pitch 0 --rate 100 -t 3
  2) UDP    9872/udp，JSON 指令，任何语言都能发（见下）
  3) 串口   ./tx.py --direct --port /dev/gimbal ...（不开本服务也能单独发）

UDP/JSON 指令格式（tx.py 发的就是这个）
    {"cmd":"tx","mode":1,"yaw":0.0,"pitch":0.0,"rate":100,"duration":3,"unit":"rad"}
    {"cmd":"once", ...同上字段...}      只发一帧
    {"cmd":"stop"}                       停连续发送，并补一帧 mode=0
    {"cmd":"raw","hex":"53 50 00 ..."}   原样下发（调协议时用）
    {"cmd":"status"}                     回一行当前状态
    {"cmd":"ping"}
  响应：{"ok":true,"msg":"...","state":{...}}

Foxglove 侧
-----------
本进程同时是 Foxglove WebSocket 服务端（默认 ws://127.0.0.1:8765），
把收发两侧的状态 advertise 成 /io/xxx 共 42 个 json 通道，布局文件见
layout_1_link.json（链路体检看板）、layout_2_loop.json（收发闭环）。

典型用法
--------
    ./start.sh                                  # 收发台 + Foxglove
    ./start.sh --read-only                      # 只验证收得到，绝不写
    ./serial_io.py --port /dev/gimbal --selftest        # 无硬件跑通全链路
    ./serial_io.py --port /dev/gimbal --baud 115200 --verbose
"""

import argparse
import base64
import collections
import hashlib
import json
import math
import os
import select
import socket
import struct
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import proto  # noqa: E402

GL = proto.GL
FRAME_LEN = proto.RX_LEN
HEAD = proto.HEAD
parse_frame = proto.parse_frame
quat_to_deg = proto.quat_to_deg
MODE_NAME = proto.MODE_NAME
TX_MODE_NAME = proto.TX_MODE_NAME

GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
SUBPROTOCOL = "foxglove.websocket.v1"

# ---------------------------------------------------------------- 频道定义
# 顺序即 channelId。只能在末尾追加，否则布局里的 topic 和 id 会对不上。
# 前缀统一 /io/，rx_ 是下位机来的，tx_ 是我们发出去的，err_ 是两者相减。
FIELDS = [
    # 链路（回答"收得到吗"）
    "rx_alive", "rx_verdict", "rx_hz", "rx_total", "rx_bytes",
    "rx_crc_err", "rx_head_err", "rx_last_age_ms",
    # 上行内容
    "rx_mode", "rx_mode_name", "rx_control", "rx_fire",
    "rx_yaw_deg", "rx_pitch_deg", "rx_roll_deg",
    "rx_yaw_raw", "rx_pitch_raw", "rx_yaw_vel", "rx_pitch_vel",
    "rx_bullet_speed", "rx_bullet_count",
    # 下行（回答"发出去了吗、发了什么"）
    "tx_armed", "tx_active", "tx_hz", "tx_total",
    "tx_mode", "tx_mode_name", "tx_fire",
    "tx_yaw_raw", "tx_pitch_raw", "tx_yaw_deg", "tx_pitch_deg",
    "tx_yaw_vel", "tx_pitch_vel", "tx_yaw_acc", "tx_pitch_acc",
    "tx_last_age_ms", "tx_err", "tx_src_name",
    # 闭环
    "err_yaw_deg", "err_pitch_deg", "uptime",
    # ---- 以下是"看全部数据"补的（追加在末尾，前 42 个 id 不变）
    # 上行帧里原本被丢掉的部分：四元数 4 个原始分量、帧序号、帧间隔、整帧原文
    "rx_q_w", "rx_q_x", "rx_q_y", "rx_q_z",
    "rx_seq", "rx_dt_ms", "rx_frame",
]
CHANNELS = [
    {"id": i + 1, "topic": "/io/" + f, "encoding": "json",
     "schemaName": "", "schema": ""}
    for i, f in enumerate(FIELDS)
]
CH_BY_FIELD = {f: i + 1 for i, f in enumerate(FIELDS)}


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
    """客户端 → 服务端：必须带掩码。返回 (frames, 剩余buf)。"""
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


class Client:
    def __init__(self, sock, addr):
        self.sock = sock
        self.addr = addr
        self.inbuf = b""
        self.subs = {}          # subId -> channelId
        self.adv = {}           # 客户端自己 advertise 的 channelId -> topic（用于 publish）
        self.alive = True
        self.frag_op = None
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

    def feed(self, chunk, on_text, on_binary):
        self.inbuf += chunk
        frames, self.inbuf = ws_decode(self.inbuf)
        for opcode, fin, payload in frames:
            if opcode == 0x8:
                self.close()
                return
            if opcode == 0x9:
                self._send(ws_encode(0xA, payload))
                continue
            if opcode == 0xA:
                continue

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
            elif op == 0x2 and whole:
                on_binary(self, whole)

    def close(self):
        self.alive = False
        try:
            self.sock.close()
        except OSError:
            pass


class FoxgloveServer:
    def __init__(self, host, port, app, name="gimbal-serial-io"):
        self.app = app
        self.name = name
        self.clients = []
        self.lsock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.lsock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.lsock.bind((host, port))
        self.lsock.listen(8)
        self.lsock.setblocking(False)
        self.host, self.port = host, port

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
            csock.settimeout(None)
            csock.setblocking(False)
            c = Client(csock, addr)
            self.clients.append(c)
            self._send_server_info(c)
            print(f"[io] + 客户端 {addr[0]}:{addr[1]}（共 {len(self.clients)} 个）")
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
        proto_hdr = headers.get("sec-websocket-protocol", "")
        resp = [
            "HTTP/1.1 101 Switching Protocols",
            "Upgrade: websocket",
            "Connection: Upgrade",
            f"Sec-WebSocket-Accept: {accept}",
        ]
        if SUBPROTOCOL in proto_hdr:
            resp.append(f"Sec-WebSocket-Protocol: {SUBPROTOCOL}")
        resp += ["", ""]
        csock.sendall("\r\n".join(resp).encode())
        return True

    def _send_server_info(self, c):
        # clientPublish 是声明的能力：客户端（Studio 的 Publish 面板）可以自己
        # advertise 一个 topic 再往里发消息，服务端在 on_binary 里接住 → 下发串口。
        # 不声明的话 Studio 根本不会给发布入口。
        c.send_text({
            "op": "serverInfo",
            "name": self.name,
            "capabilities": ["time", "clientPublish"],
            "supportedEncodings": ["json"],
        })
        c.send_text({"op": "advertise", "channels": CHANNELS})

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
        c.feed(chunk, self.on_text, self.on_binary)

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
            print(f"[io]   {c.addr[0]} 已订阅 {len(c.subs)} 路")
        elif op == "unsubscribe":
            for sid in msg.get("subscriptionIds", []):
                c.subs.pop(sid, None)
            print(f"[io]   {c.addr[0]} 剩余订阅 {len(c.subs)} 路")
        elif op == "advertise":
            # 客户端发布通道：记下来，只是为了日志里能认出是从哪个 topic 发来的
            for ch in msg.get("channels", []):
                cid, topic = ch.get("id"), ch.get("topic")
                if isinstance(cid, int):
                    c.adv[cid] = topic
            if c.adv:
                print(f"[io]   {c.addr[0]} 将发布 topic: "
                      f"{', '.join(str(t) for t in c.adv.values())}")
        elif op == "getParameters":
            c.send_text({"op": "parameters", "id": msg.get("id"), "parameters": []})
        elif op == "time":
            c.send_text({"op": "time", "id": msg.get("id"),
                         "now": time.time_ns() / 1e9})
        # 其余 op 忽略

    def on_binary(self, c, data):
        """客户端 publish 过来的二进制帧：

            opcode(0x01) | channelId(u32 LE) | payload

        客户端方向 **不带** subscriptionId 和时间戳（那是服务端→客户端才有的），
        但个别实现会多塞 8 字节时间戳，所以解析失败时再往后挪 8 字节试一次。
        """
        if len(data) < 5 or data[0] != 0x01:
            return
        cid = struct.unpack_from("<I", data, 1)[0]
        topic = c.adv.get(cid, f"<client-ch-{cid}>")
        for skip in (0, 8):
            raw = data[5 + skip:]
            if not raw:
                continue
            try:
                obj = json.loads(raw.decode("utf-8"))
            except (UnicodeDecodeError, ValueError):
                continue
            print(f"[io] ← 客户端发布 {topic}: {raw[:120].decode('utf-8', 'replace')}")
            self.app.on_remote_cmd(obj, src="ws")
            return

    def broadcast(self, values, ts_ns):
        if not self.clients:
            return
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
                c.send_binary(b"\x01" + struct.pack("<I", sid) + ts + p)

    def poll(self, timeout=0.0):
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
            print(f"[io] - 客户端断开，剩 {len(self.clients)} 个")

    def close(self):
        for c in list(self.clients):
            c.close()
        try:
            self.lsock.close()
        except OSError:
            pass


# ---------------------------------------------------------------- 串口
class SerialLink:
    """握住串口：读上行帧、写下行帧、记统计。

    fd 用 O_NONBLOCK 打开（复用 gimbal_live.SerialPort），所以 read/write
    都不会阻塞主循环 —— 主循环里还要同时处理 UDP 指令和 WebSocket。
    """

    def __init__(self, port, baud, read_only=False, dump_path=None, tx_dump=None):
        self.sim = port is None
        self.read_only = read_only
        self.sp = None
        self.fd = None
        if not self.sim:
            self.sp = proto.SerialPort(port, baud)
            self.fd = self.sp.fd

        self.buf = b""
        self.n_bytes = 0
        self.n_frames = 0
        self.n_crc = 0
        self.n_head = 0
        self.hz = 0.0
        self.last_frame = None
        self.last_raw = b""            # 最近一帧的 43 字节原文（给 /io/rx_frame 用）
        self.last_rx_t = 0.0
        self.prev_rx_t = 0.0           # 上一批帧的时刻，用来算帧间隔
        self.dt_ms = 0.0               # 相邻两帧的平均间隔（ms）
        self.t0 = time.monotonic()
        self.empty_reads = 0
        self.write_err = 0
        self.dump_fp = open(dump_path, "wb") if dump_path else None
        self.tx_dump_fp = open(tx_dump, "w", encoding="utf-8") if tx_dump else None

    # ---- 读
    def read_chunk(self):
        chunk = self.sp.read_available(4096)
        self.empty_reads = 0 if chunk else self.empty_reads + 1
        if chunk:
            self.n_bytes += len(chunk)
            if self.dump_fp:
                self.dump_fp.write(chunk)
                self.dump_fp.flush()
        return chunk

    def feed(self, chunk):
        """滑窗找 'SP' + CRC 校验。返回本次解出的帧列表。"""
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
            self.last_raw = self.buf[:FRAME_LEN]     # 原文留一份，布局里能看 hex
            self.buf = self.buf[FRAME_LEN:]
        if len(self.buf) > FRAME_LEN * 8:
            self.buf = self.buf[-FRAME_LEN:]
        return out

    def take(self, frames, now):
        k = len(frames)
        if not k:
            return
        # 一次 read 可能带回好几帧，这时所有帧的到达时刻都是 now，
        # 所以按批算平均间隔，而不是逐帧算（逐帧会出现 0ms / 突跳）。
        if self.prev_rx_t:
            self.dt_ms = (now - self.prev_rx_t) * 1000.0 / k
        self.prev_rx_t = now
        for f in frames:
            self.n_frames += 1
            self.last_frame = f
        self.last_rx_t = now

    # ---- 写
    def write(self, frame, now):
        if self.read_only:
            self.write_err += 1
            return False
        if self.sim:
            ok = True
        else:
            try:
                n = os.write(self.fd, frame)
                ok = (n == len(frame))
            except OSError:
                ok = False
        if not ok:
            self.write_err += 1
        if self.tx_dump_fp:
            self.tx_dump_fp.write(
                f"{now - self.t0:10.4f}  {'ok ' if ok else 'ERR'}  {frame.hex(' ')}\n")
            self.tx_dump_fp.flush()
        return ok

    def close(self):
        if self.dump_fp:
            self.dump_fp.close()
        if self.tx_dump_fp:
            self.tx_dump_fp.close()
        if self.sp:
            self.sp.close()

    @property
    def baud(self):
        return getattr(self.sp, "baud", 0) if self.sp else 0


# ---------------------------------------------------------------- 下发调度
class TxScheduler:
    """按 rate 连续下发，或只发一帧。

    duration 到了 / 收到 stop 都会补一帧 mode=0（放行）：不发这一帧的话，
    下位机会一直沿用最后一条指令，云台就锁在那儿了。
    """

    def __init__(self, link):
        self.link = link
        self.active = False
        self.mode = 0
        self.yaw = self.pitch = 0.0
        self.yaw_vel = self.pitch_vel = 0.0
        self.yaw_acc = self.pitch_acc = 0.0
        self.unit = "rad"
        self.rate = 100.0
        self.period = 0.01
        self.next_t = 0.0
        self.deadline = 0.0
        self.n = 0
        self.hz = 0.0
        self.n_at_stat = 0
        self.t_stat = time.monotonic()
        self.last_t = 0.0
        self.src = "none"
        self.single = False
        # 最后一帧**实际写出去**的 mode。
        # 面板要显示这个而不是 self.mode：stop() 会补发一帧 mode=0 然后恢复
        # self.mode，若面板看 self.mode 就会显示 TRACK，与真实字节不符。
        self.last_sent_mode = None

    def apply(self, req, now, src="udp"):
        self.mode = int(req.get("mode", 1))
        self.yaw = float(req.get("yaw", self.yaw))
        self.pitch = float(req.get("pitch", self.pitch))
        self.yaw_vel = float(req.get("yaw_vel", 0.0))
        self.pitch_vel = float(req.get("pitch_vel", 0.0))
        self.yaw_acc = float(req.get("yaw_acc", 0.0))
        self.pitch_acc = float(req.get("pitch_acc", 0.0))
        self.unit = "deg" if str(req.get("unit", "rad")).lower().startswith("d") else "rad"
        self.rate = float(req.get("rate", 100.0))
        dur = float(req.get("duration", 0.0))
        self.src = src
        self.single = self.rate <= 0.0
        self.period = 0.0 if self.single else 1.0 / max(1.0, self.rate)
        self.deadline = (now + dur) if dur > 0 else 0.0
        self.next_t = now
        self.active = True
        return True

    def tick(self, now):
        if not self.active:
            return
        if self.deadline and now >= self.deadline:
            self.stop(now, reason="duration 到期")
            return
        if self.single:
            self.fire(now)
            self.active = False
            return
        if now < self.next_t:
            return
        n = 0
        while now >= self.next_t and n < 50:
            self.fire(now)
            self.next_t += self.period
            n += 1
        if n >= 50:                        # 追不上就丢掉积压，别一次灌一串
            self.next_t = now + self.period

    def fire(self, now):
        frame = proto.build_tx(self.mode, self.yaw, self.yaw_vel, self.yaw_acc,
                               self.pitch, self.pitch_vel, self.pitch_acc)
        self.link.write(frame, now)
        self.last_sent_mode = self.mode
        self.n += 1
        self.last_t = now

    def stop(self, now, reason="", release=True):
        was = self.active
        self.active = False
        # 只读模式 / 从没发过东西时不补发：写不进去还会平白多一条写失败
        released = False
        if release and not self.link.read_only and self.n > 0:
            mode = self.mode
            self.mode = 0
            self.fire(now)                 # 补一帧放行
            self.mode = mode
            released = True
        if was and reason:
            print(f"[io] 停止下发（{reason}）"
                  f"{'，已补发一帧 mode=0 放行' if released else ''}")

    def tick_stat(self, now):
        if now - self.t_stat < 1.0:
            return
        dt = now - self.t_stat
        self.hz = (self.n - self.n_at_stat) / dt
        self.n_at_stat = self.n
        self.t_stat = now

    def yaw_deg(self):
        return self.yaw if self.unit == "deg" else proto.rad2deg(self.yaw)

    def pitch_deg(self):
        return self.pitch if self.unit == "deg" else proto.rad2deg(self.pitch)


# ---------------------------------------------------------------- UDP 控制口
class CtrlServer:
    def __init__(self, host, port, app):
        self.app = app
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((host, port))
        self.sock.setblocking(False)
        self.host, self.port = host, port

    def drain(self):
        for _ in range(64):
            try:
                data, addr = self.sock.recvfrom(8192)
            except (BlockingIOError, InterruptedError):
                return
            except OSError:
                return
            try:
                req = json.loads(data.decode("utf-8"))
            except (UnicodeDecodeError, ValueError):
                self.reply(addr, False, "不是合法 JSON")
                continue
            self.app.on_remote_cmd(req, addr)

    def reply(self, addr, ok, msg, state=None):
        obj = {"ok": bool(ok), "msg": msg}
        if state is not None:
            obj["state"] = state
        try:
            self.sock.sendto(json.dumps(obj, ensure_ascii=False).encode(), addr)
        except OSError:
            pass

    def close(self):
        try:
            self.sock.close()
        except OSError:
            pass


# ---------------------------------------------------------------- 主程序
class App:
    def __init__(self, args):
        self.args = args
        self.link = SerialLink(
            None if args.selftest else args.port, args.baud,
            read_only=args.read_only,
            dump_path=args.dump, tx_dump=args.tx_dump)
        self.tx = TxScheduler(self.link)
        self.server = FoxgloveServer(args.host, args.ws_port, self)
        self.ctrl = CtrlServer(args.host, args.ctrl_port, self)

        self.t0 = time.monotonic()
        self.t_stat = self.t0
        self.rx_hz = 0.0
        self.sim_t = 0.0
        self.sim_n = 0
        self.verbose = args.verbose
        self.warned_empty = False

        # 广播节奏。统计量（tx_hz 等）仍按秒更新，但**发送**独立按 fps 走：
        # 以前两者绑在同一个 1 秒分支里，于是串口 100 Hz 的帧被降采样成 1 Hz，
        # Foxglove 的 Plot 一秒一个点，窗口一拉长就是直线，看着像"数据不刷新"。
        fps = args.fps if args.fps and args.fps > 0 else 200
        self.bc_period = 1.0 / min(fps, 200.0)   # 200 是保险上限，别把主循环拖死
        self.next_bc = self.t0
        self.hz_hist = collections.deque()       # (monotonic, n_frames) 用于 1 秒滑动帧率

    def _update_hz(self, now):
        """最近 1 秒的滑动帧率。

        原来 rx_hz 只在每秒统计时算一次，高频广播下就会变成"一秒一级的台阶"。
        改成滑动窗口后，广播多少 Hz 曲线都是连续的；串口一停它也会自然掉到 0。
        """
        h = self.hz_hist
        h.append((now, self.link.n_frames))
        while len(h) > 2 and now - h[0][0] > 1.0:
            h.popleft()
        t0, n0 = h[0]
        dt = now - t0
        if dt >= 0.2:
            self.rx_hz = (self.link.n_frames - n0) / dt

    # ---- 外部指令（UDP / tx.py / Foxglove publish 共用）
    def on_remote_cmd(self, req, addr=None, src="udp"):
        now = time.monotonic()
        cmd = str(req.get("cmd", "")).lower()

        if cmd in ("tx", "once"):
            mode = int(req.get("mode", 1))
            if mode == 2 and not req.get("fire_confirmed"):
                self._answer(addr, False,
                             "mode=2 会真的开火，必须在指令里带 fire_confirmed=true")
                return
            if mode not in (0, 1, 2):
                self._answer(addr, False, f"mode 只能是 0/1/2，收到 {mode}")
                return
            if self.link.read_only:
                self._answer(addr, False, "本进程是 --read-only，不写串口")
                return
            if cmd == "once":
                req = dict(req)
                req["rate"] = 0
            self.tx.apply(req, now, src=src)
            self._answer(addr, True,
                         f"下发 mode={mode}({TX_MODE_NAME.get(mode)}) "
                         f"yaw={req.get('yaw')} pitch={req.get('pitch')} "
                         f"rate={req.get('rate', 100)} unit={self.tx.unit}")
        elif cmd == "stop":
            self.tx.stop(now, reason=f"{src} 请求停止")
            self._answer(addr, True, "已停止连续下发")
        elif cmd == "raw":
            if self.link.read_only:
                self._answer(addr, False, "本进程是 --read-only，不写串口")
                return
            hexs = str(req.get("hex", "")).replace(",", " ").replace("0x", " ")
            try:
                blob = bytes(int(b, 16) for b in hexs.split())
            except ValueError:
                self._answer(addr, False, "hex 解析失败，示例: \"53 50 00 ...\"")
                return
            ok = self.link.write(blob, now)
            self._answer(addr, ok, f"原样下发 {len(blob)} 字节"
                         f"{'' if ok else '（写失败）'}")
        elif cmd in ("status", "ping"):
            self._answer(addr, True, "状态", state=self.state_obj())
        else:
            self._answer(addr, False, f"未知 cmd: {cmd!r}"
                         "（支持 tx/once/stop/raw/status/ping）")

    def _answer(self, addr, ok, msg, state=None):
        line = ("[io] ← 指令 " if ok else "[io] ✗ 拒绝 ")
        print(line + msg)
        if addr is not None and isinstance(addr, tuple):
            self.ctrl.reply(addr, ok, msg, state)

    def state_obj(self):
        return {
            "rx_hz": round(self.rx_hz, 2), "rx_total": self.link.n_frames,
            "rx_bytes": self.link.n_bytes, "crc_err": self.link.n_crc,
            "tx_active": int(self.tx.active), "tx_total": self.tx.n,
            "tx_mode": self.tx.mode, "tx_yaw": self.tx.yaw, "tx_unit": self.tx.unit,
            "read_only": int(self.link.read_only),
            "ws_port": self.server.port, "ctrl_port": self.ctrl.port,
        }

    # ---- 数值快照（就是 broadcast 的内容）
    def values(self, now):
        self._update_hz(now)        # rx_hz 用滑动窗口，高频广播才是连续曲线
        link = self.link
        lf = link.last_frame
        tx = self.tx
        age_ms = (now - link.last_rx_t) * 1000.0 if link.last_rx_t else -1.0
        alive = 1 if (link.last_rx_t and age_ms < 500.0) else 0

        if link.n_bytes == 0:
            verdict = "NO_BYTES"
        elif link.n_frames == 0:
            verdict = "DATA_NO_FRAME"
        elif alive == 0:
            verdict = "STALLED"
        else:
            verdict = "OK"

        if lf:
            q = lf["q"]
            yw, pt, rl = quat_to_deg(q)
        else:
            q = (1.0, 0.0, 0.0, 0.0)
            yw = pt = rl = 0.0

        tx_age = (now - tx.last_t) * 1000.0 if tx.last_t else -1.0
        has_tx = tx.n > 0
        err_y = proto.ang_diff_deg(yw, tx.yaw_deg()) if has_tx else 0.0
        err_p = pt - tx.pitch_deg() if has_tx else 0.0

        return {
            "rx_alive": alive,
            "rx_verdict": verdict,
            "rx_hz": round(self.rx_hz, 2),
            "rx_total": link.n_frames,
            "rx_bytes": link.n_bytes,
            "rx_crc_err": link.n_crc,
            "rx_head_err": link.n_head,
            "rx_last_age_ms": round(age_ms, 1) if age_ms >= 0 else -1.0,

            "rx_mode": lf["mode"] if lf else -1,
            "rx_mode_name": MODE_NAME.get(lf["mode"], "NO_FRAME") if lf else "NO_FRAME",
            "rx_control": (1 if lf["mode"] != 0 else 0) if lf else 0,
            "rx_fire": (1 if lf["mode"] == 2 else 0) if lf else 0,
            "rx_yaw_deg": round(yw, 3), "rx_pitch_deg": round(pt, 3),
            "rx_roll_deg": round(rl, 3),
            "rx_yaw_raw": round(lf["yaw"], 5) if lf else 0.0,
            "rx_pitch_raw": round(lf["pitch"], 5) if lf else 0.0,
            "rx_yaw_vel": round(lf["yaw_vel"], 4) if lf else 0.0,
            "rx_pitch_vel": round(lf["pitch_vel"], 4) if lf else 0.0,
            "rx_bullet_speed": round(lf["bullet_speed"], 3) if lf else 0.0,
            "rx_bullet_count": int(lf["bullet_count"]) if lf else 0,

            "tx_armed": 0 if link.read_only else 1,
            "tx_active": 1 if tx.active else 0,
            "tx_hz": round(tx.hz, 2),
            "tx_total": tx.n,
            "tx_mode": tx.last_sent_mode if tx.last_sent_mode is not None else -1,
            "tx_mode_name": (TX_MODE_NAME.get(tx.last_sent_mode, "none")
                             if tx.last_sent_mode is not None else "none"),
            "tx_fire": 1 if tx.last_sent_mode == 2 else 0,
            "tx_yaw_raw": round(tx.yaw, 5),
            "tx_pitch_raw": round(tx.pitch, 5),
            "tx_yaw_deg": round(tx.yaw_deg(), 3),
            "tx_pitch_deg": round(tx.pitch_deg(), 3),
            "tx_yaw_vel": round(tx.yaw_vel, 4),
            "tx_pitch_vel": round(tx.pitch_vel, 4),
            "tx_yaw_acc": round(tx.yaw_acc, 4),
            "tx_pitch_acc": round(tx.pitch_acc, 4),
            "tx_last_age_ms": round(tx_age, 1) if tx_age >= 0 else -1.0,
            "tx_err": link.write_err,
            "tx_src_name": tx.src if has_tx else "none",

            "err_yaw_deg": round(err_y, 3),
            "err_pitch_deg": round(err_p, 3),
            "uptime": round(now - self.t0, 1),

            # ---- 上行帧的原始成分（"看到串口发的全部数据"）
            # 四元数 4 个分量原来只用来反解欧拉角，反解完就丢了；
            # 这里原样给出，方便核对归一化、看下位机到底发了什么。
            "rx_q_w": round(q[0], 5), "rx_q_x": round(q[1], 5),
            "rx_q_y": round(q[2], 5), "rx_q_z": round(q[3], 5),
            "rx_seq": link.n_frames,
            "rx_dt_ms": round(link.dt_ms, 2),
            # 整帧汇总：用一个 topic 就能看到 43 字节的全部内容（Raw Messages 面板）
            "rx_frame": {
                "seq": link.n_frames,
                "hex": link.last_raw.hex(" ") if link.last_raw else "",
                "mode": lf["mode"] if lf else -1,
                "q_wxyz": [round(v, 5) for v in q],
                "yaw_raw": round(lf["yaw"], 5) if lf else 0.0,
                "pitch_raw": round(lf["pitch"], 5) if lf else 0.0,
                "yaw_vel": round(lf["yaw_vel"], 4) if lf else 0.0,
                "pitch_vel": round(lf["pitch_vel"], 4) if lf else 0.0,
                "bullet_speed": round(lf["bullet_speed"], 3) if lf else 0.0,
                "bullet_count": int(lf["bullet_count"]) if lf else 0,
                "yaw_deg": round(yw, 3), "pitch_deg": round(pt, 3),
                "roll_deg": round(rl, 3),
                "dt_ms": round(link.dt_ms, 2),
            },
        }

    # ---- 模拟下位机（--selftest）
    def pump_sim(self, now):
        t = now - self.t0
        yaw = 30.0 * math.sin(t * 0.7)
        pitch = 12.0 * math.sin(t * 1.3 + 0.4)
        mode = 1 if (int(t) % 10) < 6 else 2
        hr, hp = math.radians(yaw) / 2, math.radians(pitch) / 2
        # 标准 ZYX 构造（先绕 z 转 yaw，再绕 y 转 pitch），和 quat_to_deg
        # 里 Eigen eulerAngles(2,1,0) 的约定一致：
        #     q = qz(yaw) ⊗ qy(pitch)
        #       = (cψcθ, -sψsθ, cψsθ, cθsψ)
        # 之前写成 (cψcθ, sψcθ, cψsθ, -sψsθ) —— 那是把 yaw 放在绕 x 轴上的
        # 写法，代进 quat_to_deg 后 atan2 的分子 wz+xy 恒等于 0，于是
        # rx_yaw_deg 永远是 0，真实 yaw 全跑到 rx_roll_deg 上去了。
        # 真机不受影响（它发的是自己的四元数），只有 --selftest 会中招。
        q = (math.cos(hr) * math.cos(hp),      # w
             -math.sin(hr) * math.sin(hp),     # x
             math.cos(hr) * math.sin(hp),      # y
             math.cos(hp) * math.sin(hr))      # z
        chunk = proto.build_rx(mode=mode, q=q, yaw=yaw,
                               yaw_vel=30.0 * 0.7 * math.cos(t * 0.7),
                               pitch=pitch,
                               pitch_vel=12.0 * 1.3 * math.cos(t * 1.3 + 0.4),
                               bullet_speed=15.0 + 0.3 * math.sin(t * 0.2),
                               bullet_count=100 + int(t) % 20)
        # 故意掺 2 字节噪声，让滑窗重同步也被跑到
        self.sim_n += 1
        junk = b"\x01\x02" if self.sim_n % 7 == 0 else b""
        self.link.n_bytes += len(chunk) + len(junk)
        frames = self.link.feed(junk + chunk)
        self.link.take(frames, now)

    # ---- 主循环
    def run(self, duration=0.0):
        deadline = self.t0 + duration if duration > 0 else None
        print(f"[io] 串口 {'模拟（--selftest，不碰硬件）' if self.link.sim else '已打开'}"
              f"  只读={'是' if self.link.read_only else '否'}")
        print(f"[io] Foxglove  ws://{self.args.host}:{self.server.port}"
              f"   广播 {1.0 / self.bc_period:.0f} Hz")
        print(f"[io] UDP 指令口 {self.args.ctrl_port}/udp"
              f"   （./tx.py --status 试一下）")
        print("[io] 等第一帧...\n")

        while True:
            now = time.monotonic()
            if deadline and now >= deadline:
                break

            # 1) 下发调度
            if self.tx.active:
                self.tx.tick(now)

            # 2) 收串口
            if self.link.sim:
                # 模拟模式没有串口 fd 可等，就拿 UDP 指令口当阻塞点，否则本轮
                # 循环零延迟空转，实测把一个核吃满 98%（和广播频率无关）。
                # 但等待时间不能固定 4 ms：泵帧周期是 10 ms，固定 4 ms 会让它
                # 变成 12 ms 一次，rx 直接从 100 Hz 掉到 83 Hz。所以等到"下一次
                # 泵帧还剩多久"，最多 4 ms，既不空转又不拖慢模拟帧率。
                wait = 0.01 - (now - self.sim_t)
                try:
                    select.select([self.ctrl.sock], [], [],
                                  min(0.004, max(0.0005, wait)))
                except (OSError, ValueError):
                    pass
                now = time.monotonic()      # 刚才阻塞过，重新取时间，泵帧才准点
                if now - self.sim_t >= 0.01:
                    self.sim_t = now
                    self.pump_sim(now)
            else:
                socks = [s for s in (self.link.fd, self.ctrl.sock) if s is not None]
                try:
                    r, _, _ = select.select(socks, [], [], 0.004)
                except (OSError, ValueError):
                    r = []
                for s in r:
                    if s is self.ctrl.sock:
                        self.ctrl.drain()
                    else:
                        chunk = self.link.read_chunk()
                        if chunk:
                            self.link.take(self.link.feed(chunk), now)
            if self.link.sim:
                self.ctrl.drain()

            # 串口拔掉后 fd 会一直"可读"但读到 0 字节，这里兜住忙等
            if self.link.empty_reads > 400:
                if not self.warned_empty:
                    print("[io] ✗ 连续读不到数据，设备可能已断开 —— 退出")
                    self.warned_empty = True
                break

            # 3) WebSocket 收发
            self.server.poll(0.0)

            # 4) 每秒更新一次"按秒算"的统计量（tx_hz 等），顺便打印一行
            #    注意：这里不再 broadcast —— 发送节奏归下面的分支管
            if now - self.t_stat >= 1.0:
                self.t_stat = now
                self.tx.tick_stat(now)
                if self.verbose:
                    self.print_stat(self.values(now))

            # 5) 按 --fps 广播快照（默认 50 Hz）
            #    以前这一步和上面的每秒统计绑在一起，导致 100 Hz 的串口数据
            #    被降成 1 Hz 送出，曲线上表现为一秒一个点、窗口拉长就是直线。
            #    现在拆开：统计按秒、发送按 fps，突发帧丢不掉，曲线也是连续的。
            if now >= self.next_bc:
                self.server.broadcast(self.values(now), time.time_ns())
                self.next_bc += self.bc_period
                if self.next_bc < now:          # 落后超过一个周期就重锚，不追帧
                    self.next_bc = now + self.bc_period

    def print_stat(self, v):
        line = (f"[{v['uptime']:7.1f}s] rx={v['rx_hz']:6.2f}Hz "
                f"total={v['rx_total']:6d} bytes={v['rx_bytes']:8d} "
                f"crc={v['rx_crc_err']:4d} age={v['rx_last_age_ms']:7.1f}ms "
                f"| {v['rx_verdict']}")
        if v["rx_mode"] >= 0:
            line += (f" {v['rx_mode_name']:<10}"
                     f" yaw={v['rx_yaw_deg']:+7.2f}° pitch={v['rx_pitch_deg']:+6.2f}°")
        line += (f" || tx={v['tx_hz']:5.1f}Hz n={v['tx_total']:5d}"
                 f" {v['tx_mode_name']:<10} age={v['tx_last_age_ms']:6.1f}ms")
        print(line)

    def close(self):
        self.tx.stop(time.monotonic(), reason="退出", release=True)
        self.server.close()
        self.ctrl.close()
        self.link.close()


def main():
    try:
        sys.stdout.reconfigure(line_buffering=True)
        sys.stderr.reconfigure(line_buffering=True)
    except (AttributeError, ValueError):
        pass

    p = argparse.ArgumentParser(
        description="串口收发台：验证能不能收、能不能主动发",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""示例:
  ./serial_io.py --port /dev/gimbal                      # 收发台 + Foxglove
  ./serial_io.py --port /dev/gimbal --read-only          # 只验证收得到
  ./serial_io.py --selftest --verbose                    # 无硬件跑通全链路
  ./tx.py --mode 1 --yaw 0 --pitch 0 --rate 100 -t 3     # 另一个终端主动下发
""")
    p.add_argument("--port", default="/dev/gimbal", help="串口设备，默认 /dev/gimbal")
    p.add_argument("--baud", type=int, default=115200,
                   help="波特率，默认 115200（与 io::Gimbal 用的 serial.h 默认值一致）")
    p.add_argument("--read-only", action="store_true",
                   help="纯只读：一个字节都不往下位机写（tx_armed 会显示 0）")
    p.add_argument("--host", default="127.0.0.1", help="监听地址，默认 127.0.0.1")
    p.add_argument("--ws-port", type=int, default=8765, help="Foxglove WebSocket 端口")
    p.add_argument("--ctrl-port", type=int, default=9872, help="UDP 指令端口")
    p.add_argument("--duration", type=float, default=0.0, help="运行秒数，0 = 一直跑")
    p.add_argument("--fps", type=float, default=50.0,
                   help="Foxglove 广播频率 Hz，默认 50；0 = 全速（200 Hz 封顶）。"
                        "原来的 1 Hz 会让 Plot 一秒一个点、看着像不刷新")
    p.add_argument("--verbose", action="store_true", help="每秒打印一行统计")
    p.add_argument("--dump", default=None, help="把收到的原始字节存文件")
    p.add_argument("--tx-dump", default=None, help="把发出去的每一帧 hex 存文件")
    p.add_argument("--selftest", action="store_true",
                   help="模拟下位机（不碰串口），验证收+发+Foxglove 全链路")
    args = p.parse_args()

    if not args.selftest:
        if not os.path.exists(args.port):
            print(f"[io] 设备不存在: {args.port}", file=sys.stderr)
            print("[io] 确认: ls -l /dev/gimbal /dev/ttyUSB*", file=sys.stderr)
            print("[io] 无硬件可先跑: ./serial_io.py --selftest --verbose", file=sys.stderr)
            return 1
        holders = GL.find_occupants(args.port)
        if holders:
            print("[io] ⚠ 串口已被以下进程打开（两个读者会瓜分字节流）：")
            for pid, comm in holders:
                print(f"        pid={pid} {comm}")
            print("[io] 先停掉它们，否则收不全；此时下发也会和对方抢着写。\n")

    if args.read_only:
        print("[io] 只读模式：不会向下位机写任何字节（tx 指令会被拒绝）")
    else:
        print("[io] ⚠ 可下发模式：mode=1 会让云台按你给的角运动，mode=2 会开火。"
              "只想确认收得到就加 --read-only")

    app = None
    try:
        app = App(args)
    except OSError as e:
        print(f"[io] 端口占用/无法监听: {e}", file=sys.stderr)
        print(f"[io] 换端口: --ws-port 8766 --ctrl-port 9873", file=sys.stderr)
        return 1
    except SystemExit as e:
        print(f"[io] {e}", file=sys.stderr)
        return 1

    try:
        app.run(args.duration)
    except KeyboardInterrupt:
        pass
    finally:
        app.close()

    print(f"\n[io] 结束：收 {app.link.n_frames} 帧 / {app.link.n_bytes} 字节，"
          f"CRC 错 {app.link.n_crc} 次；发 {app.tx.n} 帧，写失败 {app.link.write_err} 次")
    if not args.selftest and app.link.n_frames == 0:
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
