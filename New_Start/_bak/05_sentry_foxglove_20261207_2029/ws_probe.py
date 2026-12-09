#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""
ws_probe.py —— Foxglove WebSocket 零依赖探针

用途：在没有 Foxglove 界面（或想确认"到底有没有数据"）时，
      直接用命令行连上 foxglove_sentry.py，把通道清单和实际消息数打出来。

    /usr/bin/python3 New_Start/05_sentry_foxglove/ws_probe.py                 # 默认 5 秒
    /usr/bin/python3 New_Start/05_sentry_foxglove/ws_probe.py -d 3 --listen 60

只用标准库（socket / base64 / hashlib / struct），不依赖 websocket-client。
输出三块：
  1. 服务端 advertise 的通道表（topic / schema / 编码）
  2. 每个通道在 N 秒内收到的消息条数与频率
  3. JSON 通道的最新一条内容摘要（便于肉眼确认字段变了）
"""

import argparse
import base64
import hashlib
import json
import os
import socket
import struct
import sys
import time
from collections import defaultdict


# ---------------- 极简 WebSocket 客户端（仅实现 RFC6455 必要子集） ----------------

class WSClient:
    def __init__(self, host, port, path="/", timeout=5.0):
        self.sock = socket.create_connection((host, port), timeout=timeout)
        self.sock.settimeout(timeout)
        self.buf = bytearray()
        self._handshake(host, port, path)

    def _handshake(self, host, port, path):
        key = base64.b64encode(os.urandom(16)).decode()
        req = (
            "GET %s HTTP/1.1\r\n"
            "Host: %s:%d\r\n"
            "Upgrade: websocket\r\n"
            "Connection: Upgrade\r\n"
            "Sec-WebSocket-Key: %s\r\n"
            "Sec-WebSocket-Version: 13\r\n"
            "Sec-WebSocket-Protocol: foxglove.websocket.v1\r\n"
            "\r\n" % (path, host, port, key)
        )
        self.sock.sendall(req.encode())

        # 读 HTTP 响应头，直到空行
        head = bytearray()
        while b"\r\n\r\n" not in head:
            chunk = self.sock.recv(4096)
            if not chunk:
                raise RuntimeError("握手时连接被关闭")
            head.extend(chunk)
        idx = head.index(b"\r\n\r\n") + 4
        self.buf.extend(head[idx:])

        first = head.split(b"\r\n", 1)[0].decode(errors="replace")
        if "101" not in first:
            raise RuntimeError("握手失败: %s" % first)

        accept = base64.b64encode(
            hashlib.sha1((key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").encode()).digest()
        ).decode()
        if accept.encode() not in head:
            print("[warn] Sec-WebSocket-Accept 不匹配（服务端可能实现有误）", file=sys.stderr)

    def send_text(self, text):
        self._send_frame(0x1, text.encode())

    def _send_frame(self, opcode, payload):
        header = bytearray([0x80 | opcode])
        n = len(payload)
        mask = os.urandom(4)
        if n < 126:
            header.append(0x80 | n)
        elif n < 65536:
            header.append(0x80 | 126)
            header += struct.pack(">H", n)
        else:
            header.append(0x80 | 127)
            header += struct.pack(">Q", n)
        header += mask
        masked = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
        self.sock.sendall(bytes(header) + masked)

    def _recv_exact(self, n, deadline):
        while len(self.buf) < n:
            remain = deadline - time.time()
            if remain <= 0:
                return None
            self.sock.settimeout(max(0.02, min(remain, 0.5)))
            try:
                chunk = self.sock.recv(65536)
            except socket.timeout:
                continue
            if not chunk:
                return None
            self.buf.extend(chunk)
        out = bytes(self.buf[:n])
        del self.buf[:n]
        return out

    def recv(self, deadline):
        """返回 (opcode, payload)；超时返回 (None, None)。"""
        hdr = self._recv_exact(2, deadline)
        if hdr is None:
            return None, None
        b0, b1 = hdr[0], hdr[1]
        opcode = b0 & 0x0F
        masked = bool(b1 & 0x80)
        length = b1 & 0x7F
        if length == 126:
            ext = self._recv_exact(2, deadline)
            if ext is None:
                return None, None
            length = struct.unpack(">H", ext)[0]
        elif length == 127:
            ext = self._recv_exact(8, deadline)
            if ext is None:
                return None, None
            length = struct.unpack(">Q", ext)[0]
        mask = b""
        if masked:
            mask = self._recv_exact(4, deadline)
            if mask is None:
                return None, None
        payload = self._recv_exact(length, deadline) if length else b""
        if payload is None:
            return None, None
        if masked:
            payload = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
        return opcode, payload

    def close(self):
        try:
            self._send_frame(0x8, b"")
        except Exception:
            pass
        try:
            self.sock.close()
        except Exception:
            pass


# ---------------- Foxglove 应用层 ----------------

def parse_server_binary(payload):
    """服务端 binary: opcode(1) | subscription_id(4,LE) | timestamp(8,LE) | data"""
    if len(payload) < 13:
        return None
    op = payload[0]
    if op != 1:          # 1 = MESSAGE_DATA
        return None
    sub_id = struct.unpack("<I", payload[1:5])[0]
    ts = struct.unpack("<Q", payload[5:13])[0]
    return sub_id, ts, payload[13:]


def human(n):
    for unit in ("B", "KB", "MB"):
        if n < 1024:
            return "%.0f%s" % (n, unit) if unit == "B" else "%.1f%s" % (n, unit)
        n /= 1024.0
    return "%.1fGB" % n


def _default_port():
    """优先读 start.sh 写下的实际端口。

    8765 常被桌面 GUI 进程占用，start.sh 会自动顺延到 8766+，所以探针
    不能死认 8765，否则明明服务活着也会报"连不上"。
    """
    here = os.path.dirname(os.path.abspath(__file__))
    for p in (os.path.join(here, "..", "..", "_run", "ws_port"),
              os.path.join(here, "_run", "ws_port")):
        try:
            with open(p) as f:
                return int(f.read().strip())
        except Exception:
            continue
    return 8765


def main():
    ap = argparse.ArgumentParser(description="Foxglove WebSocket 探针")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=_default_port(),
                    help="默认读 _run/ws_port（start.sh 实际使用的端口），兜底 8765")
    ap.add_argument("-d", "--duration", type=float, default=5.0, help="采集秒数")
    ap.add_argument("--listen", type=float, default=0, help="先等 N 秒让服务端 advertise 齐（默认自动）")
    ap.add_argument("--quiet", action="store_true", help="只打印汇总表")
    ap.add_argument("--save-image", default="", metavar="DIR",
                    help="把 /camera/raw 与 /camera/annotated 各存一帧到 DIR，用来确认画面非黑")
    args = ap.parse_args()

    try:
        cli = WSClient(args.host, args.port)
    except Exception as e:
        print("[FAIL] 连不上 ws://%s:%d —— %s" % (args.host, args.port, e))
        print("       服务端没起？先跑 foxglove_sentry.py，或检查端口占用：ss -ltnp | grep %d" % args.port)
        return 2

    channels = {}
    subs = {}                 # sub_id -> channel_id
    counts = defaultdict(int)
    bytes_by_ch = defaultdict(int)
    last_json = {}
    t0 = time.time()

    # 先收 advertise（服务端通常在连接后立刻推）
    wait_until = time.time() + max(args.listen, 1.0)
    while time.time() < wait_until:
        op, payload = cli.recv(time.time() + 0.3)
        if op is None:
            break
        if op == 0x1:
            try:
                msg = json.loads(payload)
            except Exception:
                continue
            if msg.get("op") == "advertise":
                for ch in msg.get("channels", []):
                    channels[ch["id"]] = ch
                if not args.quiet:
                    print("[advertise] 收到 %d 个通道" % len(channels))
                break

    if not channels:
        print("[FAIL] 未收到 advertise —— 服务端协议层可能有问题")
        cli.close()
        return 3

    # 订阅全部通道
    sub_list = []
    for i, ch in enumerate(sorted(channels.values(), key=lambda c: c["id"]), start=1):
        subs[i] = ch["id"]
        sub_list.append({"id": i, "channelId": ch["id"]})
    cli.send_text(json.dumps({"op": "subscribe", "subscriptions": sub_list}))

    if not args.quiet:
        print("\n%-4s %-34s %-26s %-10s" % ("id", "topic", "schema", "encoding"))
        print("-" * 82)
        for ch in sorted(channels.values(), key=lambda c: c["id"]):
            print("%-4d %-34s %-26s %-10s" % (
                ch["id"], ch.get("topic", "?"), ch.get("schemaName", ""), ch.get("encoding", "")))
        print("\n采集中（%.1fs）..." % args.duration)

    deadline = t0 + args.duration
    while time.time() < deadline:
        op, payload = cli.recv(deadline)
        if op is None:
            break
        if op == 0x1:
            try:
                msg = json.loads(payload)
            except Exception:
                continue
            if msg.get("op") == "advertise":
                for ch in msg.get("channels", []):
                    channels[ch["id"]] = ch
            elif msg.get("op") == "status":
                lvl = msg.get("level", 0)
                if lvl >= 2:
                    print("[status] %s" % msg.get("message"))
            continue
        if op == 0x2:
            got = parse_server_binary(payload)
            if not got:
                continue
            sub_id, ts, data = got
            ch = channels.get(subs.get(sub_id, -1))
            if not ch:
                continue
            cid = ch["id"]
            counts[cid] += 1
            bytes_by_ch[cid] += len(data)
            if ch.get("encoding") == "json":
                try:
                    last_json[cid] = json.loads(data)
                except Exception:
                    pass
    cli.close()

    span = max(time.time() - t0, 1e-6)
    print("\n%-4s %-34s %10s %10s %12s" % ("id", "topic", "条数", "Hz", "平均大小"))
    print("-" * 76)
    empty = []
    for ch in sorted(channels.values(), key=lambda c: c["id"]):
        cid = ch["id"]
        n = counts[cid]
        if n == 0:
            empty.append(ch.get("topic", "?"))
        print("%-4d %-34s %10d %10.1f %12s" % (
            cid, ch.get("topic", "?"), n, n / span, human(bytes_by_ch[cid] // max(n, 1))))

    total = sum(counts.values())
    print("\n总计 %d 条消息 / %.1fs = %.1f Hz" % (total, span, total / span))
    if empty:
        print("[warn] 无数据通道: %s" % ", ".join(empty))
        print("       若整体为 0：哨兵程序没在发；若个别为 0：对应上游字段缺失（如没相机就没有图像）")

    # JSON 通道抽样
    if last_json and not args.quiet:
        print("\n---- JSON 通道最新内容 ----")
        for cid, obj in sorted(last_json.items()):
            ch = channels.get(cid, {})
            keys = list(obj.keys()) if isinstance(obj, dict) else type(obj).__name__
            if isinstance(keys, list):
                print("%-34s %d 个字段" % (ch.get("topic", cid), len(keys)))
                preview = {k: obj[k] for k in keys[:10]}
                print("   " + json.dumps(preview, ensure_ascii=False, default=str)[:200])
            else:
                print("%-34s %s" % (ch.get("topic", cid), keys))

    # 落盘一帧图像：直接看 JPEG 是否合法、画面是否全黑
    if args.save_image:
        os.makedirs(args.save_image, exist_ok=True)
        for cid, obj in last_json.items():
            topic = channels.get(cid, {}).get("topic", "")
            if topic not in ("/camera/raw", "/camera/annotated"):
                continue
            b64 = obj.get("data") if isinstance(obj, dict) else None
            if not b64:
                continue
            raw = base64.b64decode(b64)
            name = os.path.join(args.save_image, topic.strip("/").replace("/", "_") + ".jpg")
            with open(name, "wb") as f:
                f.write(raw)
            head_ok = raw[:2] == b"\xff\xd8" and raw[-2:] == b"\xff\xd9"
            print("[save] %s  %d 字节  合法JPEG=%s" % (name, len(raw), head_ok))

    return 0 if total > 0 else 1


if __name__ == "__main__":
    sys.exit(main())
