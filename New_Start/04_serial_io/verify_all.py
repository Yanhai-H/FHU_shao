#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""临时验收脚本：验证 49 通道真的都在发、字段值合理、布局引用全部可解析。"""
import base64
import json
import os
import socket
import struct
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
WS_PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 18901
SECS = float(sys.argv[2]) if len(sys.argv) > 2 else 5.0

ok = fail = 0


def check(name, cond, extra=""):
    global ok, fail
    if cond:
        ok += 1
        print(f"  [ ok ] {name} {extra}")
    else:
        fail += 1
        print(f"  [FAIL] {name} {extra}")


s = socket.create_connection(("127.0.0.1", WS_PORT), timeout=5)
key = base64.b64encode(os.urandom(16)).decode()
s.sendall((f"GET / HTTP/1.1\r\nHost: 127.0.0.1:{WS_PORT}\r\n"
           "Upgrade: websocket\r\nConnection: Upgrade\r\n"
           f"Sec-WebSocket-Key: {key}\r\n"
           "Sec-WebSocket-Version: 13\r\n"
           "Sec-WebSocket-Protocol: foxglove.websocket.v1\r\n\r\n").encode())
buf = b""
while b"\r\n\r\n" not in buf:
    buf += s.recv(4096)
head, buf = buf.split(b"\r\n\r\n", 1)
check("握手 101", b"101" in head.split(b"\r\n")[0])
check("回显子协议", b"foxglove.websocket.v1" in head)

chans = None


def frames(timeout):
    global buf
    s.settimeout(timeout)
    try:
        buf += s.recv(65536)
    except socket.timeout:
        pass
    out = []
    while True:
        if len(buf) < 2:
            break
        b0, b1 = buf[0], buf[1]
        ln = b1 & 0x7F
        off = 2
        if ln == 126:
            if len(buf) < 4:
                break
            ln = struct.unpack(">H", buf[2:4])[0]
            off = 4
        elif ln == 127:
            if len(buf) < 10:
                break
            ln = struct.unpack(">Q", buf[2:10])[0]
            off = 10
        if len(buf) < off + ln:
            break
        payload = buf[off:off + ln]
        buf = buf[off + ln:]
        out.append((b0 & 0x0F, payload))
    return out


t0 = time.time()
while time.time() - t0 < 3:
    for op, p in frames(0.3):
        if op == 1:
            msg = json.loads(p)
            if msg.get("op") == "advertise":
                chans = msg["channels"]
            elif msg.get("op") == "getParameters":
                s.sendall(b"\x81" + bytes([len(b'{"op":"parameters","parameters":{}}')]) + b'{"op":"parameters","parameters":{}}')
    if chans:
        break

check("advertise 收到", chans is not None)
topics = [c["topic"] for c in chans or []]
check("频道数 49", len(topics) == 49, f"实际 {len(topics)}")

# 全订阅（服务端按 channelId 订阅，不是 topic）
sub = {"op": "subscribe",
       "subscriptions": [{"id": c["id"], "channelId": c["id"]} for c in chans]}
pay = json.dumps(sub).encode()
s.sendall(b"\x81" + (bytes([126]) + struct.pack(">H", len(pay)) if len(pay) > 125 else bytes([len(pay)])) + pay)

id2topic = {c["id"]: c["topic"] for c in chans}
data = {}
end = time.time() + SECS
while time.time() < end:
    for op, p in frames(0.3):
        if op != 2 or len(p) < 13 or p[0] != 1:
            continue
        sid = struct.unpack_from("<I", p, 1)[0]
        try:
            obj = json.loads(p[13:].decode())
        except Exception:
            continue
        t = id2topic.get(sid)
        if t:
            data.setdefault(t, []).append(obj.get("data"))

got = set(data)
check("收到全部 49 个 topic", len(got) == 49, f"实际 {len(got)}")
missing = sorted(set(topics) - got)
if missing:
    print("     缺:", missing)
check("每个 topic 都至少 10 条", all(len(v) >= 10 for v in data.values()),
      f"最少 {min(len(v) for v in data.values()) if data else 0} 条")

if "/io/rx_frame" in data:
    fr = data["/io/rx_frame"][-1]
    check("rx_frame 是对象", isinstance(fr, dict))
    check("rx_frame 含 43 字节 hex", isinstance(fr.get("hex"), str)
          and len(fr["hex"].split()) == 43, f"hex 字节数 {len(fr.get('hex','').split())}")
    need = {"seq", "mode", "q_wxyz", "yaw_raw", "pitch_raw", "yaw_vel",
            "pitch_vel", "bullet_speed", "bullet_count", "yaw_deg",
            "pitch_deg", "roll_deg", "dt_ms"}
    check("rx_frame 字段齐全", need <= set(fr), f"缺 {sorted(need - set(fr))}")
    check("rx_frame 的 q 是 4 个分量", len(fr.get("q_wxyz", [])) == 4)
    check("hex 头是 '53 50' (SP)", fr.get("hex", "").startswith("53 50"),
          fr.get("hex", "")[:11])

if "/io/rx_q_w" in data:
    qs = list(zip(data["/io/rx_q_w"], data["/io/rx_q_x"],
                  data["/io/rx_q_y"], data["/io/rx_q_z"]))
    norm = [sum(v * v for v in q) ** 0.5 for q in qs]
    check("四元数模长 ≈ 1", all(abs(n - 1) < 1e-3 for n in norm),
          f"范围 {min(norm):.6f}~{max(norm):.6f}")
    check("四元数在变化", len(set(qs)) > 1, f"{len(set(qs))} 种")

if "/io/rx_dt_ms" in data:
    d = [v for v in data["/io/rx_dt_ms"] if v]
    check("帧间隔 ≈ 10ms", d and 8.0 < sum(d) / len(d) < 12.0,
          f"均值 {sum(d)/len(d):.2f}ms" if d else "无")

if "/io/rx_seq" in data:
    seq = data["/io/rx_seq"]
    check("帧序号单调增", all(b >= a for a, b in zip(seq, seq[1:])), f"{seq[0]}→{seq[-1]}")

if "/io/rx_yaw_deg" in data:
    y = data["/io/rx_yaw_deg"]
    check("yaw 在变化（不再是死线）", len(set(y)) > 1, f"{len(set(y))} 种值")

# 布局引用解析
lay = os.path.join(HERE, "layout_1_link_all.json")
d = json.load(open(lay, encoding="utf-8"))
refs = set()
for c in d["configById"].values():
    for sp in c.get("paths", []) or []:
        v = sp.get("value", "")
        refs.add(v[:-5] if v.endswith(".data") else v)
    if c.get("topicPath"):
        refs.add(c["topicPath"])
    if isinstance(c.get("path"), str):
        refs.add(c["path"].split(".data")[0])
bad = sorted(refs - set(topics))
check("布局引用的 topic 全部存在", not bad, f"多出 {bad}")
check("布局覆盖 49/49", refs == set(topics),
      f"引用 {len(refs)} / 服务 {len(topics)}")

print(f"\n结论：{ok} 项通过，{fail} 项失败")
sys.exit(0 if fail == 0 else 1)
