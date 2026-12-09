#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""ws_grab.py —— 从 Foxglove WebSocket 里抓一帧图存成 jpg

用途：怀疑"Foxglove 面板不显示"时，绕开界面直接验证——
数据流里到底有没有一张能打开的 JPEG。抓到了说明服务端 100% 没问题，
问题只可能在界面选没选 topic。

    /usr/bin/python3 New_Start/05_sentry_foxglove/ws_grab.py            # 抓一帧存 _run/frames/
    /usr/bin/python3 New_Start/05_sentry_foxglove/ws_grab.py --n 5      # 每个通道抓 5 帧

端口默认读 _run/ws_port（start.sh 写的），也可 --port 指定。
"""

import argparse
import base64
import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ws_probe import WSClient, parse_server_binary, _default_port  # noqa: E402

TOPICS = ("/camera/raw", "/camera/annotated")


def main():
    ap = argparse.ArgumentParser(description="从 WS 里抓图落盘")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=None)
    ap.add_argument("--n", type=int, default=2, help="每个通道抓几帧")
    ap.add_argument("--timeout", type=float, default=8.0)
    ap.add_argument("--out", default=None)
    args = ap.parse_args()

    port = args.port or _default_port()
    out_dir = args.out or os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                       "..", "..", "_run", "frames")
    out_dir = os.path.abspath(out_dir)
    os.makedirs(out_dir, exist_ok=True)

    c = WSClient(args.host, port)
    print("已连接 ws://%s:%d" % (args.host, port))

    # 1) 读 serverInfo / advertise，收集图像通道 id
    ids = {}
    deadline = time.time() + args.timeout
    while time.time() < deadline and len(ids) < len(TOPICS):
        frame = c.recv(deadline)
        if frame is None:
            break
        opcode, payload = frame
        if opcode != 0x1:
            continue
        msg = json.loads(payload.decode("utf-8", "replace"))
        if msg.get("op") == "advertise":
            for ch in msg.get("channels", []):
                if ch.get("topic") in TOPICS:
                    ids[ch["topic"]] = ch["id"]
    missing = [t for t in TOPICS if t not in ids]
    if missing:
        print("缺通道: %s（服务端还没收到过图像，或端口连错了）" % ", ".join(missing))

    # 2) 订阅
    subs = {}
    req = []
    for i, (topic, cid) in enumerate(sorted(ids.items()), 1):
        subs[i] = topic
        req.append({"id": i, "channelId": cid})
    if req:
        c.send_text(json.dumps({"op": "subscribe", "subscriptions": req}))
        print("已订阅: %s" % ", ".join(subs.values()))

    # 3) 收消息，解 base64 落盘
    got = {t: 0 for t in subs.values()}
    saved = []
    deadline = time.time() + args.timeout
    while time.time() < deadline and any(got[t] < args.n for t in got):
        frame = c.recv(deadline)
        if frame is None:
            break
        opcode, payload = frame
        if opcode != 0x2:
            continue
        parsed = parse_server_binary(payload)
        if parsed is None:
            continue
        sid, _ts, body = parsed
        topic = subs.get(sid)
        if topic is None or got[topic] >= args.n:
            continue
        msg = json.loads(body.decode("utf-8", "replace"))
        data = base64.b64decode(msg.get("data", ""))
        if len(data) < 4 or data[:2] != b"\xff\xd8":
            print("%s 第 %d 帧不是 JPEG（前 4 字节 %s）"
                  % (topic, got[topic] + 1, data[:4].hex()))
            continue
        got[topic] += 1
        name = "%s_ws%d.jpg" % (topic.strip("/").replace("/", "_"), got[topic])
        path = os.path.join(out_dir, name)
        with open(path, "wb") as f:
            f.write(data)
        saved.append(path)
        print("%s 第 %d 帧 → %s（%.1fKB, %s）"
              % (topic, got[topic], name, len(data) / 1024.0, msg.get("format")))

    c.close()
    for t in subs.values():
        if got[t] == 0:
            print("[!] %s 一帧都没收到（服务端没发这个通道）" % t)
    if saved:
        print("\n结论：WS 流里的图像完全正常，用系统看图工具打开上面的 jpg 就能看到画面。")
        print("      若 Foxglove 面板仍空白，就只剩「面板没选 topic」一种可能。")
        return 0
    print("\n结论：没抓到图，服务端没在发图像 → 查 C++ 侧是否取到帧（sentry_noros 日志）")
    return 2


if __name__ == "__main__":
    sys.exit(main())
