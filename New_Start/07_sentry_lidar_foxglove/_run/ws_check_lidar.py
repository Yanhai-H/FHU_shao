#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""检查雷达相关 WS 通道是否真有数据（订阅 channelId 后统计 6 秒帧数）。"""
import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from ws_probe import WSClient, parse_server_binary

WANT = ["/lidar/points", "/map/cells", "/map/image", "/nav/scene",
        "/nav/status", "/lidar/hz", "/slam/x", "/nav/vx"]


def main():
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    # start.sh 把真实端口写在仓库根的 _run/ws_port（RUN="$ROOT/_run"）
    root = os.path.dirname(os.path.dirname(here))
    port = 8765
    for p in (os.path.join(root, "_run", "ws_port"), os.path.join(here, "_run", "ws_port")):
        if os.path.exists(p):
            try:
                port = int(open(p).read().strip())
                break
            except ValueError:
                pass
    if os.environ.get("WS_PORT"):
        port = int(os.environ["WS_PORT"])
    print("连接 ws://127.0.0.1:%d" % port)
    c = WSClient("127.0.0.1", port, timeout=5)
    chans, sub2topic, nxt = {}, {}, 100

    deadline = time.time() + 8
    while time.time() < deadline:
        op, pl = c.recv(deadline)
        if pl is None:
            break
        if op != 1:
            continue
        try:
            msg = json.loads(pl)
        except ValueError:
            continue
        if msg.get("op") != "advertise":
            continue
        for ch in msg["channels"]:
            chans[ch["topic"]] = ch
        subs = []
        for ch in msg["channels"]:
            if ch["topic"] in WANT:
                sub2topic[nxt] = ch["topic"]
                subs.append({"id": nxt, "channelId": ch["id"]})
                nxt += 1
        c.send_text(json.dumps({"op": "subscribe", "subscriptions": subs}))
        print("已订阅 %d 个雷达通道（advertise 共 %d 路）" % (len(subs), len(chans)))
        break

    print("\n通道是否完成 advertise：")
    for t in WANT:
        ch = chans.get(t)
        print("  %-16s %s" % (t, ("id=%s schema=%s" % (ch["id"], ch.get("schemaName")))
                              if ch else "缺失"))

    cnt = {t: 0 for t in sub2topic.values()}
    first = {}
    deadline = time.time() + 6
    while time.time() < deadline:
        op, pl = c.recv(deadline)
        if pl is None:
            break
        if op != 2:            # 2 = binary（数据帧）；1 = text（advertise/status）
            continue
        r = parse_server_binary(pl)
        if not r:
            continue
        sid, _ts, data = r
        t = sub2topic.get(sid)
        if t is None:
            continue
        cnt[t] += 1
        if t not in first:
            first[t] = len(data)

    print("\n6 秒内各通道帧数：")
    for t in sub2topic.values():
        n = cnt.get(t, 0)
        print("  %-16s %4d 帧  %s" % (t, n, ("首帧 %d 字节" % first[t]) if t in first else "无数据"))


if __name__ == "__main__":
    main()
