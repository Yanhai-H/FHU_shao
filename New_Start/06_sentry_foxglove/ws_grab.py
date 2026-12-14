#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""ws_grab.py —— 从 Foxglove WebSocket 里抓一帧图存成 jpg

用途：怀疑"Foxglove 面板不显示"时，绕开界面直接验证——
数据流里到底有没有一张能打开的 JPEG。抓到了说明服务端 100% 没问题，
问题只可能在界面选没选 topic。

    /usr/bin/python3 New_Start/06_sentry_foxglove/ws_grab.py            # 抓一帧存 _run/frames/
    /usr/bin/python3 New_Start/06_sentry_foxglove/ws_grab.py --n 5      # 每个通道抓 5 帧
    /usr/bin/python3 New_Start/06_sentry_foxglove/ws_grab.py --check    # 只检查通道描述对不对

--check 是最有用的一条：Foxglove 是按 schemaName 给通道分桶的，schemaName 为空的
通道，Image/3D 面板**根本不会订阅**（空白且零报错）。这个检查直接告诉你
"面板该不该有图"，不需要盯界面。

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

# 带 schema 的通道 → 期望的 schemaName。为空则对应面板必然空白。
SCHEMA_EXPECT = {
    "/camera/raw": "foxglove.CompressedImage",
    "/camera/annotated": "foxglove.CompressedImage",
    "/camera/pose": "foxglove.PoseInFrame",
    "/scene": "foxglove.SceneUpdate",
    "/camera/calib": "foxglove.CameraCalibration",
}


def main():
    ap = argparse.ArgumentParser(description="从 WS 里抓图落盘")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=None)
    ap.add_argument("--n", type=int, default=2, help="每个通道抓几帧")
    ap.add_argument("--timeout", type=float, default=8.0)
    ap.add_argument("--out", default=None)
    ap.add_argument("--check", action="store_true",
                    help="检查带 schema 的通道描述（imageMode/schemaName 对不对），并各抓一帧")
    ap.add_argument("--schema-only", action="store_true",
                    help="只查通道描述，不等帧（服务刚起来就能跑）")
    args = ap.parse_args()
    if args.check:
        args.n = 1

    port = args.port or _default_port()
    out_dir = args.out or os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                       "..", "..", "_run", "frames")
    out_dir = os.path.abspath(out_dir)
    os.makedirs(out_dir, exist_ok=True)

    c = WSClient(args.host, port)
    print("已连接 ws://%s:%d" % (args.host, port))

    # 1) 读 serverInfo / advertise，收集图像通道 id
    ids = {}
    desc = {}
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
                if ch.get("topic") in SCHEMA_EXPECT:
                    desc[ch["topic"]] = ch
                if ch.get("topic") in TOPICS:
                    ids[ch["topic"]] = ch["id"]
    missing = [t for t in TOPICS if t not in ids]
    if missing:
        print("缺通道: %s（服务端还没收到过图像，或端口连错了）" % ", ".join(missing))

    # 1b) 通道描述自检：schemaName 为空 = 面板永远不会订阅
    schema_bad = []
    print("\n通道描述（Foxglove 按 schemaName 分桶，空的等于没有面板会用它）：")
    for topic, expect in SCHEMA_EXPECT.items():
        ch = desc.get(topic)
        if ch is None:
            print("  %-18s 未 advertise（该通道还没产生过数据）" % topic)
            continue
        got = ch.get("schemaName") or ""
        # ⚠ 光有 schemaName 不够：Image 面板要把 data 从 base64 变成字节，必须靠
        # schemaEncoding="jsonschema" + schema 里 "contentEncoding":"base64"。
        # 没有 schema 时 Foxglove 只做 JSON.parse，data 是字符串 → 黑底红叉。
        need_schema = topic in ("/camera/raw", "/camera/annotated")
        s_len = len(ch.get("schema") or "")
        s_enc = ch.get("schemaEncoding") or ""
        # schema 对文本类必须是**明文**；发 base64 会被 Foxglove 报
        # Unexpected token 'e', "eyJ0eXBlIj"... is not valid JSON
        has_b64 = False
        is_base64 = False
        if s_len:
            txt = ch["schema"]
            if txt.lstrip().startswith("{"):
                has_b64 = "contentEncoding" in txt and "base64" in txt
            else:
                is_base64 = True
                try:
                    import base64 as _b64
                    d = _b64.b64decode(txt).decode("utf-8", "replace")
                    has_b64 = "contentEncoding" in d and "base64" in d
                except Exception:
                    pass
        ok = (got == expect) and (
            not need_schema or (s_len > 0 and s_enc == "jsonschema" and has_b64 and not is_base64)
        )
        flag = "OK  " if ok else "BAD "
        if not ok:
            schema_bad.append((topic, got, expect))
        extra = ""
        if need_schema:
            extra = "  schema=%dB enc=%s %s" % (
                s_len, s_enc or "-",
                "传成了base64(必须明文)" if is_base64
                else ("含base64声明" if has_b64 else "缺base64声明"))
        print("  %s %-18s schemaName=%r%s%s"
              % (flag, topic, got, "" if got == expect else "  期望 %r" % expect, extra))

    if args.schema_only:
        c.close()
        if schema_bad:
            print("\n[!] 有 %d 路通道 schemaName 不对 → 对应面板必然空白" % len(schema_bad))
            print("    通道描述在进程启动时定死，修完必须重启可视化服务")
            return 3
        print("\n通道描述全部正确：Image / 3D 面板该能正常订阅。")
        return 0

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

    if schema_bad:
        print("\n[!] %d 路通道的 schemaName 不对 → 这些面板在 Foxglove 里必然空白："
              % len(schema_bad))
        for topic, got_s, expect in schema_bad:
            print("      %-18s 实际 %r，应为 %r" % (topic, got_s, expect))
        print("      通道描述在进程启动时定死，改完必须**重启可视化服务**再看。")
        if args.check:
            return 3

    if saved:
        print("\n结论：WS 流里的图像完全正常，用系统看图工具打开上面的 jpg 就能看到画面。")
        if schema_bad:
            print("      但 schemaName 不对，面板仍然不会订阅 —— 先修上面那条。")
            return 3
        print("      通道描述也正确，面板该能出图；若界面仍空白，就只剩「布局里没选 topic」。")
        return 0
    print("\n结论：没抓到图，服务端没在发图像 → 查 C++ 侧是否取到帧（sentry_noros 日志）")
    return 2


if __name__ == "__main__":
    sys.exit(main())
