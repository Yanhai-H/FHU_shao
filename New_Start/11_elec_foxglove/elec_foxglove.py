#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""功能11：电控上报数据（43B 上行帧）→ Foxglove，本地收帧时间戳

设计要点
--------
1. **不改协议帧**：43B 上行帧（io/gimbal/gimbal.hpp 的 GimbalToVision / 通信协议.md §3）
   定义里没有时间字段，本功能也不往帧里加任何东西 —— 帧解析直接复用
   07_sentry_lidar_foxglove/elec_protocol.py 的 Parser / decode_gimbal（逐字节一致）。
2. **自己记时间戳**：每收到一帧（Parser 解出一帧）立刻在本地记
       ts_ns = time.time_ns()
   这一帧派生出的所有 Foxglove 消息（标量曲线 / raw JSON / /tf / 3D 场景）都用
   这个 ts_ns 作为消息时间戳，所以 Foxglove 的 x 轴时间跟着真实时间走，不会停。
3. **只读串口**：只 open + read，没有任何 write；不影响下位机/云台。
   串口是独占资源：C++ sentry_noros / elec_protocol.py --monitor / 功能1/2 在跑时
   不能再开本功能（反之亦然）。
4. 发布复用 07 的 Hub / WsServer（Foxglove WS 协议），话题前缀 /elec/。

用法
----
  ./start.sh                         # 自动找串口（/dev/gimbal…），起 WS 8765
  ./start.sh --sim                   # 无硬件：10Hz 模拟电控帧（走同一个 Parser）
  ./start.sh --port /dev/ttyUSB0 --baud 115200
  ./start.sh --replay capture.bin    # 回放原始字节流（默认 10Hz 节奏）
  /usr/bin/python3 elec_foxglove.py --selftest
"""

import argparse
import collections
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
F7 = os.path.join(ROOT, "New_Start", "07_sentry_lidar_foxglove")
if F7 not in sys.path:
    sys.path.insert(0, F7)

# 帧定义唯一来源：不改协议、不复制一份解码器，直接用 07 的 Parser / decode_gimbal
import elec_protocol as ep     # noqa: E402
# Foxglove WS 服务端（Hub / WsServer）复用 07 的实现，协议行为与功能7 完全一致
import foxglove_sentry as f7   # noqa: E402

VERBOSE = False
GRID_HALF = 2


def log(*a):
    print("[elec]", *a, flush=True)


def vlog(*a):
    if VERBOSE:
        print("[elec]", *a, flush=True)


# =============================================================================
# 串口（只读）：最小 termios 封装，raw 8N1、无流控、非阻塞
# =============================================================================
class SerialPort:
    """只读监听串口。没有 write() 方法 —— 语义上保证一个字节都不往下位机写。

    O_RDWR 只是为了在某些驱动上能改 termios（O_RDONLY 可能 ENOTTY），
    与 tools/gimbal_live.py 的做法一致。
    """

    def __init__(self, path, baud):
        import termios
        self._termios = termios
        self.path = path
        try:
            self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        except FileNotFoundError:
            raise SystemExit("[elec] 设备不存在: %s" % path)
        except PermissionError:
            raise SystemExit("[elec] 无权限打开 %s（试试 sudo 或加入 dialout 组）" % path)
        except OSError as e:
            raise SystemExit("[elec] 打开 %s 失败: %s" % (path, e))
        const = getattr(termios, "B%d" % baud, None)
        if const is None:
            raise SystemExit("[elec] 本机 termios 不支持波特率 %d" % baud)
        attrs = termios.tcgetattr(self.fd)
        attrs[0] &= ~(termios.IGNBRK | termios.BRKINT | termios.PARMRK | termios.ISTRIP
                      | termios.INLCR | termios.IGNCR | termios.ICRNL
                      | termios.IXON | termios.IXOFF | termios.IXANY)
        attrs[1] &= ~termios.OPOST
        attrs[3] &= ~(termios.ECHO | termios.ECHONL | termios.ICANON
                      | termios.ISIG | termios.IEXTEN)
        attrs[2] &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB | termios.CRTSCTS)
        attrs[2] |= termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[4] = const
        attrs[5] = const
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        termios.tcflush(self.fd, termios.TCIFLUSH)
        self.baud = baud

    def read(self, n=4096):
        try:
            return os.read(self.fd, n)
        except (BlockingIOError, InterruptedError):
            return b""
        except OSError:
            return b""

    def close(self):
        if self.fd is not None:
            try:
                os.close(self.fd)
            finally:
                self.fd = None


# =============================================================================
# 3D 场景（/elec/scene）：地面网格(world) + 云台线框/枪管/三轴(gimbal_link)
# =============================================================================
def _pose(x, y, z, q=(0.0, 0.0, 0.0, 1.0)):
    qx, qy, qz, qw = q
    return {"position": {"x": float(x), "y": float(y), "z": float(z)},
            "orientation": {"x": float(qx), "y": float(qy), "z": float(qz), "w": float(qw)}}


def _color(r, g, b, a=1.0):
    return {"r": float(r), "g": float(g), "b": float(b), "a": float(a)}


def _box_edges(center, size):
    """线框盒子：12 条边，按 LINE_LIST（每两点一段）展开。"""
    cx, cy, cz = center
    sx, sy, sz = size[0] / 2.0, size[1] / 2.0, size[2] / 2.0
    corners = [(cx + dx * sx, cy + dy * sy, cz + dz * sz)
               for dx in (-1, 1) for dy in (-1, 1) for dz in (-1, 1)]
    edges = [(0, 1), (0, 2), (0, 4), (1, 3), (1, 5), (2, 3), (2, 6),
             (3, 7), (4, 5), (4, 6), (5, 7), (6, 7)]
    pts = []
    for a, b in edges:
        pts.append(corners[a])
        pts.append(corners[b])
    return pts


def build_scene(f, ts_ns):
    """一帧电控数据 → foxglove.SceneUpdate。

    * ground_* 在 world 系（固定不动）；
    * body / barrel / axis_* / label 在 gimbal_link 系，姿态由 /tf
      world→gimbal_link 的四元数（= 电控上报的 q）给出。
    """
    stamp = {"sec": int(ts_ns // 1_000_000_000), "nsec": int(ts_ns % 1_000_000_000)}

    def ent(eid, frame_id, **kw):
        e = {"id": eid, "frame_id": frame_id, "timestamp": stamp, "frame_locked": False}
        e.update(kw)
        return e

    def line_ent(eid, frame_id, pts, col, thick=1.5, list_type=0):
        return ent(eid, frame_id, lines=[{
            "type": int(list_type),
            "pose": _pose(0, 0, 0),
            "thickness": float(thick),
            "scale_invariant": False,
            "color": col,
            "points": [{"x": float(p[0]), "y": float(p[1]), "z": float(p[2])} for p in pts],
        }])

    ents = []
    # ---- 1. 地面：1m 网格 + 世界系主轴（world 系）
    grid = []
    for i in range(-GRID_HALF, GRID_HALF + 1):
        grid += [(-GRID_HALF, i, 0.0), (GRID_HALF, i, 0.0)]
        grid += [(i, -GRID_HALF, 0.0), (i, GRID_HALF, 0.0)]
    ents.append(line_ent("ground_grid", "world", grid, _color(0.38, 0.42, 0.50, 0.30), 1.0, 0))
    ents.append(line_ent("ground_x", "world", [(-GRID_HALF, 0, 0.001), (GRID_HALF, 0, 0.001)],
                         _color(0.85, 0.32, 0.32, 0.55), 2.0, 0))
    ents.append(line_ent("ground_y", "world", [(0, -GRID_HALF, 0.001), (0, GRID_HALF, 0.001)],
                         _color(0.32, 0.85, 0.42, 0.55), 2.0, 0))

    # ---- 2. 云台本体（gimbal_link 系）
    ents.append(line_ent("body", "gimbal_link", _box_edges((0, 0, 0), (0.16, 0.14, 0.12)),
                         _color(0.78, 0.82, 0.88, 0.95), 1.4, 0))
    ents.append(line_ent("barrel", "gimbal_link", [(0.08, 0, 0), (0.38, 0, 0)],
                         _color(0.95, 0.70, 0.22, 0.95), 4.0, 0))
    for nm, ax, col in (("X", (1, 0, 0), _color(0.95, 0.35, 0.35, 0.9)),
                        ("Y", (0, 1, 0), _color(0.35, 0.95, 0.45, 0.9)),
                        ("Z", (0, 0, 1), _color(0.40, 0.62, 1.00, 0.9))):
        ents.append(line_ent("axis_" + nm, "gimbal_link",
                             [(0, 0, 0), (ax[0] * 0.25, ax[1] * 0.25, ax[2] * 0.25)],
                             col, 1.5, 0))
    ents.append(ent("label", "gimbal_link", texts=[{
        "pose": _pose(0, 0, 0.22),
        "billboard": True,
        "font_size": 13,
        "scale_invariant": True,
        "color": _color(1.0, 1.0, 1.0, 1.0),
        "text": "%s  yaw %+.1f°  pitch %+.1f°  弹速 %.1f" % (
            f.get("mode_str", "?"), f.get("yaw_deg", 0.0),
            f.get("pitch_deg", 0.0), f.get("bullet_speed", 0.0)),
    }]))
    return {"deletions": [], "entities": ents}


# =============================================================================
# 电控帧 → Foxglove 通道
# =============================================================================
# (JSON 字段, topic)：都是标量通道（消息体 {"data": 值}），Plot 里写 <topic>.data
SCALARS = (
    ("mode", "/elec/mode"),
    ("yaw_deg", "/elec/yaw_deg"),
    ("pitch_deg", "/elec/pitch_deg"),
    ("yaw", "/elec/yaw"),
    ("pitch", "/elec/pitch"),
    ("yaw_vel", "/elec/yaw_vel"),
    ("pitch_vel", "/elec/pitch_vel"),
    ("qw", "/elec/qw"),
    ("qx", "/elec/qx"),
    ("qy", "/elec/qy"),
    ("qz", "/elec/qz"),
    ("q_norm", "/elec/q_norm"),
    ("bullet_speed", "/elec/bullet_speed"),
    ("bullet_count", "/elec/bullet_count"),
    ("rx_hz", "/elec/rx_hz"),
    ("dt_ms", "/elec/dt_ms"),
)


class ElecBridge:
    """一帧电控上报 → 一组带「本地收帧时间戳」的 Foxglove 消息。"""

    def __init__(self, hub):
        self.hub = hub
        self.frames = 0
        self.last_ts_ns = None
        self.last_dt_ms = 0.0
        self.arrivals = collections.deque()
        self.rx_hz = 0.0
        self.last_frame = None
        # 预注册通道：客户端先连上时 advertise 里也能看到全部话题
        for _, t in SCALARS:
            hub.ensure(t)
        for t in ("/elec/frames", "/elec/age_ms", "/elec/link", "/elec/aim"):
            hub.ensure(t)
        hub.ensure("/elec/raw", "", None)
        hub.ensure("/elec/status", "", None)
        hub.ensure("/elec/scene", "foxglove.SceneUpdate", None)
        hub.ensure("/tf", "foxglove.FrameTransform", None)

    def on_frame(self, f, ts_ns=None):
        """f 是 decode_gimbal 的输出；ts_ns 是**收到这一帧时本地记的时间戳**。"""
        if ts_ns is None:
            ts_ns = time.time_ns()
        # ---- 本地收帧时间戳（帧定义里没有时间字段；不改帧，就在这记）
        if self.last_ts_ns is not None:
            self.last_dt_ms = (ts_ns - self.last_ts_ns) / 1e6
        else:
            self.last_dt_ms = 0.0
        self.last_ts_ns = ts_ns
        self.frames += 1
        self.arrivals.append(ts_ns)
        cutoff = ts_ns - 2_000_000_000
        while self.arrivals and self.arrivals[0] < cutoff:
            self.arrivals.popleft()
        if len(self.arrivals) >= 2:
            span = (self.arrivals[-1] - self.arrivals[0]) / 1e9
            if span > 0.05:
                self.rx_hz = (len(self.arrivals) - 1) / span
        else:
            self.rx_hz = 0.0
        self.last_frame = f

        qw, qx, qy, qz = f["q"]
        row = {
            "mode": f["mode"],
            "yaw": f["yaw"], "yaw_deg": f["yaw_deg"], "yaw_vel": f["yaw_vel"],
            "pitch": f["pitch"], "pitch_deg": f["pitch_deg"], "pitch_vel": f["pitch_vel"],
            "qw": qw, "qx": qx, "qy": qy, "qz": qz, "q_norm": f["q_norm"],
            "bullet_speed": f["bullet_speed"], "bullet_count": f["bullet_count"],
            "rx_hz": self.rx_hz, "dt_ms": self.last_dt_ms,
        }
        hub = self.hub
        # 所有派生消息都用同一个收帧 ts_ns 作消息时间戳 → Foxglove x 轴时间跟着真实时间走
        for key, topic in SCALARS:
            hub.push(topic, row[key], ts_ns)
        hub.push("/elec/frames", self.frames, ts_ns)
        hub.push("/elec/aim", f["mode"] == 1, ts_ns)

        raw = dict(row)
        raw.update({
            "ts_ns": ts_ns,
            "ts": ts_ns / 1e9,
            "frame_no": self.frames,
            "mode_str": f["mode_str"],
            "q": [qw, qx, qy, qz],
        })
        hub.publish("/elec/raw", raw, ts_ns=ts_ns)

        # ---- TF world → gimbal_link（旋转 = 电控上报的四元数 q，归一化后发）
        n = math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz)
        if n > 1e-6:
            hub.publish("/tf", {
                "timestamp": {"sec": int(ts_ns // 1_000_000_000),
                              "nsec": int(ts_ns % 1_000_000_000)},
                "parent_frame_id": "world",
                "child_frame_id": "gimbal_link",
                "translation": {"x": 0.0, "y": 0.0, "z": 0.0},
                "rotation": {"x": qx / n, "y": qy / n, "z": qz / n, "w": qw / n},
            }, ts_ns=ts_ns, schema_name="foxglove.FrameTransform")
        hub.publish("/elec/scene", build_scene(f, ts_ns), ts_ns=ts_ns,
                    schema_name="foxglove.SceneUpdate")
        return raw

    def tick(self, now_ns=None):
        """链路状态：即使没有新帧也按「现在」更新 age/link（断流后界面不会假装在线）。"""
        if now_ns is None:
            now_ns = time.time_ns()
        if self.last_ts_ns is None:
            age_ms, link = -1.0, False
        else:
            age_ms = (now_ns - self.last_ts_ns) / 1e6
            link = age_ms < 500.0
        hub = self.hub
        hub.push("/elec/age_ms", age_ms, now_ns)
        hub.push("/elec/link", link, now_ns)
        hub.publish("/elec/status", {
            "ts_ns": now_ns,
            "ts": now_ns / 1e9,
            "link": link,
            "age_ms": age_ms,
            "rx_hz": self.rx_hz,
            "frames": self.frames,
            "dt_ms": self.last_dt_ms,
            "mode_str": self.last_frame["mode_str"] if self.last_frame else "",
        }, ts_ns=now_ns)


# =============================================================================
# 模拟 / 回放
# =============================================================================
def sim_frame_bytes(t):
    """按时间造一帧 43B 上报（用 encode_gimbal 组帧，再喂给真 Parser 解析）。"""
    yaw = 0.35 * math.sin(0.7 * t)
    pitch = 0.12 * math.sin(1.3 * t)
    yaw_vel = 0.35 * 0.7 * math.cos(0.7 * t)
    pitch_vel = 0.12 * 1.3 * math.cos(1.3 * t)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    # q = qz(yaw) * qy(pitch)，顺序 (w, x, y, z)
    q = (cy * cp, -sy * sp, cy * sp, cp * sy)
    return ep.encode_gimbal(1, q, yaw, yaw_vel, pitch, pitch_vel, 22.0, int(t) % 65536)


# =============================================================================
# 自检（不需要硬件 / Foxglove）
# =============================================================================
class _CaptureHub:
    def __init__(self):
        self.events = []
        self.channels = {}

    def ensure(self, topic, schema_name="", schema_obj=None):
        self.channels.setdefault(topic, schema_name)

    def publish(self, topic, payload, ts_ns=None, schema_name="", schema_obj=None):
        self.events.append((topic, payload, ts_ns))

    def push(self, topic, value, ts_ns=None):
        self.publish(topic, {"data": value}, ts_ns)


def selftest():
    fails = []

    def chk(cond, msg):
        print(("  [OK] " if cond else "  [!!] ") + msg)
        if not cond:
            fails.append(msg)

    print("1) 协议帧未改动：encode_gimbal → elec_protocol.Parser 解 43B 上报")
    raw = sim_frame_bytes(0.0)
    frames = ep.Parser().feed(raw, "up")
    chk(len(raw) == 43 and len(frames) == 1, "43 B 帧经 Parser 解出 1 帧")
    f0 = frames[0]
    chk(f0["mode"] == 1 and abs(f0["yaw"]) < 1e-6 and abs(f0["pitch"]) < 1e-6,
        "mode/yaw/pitch 与编码一致")

    print("2) 本地收帧时间戳：每次收帧记 ts，所有派生消息都用它")
    hub = _CaptureHub()
    br = ElecBridge(hub)
    t1 = 1_700_000_000_000_000_000
    t2 = t1 + 100_000_000          # 100 ms 后第二帧
    hub.events.clear()
    br.on_frame(f0, t1)
    ev1 = list(hub.events)
    bad = [t for t, _p, x in ev1 if x != t1]
    chk(len(ev1) > 20 and not bad,
        "第 1 帧发出 %d 条消息，时间戳全部 = 收帧 ts（不一致 %d 条）" % (len(ev1), len(bad)))
    topics = {t for t, _p, _x in ev1}
    chk({"/elec/yaw_deg", "/elec/raw", "/tf", "/elec/scene", "/elec/aim"} <= topics,
        "关键通道齐全（yaw_deg/raw/tf/scene/aim）")
    raw_msg = [p for t, p, _x in ev1 if t == "/elec/raw"][0]
    chk(raw_msg["ts_ns"] == t1 and raw_msg["frame_no"] == 1, "/elec/raw 带 ts_ns 与帧号")
    tf_msg = [p for t, p, _x in ev1 if t == "/tf"][0]
    chk(tf_msg["parent_frame_id"] == "world" and tf_msg["child_frame_id"] == "gimbal_link"
        and tf_msg["rotation"]["w"] == 1.0, "/tf world→gimbal_link 旋转 = 四元数 q")
    sc = [p for t, p, _x in ev1 if t == "/elec/scene"][0]
    ids = {e["id"] for e in sc["entities"]}
    chk({"ground_grid", "body", "barrel", "axis_X", "label"} <= ids,
        "/elec/scene 含地面/本体/枪管/三轴/标签（%d 个实体）" % len(ids))

    hub.events.clear()
    br.on_frame(f0, t2)
    chk(abs(br.last_dt_ms - 100.0) < 1e-6 and abs(br.rx_hz - 10.0) < 1e-6,
        "dt_ms=%.1f ms、rx_hz=%.1f Hz 由本地时间戳算出" % (br.last_dt_ms, br.rx_hz))

    print("3) 链路状态 tick：按「现在」打时间戳，断流 500 ms 后 link=False")
    hub.events.clear()
    br.tick(t2 + 200_000_000)
    ev = dict((t, p.get("data") if isinstance(p, dict) and "data" in p else p)
              for t, p, _x in hub.events)
    chk(ev["/elec/link"] is True and abs(ev["/elec/age_ms"] - 200.0) < 1e-6,
        "200 ms 内有帧 → link=True, age=200 ms")
    hub.events.clear()
    br.tick(t2 + 900_000_000)
    ev = dict((t, p.get("data") if isinstance(p, dict) and "data" in p else p)
              for t, p, _x in hub.events)
    chk(ev["/elec/link"] is False and abs(ev["/elec/age_ms"] - 900.0) < 1e-6,
        "900 ms 无新帧 → link=False, age=900 ms")
    ts_ok = all(x == t2 + 900_000_000 for _t, _p, x in hub.events)
    chk(ts_ok, "tick 消息时间戳 = 当前时刻（x 轴继续走）")

    print("4) 模拟数据可被真 Parser 连续解析")
    p = ep.Parser()
    n = len(p.feed(b"".join(sim_frame_bytes(i * 0.1) for i in range(5)), "up"))
    chk(n == 5, "5 帧模拟字节流全部解出")

    print("自检%s" % ("通过" if not fails else "失败: %s" % fails))
    return 0 if not fails else 1


# =============================================================================
# 主程序
# =============================================================================
def main(argv=None):
    ap = argparse.ArgumentParser(description="功能11：电控上报 43B 帧 → Foxglove（本地收帧时间戳）")
    ap.add_argument("--port", default="", help="串口设备（默认 /dev/gimbal）")
    ap.add_argument("--baud", type=int, default=115200, help="波特率（默认 115200）")
    ap.add_argument("--host", default="127.0.0.1", help="WebSocket 监听地址（默认 127.0.0.1）")
    ap.add_argument("--ws-port", type=int, default=8765, help="Foxglove WS 端口（默认 8765）")
    ap.add_argument("--sim", action="store_true", help="不连串口：模拟电控上报（走同一个 Parser）")
    ap.add_argument("--sim-hz", type=float, default=10.0, help="模拟/回放帧率（默认 10Hz）")
    ap.add_argument("--replay", default="", metavar="FILE", help="回放原始字节流文件（按 --sim-hz）")
    ap.add_argument("--record", default="", metavar="FILE",
                    help="把每帧 + 本地时间戳追加写成 JSONL")
    ap.add_argument("--duration", type=float, default=0.0, help="运行秒数（0=一直跑）")
    ap.add_argument("--verbose", action="store_true")
    ap.add_argument("--selftest", action="store_true", help="无硬件自检")
    args = ap.parse_args(argv)

    global VERBOSE
    VERBOSE = args.verbose

    if args.selftest:
        return selftest()

    hub = f7.Hub()
    bridge = ElecBridge(hub)
    try:
        ws = f7.WsServer(hub, args.host, args.ws_port)
    except OSError as e:
        log("绑定 %s:%d 失败: %s（端口被占？换 --ws-port 8766）" % (args.host, args.ws_port, e))
        return 1
    log("Foxglove 打开 ws://%s:%d" % (args.host, ws.port))
    log("Layouts → Import from file → %s" % os.path.join(HERE, "layout.json"))

    rec = open(args.record, "a", encoding="utf-8") if args.record else None
    parser = ep.Parser()
    ser = None
    replay_frames = []
    replay_i = 0
    t0 = time.time()
    deadline = t0 + args.duration if args.duration > 0 else None
    sim_period = 1.0 / max(1e-3, args.sim_hz)
    next_emit = t0
    next_tick = 0.0
    last_print = 0.0

    def emit(f, ts_ns):
        out = bridge.on_frame(f, ts_ns)
        if rec is not None:
            rec.write(json.dumps(out, ensure_ascii=False) + "\n")
            rec.flush()

    try:
        if args.replay:
            with open(args.replay, "rb") as fh:
                replay_frames = ep.Parser().feed(fh.read(), "up")
            if not replay_frames:
                log("回放文件里没解出 43B 上报帧: %s" % args.replay)
                return 1
            log("回放 %s：%d 帧，按 %.1f Hz 重放（每帧时间戳 = 本地发出时刻）"
                % (args.replay, len(replay_frames), args.sim_hz))
        elif args.sim:
            log("模拟模式：%.1f Hz 电控上报（encode_gimbal → Parser → Foxglove）" % args.sim_hz)
        else:
            port = args.port
            if not port and os.path.exists("/dev/gimbal"):
                port = "/dev/gimbal"
            if not port:
                log("没有指定串口且 /dev/gimbal 不存在；用 --port 指定，或 --sim 模拟")
                return 1
            ser = SerialPort(port, args.baud)
            log("只读监听 %s @ %d 8N1（不向下位机写任何字节）" % (port, args.baud))

        while True:
            now = time.time()
            if deadline is not None and now >= deadline:
                break
            ws.poll(0.005)

            if args.sim:
                now = time.time()
                while now >= next_emit:
                    raw = sim_frame_bytes(next_emit - t0)
                    for f in parser.feed(raw, "up"):
                        emit(f, time.time_ns())
                    next_emit += sim_period
            elif args.replay:
                if now >= next_emit:
                    emit(replay_frames[replay_i % len(replay_frames)], time.time_ns())
                    replay_i += 1
                    next_emit = now + sim_period
            else:
                chunk = ser.read(4096)
                if chunk:
                    # 收到字节的本地时刻；这一批解出的帧都用它作收帧时间戳
                    recv_ns = time.time_ns()
                    for f in parser.feed(chunk, "up"):
                        emit(f, recv_ns)

            now = time.time()
            if now >= next_tick:
                next_tick = now + 0.2
                bridge.tick()
            if args.verbose and now - last_print >= 2.0 and bridge.frames:
                last_print = now
                lf = bridge.last_frame or {}
                log("帧 %d  %s  yaw=%+.2f° pitch=%+.2f°  弹速=%.1f  |q|=%.5f  %.1f Hz"
                    % (bridge.frames, lf.get("mode_str", "?"), lf.get("yaw_deg", 0.0),
                       lf.get("pitch_deg", 0.0), lf.get("bullet_speed", 0.0),
                       lf.get("q_norm", 0.0), bridge.rx_hz))
    except KeyboardInterrupt:
        pass
    finally:
        if ser is not None:
            ser.close()
        if rec is not None:
            rec.close()
        log("退出，共处理 %d 帧（每帧一个本地时间戳）" % bridge.frames)
    return 0


if __name__ == "__main__":
    sys.exit(main())
