#!/usr/bin/python3
"""功能3 可视化服务：把 C++ 程序的 plotter 数据直接变成 Foxglove WebSocket。

背景（为什么不能复用 foxglove_bridge）
    auto_aim_debug_mpc 内部用 tools::Plotter 把 JSON 发到 UDP 127.0.0.1:9870，
    端口在 tools/plotter.hpp 里是默认参数，源码不改就动不了。
    ROS 版链路是  plotter → plotter_bridge.py → ROS2 话题 → foxglove_bridge → Foxglove，
    本文件把中间两跳合成一跳：自己讲 Foxglove WebSocket 协议，零 ROS 依赖。

四路数据（都在本进程里汇聚，互相独立，缺哪路哪路不出数）
    UDP 9870   ← tools::Plotter（云台 / 目标 / 指令 / 开火，约 100Hz）
    UDP 9871   ← gimbal_tap.py 的原始帧统计（可选，只有 --tap 启动时才有）
    yaml 配置  ← 相机参数，1Hz 重复发布（静态量，不重复发 Foxglove 画不出线）
    X11 窗口   ← C++ 的 cv::imshow("reprojection") 画面，抓成 JPEG

通道命名
    /plotter/<key>   C++ plot 的原始键，外加 deg 换算与跟随误差
    /gimbal/<key>    串口链路：上下行角度、角速度、模式、弹速、CRC 统计
    /camera/<key>    相机实现、曝光、增益、内参、畸变、采集帧率
    /debug/image     foxglove.CompressedImage（JPEG），Image 面板直接能显示

用法
    ./start.sh                      # 推荐，由 start.sh 负责端口与进程编排
    python3 foxglove_cpp.py --config configs/sentry.yaml
    python3 foxglove_cpp.py --selftest          # 没有硬件时验证协议与布局

注意
    9870 是 tools/plotter.hpp 里写死的，被别的进程占用时本程序无法接管，
    只能先停掉占用者；ws 端口与 9871 可以顺延或改。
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
import subprocess
import sys
import threading
import time

GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
SUBPROTOCOL = "foxglove.websocket.v1"
RAD2DEG = 57.29577951308232

VERBOSE = False


def log(*a):
    print("[cpp]", *a, flush=True)


def vlog(*a):
    if VERBOSE:
        print("[cpp]", *a, flush=True)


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


# ---------------------------------------------------------------- 频道
class Channel:
    __slots__ = ("id", "topic", "schema_name", "schema_b64", "schema_enc")

    def __init__(self, cid, topic, schema_name="", schema_obj=None):
        self.id = cid
        self.topic = topic
        self.schema_name = schema_name
        self.schema_b64 = ""
        self.schema_enc = ""
        if schema_obj is not None:
            self.schema_b64 = base64.b64encode(
                json.dumps(schema_obj, separators=(",", ":")).encode()).decode()
            self.schema_enc = "jsonschema"

    def wire(self):
        w = {"id": self.id, "topic": self.topic, "encoding": "json",
             "schemaName": self.schema_name, "schema": self.schema_b64}
        if self.schema_enc:
            w["schemaEncoding"] = self.schema_enc
        return w


COMPRESSED_IMAGE_SCHEMA = {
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


class Client:
    def __init__(self, sock, addr):
        self.sock = sock
        self.addr = addr
        self.inbuf = b""
        self.subs = {}          # subId -> channelId
        self.alive = True
        self.frag_op = None
        self.frag_buf = b""
        self.dropped = 0

    def send_text(self, obj):
        self._send(ws_encode(0x1, json.dumps(obj, separators=(",", ":")).encode()))

    def send_binary(self, data):
        self._send(ws_encode(0x2, data))

    def _send(self, data):
        if not self.alive:
            return
        try:
            # 非阻塞发送：慢客户端只会丢掉自己的帧，不会把整个循环拖住
            self.sock.send(data)
        except (BlockingIOError, InterruptedError):
            self.dropped += 1
        except OSError:
            self.alive = False

    def feed(self, chunk, on_text):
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
                self.frag_op, self.frag_buf = opcode, payload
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


class Hub:
    """频道注册表 + 广播。频道可随数据动态新增，新增时补发 advertise。"""

    def __init__(self):
        self.channels = {}      # topic -> Channel
        self.by_id = {}         # id -> Channel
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
        vlog("新频道", topic, "id=", ch.id)
        return ch

    # ---- 建帧与发送
    def publish(self, topic, payload, ts_ns=None, schema_name="", schema_obj=None):
        ch = self.ensure(topic, schema_name, schema_obj)
        if not self.clients:
            return
        if ts_ns is None:
            ts_ns = time.time_ns()
        body = json.dumps(payload, separators=(",", ":")).encode()
        head = b"\x01"
        ts = struct.pack("<Q", ts_ns)
        for c in self.clients:
            if not c.alive or not c.subs:
                continue
            for sid, cid in c.subs.items():
                if cid == ch.id:
                    c.send_binary(head + struct.pack("<I", sid) + ts + body)

    def push(self, topic, value, ts_ns=None):
        self.publish(topic, {"data": value}, ts_ns)

    def push_image(self, jpeg, frame_id="reprojection", ts_ns=None):
        ts_ns = ts_ns or time.time_ns()
        self.publish(
            "/debug/image",
            {"timestamp": {"sec": ts_ns // 1_000_000_000, "nsec": ts_ns % 1_000_000_000},
             "frame_id": frame_id,
             "format": "jpeg",
             "data": base64.b64encode(jpeg).decode()},
            ts_ns=ts_ns,
            schema_name="foxglove.CompressedImage",
            schema_obj=COMPRESSED_IMAGE_SCHEMA,
        )


# ---------------------------------------------------------------- WS 服务端
class WsServer:
    def __init__(self, hub, host, port):
        self.hub = hub
        self.lsock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.lsock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.lsock.bind((host, port))
        self.lsock.listen(8)
        self.lsock.setblocking(False)
        hub.lsock = self.lsock
        self.host, self.port = host, port
        log(f"Foxglove WebSocket 监听 ws://{host}:{port}")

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
            self.hub.clients.append(c)
            self._server_info(c)
            log(f"+ 客户端 {addr[0]}:{addr[1]}（共 {len(self.hub.clients)} 个）")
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
        accept = base64.b64encode(hashlib.sha1((key + GUID).encode()).digest()).decode()
        proto = headers.get("sec-websocket-protocol", "")
        resp = ["HTTP/1.1 101 Switching Protocols",
                "Upgrade: websocket",
                "Connection: Upgrade",
                f"Sec-WebSocket-Accept: {accept}"]
        # 不回显子协议，Foxglove 会直接拒绝连接，且不给任何提示
        if SUBPROTOCOL in proto:
            resp.append(f"Sec-WebSocket-Protocol: {SUBPROTOCOL}")
        resp += ["", ""]
        csock.sendall("\r\n".join(resp).encode())
        return True

    def _server_info(self, c):
        c.send_text({"op": "serverInfo", "name": "sp_vision_25-cpp-nows",
                     "capabilities": ["time"], "supportedEncodings": ["json"]})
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
            for sub in msg.get("subscriptions", []):
                sid, cid = sub.get("id"), sub.get("channelId")
                if isinstance(sid, int) and isinstance(cid, int):
                    c.subs[sid] = cid
            log(f"  {c.addr[0]} 已订阅 {len(c.subs)} 路")
        elif op == "unsubscribe":
            for sid in msg.get("subscriptionIds", []):
                c.subs.pop(sid, None)
        elif op == "getParameters":
            # 不回空表的话 Foxglove 参数面板会一直转圈
            c.send_text({"op": "parameters", "id": msg.get("id"), "parameters": []})
        elif op == "time":
            c.send_text({"op": "time", "id": msg.get("id"), "now": time.time_ns() / 1e9})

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
            else:
                for c in self.hub.clients:
                    if c.sock is s and c.alive:
                        try:
                            chunk = c.sock.recv(65536)
                        except (BlockingIOError, InterruptedError):
                            break
                        except OSError:
                            c.close()
                            break
                        if not chunk:
                            c.close()
                        else:
                            c.feed(chunk, self.on_text)
                        break
        before = len(self.hub.clients)
        self.hub.clients = [c for c in self.hub.clients if c.alive]
        if len(self.hub.clients) < before:
            log(f"- 客户端断开，剩 {len(self.hub.clients)} 个")

    def close(self):
        for c in list(self.hub.clients):
            c.close()
        try:
            self.lsock.close()
        except OSError:
            pass


# ---------------------------------------------------------------- UDP 接收
def flatten(obj, prefix=""):
    """嵌套 dict 拍平：{"roi":{"x":1}} -> {"roi.x":1}。列表保持原样。"""
    out = {}
    if isinstance(obj, dict):
        for k, v in obj.items():
            key = f"{prefix}.{k}" if prefix else str(k)
            if isinstance(v, dict):
                out.update(flatten(v, key))
            else:
                out[key] = v
    return out


class UdpIn(threading.Thread):
    """收一路 UDP JSON（C++ 的 plotter 或 tap 的统计），按前缀发到 Foxglove。"""

    def __init__(self, hub, port, prefix, on_values=None, name="udp"):
        super().__init__(daemon=True)
        self.hub, self.port, self.prefix = hub, port, prefix
        self.on_values = on_values
        self.name_ = name
        self.stop = False
        self.packets = 0
        self.bad = 0
        self.last_ts = 0.0
        self.sock = None

    def open(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            s.bind(("0.0.0.0", self.port))
        except OSError as e:
            s.close()
            raise SystemExit(
                f"[cpp] UDP {self.port} 绑定失败：{e}\n"
                f"      9870 是 tools/plotter.hpp 里写死的端口，被占用就没法接管，"
                f"请先停掉占用者（./stop.sh 或 pkill -f plotter_bridge）")
        s.settimeout(0.2)
        self.sock = s
        log(f"UDP {self.port} 已绑定 → 前缀 {self.prefix}")
        return self

    def run(self):
        while not self.stop:
            try:
                data, _ = self.sock.recvfrom(65535)
            except socket.timeout:
                continue
            except OSError:
                break
            now = time.time()
            try:
                obj = json.loads(data)
            except ValueError:
                self.bad += 1
                continue
            if not isinstance(obj, dict):
                self.bad += 1
                continue
            self.packets += 1
            self.last_ts = now
            ts_ns = int(now * 1e9)
            for k, v in flatten(obj).items():
                if isinstance(v, bool) or isinstance(v, (int, float)):
                    self.hub.push(f"{self.prefix}/{k}", v, ts_ns)
                elif isinstance(v, str):
                    self.hub.push(f"{self.prefix}/{k}", v, ts_ns)
            if self.on_values:
                self.on_values(obj, ts_ns)

    def close(self):
        self.stop = True
        if self.sock:
            try:
                self.sock.close()
            except OSError:
                pass


# ---------------------------------------------------------------- 派生量
class Deriver:
    """/plotter 收数后顺手算出：度、跟随误差、链路速率、以及 /gimbal 的兜底量。

    为什么要在 Python 里换算：auto_aim_debug_mpc 里 gimbal_yaw / target_yaw / plan_yaw
    都是弧度（源码没有乘 57.3，只有 mt_* 版本才乘），直接画在 Foxglove 上量级不对。
    """

    def __init__(self, hub):
        self.hub = hub
        self.pkt = 0
        self.pkt_win = 0
        self.t_win = time.time()
        self.last_ts = 0.0
        self.have_tap = False
        self.last_g = {}
        self.hz = 0.0
        self.gap_ms = 0.0

    def on_plotter(self, obj, ts_ns):
        self.pkt += 1
        self.pkt_win += 1
        self.last_ts = time.time()
        g = obj
        deg = {}
        for src, dst in (("gimbal_yaw", "gimbal_yaw_deg"),
                         ("gimbal_pitch", "gimbal_pitch_deg"),
                         ("target_yaw", "target_yaw_deg"),
                         ("target_pitch", "target_pitch_deg"),
                         ("plan_yaw", "plan_yaw_deg"),
                         ("plan_pitch", "plan_pitch_deg")):
            if isinstance(g.get(src), (int, float)):
                deg[dst] = round(g[src] * RAD2DEG, 4)
        for k, v in deg.items():
            self.hub.push(f"/plotter/{k}", v, ts_ns)
        # 跟随误差：下行指令 - 上行实际（度），就是串口往返 + 机械响应
        if "plan_yaw_deg" in deg and "gimbal_yaw_deg" in deg:
            self.hub.push("/gimbal/follow_err_yaw", round(deg["plan_yaw_deg"] - deg["gimbal_yaw_deg"], 4), ts_ns)
        if "plan_pitch_deg" in deg and "gimbal_pitch_deg" in deg:
            self.hub.push("/gimbal/follow_err_pitch", round(deg["plan_pitch_deg"] - deg["gimbal_pitch_deg"], 4), ts_ns)

        # ---- /gimbal 兜底：没开 --tap 时用 plotter 的量填上行/下行，布局不至于全空
        up = {}
        if not self.have_tap:
            if "gimbal_yaw_deg" in deg:
                up["up_yaw_deg"] = deg["gimbal_yaw_deg"]
            if "gimbal_pitch_deg" in deg:
                up["up_pitch_deg"] = deg["gimbal_pitch_deg"]
            if isinstance(g.get("gimbal_yaw_vel"), (int, float)):
                up["up_yaw_vel"] = g["gimbal_yaw_vel"]
            if isinstance(g.get("gimbal_pitch_vel"), (int, float)):
                up["up_pitch_vel"] = g["gimbal_pitch_vel"]
            up["up_source"] = 1          # 1 = plotter 推导，2 = 原始帧
        if "plan_yaw_deg" in deg:
            up["dn_yaw_deg"] = deg["plan_yaw_deg"]
        if "plan_pitch_deg" in deg:
            up["dn_pitch_deg"] = deg["plan_pitch_deg"]
        if isinstance(g.get("plan_yaw_vel"), (int, float)):
            up["dn_yaw_vel"] = g["plan_yaw_vel"]
        if isinstance(g.get("plan_pitch_vel"), (int, float)):
            up["dn_pitch_vel"] = g["plan_pitch_vel"]
        if isinstance(g.get("fire"), (int, float)):
            up["dn_fire"] = int(g["fire"])
        for k, v in up.items():
            self.hub.push(f"/gimbal/{k}", v, ts_ns)

    def on_tap(self, obj, ts_ns):
        self.have_tap = True
        self.hub.push("/gimbal/up_source", 2, ts_ns)

    def tick(self):
        now = time.time()
        dt = now - self.t_win
        if dt >= 1.0:
            self.hz = self.pkt_win / dt
            self.pkt_win = 0
            self.t_win = now
            self.hub.push("/plotter/link_hz", round(self.hz, 2))
            self.hub.push("/gimbal/link_hz", round(self.hz, 2))
        if self.last_ts:
            gap = (now - self.last_ts) * 1000.0
            self.gap_ms = gap
            self.hub.push("/gimbal/link_gap_ms", round(gap, 1))
            self.hub.push("/gimbal/link_stale", 1 if gap > 500 else 0)
        else:
            self.hub.push("/gimbal/link_stale", 1)


# ---------------------------------------------------------------- 相机参数
CAMERA_KEYS = [
    "camera_name", "vid_pid", "exposure_ms", "gain", "gamma",
    "image_width", "image_height", "fov_h", "fov_v", "new_fov_h", "new_fov_v",
    "usb_frame_rate", "usb_exposure", "usb_gain", "usb_gamma", "use_roi",
]


def load_camera_info(path):
    """只取相机相关键，发布成 /camera/*。解析失败返回 ({}, 错误说明)。"""
    try:
        import yaml
    except ImportError:
        return {}, "缺少 PyYAML，相机面板只有运行期字段"
    try:
        with open(path, "r", encoding="utf-8") as f:
            cfg = yaml.safe_load(f) or {}
    except FileNotFoundError:
        return {}, f"配置文件不存在: {path}"
    except Exception as e:                                    # noqa: BLE001
        return {}, f"配置文件解析失败: {e}"

    out = {}
    for k in CAMERA_KEYS:
        if isinstance(cfg.get(k), (int, float, str)):
            out[k] = cfg[k]
    out["use_roi_i"] = 1 if cfg.get("use_roi") else 0

    roi = cfg.get("roi") or {}
    if isinstance(roi, dict):
        for k in ("x", "y", "width", "height"):
            if isinstance(roi.get(k), (int, float)):
                out[f"roi_{k}"] = roi[k]

    cm = cfg.get("camera_matrix") or []
    if isinstance(cm, list) and len(cm) >= 9:
        out["cam_fx"], out["cam_cx"] = cm[0], cm[2]
        out["cam_fy"], out["cam_cy"] = cm[4], cm[5]
    dc = cfg.get("distort_coeffs") or []
    if isinstance(dc, list):
        for i, n in enumerate(("k1", "k2", "p1", "p2", "k3")):
            if i < len(dc) and isinstance(dc[i], (int, float)):
                out[n] = dc[i]
    return out, ""


class CameraFeed(threading.Thread):
    """静态参数 1Hz 重复发；运行期字段（帧率/图像大小）由抓图线程更新。"""

    def __init__(self, hub, info, err=""):
        super().__init__(daemon=True)
        self.hub, self.info, self.err = hub, info, err
        self.runtime = {"image_fps": 0.0, "image_kb": 0.0, "image_ok": 0,
                        "image_w": 0, "image_h": 0}
        self.stop = False

    def run(self):
        while not self.stop:
            for k, v in self.info.items():
                self.hub.push(f"/camera/{k}", v)
            for k, v in self.runtime.items():
                self.hub.push(f"/camera/{k}", v)
            if self.err:
                self.hub.push("/camera/diag", self.err)
            time.sleep(1.0)

    def set_runtime(self, **kw):
        self.runtime.update(kw)


# ---------------------------------------------------------------- 图像抓取
class WinGrabber(threading.Thread):
    """抓 C++ 的 cv::imshow 窗口（默认 reprojection），XWD 取像素，PIL 转 JPEG。

    为什么不用 ffmpeg x11grab：本机 ffmpeg 因 libavutil 版本错配直接崩
    （undefined symbol: av_opt_child_class_iterate），xwd 反而干净。
    为什么不用 xwd -root：root 窗口在这个 X 上会报 BadColor（无 colormap），
    抓具体窗口 id 才正常。
    """

    def __init__(self, hub, cam, window="reprojection", fps=10, quality=80):
        super().__init__(daemon=True)
        self.hub, self.cam = hub, cam
        self.window, self.fps, self.quality = window, fps, quality
        self.stop = False
        self.fail = 0
        self.wid = None
        self.last_warn = 0.0
        self.frames = 0

    def find_window(self):
        try:
            r = subprocess.run(["xwininfo", "-name", self.window],
                               capture_output=True, timeout=3)
        except (OSError, subprocess.SubprocessError):
            return None
        if r.returncode != 0:
            return None
        for line in r.stdout.decode("latin-1", "replace").splitlines():
            # 实际输出是 `xwininfo: Window id: 0x4000015 "reprojection"`，
            # 行首有 "xwininfo: " 前缀，不能直接判断 startswith("Window id:")
            if "Window id:" in line:
                return line.split("Window id:", 1)[1].split()[0]
        return None

    def grab(self):
        try:
            r = subprocess.run(["xwd", "-id", self.wid, "-silent"],
                               capture_output=True, timeout=3)
        except (OSError, subprocess.SubprocessError):
            return None
        return r.stdout if r.returncode == 0 and len(r.stdout) > 100 else None

    def run(self):
        try:
            from PIL import Image
        except ImportError:
            log("没有 PIL，图像面板停用（pip install pillow 可恢复）")
            return
        import io
        period = 1.0 / max(1, self.fps)
        t_prev = 0.0
        fps_ema = 0.0
        while not self.stop:
            t0 = time.time()
            if not self.wid:
                self.wid = self.find_window()
                if not self.wid:
                    self.cam.set_runtime(image_ok=0)
                    if t0 - self.last_warn > 5:
                        log(f"没找到窗口 {self.window!r}（C++ 启动后 cv::imshow 才会创建）")
                        self.last_warn = t0
                    time.sleep(1.0)
                    continue
                log(f"抓取窗口 {self.window!r} id={self.wid}")
            raw = self.grab()
            if not raw:
                self.wid = None
                self.fail += 1
                continue
            try:
                img = self.xwd_to_image(raw, Image)
            except Exception:                                  # noqa: BLE001
                self.wid = None
                continue
            if img is None:
                self.wid = None
                continue
            buf = io.BytesIO()
            img.save(buf, format="JPEG", quality=self.quality)
            jpeg = buf.getvalue()
            self.hub.push_image(jpeg, self.window)
            self.frames += 1
            now = time.time()
            if t_prev:
                inst = 1.0 / max(1e-6, now - t_prev)
                fps_ema = inst if fps_ema == 0 else fps_ema * 0.8 + inst * 0.2
            t_prev = now
            self.cam.set_runtime(image_fps=round(fps_ema, 1),
                                 image_kb=round(len(jpeg) / 1024.0, 1),
                                 image_ok=1, image_w=img.width, image_h=img.height)
            rest = period - (time.time() - t0)
            if rest > 0:
                time.sleep(rest)

    @staticmethod
    def xwd_to_image(raw, Image):
        """XWD → PIL.Image。头 100 字节 25 个大端 u32，随后 ncolors*12 字节色表。"""
        if len(raw) < 100:
            return None
        h = struct.unpack(">25I", raw[:100])
        hs, _ver, _fmt, _depth, w, hh = h[0], h[1], h[2], h[3], h[4], h[5]
        bpp, bpl, ncolors = h[11], h[12], h[19]
        if w <= 0 or hh <= 0 or bpl <= 0:
            return None
        off = hs + ncolors * 12
        need = bpl * hh
        px = raw[off:off + need]
        if len(px) < need:
            return None
        bpx = bpl // w
        if bpx == 4:
            mode = "BGRX"
        elif bpx == 3:
            mode = "BGR"
        elif bpx == 2:
            mode = "BGR;16"
        else:
            return None
        if bpl == w * bpx:
            return Image.frombytes("RGB", (w, hh), px, "raw", mode)
        # 行有填充时必须逐行截取，否则整张图会斜切
        rows = b"".join(px[y * bpl: y * bpl + w * bpx] for y in range(hh))
        return Image.frombytes("RGB", (w, hh), rows, "raw", mode)


# ---------------------------------------------------------------- 自检数据源
class SelfTest(threading.Thread):
    """没有硬件时喂合成数据：数值走和真机完全相同的通道与编码。"""

    def __init__(self, hub, cam, plotter_port, tap_port):
        super().__init__(daemon=True)
        self.hub, self.cam = hub, cam
        self.plotter_port, self.tap_port = plotter_port, tap_port
        self.stop = False

    def run(self):
        tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        txg = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        t0 = time.time()
        i = 0
        while not self.stop:
            t = time.time() - t0
            i += 1
            yaw = 0.35 * math.sin(t * 0.8)
            pitch = 0.08 * math.sin(t * 1.3)
            plan = yaw + 0.02 * math.sin(t * 6.0)
            data = {
                "t": t,
                "gimbal_yaw": yaw, "gimbal_yaw_vel": 0.35 * 0.8 * math.cos(t * 0.8),
                "gimbal_pitch": pitch, "gimbal_pitch_vel": 0.08 * 1.3 * math.cos(t * 1.3),
                "target_yaw": yaw + 0.01, "target_pitch": pitch - 0.005,
                "plan_yaw": plan, "plan_yaw_vel": 0.0, "plan_yaw_acc": 0.0,
                "plan_pitch": plan - 0.001, "plan_pitch_vel": 0.0, "plan_pitch_acc": 0.0,
                "fire": 1 if (i % 120) < 12 else 0,
                "fired": 1 if (i % 120) == 0 else 0,
                "target_z": 0.28 + 0.02 * math.sin(t * 0.4),
                "target_vz": 0.008 * math.cos(t * 0.4),
                "w": 1.2,
            }
            try:
                tx.sendto(json.dumps(data).encode(), ("127.0.0.1", self.plotter_port))
            except OSError:
                pass
            g = {
                "mode": 1, "mode_name": "AUTO_AIM",
                "q_w": 1.0, "q_x": 0.0, "q_y": 0.0, "q_z": 0.0,
                "yaw": yaw, "yaw_vel": 0.0, "pitch": pitch, "pitch_vel": 0.0,
                "bullet_speed": 15.6, "bullet_count": 12,
                "quat_yaw_deg": yaw * RAD2DEG, "quat_pitch_deg": pitch * RAD2DEG,
                "rx_hz": 100.0, "rx_crc_err": 0, "rx_head_err": 0,
                "tx_mode": 2, "tx_yaw": plan, "tx_yaw_vel": 0.0, "tx_yaw_acc": 0.0,
                "tx_pitch": plan - 0.001, "tx_pitch_vel": 0.0, "tx_pitch_acc": 0.0,
                "tx_hz": 100.0, "tx_crc_err": 0, "crc_err": 0,
            }
            try:
                txg.sendto(json.dumps(g).encode(), ("127.0.0.1", self.tap_port))
            except OSError:
                pass
            # 合成图像：1280x720 → 640x360 的棋盘 + 十字，模拟 C++ 画过框的画面
            if i % 10 == 0:
                try:
                    from PIL import Image, ImageDraw
                    import io
                    img = Image.new("RGB", (640, 360), (28, 30, 34))
                    d = ImageDraw.Draw(img)
                    for x in range(0, 640, 40):
                        d.line([(x, 0), (x, 360)], fill=(44, 48, 54))
                    for y in range(0, 360, 40):
                        d.line([(0, y), (640, y)], fill=(44, 48, 54))
                    cx = int(320 + 60 * math.sin(t))
                    cy = int(180 + 30 * math.cos(t * 1.3))
                    d.rectangle([cx - 40, cy - 60, cx + 40, cy + 60], outline=(0, 255, 0), width=2)
                    d.line([(cx - 6, cy), (cx + 6, cy)], fill=(255, 40, 40), width=2)
                    d.line([(cx, cy - 6), (cx, cy + 6)], fill=(255, 40, 40), width=2)
                    d.text((10, 8), f"selftest t={t:5.1f}s", fill=(200, 200, 200))
                    buf = io.BytesIO()
                    img.save(buf, format="JPEG", quality=80)
                    self.hub.push_image(buf.getvalue(), "selftest")
                    self.cam.set_runtime(image_fps=10.0, image_kb=round(len(buf.getvalue()) / 1024.0, 1),
                                         image_ok=1, image_w=640, image_h=360)
                except ImportError:
                    pass
            time.sleep(0.01)

    def close(self):
        self.stop = True


# ---------------------------------------------------------------- 主流程
def cpu_cfg_camera_info(path):
    return load_camera_info(path)


def main():
    global VERBOSE
    ap = argparse.ArgumentParser(
        description="C++ plotter → Foxglove WebSocket（不经 ROS）")
    ap.add_argument("--config", default="configs/sentry.yaml", help="用于发布相机参数的 yaml")
    ap.add_argument("--plotter-port", type=int, default=9870, help="C++ plotter 的 UDP 端口（写死，一般不改）")
    ap.add_argument("--tap-port", type=int, default=9871, help="gimbal_tap 的 UDP 端口")
    ap.add_argument("--ws-port", type=int, default=8765, help="Foxglove WebSocket 端口")
    ap.add_argument("--host", default="127.0.0.1", help="WebSocket 绑定地址")
    ap.add_argument("--window", default="reprojection", help="要抓取的 OpenCV 窗口名")
    ap.add_argument("--image-fps", type=int, default=10, help="抓图帧率")
    ap.add_argument("--image-quality", type=int, default=80, help="JPEG 质量")
    ap.add_argument("--no-image", action="store_true", help="不抓图（无 GUI 时）")
    ap.add_argument("--selftest", action="store_true", help="用合成数据自检，不需要硬件")
    ap.add_argument("--duration", type=float, default=0.0, help="跑多少秒后退出，0=一直跑")
    ap.add_argument("--verbose", action="store_true")
    args = ap.parse_args()

    VERBOSE = args.verbose
    hub = Hub()
    deriver = Deriver(hub)

    info, err = cpu_cfg_camera_info(args.config)
    log(f"相机参数来源 {args.config}：{len(info)} 项" + (f"（{err}）" if err else ""))
    cam = CameraFeed(hub, info, err)
    cam.start()

    plotter = UdpIn(hub, args.plotter_port, "/plotter",
                    on_values=deriver.on_plotter, name="plotter").open()
    plotter.start()
    tap = UdpIn(hub, args.tap_port, "/gimbal",
                on_values=deriver.on_tap, name="tap").open()
    tap.start()

    grabber = None
    if not args.no_image and not args.selftest:
        # 先把图像频道建出来，布局里的 Image 面板一进来就有目标
        hub.ensure("/debug/image", "foxglove.CompressedImage", COMPRESSED_IMAGE_SCHEMA)
        grabber = WinGrabber(hub, cam, args.window, args.image_fps, args.image_quality)
        grabber.start()
    if args.selftest:
        hub.ensure("/debug/image", "foxglove.CompressedImage", COMPRESSED_IMAGE_SCHEMA)
        SelfTest(hub, cam, args.plotter_port, args.tap_port).start()
        log("自检模式：合成 plotter / gimbal / 图像数据")

    server = WsServer(hub, args.host, args.ws_port)
    log(f"Foxglove 连接 ws://{args.host}:{args.ws_port}"
        f"    9870←plotter  9871←tap  图像={'关' if args.no_image else args.window}")

    t_end = time.time() + args.duration if args.duration > 0 else None
    # 看门狗：start.sh 用 setsid 起本进程，自成会话组。如果 start.sh 被
    # SIGKILL / 关终端踢掉而 cleanup 没来得及跑，本进程就成了孤儿，于是一直
    # 占着 9870/9871/8765。这里主动发现父进程消失就自己退出。
    # 判据用「ppid 变了」而不是「ppid == 1」：有些环境（含 subreaper 的容器、
    # systemd 用户会话）会把孤儿挂到别的 pid 上，不一定还是 1。
    base_ppid = os.getppid()
    t_ppid = time.time()
    try:
        while True:
            server.poll(0.01)
            deriver.tick()
            if time.time() - t_ppid > 2.0:
                t_ppid = time.time()
                if base_ppid != 1 and os.getppid() != base_ppid:
                    log(f"父进程 {base_ppid} 已退出，自动收尾（避免留下孤儿占用 9870）")
                    break
            if t_end and time.time() >= t_end:
                break
    except KeyboardInterrupt:
        log("收到 Ctrl-C")
    finally:
        for o in (plotter, tap):
            o.close()
        if grabber:
            grabber.stop = True
        cam.stop = True
        server.close()
        log(f"统计: plotter {plotter.packets} 包, tap {tap.packets} 包, "
            f"图像 {grabber.frames if grabber else 0} 帧")
    return 0


if __name__ == "__main__":
    sys.exit(main())
