#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""
tune131_bridge.py —— 功能13.1 实时调参服务（复用 13.1 自己的 foxglove_sentry.py，只打补丁）

在功能13 的 tune13_bridge.py 基础上增加：
  · control.json 的 "yaml" 段：sentry.yaml 里除标定外的参数热覆盖（深合并 / null 清除）
  · /startup 话题：启动项覆盖 → 写 startup_overrides.yaml（下次 start.sh 生效）
  · /tuning/state 附带 yaml 原值、control 覆盖、startup 覆盖与配置文件路径

为什么需要这层薄封装：
  1. 13 的 Bridge 把 control.json 读进内存 self.control 后就不再同步磁盘；如果
     tune.py / 手工编辑改了文件，下一次 WS publish 会把旧内存值合并写回、
     把外部修改覆盖掉。→ 每次 publish 前先从磁盘重读。
  2. C++ 对 bool/string 字段用 j.value()，类型不对会抛 type_error 直接崩进程。
     → 写入前用 tune_schema.sanitize() 校验（不夹紧），未知键丢弃。
  3. 新增 /tuning/state 通道：4Hz 广播磁盘上当前的 control.json + yaml + 配置路径，
     调参页面（tune.html）据此回显「服务端现在真正生效的值」。
  4. 13 原有的 /nav/goal（雷达目标点）、/camera/tune（相机面板）、/tuning 全部保留。

用法（一般由 start.sh 启动）：
  /usr/bin/python3 New_Start/13.1_sentry_usbmax/tune131_bridge.py \
      --ws-port 8765 --control _run/13.1_usbmax/control.json --config _run/13.1_usbmax/sentry.run.yaml
其余参数与 foxglove_sentry.py 完全一致（--lidar/--no-lidar/--nav-port/--selftest...）。
"""

import os
import sys
import threading
import time

import yaml

try:  # 二值化预览可选依赖：没装 cv2/numpy 时只禁用 /camera/binary
    import cv2 as _cv2
    import numpy as _np
except Exception:
    _cv2 = None
    _np = None

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import foxglove_sentry as fs  # noqa: E402  (功能13.1 同目录的桥接)
import tune_schema as ts      # noqa: E402  (13.1 同目录的字段校验)

DEFAULT_CONTROL = os.path.join(ROOT, "_run", "13.1_usbmax", "control.json")
DEFAULT_CONFIG = os.path.join(ROOT, "_run", "13.1_usbmax", "sentry.run.yaml")

STATE_TOPIC = "/tuning/state"
STATE_HZ = 4.0
NAV_TOPICS = ("/nav/goal", "/nav/target")
MAP_TOPICS = ("/map/control", "/map/cmd", "/map/load", "/map/clear")  # 运行时地图管理，原样交给 LIDAR
CAMERA_TOPICS = ("/camera/tune", "/camera/usb")
STARTUP_TOPIC = "/startup"
BINARY_TOPIC = "/camera/binary"   # 二值化预览（BGR2GRAY + threshold，与 detector 一致）

# ---- PlotJuggler 适配（功能13.1）----
# PlotJuggler 4 的 Foxglove Bridge 插件按批订阅（每批约 8 个通道，等前一批有数据才继续），
# 而主 WS 端有 73 个通道（含无雷达时没有数据的 /lidar/* /slam/* /nav/*），
# 它订阅到无数据的那批就停住，看不到后面的 /sentry/*。
# 所以给 PlotJuggler 单独开一个精简 WS 端：只 advertise /sentry/raw
# （JSON Parser 会把所有数值字段扁平化成 /sentry/raw/<字段> 曲线），第一批就有数据。
PJ_WS_PORT = 0          # 0 = 关闭（--pj-ws-port 设置）
PJ_HOST = "127.0.0.1"
PJ_TOPIC = "/sentry/raw"
PJ_HZ = 10.0            # 发给 PlotJuggler 的限速（Hz）：全量 JSON 30~60Hz 会把 JSON Parser 压垮

# 页面「当前使用的配置 / 当前生效值」要用的 yaml 键（只读，不参与写入）
YAML_KEYS = (
    # 检测 / YOLO
    "enemy_color", "yolo_name", "classify_model", "yolo11_model_path", "yolov8_model_path",
    "yolov5_model_path", "device", "min_confidence", "use_traditional", "roi", "use_roi",
    "threshold", "max_angle_error", "min_lightbar_ratio", "max_lightbar_ratio",
    "min_lightbar_length", "min_armor_ratio", "max_armor_ratio", "max_side_ratio",
    "max_rectangular_error",
    # 相机 / USB / CAN / 其它启动项
    "image_width", "image_height", "fov_h", "fov_v", "camera_name", "exposure_ms", "gain",
    "vid_pid", "com_port", "quaternion_canid", "bullet_speed_canid", "send_canid",
    "can_interface", "mode", "usb_frame_rate", "usb_exposure", "usb_gamma", "usb_gain",
    "usb_throughput_limit_mbs", "usb_max_fps", "usb_pixel_format", "usb_roi_width",
    "usb_roi_height",
    # 跟踪 / 瞄准 / 开火
    "min_detect_count", "max_temp_lost_count", "outpost_max_temp_lost_count",
    "yaw_offset", "pitch_offset", "comming_angle", "leaving_angle",
    "left_yaw_offset", "right_yaw_offset", "decision_speed",
    "high_speed_delay_time", "low_speed_delay_time",
    "first_tolerance", "second_tolerance", "judge_distance", "auto_fire",
)


def _patch():
    B = fs.Bridge
    if getattr(B, "_tune131_patched", False):
        return
    orig_init = B.__init__
    orig_publish = B.on_publish
    orig_on_plot = B.on_plot
    orig_on_jpeg = B.on_jpeg

    def __init__(self, hub, ws, control_path, cfg_path):
        # 预注册状态通道：客户端一连接就能在 advertise 里看到
        hub.ensure(STATE_TOPIC)
        # 预注册全部 Plotter 标量通道（/sentry/<key>）：PlotJuggler 4 的 Foxglove Bridge
        # 插件只处理连接时 serverInfo 里列出的通道，不处理之后的动态 advertise，
        # 所以必须在客户端连进来之前 ensure 一遍（否则 PlotJuggler 只能看到 /cam/*）
        for _key, _topic, _ in fs.PLOT_TOPICS:
            hub.ensure(_topic)
        # 二值化预览通道：必须在客户端连进来之前把 schema 注册好（同 /camera/raw）
        hub.ensure(BINARY_TOPIC, "foxglove.CompressedImage", fs.IMAGE_SCHEMA)
        if _cv2 is None:
            fs.log("[binary] 未安装 cv2/numpy，/camera/binary 二值化预览不可用（原始图像不受影响）")
        orig_init(self, hub, ws, control_path, cfg_path)
        self._tune_mtime = self._stat_mtime()
        self._last_state = 0.0
        self._yaml_info = self._load_yaml_info()
        self.startup_path = os.path.join(
            os.path.dirname(os.path.abspath(control_path)) or ".", "startup_overrides.yaml")
        self._startup = self._load_startup()
        # 13 的 Bridge 没有 nav_tick 线程，这里起一个守护线程按 4Hz 广播状态，
        # 不依赖 C++ 是否有 plot 包（外部改文件也能在页面回显跟上）
        threading.Thread(target=self._state_loop, daemon=True).start()

        # ---- PlotJuggler 专用精简 WS 端（只发 /sentry/raw）----
        self._pj_hub = None
        self._pj_ws = None
        if PJ_WS_PORT > 0:
            try:
                ph = fs.Hub()
                ph.ensure(PJ_TOPIC)
                pws = fs.WsServer(ph, PJ_HOST, PJ_WS_PORT)
                self._pj_hub = ph
                self._pj_ws = pws

                def _pj_loop():
                    # WsServer.accept() 把客户端 socket 设成非阻塞，而 Client._send 用 sendall：
                    # 发送缓冲一满就抛 BlockingIOError → Client 被标记 dead 断开。
                    # PlotJuggler 的接收节奏比 50Hz 的 /sentry/raw 慢时就会踩到，所以这里
                    # 把新接入的客户端 socket 改回阻塞（带 1s 超时），保证发送不丢帧。
                    seen = set()
                    while True:
                        try:
                            pws.poll(0.01)
                            for c in list(pws.hub.clients):
                                if id(c) not in seen and c.alive:
                                    seen.add(id(c))
                                    try:
                                        c.sock.setblocking(True)
                                        c.sock.settimeout(1.0)
                                    except OSError:
                                        pass
                        except Exception as e:  # 单客户端异常不能影响主服务
                            fs.log("[pj] WS 循环异常:", e)
                            time.sleep(0.05)

                threading.Thread(target=_pj_loop, daemon=True).start()
                fs.log("PlotJuggler 专用 WS: ws://%s:%d（只发 %s，PlotJuggler → Foxglove Bridge 连它）"
                       % (PJ_HOST, PJ_WS_PORT, PJ_TOPIC))
            except OSError as e:
                fs.log("[pj] 绑定 %s:%d 失败: %s（PlotJuggler 适配关闭）" % (PJ_HOST, PJ_WS_PORT, e))

    def _state_loop(self):
        while True:
            time.sleep(1.0 / STATE_HZ)
            try:
                self._reload_from_disk()
                self._publish_state()
            except Exception as e:
                fs.log("[tuning] 状态广播异常:", e)

    def _stat_mtime(self):
        try:
            return os.stat(self.control_path).st_mtime_ns
        except OSError:
            return -1

    def _reload_from_disk(self, force=False):
        """磁盘变了（或强制）就重读，保证内存与文件一致"""
        mt = self._stat_mtime()
        if force or mt != self._tune_mtime:
            d = self._load_control()
            if isinstance(d, dict):
                self.control = d
            self._tune_mtime = mt

    def _load_yaml_info(self):
        """读运行配置 yaml：路径 / 源文件 / 生成时间 + 页面要展示的原始键值"""
        info = {"path": self.cfg_path, "source": "", "generated": "",
                "mtime_ns": 0, "yaml": {}}
        try:
            st = os.stat(self.cfg_path)
            info["mtime_ns"] = st.st_mtime_ns
            with open(self.cfg_path, "r", encoding="utf-8") as f:
                text = f.read()
            for line in text.splitlines()[:15]:
                s = line.strip()
                if s.startswith("#") and "源文件" in s and ":" in s:
                    info["source"] = s.split(":", 1)[1].strip()
                elif s.startswith("#") and "生成时间" in s and ":" in s:
                    info["generated"] = s.split(":", 1)[1].strip()
            d = yaml.safe_load(text) or {}
            if isinstance(d, dict):
                info["yaml"] = {k: d[k] for k in YAML_KEYS if k in d}
        except Exception as e:
            fs.log("[tuning] 读取配置失败 %s: %s" % (self.cfg_path, e))
        return info

    def _reload_yaml(self):
        try:
            mt = os.stat(self.cfg_path).st_mtime_ns
        except OSError:
            mt = -1
        if mt != self._yaml_info.get("mtime_ns", 0):
            self._yaml_info = self._load_yaml_info()

    # ---- 启动项覆盖（startup_overrides.yaml）
    def _load_startup(self):
        try:
            with open(self.startup_path, "r", encoding="utf-8") as f:
                d = yaml.safe_load(f)
            return d if isinstance(d, dict) else {}
        except (OSError, yaml.YAMLError):
            return {}

    def _write_startup(self):
        try:
            os.makedirs(os.path.dirname(self.startup_path) or ".", exist_ok=True)
            tmp = self.startup_path + ".tmp"
            with open(tmp, "w", encoding="utf-8") as f:
                f.write("# 功能13.1 启动项覆盖（tune.html 的「启动项」卡片写入）\n")
                f.write("# start.sh 会通过 gen_config.py --overrides 合并进运行 yaml，下次启动生效\n")
                f.write("# 删掉本文件即恢复全部 sentry.yaml 原值\n")
                if self._startup:
                    yaml.safe_dump(self._startup, f, allow_unicode=True, sort_keys=False)
                else:
                    f.write("{}\n")
            os.replace(tmp, self.startup_path)
            return True
        except Exception as e:
            fs.log("[startup] 写 startup_overrides.yaml 失败:", e)
            return False

    def _apply_startup(self, data):
        clean, warns = ts.sanitize_startup(data)
        for w in warns:
            fs.log("[startup] %s" % w)
        if not clean:
            fs.log("[startup] 无有效字段，忽略 ← %s" % STARTUP_TOPIC)
            return
        cur = dict(self._startup)
        for k, v in clean.items():
            if v is None:
                cur.pop(k, None)
            else:
                cur[k] = v
        self._startup = cur
        ok = self._write_startup()
        fs.log("启动项 %s ← %s [%s]（下次启动生效）" % (
            "已写入" if ok else "失败", STARTUP_TOPIC, ", ".join(list(clean.keys())[:8])))

    def _publish_state(self):
        try:
            self._reload_yaml()
            try:
                lp = fs.LIDAR[0] if isinstance(getattr(fs, "LIDAR", None), list) else None
                map_info = lp.get_map_info(True) if lp is not None else {
                    "available": False, "maps_dir": "", "maps": [], "static": False,
                    "file": None, "name": None, "origin": None, "resolution": None,
                    "pose": [0.0, 0.0, 0.0], "state": "雷达/地图未启用",
                    "cells_obs": 0, "cells_free": 0, "msg": "", "msg_ok": True, "msg_at": 0.0,
                }
            except Exception as e:
                map_info = {"available": False, "maps_dir": "", "maps": [], "msg": str(e)}
            self.hub.publish(STATE_TOPIC, {
                "t": round(time.time(), 3),
                "path": self.control_path,
                "mtime_ns": self._tune_mtime,
                "control": self.control,
                "config": {
                    "path": self._yaml_info.get("path", self.cfg_path),
                    "source": self._yaml_info.get("source", ""),
                    "generated": self._yaml_info.get("generated", ""),
                    "mtime_ns": self._yaml_info.get("mtime_ns", 0),
                },
                "yaml": self._yaml_info.get("yaml", {}),
                "startup": self._startup,
                "startup_path": self.startup_path,
                "map": map_info,
            })
        except Exception as e:  # 状态广播失败不能影响调参主链路
            fs.log("[tuning] 发布状态失败:", e)

    def on_publish(self, topic, data):
        if not isinstance(data, dict):
            fs.log("[tuning] 忽略非对象 publish:", topic)
            return
        # 先对齐磁盘，再合并 —— 避免把外部修改（tune.py / 手改）覆盖回旧值
        self._reload_from_disk(force=True)
        if topic in NAV_TOPICS or topic in MAP_TOPICS:
            # 雷达目标点 / 地图管理等非调参 topic：原样交给 13 的 LIDAR
            orig_publish(self, topic, data)
        elif topic == STARTUP_TOPIC:
            self._apply_startup(data)
        else:
            payload = data
            # 13 的 /camera/tune 允许扁平写法 {"throughput_mbs": 0}；
            # tune_schema 只认嵌套 {"camera": {...}}，这里统一包一层
            if topic in CAMERA_TOPICS and not isinstance(data.get("camera"), dict):
                payload = {"camera": data}
            clean, warns = ts.sanitize(payload, clamp=False)
            for w in warns:
                fs.log("[tuning] %s" % w)
            if not clean:
                fs.log("[tuning] 无有效字段，忽略 ← %s" % topic)
                return
            # yaml 段需要深合并进 control["yaml"]（13 原桥接只对 camera 做嵌套合并）
            ypatch = clean.pop("yaml", None)
            if isinstance(ypatch, dict):
                cur = self.control.get("yaml")
                cur = dict(cur) if isinstance(cur, dict) else {}
                for yk, yv in ypatch.items():
                    if yk == "roi":
                        if yv is None:
                            cur.pop("roi", None)
                        elif isinstance(yv, dict):
                            r = cur.get("roi")
                            r = dict(r) if isinstance(r, dict) else {}
                            for rk, rv in yv.items():
                                if rv is None:
                                    r.pop(rk, None)
                                else:
                                    r[rk] = rv
                            if r:
                                cur["roi"] = r
                            else:
                                cur.pop("roi", None)
                    elif yv is None:
                        cur.pop(yk, None)
                    else:
                        cur[yk] = yv
                if cur:
                    self.control["yaml"] = cur
                else:
                    self.control.pop("yaml", None)
                ok = self._write_control()
                fs.log("yaml 调参 %s ← %s [%s]" % (
                    "已写入" if ok else "失败", topic, ", ".join(list(ypatch.keys())[:8])))
            if clean:
                orig_publish(self, topic, clean)
        self._tune_mtime = self._stat_mtime()
        self._publish_state()

    def on_plot(self, j, ts):
        orig_on_plot(self, j, ts)
        ph = getattr(self, "_pj_hub", None)
        if ph is None:
            return
        now = time.time()
        if now - getattr(self, "_pj_last", 0.0) < 1.0 / PJ_HZ:
            return
        self._pj_last = now
        # 只保留数值字段（bool 转 0/1）：去掉字符串/数组/嵌套对象，
        # 减小 payload 并让 PlotJuggler 只出现能画曲线的标量字段
        flat = {}
        for k, v in j.items():
            if isinstance(v, bool):
                flat[k] = 1.0 if v else 0.0
            elif isinstance(v, (int, float)):
                flat[k] = v
        try:
            ph.publish(PJ_TOPIC, flat, ts_ns=ts)
        except Exception as e:
            fs.log("[pj] 发布失败:", e)

    def _effective_threshold(self):
        """当前生效的二值化阈值：control.json 的 yaml 覆盖优先，其次运行 yaml，默认 150"""
        def _num(v):
            return float(v) if isinstance(v, (int, float)) and not isinstance(v, bool) else None
        cy = self.control.get("yaml") if isinstance(self.control, dict) else None
        if isinstance(cy, dict) and "threshold" in cy:
            v = _num(cy.get("threshold"))
            if v is not None:
                return v
        yi = getattr(self, "_yaml_info", None)
        y = yi.get("yaml", {}) if isinstance(yi, dict) else {}
        v = _num(y.get("threshold")) if isinstance(y, dict) else None
        return v if v is not None else 150.0

    def _binary_wanted(self):
        ch = self.hub.channels.get(BINARY_TOPIC)
        if ch is None:
            return False
        for c in list(self.hub.clients):
            if not c.alive:
                continue
            if ch.id in list(c.subs.values()):
                return True
        return False

    def _publish_binary(self, jpeg):
        if _cv2 is None or _np is None or not self._binary_wanted():
            return
        try:
            img = _cv2.imdecode(_np.frombuffer(jpeg, dtype=_np.uint8), _cv2.IMREAD_COLOR)
            if img is None:
                return
            gray = _cv2.cvtColor(img, _cv2.COLOR_BGR2GRAY)
            th = min(255.0, max(0.0, self._effective_threshold()))
            _, bimg = _cv2.threshold(gray, th, 255.0, _cv2.THRESH_BINARY)
            ok, buf = _cv2.imencode(".jpg", bimg, [int(_cv2.IMWRITE_JPEG_QUALITY), 80])
            if ok:
                self.hub.push_image(BINARY_TOPIC, buf.tobytes(), "camera", time.time_ns())
        except Exception as e:
            now = time.time()
            if now - getattr(self, "_bin_warn_at", 0.0) > 5.0:
                self._bin_warn_at = now
                fs.log("[binary] 生成二值化预览失败:", e)

    def on_jpeg(self, which, data):
        orig_on_jpeg(self, which, data)
        # 原始图先照常推送；二值化预览只在有订阅者时按当前 threshold 现算
        if which == "raw":
            self._publish_binary(data)

    B.__init__ = __init__
    B.on_jpeg = on_jpeg
    B._publish_binary = _publish_binary
    B._binary_wanted = _binary_wanted
    B._effective_threshold = _effective_threshold
    B.on_plot = on_plot
    B._stat_mtime = _stat_mtime
    B._reload_from_disk = _reload_from_disk
    B._load_yaml_info = _load_yaml_info
    B._reload_yaml = _reload_yaml
    B._load_startup = _load_startup
    B._write_startup = _write_startup
    B._apply_startup = _apply_startup
    B._publish_state = _publish_state
    B._state_loop = _state_loop
    B.on_publish = on_publish
    B._tune131_patched = True


def main():
    global PJ_WS_PORT, PJ_HOST
    argv = [sys.argv[0]]
    rest = list(sys.argv[1:])
    i = 0
    while i < len(rest):
        a = rest[i]
        if a.startswith("--pj-ws-port="):
            try:
                PJ_WS_PORT = int(a.split("=", 1)[1])
            except ValueError:
                pass
            i += 1
            continue
        if a == "--pj-ws-port" and i + 1 < len(rest):
            try:
                PJ_WS_PORT = int(rest[i + 1])
            except ValueError:
                pass
            i += 2
            continue
        if a.startswith("--pj-host="):
            PJ_HOST = a.split("=", 1)[1] or "127.0.0.1"
            i += 1
            continue
        if a == "--pj-host" and i + 1 < len(rest):
            PJ_HOST = rest[i + 1] or "127.0.0.1"
            i += 2
            continue
        argv.append(a)
        i += 1

    def has(flag):
        return any(a == flag or a.startswith(flag + "=") for a in argv[1:])

    if not has("--control"):
        argv += ["--control", DEFAULT_CONTROL]
    if not has("--config"):
        argv += ["--config", DEFAULT_CONFIG]
    sys.argv = argv

    _patch()
    fs.log("功能13.1 调参：/tuning（含 yaml 段）、/camera/tune、/startup 写入经 tune_schema 校验；"
           "%s 以 %.0fHz 广播" % (STATE_TOPIC, STATE_HZ))
    return fs.main()


if __name__ == "__main__":
    sys.exit(main() or 0)
