#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""
tune13_bridge.py —— 功能13 实时调参服务（复用 13 自己的 foxglove_sentry.py，只打补丁）

为什么需要这层薄封装：
  1. 13 的 Bridge 把 control.json 读进内存 self.control 后就不再同步磁盘；如果
     tune.py / 手工编辑改了文件，下一次 WS publish 会把旧内存值合并写回、
     把外部修改覆盖掉。→ 每次 publish 前先从磁盘重读。
  2. C++ 对 bool/string 字段用 j.value()，类型不对会抛 type_error 直接崩进程。
     → 写入前用 tune_schema.sanitize() 校验 + clamp，未知键丢弃。
  3. 新增 /tuning/state 通道：4Hz 广播磁盘上当前的 control.json，
     调参页面（tune.html）据此回显「服务端现在真正生效的值」。
  4. 13 原有的 /nav/goal（雷达目标点）、/camera/tune（相机面板）、/tuning 全部保留。

用法（一般由 start.sh 启动）：
  /usr/bin/python3 New_Start/13_sentry_usbmax/tune13_bridge.py \
      --ws-port 8765 --control _run/13_usbmax/control.json --config _run/13_usbmax/sentry.run.yaml
其余参数与 foxglove_sentry.py 完全一致（--lidar/--no-lidar/--nav-port/--selftest...）。
"""

import os
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
DIR99 = os.path.join(ROOT, "New_Start", "99_sentry_tuning")
for _p in (HERE, DIR99):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import foxglove_sentry as fs  # noqa: E402  (功能13 同目录的桥接)
import tune_schema as ts      # noqa: E402  (功能99 的字段校验/clamp)

DEFAULT_CONTROL = os.path.join(ROOT, "_run", "13_usbmax", "control.json")
DEFAULT_CONFIG = os.path.join(ROOT, "_run", "13_usbmax", "sentry.run.yaml")

STATE_TOPIC = "/tuning/state"
STATE_HZ = 4.0
NAV_TOPICS = ("/nav/goal", "/nav/target")
CAMERA_TOPICS = ("/camera/tune", "/camera/usb")

# 页面「当前使用的配置 / 当前生效值」要用的 yaml 键（只读，不参与写入）
YAML_KEYS = (
    "min_confidence", "min_detect_count", "max_temp_lost_count",
    "yaw_offset", "pitch_offset", "high_speed_delay_time", "low_speed_delay_time",
    "decision_speed", "first_tolerance", "second_tolerance",
    "exposure_ms", "gain",
    "usb_throughput_limit_mbs", "usb_max_fps", "usb_roi_width", "usb_roi_height",
    "image_width", "image_height", "camera_name", "yolo_name", "enemy_color", "auto_fire",
)


def _patch():
    B = fs.Bridge
    if getattr(B, "_tune13_patched", False):
        return
    orig_init = B.__init__
    orig_publish = B.on_publish

    def __init__(self, hub, ws, control_path, cfg_path):
        # 预注册状态通道：客户端一连接就能在 advertise 里看到
        hub.ensure(STATE_TOPIC)
        orig_init(self, hub, ws, control_path, cfg_path)
        self._tune_mtime = self._stat_mtime()
        self._last_state = 0.0
        self._yaml_info = self._load_yaml_info()
        # 13 的 Bridge 没有 nav_tick 线程，这里起一个守护线程按 4Hz 广播状态，
        # 不依赖 C++ 是否有 plot 包（外部改文件也能在页面回显跟上）
        threading.Thread(target=self._state_loop, daemon=True).start()

    def _state_loop(self):
        while True:
            time.sleep(1.0 / STATE_HZ)
            try:
                self._reload_from_disk()
                self._publish_state()
            except Exception as e:
                fs.log("[tuning] 状态广播异常:", e)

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
            import yaml  # 与 foxglove_sentry.push_calibration 同一依赖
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

    def _publish_state(self):
        try:
            self._reload_yaml()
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
            })
        except Exception as e:  # 状态广播失败不能影响调参主链路
            fs.log("[tuning] 发布状态失败:", e)

    def on_publish(self, topic, data):
        if not isinstance(data, dict):
            fs.log("[tuning] 忽略非对象 publish:", topic)
            return
        # 先对齐磁盘，再合并 —— 避免把外部修改（tune.py / 手改）覆盖回旧值
        self._reload_from_disk(force=True)
        if topic in NAV_TOPICS:
            # 雷达目标点等非调参 topic：原样交给 13 的 LIDAR
            orig_publish(self, topic, data)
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
            orig_publish(self, topic, clean)
        self._tune_mtime = self._stat_mtime()
        self._publish_state()

    B.__init__ = __init__
    B._stat_mtime = _stat_mtime
    B._reload_from_disk = _reload_from_disk
    B._publish_state = _publish_state
    B._state_loop = _state_loop
    B._load_yaml_info = _load_yaml_info
    B._reload_yaml = _reload_yaml
    B.on_publish = on_publish
    B._tune13_patched = True


def main():
    argv = list(sys.argv)

    def has(flag):
        return any(a == flag or a.startswith(flag + "=") for a in argv[1:])

    if not has("--control"):
        argv += ["--control", DEFAULT_CONTROL]
    if not has("--config"):
        argv += ["--config", DEFAULT_CONFIG]
    sys.argv = argv

    _patch()
    fs.log("功能13 调参：/tuning、/camera/tune 写入经 tune_schema 校验；"
           "%s 以 %.0fHz 广播当前 control.json" % (STATE_TOPIC, STATE_HZ))
    return fs.main()


if __name__ == "__main__":
    sys.exit(main() or 0)
