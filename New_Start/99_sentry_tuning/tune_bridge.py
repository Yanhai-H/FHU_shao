#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""
tune_bridge.py —— 功能99 调参服务（复用功能12 的 foxglove_sentry.py，只打三处补丁）

为什么需要这层薄封装：
  1. 功能12 的 Bridge 把 control.json 读进内存 self.control 后就不再同步磁盘；
     如果 tune.py / 手工编辑改了文件，下一次 WS publish 会把旧内存值合并写回、
     把外部修改覆盖掉。→ 每次 publish 前先从磁盘重读。
  2. C++ 对 bool/string 字段用 j.value()，类型不对会抛 type_error 直接崩进程。
     → 写入前用 tune_schema.sanitize() 校验 + clamp，未知键丢弃。
  3. 新增 /tuning/state 通道：每秒 4 次广播磁盘上当前的 control.json，
     调参页面据此回显「服务端现在真正生效的值」。

用法（一般由 start.sh 启动）：
  /usr/bin/python3 New_Start/99_sentry_tuning/tune_bridge.py \
      --ws-port 8766 --control _run/99_tune/control.json --config _run/99_tune/sentry.run.yaml
其余参数与功能12 完全一致（--plot-port/--img-port/--ann-port/--nav-port/--selftest...）。
"""

import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
DIR12 = os.path.join(ROOT, "New_Start", "12_sentry_ros2_foxglove")
for _p in (DIR12, HERE):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import foxglove_sentry as fs  # noqa: E402
import tune_schema as ts      # noqa: E402

DEFAULT_CONTROL = os.path.join(ROOT, "_run", "99_tune", "control.json")
DEFAULT_CONFIG = os.path.join(ROOT, "_run", "99_tune", "sentry.run.yaml")

STATE_TOPIC = "/tuning/state"
STATE_HZ = 4.0


def _patch():
    B = fs.Bridge
    if getattr(B, "_tune99_patched", False):
        return
    orig_init = B.__init__
    orig_publish = B.on_publish
    orig_nav_tick = B.nav_tick

    def __init__(self, hub, ws, control_path, cfg_path, nav=None):
        # 预注册状态通道，客户端一连接就能在 advertise 里看到
        hub.ensure(STATE_TOPIC)
        orig_init(self, hub, ws, control_path, cfg_path, nav=nav)
        self._tune_mtime = self._stat_mtime()
        self._last_state = 0.0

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
            self.hub.publish(STATE_TOPIC, {
                "t": round(time.time(), 3),
                "path": self.control_path,
                "mtime_ns": self._tune_mtime,
                "control": self.control,
            })
        except Exception as e:  # 状态广播失败不能影响调参主链路
            fs.log("[tuning] 发布状态失败:", e)

    def on_publish(self, topic, data):
        if not isinstance(data, dict):
            fs.log("[tuning] 忽略非对象 publish:", topic)
            return
        # 先对齐磁盘，再合并 —— 避免把外部修改（tune.py/手改）覆盖回旧值
        self._reload_from_disk(force=True)
        is_nav = topic in fs.NAV_TOPICS or data.get("op") == "nav"
        if is_nav:
            orig_publish(self, topic, data)
        else:
            clean, warns = ts.sanitize(data)
            for w in warns:
                fs.log("[tuning] %s" % w)
            if not clean:
                fs.log("[tuning] 无有效字段，忽略 ← %s" % topic)
                return
            orig_publish(self, topic, clean)
        self._tune_mtime = self._stat_mtime()
        self._publish_state()

    def nav_tick(self):
        orig_nav_tick(self)
        now = time.time()
        if now - self._last_state >= 1.0 / STATE_HZ:
            self._last_state = now
            self._reload_from_disk()
            self._publish_state()

    B.__init__ = __init__
    B._stat_mtime = _stat_mtime
    B._reload_from_disk = _reload_from_disk
    B._publish_state = _publish_state
    B.on_publish = on_publish
    B.nav_tick = nav_tick
    B._tune99_patched = True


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
    fs.log("功能99：/tuning 写入经 tune_schema 校验；%s 以 %.0fHz 广播当前 control.json"
           % (STATE_TOPIC, STATE_HZ))
    return fs.main()


if __name__ == "__main__":
    sys.exit(main() or 0)
