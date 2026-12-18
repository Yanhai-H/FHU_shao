#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""pj_connect.py —— 功能14.1 的 PlotJuggler 4 适配

原理：
  tune131_bridge.py 在 --pj-ws-port（默认 8767）上开了一个**精简**的 Foxglove WS 端：
  只 advertise /sentry/raw 一个通道（C++ Plotter 的全量 JSON，所有数值字段会被
  PlotJuggler 的 JSON Parser 扁平化成 /sentry/raw/<字段> 曲线）。

  PlotJuggler 4 自带 Foxglove Bridge 插件（数据源列表里的 "Foxglove Bridge"），
  本脚本通过 PlotJuggler 的 MCP 接口（~/.local/share/PlotJuggler/PlotJuggler4/mcp-instances/*.json
  里的端口 + token，HTTP POST /mcp）让它：
    1) 启动/复用 Foxglove Bridge 流，连 ws://127.0.0.1:<pj_ws_port>
    2) 等 /sentry/raw 出现
    3) 用 plot_tab 建 4 个曲线页签（云台/目标/通信与下行/相机）

用法（一般由 start.sh 自动调用；也可单独跑）：
  /usr/bin/python3 New_Start/14.1_sentry_serial_tuning/pj_connect.py --ws-port 8767 --launch
  /usr/bin/python3 New_Start/14.1_sentry_serial_tuning/pj_connect.py --status
  /usr/bin/python3 New_Start/14.1_sentry_serial_tuning/pj_connect.py --stop

参数：
  --ws-port N      tune141_bridge 的 PlotJuggler 专用 WS 端口（默认读 _run/14.1_serial/pj_ws_port，否则 8767）
  --host H         默认 127.0.0.1
  --launch         没有运行中的 PlotJuggler 时自动启动（plotjuggler4 --mcp）
  --no-tabs        只连接数据流，不建曲线页签
  --status         只打印 PlotJuggler 当前状态（数据集/页签/流）
  --stop           停掉连到本端口的 Foxglove Bridge 流，并关闭本脚本建的页签
  --unload         配合 --stop：同时卸载该流数据集（默认保留已收数据）
"""

import argparse
import glob
import json
import os
import shutil
import signal
import subprocess
import sys
import time
import urllib.error
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
RUN_DIR = os.path.join(ROOT, "_run", "14.1_serial")
PORT_FILE = os.path.join(RUN_DIR, "pj_ws_port")
INST_DIR = os.path.expanduser("~/.local/share/PlotJuggler/PlotJuggler4/mcp-instances")
TOPIC = "/sentry/raw"
TAB_PREFIX = "sentry141-"
STREAM_SOURCE = "Foxglove Bridge"

# 曲线组：字段名 = /sentry/raw 里的 JSON 键（C++ Plotter 的 d 字段）
TABS = [
    ("yaw", "云台与瞄准", [
        "cmd_yaw_deg", "gimbal_yaw_deg", "err_yaw_deg",
        "cmd_pitch_deg", "gimbal_pitch_deg", "err_pitch_deg", "aim_valid",
    ]),
    ("target", "目标与 EKF", [
        "target_num", "target_lock", "tg_dist", "pnp_dist", "pnp_gimbal_dist", "pnp_count",
        "tg_vx", "tg_vy", "tg_vz", "tg_yaw", "tg_r", "tg_w",
    ]),
    ("comm", "通信与下行", [
        "rx_hz", "fps", "loop_ms", "yolo_ms", "tx_age_ms",
        "tx_seq", "tx_sent", "tx_mode", "bullet_speed", "bullet_count", "cmd_fire",
    ]),
    ("cam", "相机与 USB", [
        "cam_exposure_ms", "cam_gain", "cam_capture_fps", "cam_bandwidth_mbs",
        "cam_tp_limit", "cam_fps_result", "cam_fps_set", "cam_usb_mbps", "cam_link_mbps",
        "cam_width", "cam_height",
    ]),
]


def log(*a):
    print("[pj]", *a, flush=True)


# ---------------------------------------------------------------- PlotJuggler 实例发现

def _pid_alive(pid):
    try:
        os.kill(int(pid), 0)
        return True
    except (OSError, ValueError):
        return False


def find_instances():
    out = []
    for fn in glob.glob(os.path.join(INST_DIR, "*.json")):
        try:
            with open(fn, "r", encoding="utf-8") as f:
                d = json.load(f)
        except (OSError, ValueError):
            continue
        if not isinstance(d, dict) or "port" not in d or "token" not in d:
            continue
        if not _pid_alive(d.get("pid", 0)):
            continue
        d["_file"] = fn
        out.append(d)
    out.sort(key=lambda d: d.get("started_ms", 0))
    return out


def find_plotjuggler_exe():
    for cand in (shutil.which("plotjuggler4"), shutil.which("plotjuggler"),
                 os.path.expanduser("~/.local/bin/plotjuggler4"),
                 "/home/feihu/.local/bin/plotjuggler4"):
        if cand and os.path.isfile(cand) and os.access(cand, os.X_OK):
            return cand
    return None


def launch_plotjuggler():
    exe = find_plotjuggler_exe()
    if not exe:
        log("找不到 plotjuggler4（~/.local/bin/plotjuggler4），无法自动启动")
        return None
    if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        log("DISPLAY / WAYLAND_DISPLAY 都为空，无法启动图形界面；请在有桌面的终端里启动 PlotJuggler")
        return None
    old = {d["pid"] for d in find_instances()}
    log("启动 PlotJuggler: %s --mcp" % exe)
    try:
        subprocess.Popen([exe, "--mcp"], stdin=subprocess.DEVNULL,
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                         start_new_session=True)
    except OSError as e:
        log("启动失败: %s" % e)
        return None
    deadline = time.time() + 25
    while time.time() < deadline:
        time.sleep(0.4)
        insts = find_instances()
        for d in insts:
            if d["pid"] not in old:
                log("PlotJuggler 已启动（pid %s，MCP 端口 %s）" % (d["pid"], d["port"]))
                return d
    log("等待 PlotJuggler MCP 就绪超时（25s）")
    return None


# ---------------------------------------------------------------- MCP 客户端

class Mcp:
    def __init__(self, inst):
        self.port = inst["port"]
        self.token = inst["token"]
        self.pid = inst.get("pid")
        self._id = 0

    def rpc(self, method, params=None, timeout=35):
        self._id += 1
        body = json.dumps({"jsonrpc": "2.0", "id": self._id, "method": method,
                           "params": params or {}}).encode()
        req = urllib.request.Request(
            "http://127.0.0.1:%d/mcp" % self.port, data=body,
            headers={"Content-Type": "application/json",
                     "Accept": "application/json, text/event-stream",
                     "Authorization": "Bearer " + self.token})
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return json.loads(r.read().decode())

    def call(self, name, args=None, timeout=35):
        r = self.rpc("tools/call", {"name": name, "arguments": args or {}}, timeout=timeout)
        if "error" in r:
            raise RuntimeError("MCP %s 错误: %s" % (name, r["error"]))
        res = r.get("result", {})
        txt = "".join(x.get("text", "") for x in res.get("content", []) if x.get("type") == "text")
        try:
            return json.loads(txt)
        except ValueError:
            return txt


# ---------------------------------------------------------------- 业务

def url_for(host, port):
    return "ws://%s:%d" % (host, port)


def stream_datasets(st, url):
    """返回 (正在运行的匹配流, 已停止但同 URL 的旧流)"""
    live, dead = [], []
    for d in st.get("datasets", []) or []:
        cfg = d.get("config") or {}
        u = str(cfg.get("url", ""))
        if u.rstrip("/") != url.rstrip("/"):
            continue
        if d.get("stream") == STREAM_SOURCE:
            live.append(d)
        elif str(d.get("name", "")).startswith("[stream] " + STREAM_SOURCE):
            dead.append(d)   # 停流后留下的同名数据集，先卸掉避免 topic 重名
    return live, dead


def stop_streams(mcp, url, unload=False):
    """停掉/卸载 url 对应的 Foxglove Bridge 流（含已停流但保留的旧 [stream] 数据集）"""
    st = mcp.call("get_status")
    stopped = []
    for d in st.get("datasets", []) or []:
        cfg = d.get("config") or {}
        u = str(cfg.get("url", ""))
        is_stream = d.get("stream") == STREAM_SOURCE
        is_old = str(d.get("name", "")).startswith("[stream] " + STREAM_SOURCE)
        if is_stream:
            if u.rstrip("/") != url.rstrip("/"):
                continue
            try:
                mcp.call("stop_stream", {"dataset": d["id"]})
            except Exception as e:
                log("stop_stream(%s) 失败: %s" % (d.get("id"), e))
            stopped.append(d.get("id"))
            if unload:
                try:
                    mcp.call("unload_file", {"dataset": d["id"], "wait_s": 3})
                except Exception as e:
                    log("unload_file(%s) 失败: %s" % (d.get("id"), e))
        elif is_old and unload:
            # 已停流的 [stream] Foxglove Bridge 数据集：停流后 config.url 可能已被清掉，
            # 只在用户显式 --stop --unload 时卸载（避免堆积同名数据集）
            try:
                mcp.call("unload_file", {"dataset": d["id"], "wait_s": 3})
            except Exception as e:
                log("unload_file(%s) 失败: %s" % (d.get("id"), e))
    return stopped


def close_our_tabs(mcp):
    closed = []
    try:
        tabs = mcp.call("plot_tab", {"action": "list"}).get("tabs", [])
    except Exception:
        return closed
    for t in tabs:
        name = t.get("tab", "")
        if name.startswith(TAB_PREFIX):
            try:
                mcp.call("plot_tab", {"action": "close", "tab": name})
                closed.append(name)
            except Exception as e:
                log("关闭页签 %s 失败: %s" % (name, e))
    return closed


def build_tabs(mcp):
    built = []
    for suffix, title, fields in TABS:
        tab = TAB_PREFIX + suffix
        try:
            mcp.call("plot_tab", {"action": "create", "tab": tab, "title": title})
            curves = [TOPIC + "/" + f for f in fields]
            r = mcp.call("plot_tab", {"action": "add", "tab": tab, "curves": curves})
            landed = r.get("curves", []) if isinstance(r, dict) else []
            missing = [f for f in fields if not any(c.get("field") == f for c in landed)]
            built.append((tab, title, len(landed), len(fields), missing))
        except Exception as e:
            log("建页签 %s 失败: %s" % (tab, e))
    return built


def wait_topic(mcp, timeout=25.0):
    """等 /sentry/raw 被 JSON Parser 解出数值字段（fields>0）；有同名旧 dataset 时取有字段的那个"""
    deadline = time.time() + timeout
    last = None
    while time.time() < deadline:
        try:
            lt = mcp.call("list_topics", {"filter": TOPIC, "limit": 20})
            topics = lt.get("topics", []) if isinstance(lt, dict) else []
            hit = [t for t in topics if t.get("topic") == TOPIC]
            if hit:
                last = hit[0]
                good = [t for t in hit if t.get("fields", 0) > 0]
                if good:
                    return good[0]
        except Exception as e:
            last = str(e)
        time.sleep(0.3)
    return last


def do_connect(args, url):
    inst = None
    insts = find_instances()
    if insts:
        inst = insts[-1]
    elif args.launch:
        inst = launch_plotjuggler()
    if inst is None:
        log("PlotJuggler 未运行（MCP 实例不存在）。先打开 PlotJuggler（或在 start.sh 里选 y / 加 --plotjuggler）")
        return 2
    mcp = Mcp(inst)
    try:
        st = mcp.call("get_status")
    except (urllib.error.URLError, OSError) as e:
        log("连接 PlotJuggler MCP（端口 %s）失败: %s" % (inst.get("port"), e))
        return 2
    if st.get("user_dialog"):
        log("PlotJuggler 有对话框打开（%s），请先关掉它" % st.get("user_dialog"))
        return 2

    live, dead = stream_datasets(st, url)
    for d in dead:
        try:
            mcp.call("unload_file", {"dataset": d["id"], "wait_s": 2})
            log("卸载旧数据集：%s（dataset %s）" % (d.get("name"), d.get("id")))
        except Exception:
            pass
    if live:
        ds = live[0]
        log("复用已有数据流：%s（dataset %s）" % (ds.get("name"), ds.get("id")))
    else:
        try:
            r = mcp.call("start_stream", {"source": STREAM_SOURCE,
                                          "config": {"url": url}, "wait_s": 10})
        except Exception as e:
            log("start_stream 失败: %s" % e)
            return 2
        log("start_stream: %s" % (json.dumps(r, ensure_ascii=False)[:160]))
        # 等 dataset 出现
        ds = None
        deadline = time.time() + 10
        while time.time() < deadline:
            time.sleep(0.3)
            st2 = mcp.call("get_status")
            live2, _ = stream_datasets(st2, url)
            if live2:
                ds = live2[0]
                break
        if ds is None:
            log("流已发起但还没看到 dataset；稍后 PlotJuggler 里应会出现 [stream] Foxglove Bridge")
            ds = {"name": "(pending)", "id": None}
        else:
            log("已连接数据流：%s（dataset %s）← %s" % (ds.get("name"), ds.get("id"), url))

    top = wait_topic(mcp, 25.0)
    has_fields = isinstance(top, dict) and top.get("fields", 0) > 0
    if has_fields:
        log("收到 %s（%d 个数值字段）" % (TOPIC, top.get("fields", 0)))
    else:
        log("等 %s 字段超时（哨兵还没出第一帧 plot 数据？）" % TOPIC)
        if not args.no_tabs:
            log("先不建曲线页签；哨兵出帧后再跑一次 pj_connect.py 即可（数据流已连好，不用重连）")
            return 0

    if not args.no_tabs:
        close_our_tabs(mcp)
        built = build_tabs(mcp)
        for tab, title, n, total, missing in built:
            extra = ("，缺: " + ", ".join(missing)) if missing else ""
            log("页签「%s」: %d/%d 条曲线%s" % (title, n, total, extra))
        if built:
            try:
                mcp.call("plot_tab", {"action": "focus", "tab": built[0][0]})
            except Exception:
                pass
    log("完成。PlotJuggler 左侧 Datasets 里选 [stream] Foxglove Bridge，"
        "曲线在 /sentry/raw/<字段>；也可以自己在左边树里拖任意字段到图上")
    return 0


def do_status():
    insts = find_instances()
    if not insts:
        log("没有运行中的 PlotJuggler（MCP 实例不存在）")
        return 1
    inst = insts[-1]
    log("PlotJuggler pid=%s MCP 端口=%s（共 %d 个实例）" % (inst.get("pid"), inst.get("port"), len(insts)))
    mcp = Mcp(inst)
    try:
        st = mcp.call("get_status")
    except Exception as e:
        log("get_status 失败: %s" % e)
        return 1
    print(json.dumps(st, ensure_ascii=False, indent=2))
    try:
        print("tabs:", json.dumps(mcp.call("plot_tab", {"action": "list"}), ensure_ascii=False))
    except Exception as e:
        print("tabs: 失败", e)
    return 0


def do_stop(args, url):
    insts = find_instances()
    if not insts:
        log("没有运行中的 PlotJuggler，无需停止")
        return 0
    mcp = Mcp(insts[-1])
    stopped = stop_streams(mcp, url, unload=args.unload)
    closed = [] if args.keep_tabs else close_our_tabs(mcp)
    log("已停止流: %s；关闭页签: %s" % (stopped or "无", closed or "无（保留）"))
    return 0


def default_port():
    try:
        with open(PORT_FILE, "r", encoding="utf-8") as f:
            return int(f.read().strip())
    except (OSError, ValueError):
        return 8767


def main():
    ap = argparse.ArgumentParser(description="功能14.1 PlotJuggler 4 适配（MCP 自动连接 + 建曲线页签）")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--ws-port", type=int, default=0,
                    help="tune141_bridge 的 PlotJuggler 专用 WS 端口（默认读 _run/14.1_serial/pj_ws_port，否则 8767）")
    ap.add_argument("--launch", action="store_true", help="没有运行中的 PlotJuggler 时自动启动 plotjuggler4 --mcp")
    ap.add_argument("--no-tabs", action="store_true", help="只连接数据流，不建曲线页签")
    ap.add_argument("--status", action="store_true", help="打印 PlotJuggler 当前状态")
    ap.add_argument("--stop", action="store_true", help="停掉连到本端口的流并关闭本脚本建的页签")
    ap.add_argument("--unload", action="store_true", help="配合 --stop：同时卸载该流数据集")
    ap.add_argument("--keep-tabs", action="store_true", help="配合 --stop：保留曲线页签（只看最后数据）")
    args = ap.parse_args()
    port = args.ws_port or default_port()
    url = url_for(args.host, port)

    if args.status:
        return do_status()
    if args.stop:
        return do_stop(args, url)
    return do_connect(args, url)


if __name__ == "__main__":
    sys.exit(main() or 0)
