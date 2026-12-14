#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""生成"全量"布局：把你保存的 layout_1_link.json 扩成 49 个通道全覆盖。

做法
----
不是重新画一张布局，而是 **读你那份文件**，把它里面 10 个面板原样留下
（id、标题、颜色规则、曲线标签一个不改），再往上加面板，最后重排 mosaic 树
腾出位置。所以导入后你会发现原来的面板都还在，只是位置变了。

为什么只加不改
--------------
`serial_io.py` 的频道表是"只能在末尾追加"的（channelId 就是下标），
这里用同一张表做覆盖检查，能保证布局里引用的每个路径服务端都真的在发。

用法
----
    ./make_layout_all.py                       # 用桌面上那份做底，输出到本目录
    ./make_layout_all.py 底布局.json 输出.json
    ./make_layout_all.py --dry-run             # 只打印覆盖报告，不写文件
"""

import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import serial_io  # noqa: E402  只为拿 FIELDS（导入无副作用）

DEFAULT_BASE = os.path.expanduser("~/桌面/布局/New_start/4/layout_1_link.json")
OUT_NAME = "layout_1_link_all.json"


# ---------------------------------------------------------------- mosaic 工具
def side(*items):
    """横向排（左右并排）。items = (节点, 权重)。"""
    items = list(items)
    if len(items) == 1:
        return items[0][0]
    node, w = items[0]
    rest = sum(x[1] for x in items[1:])
    return {"direction": "row", "first": node, "second": side(*items[1:]),
            "splitPercentage": max(5, round(100.0 * w / (w + rest)))}


def stack(*items):
    """纵向排（上下叠）。items = (节点, 权重)。"""
    items = list(items)
    if len(items) == 1:
        return items[0][0]
    node, w = items[0]
    rest = sum(x[1] for x in items[1:])
    return {"direction": "column", "first": node, "second": stack(*items[1:]),
            "splitPercentage": max(5, round(100.0 * w / (w + rest)))}


# ---------------------------------------------------------------- 面板工具
def series(path, label):
    return {"value": path + ".data", "enabled": True,
            "timestampMethod": "receiveTime", "label": label}


def plot(title, ylabel, *pairs, width=30):
    return {
        "title": title, "showXAxis": True, "showYAxis": True,
        "xAxisVal": "timestamp", "xAxisLabel": "时间", "yAxisLabel": ylabel,
        "isSynced": True, "followingViewWidth": width,
        "legend": {"position": "floating", "visible": True},
        "paths": [series(p, lb) for p, lb in pairs],
    }


def ind(path, rules, fallback_label, size=18):
    return {"path": path + ".data", "fallbackColor": "#6b7280",
            "fallbackLabel": fallback_label, "rules": rules,
            "fontSize": size, "style": "bulb"}


def rule(value, color, label):
    return {"operator": "=", "value": value, "rawValue": value,
            "color": color, "label": label}


# ---------------------------------------------------------------- 新增面板
def build_new_panels():
    p = {}

    # 上行：yaw/pitch 与角速度，全部原样单位（不做任何换算）
    p["Plot!raw"] = plot(
        "上行原始字段：yaw / pitch / 角速度（下位机给的原始单位，未换算）", "raw",
        ("/io/rx_yaw_raw", "yaw_raw(帧内 float)"),
        ("/io/rx_pitch_raw", "pitch_raw(帧内 float)"),
        ("/io/rx_yaw_vel", "yaw_vel"),
        ("/io/rx_pitch_vel", "pitch_vel"),
    )

    # 四元数 4 个原始分量
    p["Plot!quat"] = plot(
        "四元数原始分量 w/x/y/z（帧内 3~18 字节，float32×4）", "q",
        ("/io/rx_q_w", "w"), ("/io/rx_q_x", "x"),
        ("/io/rx_q_y", "y"), ("/io/rx_q_z", "z"),
    )

    # 下发：29 字节帧里的 6 个 float + 换算后的度
    p["Plot!txcmd"] = plot(
        "下发指令角：raw（我写进帧的）vs deg（换算后）", "deg / raw",
        ("/io/tx_yaw_deg", "tx_yaw_deg"), ("/io/tx_pitch_deg", "tx_pitch_deg"),
        ("/io/tx_yaw_raw", "tx_yaw_raw"), ("/io/tx_pitch_raw", "tx_pitch_raw"),
    )

    p["Plot!txdyn"] = plot(
        "下发角速度 / 角加速度（帧内 6 个 float 里的 4 个）", "rad/s, rad/s²",
        ("/io/tx_yaw_vel", "yaw_vel"), ("/io/tx_pitch_vel", "pitch_vel"),
        ("/io/tx_yaw_acc", "yaw_acc"), ("/io/tx_pitch_acc", "pitch_acc"),
    )

    p["Plot!err"] = plot(
        "闭环误差：四元数反解角 − 我下发的角（0 附近 = 跟随正常）", "deg",
        ("/io/err_yaw_deg", "err_yaw"), ("/io/err_pitch_deg", "err_pitch"),
    )

    # 状态位：用 0/1 台阶看状态切换
    p["Plot!flags"] = plot(
        "状态位（0/1 台阶）：mode / control / fire / armed", "0/1",
        ("/io/rx_mode", "rx_mode"), ("/io/tx_mode", "tx_mode(我方)"),
        ("/io/rx_control", "rx_control"),
        ("/io/rx_fire", "rx_fire"), ("/io/tx_active", "tx_active"),
        ("/io/tx_fire", "tx_fire"), ("/io/tx_armed", "tx_armed"),
    )

    p["Plot!txstat"] = plot(
        "下发统计：累计帧 / 写失败 / 帧序号 / 运行秒", "count",
        ("/io/tx_total", "tx_total"), ("/io/tx_err", "tx_err"),
        ("/io/rx_seq", "rx_seq(帧序号)"), ("/io/uptime", "uptime(s)"),
    )

    # 两个字符串型通道用指示灯（Plot 画不了字符串）
    p["Indicator!txmode"] = ind(
        "/io/tx_mode_name",
        [rule("RELEASE", "#3a3f4b", "我方：放行"),
         rule("TRACK", "#2f7de1", "我方：跟踪"),
         rule("TRACK_FIRE", "#e24b4a", "我方：跟踪+开火"),
         rule("none", "#6b7280", "还没发过")],
        "未下发过")

    p["Indicator!txsrc"] = ind(
        "/io/tx_src_name",
        [rule("udp", "#20a060", "来源：UDP/tx.py"),
         rule("ws", "#a855f7", "来源：Foxglove"),
         rule("none", "#6b7280", "来源：无")],
        "无指令")

    # 整帧报文：43 字节 hex + 全部字段，一个面板看全
    p["RawMessages!frame"] = {"topicPath": "/io/rx_frame"}

    return p


# ---------------------------------------------------------------- 主流程
def collect_paths(cfg):
    """把一个布局里引用到的所有 topic 抠出来（Plot 的 value / RawMessages 的 topicPath）。"""
    out = set()
    for c in cfg.values():
        if not isinstance(c, dict):
            continue
        for s in c.get("paths", []) or []:
            v = s.get("value") if isinstance(s, dict) else None
            if isinstance(v, str) and v.startswith("/io/"):
                out.add(v[:-5] if v.endswith(".data") else v)
        t = c.get("topicPath")
        if isinstance(t, str) and t.startswith("/io/"):
            out.add(t)
        v = c.get("path")            # Indicator 的 FoxQL 单条路径
        if isinstance(v, str) and v.startswith("/io/"):
            out.add(v.split(".data")[0])
    return out


def main(argv):
    args = [a for a in argv[1:] if not a.startswith("--")]
    dry = "--dry-run" in argv
    base_path = args[0] if args else DEFAULT_BASE
    if not os.path.isfile(base_path):
        fallback = os.path.join(HERE, "layout_1_link.json")
        if os.path.isfile(fallback):
            print(f"[warn] {base_path} 不存在，改用 {fallback}")
            base_path = fallback
        else:
            sys.exit(f"[fail] 找不到基础布局 {base_path}")
    out_path = args[1] if len(args) > 1 else os.path.join(HERE, OUT_NAME)

    base = json.load(open(base_path, encoding="utf-8"))
    cfg = dict(base.get("configById") or {})
    keep = len(cfg)

    new = build_new_panels()
    for k, v in new.items():
        if k in cfg:
            print(f"[warn] 面板 id 冲突，覆盖：{k}")
        cfg[k] = v

    # 你原本的 Plot!age 只画了"最近一帧距今"，这里再挂一条"相邻两帧间隔"，
    # 两个一起看才能分清"没数据"和"数据在抖"。原有两条曲线不动。
    age = cfg.get("Plot!age")
    if isinstance(age, dict):
        have = {(s or {}).get("value") for s in age.get("paths", [])}
        if "/io/rx_dt_ms.data" not in have:
            age.setdefault("paths", []).append(series("/io/rx_dt_ms", "rx_dt_ms(帧间隔)"))

    # 排布：6 条横带。原来 10 个面板分散在各带里，位置变了但都在。
    band_ind = side(("Indicator!rxalive", 1), ("Indicator!verdict", 1),
                    ("Indicator!txmode", 1), ("Indicator!armed", 1),
                    ("Indicator!txsrc", 1), ("Indicator!mode", 1))
    band_frame = side(("RawMessages!frame", 38), ("Plot!raw", 62))
    band_att = side(("Plot!att", 1), ("Plot!quat", 1), ("Plot!ball", 1))
    band_link = side(("Plot!rate", 1), ("Plot!age", 1), ("Plot!crc", 1))
    band_tx = side(("Plot!txcmd", 1), ("Plot!txdyn", 1), ("Plot!err", 1))
    band_sum = side(("Plot!count", 1), ("Plot!flags", 1), ("Plot!txstat", 1))

    layout = stack((band_ind, 8), (band_frame, 20), (band_att, 18),
                   (band_link, 18), (band_tx, 18), (band_sum, 18))

    # 树上出现的面板必须在 configById 里，反之亦然
    seen = set()

    def walk(n):
        if isinstance(n, dict) and "first" in n:
            walk(n["first"])
            walk(n["second"])
        else:
            seen.add(n)
    walk(layout)
    miss_cfg = seen - set(cfg)
    unused = set(cfg) - seen
    if miss_cfg:
        sys.exit(f"[fail] 树里引用了不存在的面板 id：{sorted(miss_cfg)}")
    for k in sorted(unused):
        print(f"[warn] 面板没进树（会被丢弃）：{k}")

    used = collect_paths({k: cfg[k] for k in seen})
    fields = {"/io/" + f for f in serial_io.FIELDS}
    missing = sorted(fields - used)
    extra = sorted(used - fields)

    print(f"基础布局：{base_path}（原有 {keep} 个面板，原样保留）")
    print(f"输出    ：{out_path}")
    print(f"面板    ：{len(seen)} 个（新增 {len(new)}）")
    print(f"通道    ：服务发 {len(fields)} 个，布局引用 {len(used)} 个，"
          f"覆盖 {len(used & fields)}/{len(fields)}")
    if missing:
        print(f"[warn] 布局里没引用到的通道（{len(missing)}）：{missing}")
    if extra:
        print(f"[warn] 布局引用了服务端没有的通道（{len(extra)}）：{extra}")
    if not missing and not extra:
        print("覆盖检查：49/49 全部有面板，没有多余引用 ✓")

    if dry:
        print("（--dry-run，未写文件）")
        return 0

    out = {
        "configById": cfg,
        "globalVariables": base.get("globalVariables") or {},
        "userNodes": base.get("userNodes") or {},
        "playbackConfig": base.get("playbackConfig") or {"speed": 1},
        "layout": layout,
    }
    with open(out_path, "w", encoding="utf-8") as f:
        json.dump(out, f, ensure_ascii=False, indent=1)
    print(f"[ok] 已写入 {out_path}")

    # 底布局来自桌面就把全量版也放一份在旁边，方便直接在 Studio 里导入
    d = os.path.dirname(os.path.abspath(base_path))
    if os.path.isdir(d) and os.path.abspath(d) != HERE:
        side_path = os.path.join(d, OUT_NAME)
        with open(side_path, "w", encoding="utf-8") as f:
            json.dump(out, f, ensure_ascii=False, indent=1)
        print(f"[ok] 同时放了一份到 {side_path}（原文件未动）")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
