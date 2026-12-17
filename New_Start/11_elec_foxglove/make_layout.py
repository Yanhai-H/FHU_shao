#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""make_layout.py —— 功能11 的 Foxglove 布局（从功能7 的 Youhua.json 复制一份后修改）

来源：本目录的 Youhua.json 是从 ../07_sentry_lidar_foxglove/Youhua.json 原样复制
过来的底版（21 面板：视觉 + 雷达）。本脚本**保留它的顶层结构与面板写法**
（configById / globalVariables / userNodes / playbackConfig / layout，以及
plot()/line()/indicator()/raw_messages()/3D 面板的键名与配色风格），把面板清单
与布局树换成「电控上报 43B 帧」的通道：

    视觉/雷达面板（图像、点云、PnP、导航…）  →  电控面板（姿态/角速度/四元数/弹道/链路）
    /sentry/* /lidar/* /camera/*             →  /elec/*
    3D!vision + 3D!map                       →  3D!attitude（跟随云台近景）
                                                 + 3D!world（固定世界视角看云台转）

布局树骨架沿用 Youhua.json：
    上 54%  ← 三列（左 40% 曲线+3D / 中 26% 链路曲线+状态 JSON / 右 34% 3D+四元数）
    中 20%  ← 一行四张曲线
    底 ~26% ← 状态灯 + 原始 JSON

用法：
    /usr/bin/python3 make_layout.py            # 生成同目录 layout.json
    /usr/bin/python3 make_layout.py --check    # 生成后调用 tools 校验器
    /usr/bin/python3 make_layout.py --tree     # 只打印布局树
"""

import argparse
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
BASE = os.path.join(HERE, "Youhua.json")     # 从 07 复制来的底版

# ---- 话题常量
T_SCENE = "/elec/scene"
T_RAW = "/elec/raw"
T_STATUS = "/elec/status"
T_LINK = "/elec/link"
T_AIM = "/elec/aim"


# =============================================================================
# 1) 面板工厂（键名与 07/make_layout.py 保持一致，实测过 Foxglove 2.42）
# =============================================================================
def plot(paths, ylabel="", window=12.0):
    """Plot 面板。paths 是 line() 的列表。

    与 Youhua.json 相同：x 轴用 timestamp，滑动窗口 followingViewWidth，
    所有 Plot 用 isSynced 共用一条时间轴。消息时间戳由 elec_foxglove.py 在
    **收到电控帧时**本地记录，所以这条时间轴跟着真实时间走。
    """
    return {
        "showXAxisLabels": True,
        "showYAxisLabels": True,
        "showLegend": True,
        "xAxisVal": "timestamp",
        "xAxisLabel": "时间",
        "isSynced": True,
        "followingViewWidth": window,
        "playbackBarPosition": "right",
        "paths": paths,
        "yAxisLabel": ylabel,
        "legend": {"position": "floating"},
    }


def line(path, label, color):
    """Plot 里的一条曲线。path 必须是 `<topic>.data`。"""
    return {
        "value": path,
        "enabled": True,
        "label": label,
        "color": color,
        "timestampMethod": "receiveTime",
    }


def indicator(topic, on_label="ON", off_label="OFF",
              on_color="#37b24d", off_color="#495057",
              style="circle", size=18):
    """Indicator 面板：消息体 {"data": bool}，规则匹配 True/False。"""
    return {
        "path": "%s.data" % topic,
        "fallbackColor": "#6b7280",
        "fallbackLabel": "NO DATA",
        "rules": [
            {"operator": "=", "value": True, "rawValue": True,
             "color": on_color, "label": on_label},
            {"operator": "=", "value": False, "rawValue": False,
             "color": off_color, "label": off_label},
        ],
        "fontSize": size,
        "style": style,
    }


def raw_messages(topic):
    """RawMessages 面板，看嵌套 JSON 用（Plot 画不了对象型通道）。"""
    return {
        "topicPath": topic,
        "diffEnabled": False,
        "diffMethod": "custom",
        "diffTopicPath": "",
        "showFullMessageForDiff": False,
        "fontSize": 11,
    }


def scene3d(follow_tf="gimbal_link", distance=2.6, phi=58.0, fovy=40.0,
            target=None, near=0.1, far=3000.0):
    """3D 面板（照 07/Youhua.json 的 3D!vision 键名）。

    followTf="gimbal_link"：跟随云台（云台转视角就转，看本体近景）；
    followTf="world"      ：固定世界视角（看云台在网格上怎么转）。
    /elec/scene 里 ground_* 在 world 系，body/barrel/axis_*/label 在 gimbal_link 系，
    gimbal_link 的姿态由 /tf（旋转 = 电控四元数 q）给出。
    """
    return {
        "general": {},
        "cameraState": {
            "distance": distance,
            "perspective": True,
            "phi": phi,
            "thetaOffset": 30.0,
            "target": target if target is not None else [0, 0, 0.05],
            "targetOffset": [0, 0, 0],
            "targetOrientation": [0, 0, 0, 1],
            "fovy": fovy,
            "near": near,
            "far": far,
        },
        "followMode": "follow-pose",
        "followTf": follow_tf,
        "scene": {"transforms": {"showLabel": False}},
        "transforms": {},
        "topics": {
            T_SCENE: {"visible": True, "showOutlines": False},
        },
        # /elec/scene 里已经画了 1m 网格，再开面板自带 Grid 会重影
        "layers": {
            "grid_layer": {
                "visible": False,
                "frameLocked": True,
                "label": "Grid",
                "layerId": "foxglove.Grid",
                "frameId": "world",
                "size": 10,
                "divisions": 10,
                "lineWidth": 1,
                "color": "#248eff",
                "position": [0, 0, 0],
                "rotation": [0, 0, 0],
                "order": 1,
            }
        },
        "publish": {
            "type": "point",
            "poseTopic": "/move_base_simple/goal",
            "pointTopic": "/clicked_point",
            "poseEstimateTopic": "/initialpose",
            "poseEstimateXDeviation": 0.5,
            "poseEstimateYDeviation": 0.5,
            "poseEstimateThetaDeviation": 0.26179939,
        },
        "imageMode": {},
    }


# =============================================================================
# 2) 面板清单（电控数据）
# =============================================================================
def build_panels():
    return {
        # ---- 3D：跟随云台近景 / 固定世界视角
        "3D!attitude": scene3d("gimbal_link", distance=2.6, phi=58.0, fovy=40.0,
                               target=[0, 0, 0.05]),
        "3D!world": scene3d("world", distance=4.2, phi=62.0, fovy=45.0,
                            target=[0, 0, 0.1], near=0.05, far=100.0),

        # ---- 姿态角：yaw / pitch（度）
        "Plot!angle": plot([
            line("/elec/yaw_deg.data", "yaw (°)", "#ffd43b"),
            line("/elec/pitch_deg.data", "pitch (°)", "#4dabf7"),
        ], "deg", 20),

        # ---- 角速度：yaw_vel / pitch_vel（rad/s）
        "Plot!rate": plot([
            line("/elec/yaw_vel.data", "yaw_vel (rad/s)", "#ff6b6b"),
            line("/elec/pitch_vel.data", "pitch_vel (rad/s)", "#69db7c"),
        ], "rad/s", 20),

        # ---- 四元数（电控上报的 q，w/x/y/z）
        "Plot!quat": plot([
            line("/elec/qw.data", "qw", "#4dabf7"),
            line("/elec/qx.data", "qx", "#ff6b6b"),
            line("/elec/qy.data", "qy", "#69db7c"),
            line("/elec/qz.data", "qz", "#ffd43b"),
        ], "quat", 20),

        # ---- 弹道：弹速 / 累计弹数
        "Plot!ballistic": plot([
            line("/elec/bullet_speed.data", "弹速 (m/s)", "#ffa94d"),
            line("/elec/bullet_count.data", "累计弹数", "#e599f7"),
        ], "m/s / 发", 20),

        # ---- 模式（0 空闲 / 1 自瞄 / 2 小符 / 3 大符）
        "Plot!mode": plot([
            line("/elec/mode.data", "mode", "#38d9a9"),
        ], "mode", 20),

        # ---- 链路：收帧频率 / 帧间隔（时间戳是本地收帧时记的）
        "Plot!link": plot([
            line("/elec/rx_hz.data", "收帧频率 (Hz)", "#38d9a9"),
            line("/elec/dt_ms.data", "帧间隔 (ms)", "#ffa94d"),
        ], "Hz / ms", 20),

        # ---- 四元数模长（正常应恒为 1，用来发现下位机四元数异常）
        "Plot!qnorm": plot([
            line("/elec/q_norm.data", "|q|", "#ffd43b"),
        ], "|q|", 20),

        # ---- 状态灯
        "Indicator!link": indicator(T_LINK, "LINK", "NO DATA",
                                    "#37b24d", "#c92a2a", "circle", 18),
        "Indicator!aim": indicator(T_AIM, "AUTO_AIM", "IDLE/BUFF",
                                   "#f76707", "#495057", "bulb", 20),

        # ---- 原始 JSON
        "RawMessages!raw": raw_messages(T_RAW),
        "RawMessages!status": raw_messages(T_STATUS),
    }


# =============================================================================
# 3) 布局树（沿用 Youhua.json 的骨架）
# =============================================================================
def split(first, second, direction, pct):
    assert direction in ("row", "column"), direction
    assert 1 <= pct <= 99, pct
    return {"first": first, "second": second,
            "direction": direction, "splitPercentage": pct}


def ladder(ids, pcts):
    assert len(pcts) == len(ids) - 1, (len(ids), len(pcts))
    node = ids[-1]
    for i in range(len(ids) - 2, -1, -1):
        node = split(ids[i], node, "column", pcts[i])
    return node


def row_of(ids):
    n = len(ids)
    node = ids[-1]
    for i in range(n - 2, -1, -1):
        node = split(ids[i], node, "row", 100.0 / (n - i))
    return node


def build_tree():
    """整块画面（骨架同 Youhua.json：上 54% 三列 / 中曲线 / 底状态条）。

        上 54%
          左列 40%: Plot!angle (上 40%) / 3D!attitude (下 60%)
          中列 26%: Plot!link  (上 46%) / RawMessages!status (下 54%)
          右列 34%: 3D!world   (上 58%) / Plot!quat (下 42%)
        中 22%  ← 一行四张曲线：角速度 / 弹道 / 模式 / |q|
        底 24%  ← 两个状态灯 + 原始 JSON
    """
    col_a = ladder(["Plot!angle", "3D!attitude"], [40])
    col_b = ladder(["Plot!link", "RawMessages!status"], [46])
    col_c = ladder(["3D!world", "Plot!quat"], [58])
    top_right = split(col_b, col_c, "row", 26.0 / 60.0 * 100.0)
    top = split(col_a, top_right, "row", 40)

    plots = row_of(["Plot!rate", "Plot!ballistic", "Plot!mode", "Plot!qnorm"])
    status = split(row_of(["Indicator!link", "Indicator!aim"]),
                   "RawMessages!raw", "row", 22)
    lower = split(plots, status, "column", 76)
    return split(top, lower, "column", 54)


def build():
    """读取从 07 复制来的 Youhua.json 底版，替换 configById / layout，保留其余顶层键。"""
    with open(BASE, "r", encoding="utf-8") as f:
        base = json.load(f)
    out = {
        "configById": build_panels(),
        "globalVariables": base.get("globalVariables", {}),
        "userNodes": base.get("userNodes", {}),
        "playbackConfig": base.get("playbackConfig", {"speed": 1.0}),
        "layout": build_tree(),
    }
    return out, base


# =============================================================================
# 自检
# =============================================================================
def self_check(data):
    panels = data["configById"]
    used, problems = [], []

    def walk(node):
        if isinstance(node, str):
            used.append(node)
        elif isinstance(node, dict):
            walk(node["first"])
            walk(node["second"])
        else:
            problems.append("布局树里出现非法节点: %r" % (node,))

    walk(data["layout"])
    for pid in used:
        if pid not in panels:
            problems.append("布局引用了不存在的面板 id: %s" % pid)
    for pid in panels:
        if pid not in used:
            problems.append("面板 %s 没被布局树引用（导入后不会显示）" % pid)
    if len(used) != len(set(used)):
        problems.append("同一个面板被放了两次: %s" % used)
    return problems


def print_tree(data):
    def walk(node, depth=0):
        pad = "  " * depth
        if isinstance(node, str):
            cfg = data["configById"][node]
            extra = ""
            if "topicPath" in cfg:
                extra = "  → %s" % cfg["topicPath"]
            elif "path" in cfg:
                extra = "  → %s" % cfg["path"]
            elif "paths" in cfg:
                extra = "  → " + ", ".join(p["value"] for p in cfg["paths"])
            elif cfg.get("followTf"):
                extra = "  → followTf=%s, topics=%s" % (
                    cfg["followTf"], ", ".join(cfg.get("topics", {}).keys()))
            print("%s%s%s" % (pad, node, extra))
            return
        d = "左右" if node["direction"] == "row" else "上下"
        print("%s[%s %d%% / %d%%]" % (pad, d, node["splitPercentage"],
                                      100 - node["splitPercentage"]))
        walk(node["first"], depth + 1)
        walk(node["second"], depth + 1)

    walk(data["layout"])


def main():
    ap = argparse.ArgumentParser(description="生成功能11（电控）的 Foxglove 布局")
    ap.add_argument("-o", "--out", default=os.path.join(HERE, "layout.json"))
    ap.add_argument("--check", action="store_true", help="生成后调用 tools/check_foxglove_layout.py")
    ap.add_argument("--tree", action="store_true", help="只打印布局树，不写文件")
    args = ap.parse_args()

    data, base = build()
    problems = self_check(data)
    print("底版 %s（%d 个面板）→ 功能11 %d 个面板"
          % (os.path.basename(BASE), len(base.get("configById", {})), len(data["configById"])))

    if args.tree:
        print_tree(data)
        for p in problems:
            print("[!] " + p)
        return 1 if problems else 0

    with open(args.out, "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)
    print("已生成 %s（%d 个面板）" % (args.out, len(data["configById"])))
    for k in data["configById"]:
        print("  -", k)
    for p in problems:
        print("[!] " + p)

    rc = 1 if problems else 0
    if args.check:
        checker = os.path.join(ROOT, "tools", "check_foxglove_layout.py")
        if not os.path.exists(checker):
            print("[warn] 找不到 %s，跳过校验" % checker)
            return rc
        rc |= subprocess.run(["/usr/bin/python3", checker, args.out]).returncode
    return rc


if __name__ == "__main__":
    sys.exit(main())
