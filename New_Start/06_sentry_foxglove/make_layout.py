#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""
make_layout.py —— 生成功能6 的 Foxglove 布局（重写版，面板构成与旧版一致）

代码分三层，改布局时按需只动其中一层：

    1) 面板工厂    image() / plot() / indicator() / scene3d() / raw_messages()
                   只负责「一个面板长什么样」，与摆放位置无关
    2) 面板清单    build_panels()  →  {面板 id: 面板 config}
                   增删面板改这里
    3) 布局树      build_tree()    →  mosaic 树（first / second / direction / splitPercentage）
                   调比例改这里，两个小工具 split()（分两块）和 ladder()（竖着叠一串）

用法：
    /usr/bin/python3 make_layout.py                 # 写同目录 layout.json
    /usr/bin/python3 make_layout.py -o x.json
    /usr/bin/python3 make_layout.py --check         # 生成后调用 tools 里的校验器
    /usr/bin/python3 make_layout.py --tree          # 只打印布局树，不写文件

Foxglove 里导入：Layouts → Import from file → 选 layout.json
导入后建议 Ctrl+S 存成本地布局，之后启动自动恢复。
"""

import argparse
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))

# ---- 话题常量：面板只认这几个字符串，改话题只改这里
T_RAW = "/camera/raw"
T_ANN = "/camera/annotated"
T_SCENE = "/scene"
T_POSE = "/camera/pose"
T_CALIB = "/camera/calib"
T_STATE = "/sentry/raw"
T_MODE = "/sentry/mode"


# =============================================================================
# 1) 面板工厂
# =============================================================================
def image(topic):
    """Image 面板。

    两处坑，缺一处就是**空白且零报错**：

    1) `imageMode` 必须是对象，`imageTopic` 嵌在里面。
       Foxglove 2.42 读的是 config.imageMode.imageTopic（renderer/544.*.js），
       官方"自动生成布局"也是 { imageMode: { imageTopic: topic } }。
       写成 {"imageMode": "image", "imageTopic": topic} 就永远白屏。

    2) 其余 5 个键必须一起给。Image 面板内部也走 ThreeDeeRender，它的默认 config
       就是 asar 里 ru("image") 的返回值：
           ["imageMode", "scene", "imageAnnotations", "transforms", "topics", "layers"]
       "Import from file" 是**整份替换**，不合并默认值 —— 少了 topics，
       跑 `config.topics[topic]` 的地方会抛 TypeError，订阅列表直接构造失败，
       面板一个通道都不订。
    """
    return {
        "imageMode": {"imageTopic": topic},
        "scene": {},
        "imageAnnotations": {},
        "transforms": {},
        "topics": {},
        "layers": {},
    }


def plot(paths, ylabel="", window=12.0):
    """Plot 面板。paths 是 line() 的列表。

    键名以 Foxglove 2.42 的 Plot 面板源码为准（从 app.asar 里核对过）：
      - 曲线数组叫 `paths`（不是 `series`），项里用 value/enabled/color/label
      - 刻度开关叫 `showXAxisLabels` / `showYAxisLabels`，
        以前写的 `showXAxis` / `showYAxis` 是废键，一直被静默忽略
      - x 轴时间窗口：只要给了 `followingViewWidth`，内部 `pt()` 就判成 Sliding；
        再写 `timeWindowMode` 反而可能撞上枚举字符串不一致
      - `isSynced` 有效：「Sync with other plots」，所有 Plot 共用一条时间轴
    `window` 是滑动窗口秒数。原先 30s 太宽——y 轴自动缩放后，
    每秒 0.1ms 级别的抖动在 30 秒跨度里被压成一条直线，看着就像"数据不动"。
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
    """Indicator 面板。新版只认单条 FoxQL 路径，消息体 {"data": x} 所以带 .data。"""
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


def scene3d():
    """3D 面板。

    键名照抄 Foxglove 自己保存的布局（thetaOffset 而非 theta）；
    多写未知键在 2.42 会被丢字段甚至整块报错，所以只保留实测存在的键。
    `general` 必须给（哪怕空对象）：导入布局是整份替换不合并默认值，缺它面板
    会被当作未初始化。
    """
    return {
        "general": {},
        "cameraState": {
            # 新场景的可见范围是「机器人 0.4m + 地面 6m + 视锥 4m」，
            # 11m 的机位会把哨兵缩成一个点，压到 6.5m 刚好装下视锥。
            "distance": 6.5,
            "perspective": True,
            "phi": 55.0,
            "thetaOffset": 35.0,
            "target": [0, 0, 0.25],
            "targetOffset": [0, 0, 0],
            "targetOrientation": [0, 0, 0, 1],
            "fovy": 45.0,
            "near": 0.1,
            "far": 3000.0,
        },
        "followMode": "follow-pose",
        "followTf": "world",
        "scene": {"transforms": {"showLabel": False}},
        "transforms": {},
        "topics": {
            T_SCENE: {"visible": True, "showOutlines": False},
            # PoseInFrame 在 3D 里会被画成红/绿/蓝三色姿态标记，正好糊在视野中央；
            # 相机位姿改由 /scene 里的 cam_body 线框表达，这里关掉更干净。
            T_POSE: {"visible": False},
            # 内参只是给面板做投影用的输入，本身不需要在场景里画东西
            T_CALIB: {"visible": False},
        },
        # /scene 里已经画了带红绿主轴的 1m 网格，再开面板自带的 Grid 会重影
        "layers": {
            "grid_layer": {
                "visible": False,
                "frameLocked": True,
                "label": "Grid",
                "layerId": "foxglove.Grid",
                "frameId": "world",
                "size": 20,
                "divisions": 20,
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


# =============================================================================
# 2) 面板清单
# =============================================================================
def build_panels():
    """返回 {面板 id: 面板 config}。面板 id 会被布局树引用，改名要同步改。"""
    return {
        # ---- 图像（海康相机）：原图 / 标注图
        "Image!raw": image(T_RAW),
        "Image!ann": image(T_ANN),

        # ---- 3D 场景
        "3D!scene": scene3d(),

        # ---- 曲线
        # 误差：四条同量纲（deg）画一起，方便看跟随好坏
        "Plot!err": plot([
            line("/sentry/err_yaw_deg.data", "yaw err (deg)", "#ff6b6b"),
            line("/sentry/err_pitch_deg.data", "pitch err (deg)", "#4dabf7"),
            line("/sentry/cmd_yaw_deg.data", "cmd yaw (deg)", "#ffd43b"),
            line("/sentry/gimbal_yaw_deg.data", "gimbal yaw (deg)", "#69db7c"),
        ], "deg", 20),
        # 弹道/距离单独一图：量纲差太多，混在误差图里会把误差压成一条线
        "Plot!dist": plot([
            line("/sentry/dist.data", "dist (m)", "#ffa94d"),
            line("/sentry/bullet_speed.data", "bullet speed (m/s)", "#9775fa"),
        ], "m / (m/s)", 20),
        # 帧率/耗时：排查卡顿用
        "Plot!perf": plot([
            line("/sentry/fps.data", "fps", "#38d9a9"),
            line("/sentry/yolo_ms.data", "yolo (ms)", "#f783ac"),
            line("/sentry/loop_ms.data", "loop (ms)", "#a9e34b"),
            # 帧年龄 = 现在 - 本帧图像采集时刻。它和 loop_ms 的区别：
            # loop_ms 只是这一圈算得快不快，帧年龄还含"等相机出图"的时间。
            # 相机供帧跟不上时，loop_ms 很漂亮而 tx_age_ms 会一路翘起来。
            line("/sentry/tx_age_ms.data", "frame age (ms)", "#ffa94d"),
        ], "fps / ms", 12),
        # 时间在走的证据 + 下发记账。
        # frame_id 只在出图时自增（img_fps≈15Hz），是一条阶梯上升线；
        # 它一旦走平，说明相机/出图停了，此时 tx_seq 平不是下发的问题。
        # tx_seq 每发一包 +1，跳号 = 丢包；serial=SIM 时恒 0，是正常现象。
        "Plot!tx": plot([
            line("/sentry/frame_id.data", "frame_id (出图计数)", "#4dabf7"),
            line("/sentry/tx_seq.data", "tx seq (下发包号)", "#e599f7"),
            line("/sentry/rx_hz.data", "rx Hz (下位机上行)", "#12b886"),
        ], "计数 / Hz", 12),
        # 直接画 /sentry/raw 里的顶层字段。
        # 和上面那些单字段通道的区别：这里走的是整包 JSON（875B/帧），
        # 用来确认「raw 这条通道本身在流动」，字段名和 RawMessages 面板里看到的完全一致。
        "Plot!raw": plot([
            line("/sentry/raw.frame_id", "raw.frame_id", "#4dabf7"),
            line("/sentry/raw.armor_count", "raw.armor_count", "#ffa94d"),
            line("/sentry/raw.aim_valid", "raw.aim_valid", "#38d9a9"),
            line("/sentry/raw.target_lock", "raw.target_lock", "#ff6b6b"),
        ], "raw 字段", 12),

        # ---- 状态灯
        "Indicator!mode": indicator(T_MODE,
                                    "AUTO_AIM", "IDLE", "#f76707", "#495057", "bulb", 20),
        "Indicator!cam": indicator("/sentry/camera_ok", "CAM OK", "NO CAM", "#37b24d", "#c92a2a"),
        "Indicator!ser": indicator("/sentry/serial_ok", "SERIAL", "SIM", "#37b24d", "#f59f00"),
        "Indicator!lock": indicator("/sentry/target_lock", "LOCK", "----", "#1c7ed6", "#495057"),
        "Indicator!fire": indicator("/sentry/cmd_fire", "FIRE", "HOLD", "#e24b4a", "#3a3f4b", "bulb", 24),

        # ---- 原始 JSON（对象型通道只能用这个看）
        "RawMessages!raw": raw_messages(T_STATE),
    }


# =============================================================================
# 3) 布局树
# =============================================================================
def split(first, second, direction, pct):
    """把两块拼起来。

    direction 语义（Foxglove 2.42 的 CSS 实测）：
        "row"    = 左右并排，竖分隔条，pct 是**左**块宽度占比
        "column" = 上下叠放，横分隔条，pct 是**上**块高度占比
    """
    assert direction in ("row", "column"), direction
    assert 1 <= pct <= 99, pct
    return {"first": first, "second": second,
            "direction": direction, "splitPercentage": pct}


def ladder(ids, pcts):
    """把一串面板自上而下叠起来。

    pcts[i] 是第 i 块占「父节点当前可用空间」的百分比，
    所以最后一个面板不需要 pct（length 比 ids 少 1）。
        ladder([a, b, c], [60, 50]) ==
        {first: a, second: {first: b, second: c, column, 50}, column, 60}
    """
    assert len(pcts) == len(ids) - 1, (len(ids), len(pcts))
    node = ids[-1]
    for i in range(len(ids) - 2, -1, -1):
        node = split(ids[i], node, "column", pcts[i])
    return node


def row_of(ids):
    """把一串面板左右均分（每个 1/n）。

    和 ladder 的区别：ladder 的 pcts 是手写的递推比例，容易算错；
    等宽时直接用 100/(n-i) 递推，n 个面板天然各占 1/n。
    """
    n = len(ids)
    node = ids[-1]
    for i in range(n - 2, -1, -1):
        node = split(ids[i], node, "row", 100.0 / (n - i))
    return node


def build_tree():
    """整块画面的拼接。比例注释是「占父级多少」，改之前先想清楚层级。

    布局目标：**曲线要够宽**。旧版把 5 个状态灯竖着堆成一条 24% 宽的窄带，
    曲线全被挤到左下角一小块，12 秒的抖动压缩在 200px 宽的格子里根本看不出来。
    现在改成：
        上班部分 60% 图像列 | 40% 3D
        下班部分 2×2 曲线（误差/距离、性能/下发+raw）
        最底一条 8% 高的横排状态灯 —— 灯只需要一行字，不需要 1/4 屏宽
    """
    # 上：左图像（原图/标注各半），右 3D
    images = split("Image!raw", "Image!ann", "column", 50)
    top = split(images, "3D!scene", "row", 60)

    # 下左：误差在上、距离在下（都是"看数值"的，上下分比左右分更宽）
    plots_a = split("Plot!err", "Plot!dist", "column", 55)
    # 下右：性能在上，下发序号与 raw 并排在下
    plots_b = split("Plot!perf", split("Plot!tx", "Plot!raw", "row", 50), "column", 50)

    bottom = split(plots_a, plots_b, "row", 50)

    # 上 52% / 下 48%
    work = split(top, bottom, "column", 52)

    # 底部横排：5 个状态灯（各 15.6%）+ 原始 JSON（22%）。
    # RawMessages 给 22% 宽是为了还能看清字段名，高度只有 8% 但能滚动。
    status = row_of([
        "Indicator!mode",
        "Indicator!cam",
        "Indicator!ser",
        "Indicator!lock",
        "Indicator!fire",
        "RawMessages!raw",
    ])

    # 工作区 92% / 状态条 8%
    return split(work, status, "column", 92)


def build():
    return {
        "configById": build_panels(),
        "globalVariables": {},
        "userNodes": {},
        "playbackConfig": {"speed": 1.0},
        "layout": build_tree(),
    }


# =============================================================================
# 自检：面板清单与布局树必须对得上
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


def print_tree():
    data = build()

    def walk(node, depth=0):
        pad = "  " * depth
        if isinstance(node, str):
            cfg = data["configById"][node]
            extra = ""
            mode = (cfg.get("imageMode") or {}).get("imageTopic")
            if mode:
                extra = "  → %s" % mode
            elif "topicPath" in cfg:
                extra = "  → %s" % cfg["topicPath"]
            elif "path" in cfg:
                extra = "  → %s" % cfg["path"]
            print("%s%s%s" % (pad, node, extra))
            return
        d = "左右" if node["direction"] == "row" else "上下"
        print("%s[%s %d%% / %d%%]" % (pad, d, node["splitPercentage"],
                                      100 - node["splitPercentage"]))
        walk(node["first"], depth + 1)
        walk(node["second"], depth + 1)

    walk(data["layout"])


def main():
    ap = argparse.ArgumentParser(description="生成功能6 的 Foxglove 布局")
    ap.add_argument("-o", "--out", default=os.path.join(HERE, "layout.json"))
    ap.add_argument("--check", action="store_true", help="生成后调用 tools/check_foxglove_layout.py")
    ap.add_argument("--tree", action="store_true", help="只打印布局树")
    args = ap.parse_args()

    data = build()
    problems = self_check(data)

    if args.tree:
        print_tree()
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
