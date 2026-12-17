#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""
make_layout.py —— 生成功能12 的 Foxglove 布局（ROS2 接口 + 43B/38B 合并帧 + 导航选点 + 视觉调试）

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

功能12 的布局原则（调试优先，全部为真实通道）：
  * 每一块面板都绑在 C++ 实际发布的通道上，没有任何"造出来的"/"占位"的曲线；
  * 3D 场景 /scene 同时含自瞄场景与导航顶点（nav_v*/nav_path/nav_goal）；
  * 新增 ROS2 接口面板（ros2_pub_*、enemy/autoaim 计数）与合并帧/导航面板
    （frame_merged、combined_seq、nav_vx/wz、nav_age_ms 等）；
  * HTML 查看器 viewer.html 承担"选择顶点"的交互（Foxglove 3D 面板本身不支持点选）。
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
T_PNP = "/sentry/pnp"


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
    """视觉 3D 面板（仿 tracker_part.json 的 3D 布局，跟踪云台近景）。

    键名照抄 Foxglove 自己保存的布局（thetaOffset 而非 theta）；
    多写未知键在 2.42 会被丢字段甚至整块报错，所以只保留实测存在的键。
    `general` 必须给（哪怕空对象）：导入布局是整份替换不合并默认值，缺它面板
    会被当作未初始化。

    与旧版（followTf=world，6.5 m 远景）的区别，参照 tracker_part.json：
      * followTf = "gimbal_link"（桥里发 world→gimbal_link 的 /tf，旋转=云台 q），
        followMode="follow-pose"：视角随云台转，装甲板始终在正前方近景；
      * 机位拉近到 3.2 m、fovy 40°、phi 58°，接近 tracker_part 的 2.44 m / 40°；
      * topics 仍用本项目的 /scene（里面已画云台/装甲板/目标/瞄准点/弹道/PnP 黄十字）。
    """
    return {
        "general": {},
        "cameraState": {
            "distance": 3.2,
            "perspective": True,
            "phi": 58.0,
            "thetaOffset": 30.0,
            "target": [0, 0, 0.25],
            "targetOffset": [0, 0, 0],
            "targetOrientation": [0, 0, 0, 1],
            "fovy": 40.0,
            "near": 0.1,
            "far": 3000.0,
        },
        "followMode": "follow-pose",
        "followTf": "gimbal_link",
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
        # ---- 视觉世界（云台/装甲板/弹道 + 相机图像与视锥 + 导航顶点/路径）
        "3D!vision": scene3d(),

        # ---- 图像：标注图 / 原图
        "Image!ann": image(T_ANN),
        "Image!raw": image(T_RAW),

        # ---- 视觉：跟随误差
        "Plot!sentry": plot([
            line("/sentry/err_yaw_deg.data", "yaw err (deg)", "#ff6b6b"),
            line("/sentry/err_pitch_deg.data", "pitch err (deg)", "#4dabf7"),
            line("/sentry/cmd_yaw_deg.data", "cmd yaw (deg)", "#ffd43b"),
            line("/sentry/gimbal_yaw_deg.data", "gimbal yaw (deg)", "#69db7c"),
        ], "deg", 20),
        # ---- 性能与时间是否在走
        "Plot!perf": plot([
            line("/sentry/fps.data", "fps", "#38d9a9"),
            line("/sentry/yolo_ms.data", "yolo (ms)", "#f783ac"),
            line("/sentry/loop_ms.data", "loop (ms)", "#a9e34b"),
            line("/sentry/tx_age_ms.data", "帧年龄 (ms)", "#ffa94d"),
        ], "fps / ms", 12),
        # ---- PnP 原始距离 vs EKF 距离
        "Plot!pnp": plot([
            line("/sentry/pnp_dist.data", "PnP 相机→中心 (m)", "#ffd43b"),
            line("/sentry/pnp_gimbal_dist.data", "PnP 云台→中心 (m)", "#ffa94d"),
            line("/sentry/dist.data", "EKF 云台→目标 (m)", "#4dabf7"),
        ], "m", 20),
        # ---- 合并帧与导航（38B 'S','X' 的导航字段 + UDP 收到的原始值）
        "Plot!nav": plot([
            line("/sentry/nav_vx.data", "tx vx (m/s)", "#38d9a9"),
            line("/sentry/nav_wz.data", "tx wz (rad/s)", "#4dabf7"),
            line("/sentry/nav_rx_vx.data", "rx vx (m/s)", "#ffd43b"),
            line("/sentry/nav_rx_wz.data", "rx wz (rad/s)", "#f783ac"),
            line("/sentry/nav_age_ms.data", "指令年龄 (ms)", "#ffa94d"),
        ], "vx / wz / ms", 15),
        # ---- 合并帧计数与串口下行
        "Plot!tx": plot([
            line("/sentry/frame_id.data", "出图计数 frame_id", "#4dabf7"),
            line("/sentry/tx_seq.data", "下发包号 tx_seq", "#e599f7"),
            line("/sentry/combined_seq.data", "合并帧 combined_seq", "#ffd43b"),
            line("/sentry/nav_packets.data", "UDP 导航指令包数", "#12b886"),
            line("/sentry/rx_hz.data", "上行速率 rx Hz", "#69db7c"),
        ], "计数 / Hz", 12),
        # ---- ROS2 接口（io::ROS2）
        "Plot!ros2": plot([
            line("/sentry/ros2_pub_count.data", "pub 次数", "#4dabf7"),
            line("/sentry/ros2_pub_nonzero.data", "pub 非零(有目标)", "#ff6b6b"),
            line("/sentry/ros2_enemy_msgs.data", "enemy_status 收到", "#ffd43b"),
            line("/sentry/ros2_autoaim_msgs.data", "autoaim_target 收到", "#69db7c"),
            line("/sentry/ros2_pub_x.data", "pub x (m)", "#f783ac"),
            line("/sentry/ros2_pub_y.data", "pub y (m)", "#a9e34b"),
        ], "计数 / m", 20),

        # ---- 状态灯
        "Indicator!mode": indicator(T_MODE, "AUTO_AIM", "IDLE", "#f76707", "#495057", "bulb", 20),
        "Indicator!cam": indicator("/sentry/camera_ok", "CAM OK", "NO CAM", "#37b24d", "#c92a2a"),
        "Indicator!ser": indicator("/sentry/serial_ok", "SERIAL", "SIM", "#37b24d", "#f59f00"),
        "Indicator!lock": indicator("/sentry/target_lock", "LOCK", "----", "#1c7ed6", "#495057"),
        "Indicator!fire": indicator("/sentry/cmd_fire", "FIRE", "HOLD", "#e24b4a", "#3a3f4b", "bulb", 24),
        "Indicator!merged": indicator("/sentry/frame_merged", "X38", "LEGACY", "#37b24d", "#f59f00"),
        "Indicator!nav": indicator("/sentry/nav_sent", "NAV TX", "NO NAV", "#1c7ed6", "#495057"),
        "Indicator!ros2": indicator("/sentry/ros2_ok", "ROS2 OK", "NO ROS2", "#37b24d", "#c92a2a"),

        # ---- 原始 JSON（对象型通道）
        "RawMessages!raw": raw_messages(T_STATE),
        "RawMessages!pnp": raw_messages(T_PNP),
        "RawMessages!nav": raw_messages("/sentry/nav"),
        "RawMessages!ros2": raw_messages("/sentry/ros2"),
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
    """把一串面板自上而下叠起来（pcts 是逐级的相对比例）。"""
    assert len(pcts) == len(ids) - 1, (len(ids), len(pcts))
    node = ids[-1]
    for i in range(len(ids) - 2, -1, -1):
        node = split(ids[i], node, "column", pcts[i])
    return node


def row_of(ids):
    """把一串面板左右均分（每个 1/n）。"""
    n = len(ids)
    node = ids[-1]
    for i in range(n - 2, -1, -1):
        node = split(ids[i], node, "row", 100.0 / (n - i))
    return node


def build_tree():
    """整块画面的拼接（功能12 调试优先）。

        上 50%
          左列 36%: Image!ann (上 44%) / 3D!vision (下 56%)
          中列 26%: Plot!pnp (上 50%) / RawMessages!pnp (下 50%)
          右列 38%: Plot!nav (上 42%) / Plot!tx (下 30%) / Plot!perf (下 28%)
        中 30%
          左列 58%: Plot!ros2 (上 52%) / RawMessages!ros2 (下 48%)
          右列 42%: Plot!sentry (上 50%) / RawMessages!nav (下 50%)
        下 20%
          状态灯一行（8 个）+ RawMessages!raw + Image!raw
    """
    col_a = ladder(["Image!ann", "3D!vision"], [44])
    col_b = ladder(["Plot!pnp", "RawMessages!pnp"], [50])
    col_c = ladder(["Plot!nav", "Plot!tx", "Plot!perf"], [42, 30])
    top_right = split(col_b, col_c, "row", 26.0 / 64.0 * 100.0)
    top = split(col_a, top_right, "row", 36)

    mid_a = ladder(["Plot!ros2", "RawMessages!ros2"], [52])
    mid_b = ladder(["Plot!sentry", "RawMessages!nav"], [50])
    mid = split(mid_a, mid_b, "row", 58)

    lamps = row_of(["Indicator!mode", "Indicator!cam", "Indicator!ser", "Indicator!lock",
                    "Indicator!fire", "Indicator!merged", "Indicator!nav", "Indicator!ros2"])
    bottom = split(lamps, split("RawMessages!raw", "Image!raw", "row", 50), "column", 38)

    lower = split(mid, bottom, "column", 60)
    return split(top, lower, "column", 50)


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
                extra = "  → %s" % cfg["imageMode"].get("imageTopic")
            elif "topicPath" in cfg:
                extra = "  → %s" % cfg["topicPath"]
            elif "path" in cfg:
                extra = "  → %s" % cfg["path"]
            elif "paths" in cfg:
                extra = "  → " + ", ".join(p["value"] for p in cfg["paths"])
            print("%s%s%s" % (pad, node, extra))
            return
        d = "左右" if node["direction"] == "row" else "上下"
        print("%s[%s %d%% / %d%%]" % (pad, d, node["splitPercentage"],
                                      100 - node["splitPercentage"]))
        walk(node["first"], depth + 1)
        walk(node["second"], depth + 1)

    walk(data["layout"])


def main():
    ap = argparse.ArgumentParser(description="生成功能12 的 Foxglove 布局（ROS2 + 合并帧 + 导航）")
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
