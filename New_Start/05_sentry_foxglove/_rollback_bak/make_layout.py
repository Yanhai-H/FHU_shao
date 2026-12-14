#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""
make_layout.py —— 生成功能5专用的 Foxglove 布局

布局目标（一眼看全四件事）：
    左半  相机实时 + 标注图（上下各一）
    右上  3D 场景（装甲板姿态、目标中心、瞄准点、弹道、云台三轴、地面网格）
    右下  误差曲线（Plot）+ 状态指标（Indicator）+ 原始 JSON（RawMessages）

用法：
    /usr/bin/python3 make_layout.py              # 写到同目录 layout.json
    /usr/bin/python3 make_layout.py -o x.json
    /usr/bin/python3 make_layout.py --check      # 生成后立刻用 tools 里的校验器验证

Foxglove 里导入：Layouts → Import from file → 选 layout.json
注意：Foxglove 会记住当前布局，导入后请在下拉里手动切到 "sentry (功能5)"。
"""

import argparse
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))


def image_panel(topic):
    # ⚠ imageMode 必须是**对象**，imageTopic 嵌在它里面。
    # 这是从 Foxglove 2.42 自己的打包代码里挖出来的（renderer/544.*.js）：
    #   运行时一律读 config.imageMode.imageTopic / config.imageMode.calibrationTopic
    #   官方"自动生成布局"（renderer/8789.*.js）也是
    #       o[panelId] = { imageMode: { imageTopic: topicName } }
    # 曾写成 {"imageMode": "image", "imageTopic": topic}（imageMode 是字符串），
    # 结果 config.imageMode.imageTopic === undefined，面板永远空白且不报错。
    #
    # ⚠⚠ 另外**必须把其余默认键一起写全**。官方那段 {imageMode:{...}} 只是"新建面板时
    # 覆盖到默认 config 上"的片段，面板 ctor 会给它补上 scene/topics/layers…；
    # 而 Import from file 是**整份替换**，不合并默认值。缺了 topics，ThreeDeeRender 的
    # 订阅选择处会算 `config.topics[topic]` → TypeError，订阅列表构造不出来 → 面板
    # 一个通道都不订（图像订阅=0），依旧零报错。键名取自 asar 里的
    #   ru("image") → ["imageMode","scene","imageAnnotations","transforms","topics","layers"]
    return {
        "imageMode": {"imageTopic": topic},
        "scene": {},
        "imageAnnotations": {},
        "transforms": {},
        "topics": {},
        "layers": {},
    }


def plot_panel(paths, ylabel=""):
    return {
        "showXAxis": True,
        "showYAxis": True,
        "xAxisVal": "timestamp",
        "xAxisLabel": "时间",
        "isSynced": True,
        "followingViewWidth": 30,
        "paths": paths,
        "yAxisLabel": ylabel,
        "legend": {"position": "floating", "visible": True},
    }


def indicator_panel(topic, on_label="ON", off_label="OFF", on_color="#37b24d",
                    off_color="#495057", style="circle", size=18):
    # 新版 Indicator 只认单条 FoxQL 路径；消息体是 {"data": x} 所以要带 .data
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


def line(value, label, color):
    return {
        "value": value,
        "enabled": True,
        "label": label,
        "color": color,
        "timestampMethod": "receiveTime",
    }


def scene_panel():
    # 键名照抄 Foxglove 自己保存的布局（thetaOffset 而非 theta），
    # 多写未知键在 2.42 会被丢字段甚至整块面板报错，所以只保留实测存在的键
    return {
        # ru("3d") 的默认键列表是 ["general","scene","cameraState","transforms",
        # "topics","layers","publish"]，导入布局是整份替换不合并默认值，缺 general 会被
        # 面板当作未初始化（3D 能显示但设置项异常），这里补上空对象。
        "general": {},
        "cameraState": {
            "distance": 11.0,
            "perspective": True,
            "phi": 62.0,
            "thetaOffset": 42.0,
            "target": [0, 0, 0],
            "targetOffset": [0, 0, 0],
            "targetOrientation": [0, 0, 0, 1],
            "fovy": 45.0,
            "near": 0.3,
            "far": 3000.0,
        },
        "followMode": "follow-pose",
        "followTf": "world",
        "scene": {"transforms": {"showLabel": False}},
        "transforms": {},
        "topics": {
            "/scene": {"visible": True, "showOutlines": False},
            "/camera/pose": {"visible": True},
            "/camera/calib": {"visible": True},
        },
        # 地面网格用 3D 面板自带的 Grid 层，比在 C++ 里画方块干净
        "layers": {
            "grid_layer": {
                "visible": True,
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


def build():
    config = {}
    tree = {}

    # ---- 面板定义
    config["Image!raw"] = image_panel("/camera/raw")
    config["Image!ann"] = image_panel("/camera/annotated")
    config["3D!scene"] = scene_panel()

    config["Plot!err"] = plot_panel([
        line("/sentry/err_yaw_deg.data", "yaw err (deg)", "#ff6b6b"),
        line("/sentry/err_pitch_deg.data", "pitch err (deg)", "#4dabf7"),
        line("/sentry/cmd_yaw_deg.data", "cmd yaw (deg)", "#ffd43b"),
        line("/sentry/gimbal_yaw_deg.data", "gimbal yaw (deg)", "#69db7c"),
    ], "deg")

    # 弹道/距离单独一图：量纲差太多，混在误差图里会把误差压成一条线
    config["Plot!dist"] = plot_panel([
        line("/sentry/dist.data", "dist (m)", "#ffa94d"),
        line("/sentry/bullet_speed.data", "bullet speed (m/s)", "#9775fa"),
    ], "m / (m/s)")

    # 帧率/耗时：排查卡顿用
    config["Plot!perf"] = plot_panel([
        line("/sentry/fps.data", "fps", "#38d9a9"),
        line("/sentry/yolo_ms.data", "yolo (ms)", "#f783ac"),
        line("/sentry/loop_ms.data", "loop (ms)", "#a9e34b"),
    ], "fps / ms")

    config["Indicator!mode"] = indicator_panel(
        "/sentry/mode", "AUTO_AIM", "IDLE", "#f76707", "#495057", "bulb", 20)
    config["Indicator!cam"] = indicator_panel(
        "/sentry/camera_ok", "CAM OK", "NO CAM", "#37b24d", "#c92a2a")
    config["Indicator!ser"] = indicator_panel(
        "/sentry/serial_ok", "SERIAL", "SIM", "#37b24d", "#f59f00")
    config["Indicator!lock"] = indicator_panel(
        "/sentry/target_lock", "LOCK", "----", "#1c7ed6", "#495057")
    config["Indicator!fire"] = indicator_panel(
        "/sentry/cmd_fire", "FIRE", "HOLD", "#e24b4a", "#3a3f4b", "bulb", 24)
    config["RawMessages!raw"] = {
        "topicPath": "/sentry/raw",
        "diffEnabled": False,
        "diffMethod": "custom",
        "diffTopicPath": "",
        "showFullMessageForDiff": False,
        "fontSize": 11,
    }

    # ---- 布局树
    # direction 语义：row = 左右并排（竖向分隔条），column = 上下叠（横向分隔条）
    def leaf(name):
        return name

    # 左侧：原始图在上、标注图在下，**各占 50%**。
    # 之前给标注图 58% 是想让它更醒目，结果窗口矮时原图被压成一条缝，
    # 看起来就像"布局里没有原图"。两张等大最稳。
    left = {
        "first": leaf("Image!raw"),
        "second": leaf("Image!ann"),
        "direction": "column",
        "splitPercentage": 50,
    }

    # 右下再分：曲线区 vs 状态区
    bottom_right = {
        "first": leaf("Plot!err"),
        "second": {
            "first": leaf("Plot!dist"),
            "second": leaf("Plot!perf"),
            "direction": "column",
            "splitPercentage": 50,
        },
        "direction": "row",
        "splitPercentage": 58,
    }

    right = {
        "first": leaf("3D!scene"),
        "second": bottom_right,
        "direction": "column",
        "splitPercentage": 62,
    }

    # 最右侧一列：5 个 Indicator 竖叠 + 原始 JSON（mosaic 没有/侧栏，只能这样排）
    status_col = {
        "first": leaf("Indicator!mode"),
        "second": {
            "first": leaf("Indicator!cam"),
            "second": {
                "first": leaf("Indicator!ser"),
                "second": {
                    "first": leaf("Indicator!lock"),
                    "second": {
                        "first": leaf("Indicator!fire"),
                        "second": leaf("RawMessages!raw"),
                        "direction": "column",
                        "splitPercentage": 30,
                    },
                    "direction": "column",
                    "splitPercentage": 25,
                },
                "direction": "column",
                "splitPercentage": 33,
            },
            "direction": "column",
            "splitPercentage": 50,
        },
        "direction": "column",
        "splitPercentage": 50,
    }

    root = {
        "first": {
            "first": left,
            "second": right,
            # 图像列给 58%（原来 50%）：两张图各自变宽约 16%，
            # 1280×1024 的图缩下去仍看得清装甲板轮廓。
            "direction": "row",
            "splitPercentage": 58,
        },
        "second": status_col,
        "direction": "row",
        "splitPercentage": 76,
    }

    return {
        "configById": config,
        "globalVariables": {},
        "userNodes": {},
        "playbackConfig": {"speed": 1.0},
        "layout": root,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-o", "--out", default=os.path.join(HERE, "layout.json"))
    ap.add_argument("--check", action="store_true", help="生成后调用 tools/check_foxglove_layout.py 校验")
    args = ap.parse_args()

    data = build()
    with open(args.out, "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)
    print("已生成 %s（%d 个面板）" % (args.out, len(data["configById"])))
    for k in data["configById"]:
        print("  -", k)

    if args.check:
        checker = os.path.join(ROOT, "tools", "check_foxglove_layout.py")
        if not os.path.exists(checker):
            print("[warn] 找不到 %s，跳过校验" % checker)
            return 0
        r = subprocess.run(["/usr/bin/python3", checker, args.out])
        return r.returncode
    return 0


if __name__ == "__main__":
    sys.exit(main())
