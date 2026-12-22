#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""
make_layout.py —— 生成功能7 的 Foxglove 布局（视觉 + 雷达建图/导航，全真实值）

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

功能7 的布局原则（用户要求「全为真实值」）：
  * 每一块面板都绑在一个**真实测量通道**上，没有任何"造出来的"/"占位"的曲线；
  * 没设备时面板就是空的 —— 那是真实状态（没有数据），不是画一条假的 0 线；
  * 视觉世界系 world 与雷达地图系 map 是两个不同的原点，**不硬拼**：
    分成两个 3D 面板，各自 follow 自己的 frame，谁也污染不了谁；
  * 设目的地：在 3D!map 面板里双击地面（publish=point → /nav/goal），
    或者命令行发 UDP 9876 {"x":.,"y":.}。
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
# ---- 功能7：雷达 / 建图 / 导航
T_CLOUD = "/lidar/points"      # 真实点云（map 系）
T_CELLS = "/map/cells"         # 真实命中栅格
T_MAPIMG = "/map/image"        # 占据栅格 PNG
T_NAVSCENE = "/nav/scene"      # 位姿/路径/轨迹/目标
T_NAVSTATE = "/nav/status"     # 带 stamp/age_ms 的状态 JSON
# ---- 功能13：相机 USB 链路 / 吞吐 / 帧率
T_CAMSTATS = "/cam/stats"      # 相机链路汇总 JSON（usb/tp/fps/payload）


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
# 2) 面板清单
# =============================================================================
def indicator_num(topic, on_value=1, on_label="ON", off_label="OFF"):
    """数值型 Indicator（如 /lidar/online 发的是 1/0，不是 true/false）。"""
    d = indicator(topic, on_label, off_label)
    d["rules"] = [
        {"operator": "=", "value": on_value, "rawValue": on_value,
         "color": "#37b24d", "label": on_label},
        {"operator": "=", "value": 0, "rawValue": 0, "color": "#c92a2a",
         "label": off_label},
    ]
    return d


def scene3d_map():
    """雷达地图 3D 面板：显示真实点云 + 障碍栅格 + 导航场景。

    和视觉那个 3D 面板的区别：
      * followTf / 网格层都锁在 map（雷达开机位置为原点），不是 world；
      * 网格打开（雷达建图需要比例尺，1 m 一格）；
      * publish=point 指向 /nav/goal —— 在面板里双击地面就设目的地，
        Foxglove 发出来就是 map 系坐标，服务端 on_publish 直接收。
    """
    cfg = scene3d()
    cfg["cameraState"].update({
        "distance": 16.0,        # 600 格 × 0.1 m = 60 m 的地图，先给 16 m 机位
        "phi": 62.0,
        "thetaOffset": 30.0,
        "target": [0, 0, 0],
        "fovy": 50.0,
        "near": 0.05,
        "far": 200.0,
    })
    cfg["followTf"] = "map"
    cfg["topics"] = {
        T_CLOUD: {"visible": True},
        T_CELLS: {"visible": True},
        T_NAVSCENE: {"visible": True},
    }
    grid = dict(cfg["layers"]["grid_layer"])
    grid.update({"visible": True, "frameId": "map", "size": 20, "divisions": 20})
    cfg["layers"] = {"grid_layer": grid}
    cfg["publish"] = {
        "type": "point",
        "pointTopic": "/nav/goal",       # ← 双击设目标
        "poseTopic": "/initialpose",
        "poseEstimateTopic": "",
        "poseEstimateXDeviation": 0.5,
        "poseEstimateYDeviation": 0.5,
        "poseEstimateThetaDeviation": 0.26179939,
    }
    return cfg


def build_panels():
    """返回 {面板 id: 面板 config}。面板 id 会被布局树引用，改名要同步改。"""
    return {
        # ---- 雷达地图（真实点云 + 障碍栅格 + 位姿/路径/目标）
        "3D!map": scene3d_map(),
        # ---- 视觉世界（云台/装甲板/弹道 + 相机图像与视锥）
        "3D!vision": scene3d(),

        # ---- 图像：占据栅格图 / 原图 / 标注图
        "Image!map": image(T_MAPIMG),
        "Image!raw": image(T_RAW),
        "Image!ann": image(T_ANN),

        # ---- 雷达与建图：频率、点数、匹配点数、ICP 残差
        "Plot!lidar": plot([
            line("/lidar/hz.data", "点云帧率 (Hz)", "#38d9a9"),
            line("/lidar/pts.data", "投影后点数", "#4dabf7"),
            line("/lidar/matched.data", "ICP 内点数", "#e599f7"),
            line("/lidar/icp_res.data", "ICP 残差 (m)", "#ffa94d"),
        ], "Hz / 点 / m", 20),
        # ---- 位姿：三个量纲不同的量，但都直接反映"定位在不在动"
        "Plot!pose": plot([
            line("/slam/x.data", "x (m)", "#4dabf7"),
            line("/slam/y.data", "y (m)", "#e599f7"),
            line("/slam/yaw_deg.data", "yaw (deg)", "#ffd43b"),
            line("/slam/step_m.data", "单帧位移 (m)", "#69db7c"),
        ], "m / deg", 20),
        # ---- 导航：剩余距离、路径长度、建议速度
        "Plot!nav": plot([
            line("/nav/dist_m.data", "直线距离 (m)", "#ff6b6b"),
            line("/nav/path_m.data", "路径长度 (m)", "#ffa94d"),
            line("/nav/vx.data", "建议 vx (m/s)", "#4dabf7"),
            line("/nav/vy.data", "建议 vy (m/s)", "#20c997"),
            line("/nav/w.data", "建议 w (rad/s)", "#9775fa"),
            # 下面几条是 C++ 报的真实值，分两对：
            #   下发 vx/vy/wz = 真的写进串口那一帧（42 B 'S','Y'，omni 模式）；
            #   收到 vx/vy/wz = 从 UDP 收到的原始指令（未限幅）。
            # 曲线贴合 = 链路正常；建议 0.5 而下发 0 = 被限幅或超时停车；
            # 收到有值而下发恒 0 = 没有串口（或 nav_enable=false），一眼分清。
            line("/sentry/nav_vx.data", "下发 vx (m/s)", "#69db7c"),
            line("/sentry/nav_vy.data", "下发 vy (m/s)", "#38d9a9"),
            line("/sentry/nav_wz.data", "下发 wz (rad/s)", "#f06595"),
            line("/sentry/nav_rx_vx.data", "收到 vx (m/s)", "#a9e34b"),
            line("/sentry/nav_rx_vy.data", "收到 vy (m/s)", "#96f2d7"),
            line("/sentry/nav_rx_wz.data", "收到 wz (rad/s)", "#ffa8a8"),
        ], "m / m·s⁻¹ / rad·s⁻¹", 20),
        # ---- 视觉：跟随误差（和功能6 同一条链路的真实值）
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
        # ---- PnP 原始距离（相机光心→装甲板中心 / 云台原点→装甲板中心）vs EKF 距离
        "Plot!pnp": plot([
            line("/sentry/pnp_dist.data", "PnP 相机→中心 (m)", "#ffd43b"),
            line("/sentry/pnp_gimbal_dist.data", "PnP 云台→中心 (m)", "#ffa94d"),
            line("/sentry/dist.data", "EKF 云台→目标 (m)", "#4dabf7"),
        ], "m", 20),
        # ---- 下发记账：raw 不流动时这里一眼能看出来
        "Plot!tx": plot([
            line("/sentry/frame_id.data", "出图计数 frame_id", "#4dabf7"),
            line("/sentry/tx_seq.data", "下发包号 tx_seq", "#e599f7"),
            line("/sentry/rx_hz.data", "上行速率 rx Hz", "#12b886"),
        ], "计数 / Hz", 12),
        # ---- 上行 47B MCU 时间戳 / 图像-IMU 时间对齐
        "Plot!imu": plot([
            line("/sentry/imu_ts_gap_ms.data", "相邻帧 MCU 时间戳差 (ms)", "#4dabf7"),
            line("/sentry/imu_age_ms.data", "上行帧到达年龄 (ms)", "#ffa94d"),
            line("/sentry/rx_hz.data", "上行帧率 rx Hz", "#12b886"),
            line("/sentry/q_img_sync.data", "图像时刻对齐 (1=命中)", "#e599f7"),
        ], "ms / Hz", 12),
        # ---- 功能13：相机采集帧率（实测 vs 相机生效上限 vs 设定值）
        "Plot!cam": plot([
            line("/cam/capture_fps.data", "实测采集 fps", "#38d9a9"),
            line("/cam/fps_result.data", "相机生效上限 fps", "#ffa94d"),
            line("/cam/fps_set.data", "设定帧率 fps", "#4dabf7"),
            line("/cam/bandwidth_mbs.data", "实测带宽 MB/s", "#e599f7"),
        ], "fps / MB/s", 12),

        # ---- 状态灯
        "Indicator!lidar": indicator_num("/lidar/online", 1, "LIDAR", "NO LIDAR"),
        "Indicator!mode": indicator(T_MODE, "AUTO_AIM", "IDLE", "#f76707", "#495057", "bulb", 20),
        "Indicator!cam": indicator("/sentry/camera_ok", "CAM OK", "NO CAM", "#37b24d", "#c92a2a"),
        "Indicator!ser": indicator("/sentry/serial_ok", "SERIAL", "SIM", "#37b24d", "#f59f00"),
        "Indicator!lock": indicator("/sentry/target_lock", "LOCK", "----", "#1c7ed6", "#495057"),
        "Indicator!fire": indicator("/sentry/cmd_fire", "FIRE", "HOLD", "#e24b4a", "#3a3f4b", "bulb", 24),

        # ---- 原始 JSON（对象型通道只能这么看：导航状态 / 视觉全量 / PnP 汇总）
        "RawMessages!nav": raw_messages(T_NAVSTATE),
        "RawMessages!raw": raw_messages(T_STATE),
        "RawMessages!pnp": raw_messages("/sentry/pnp"),
        "RawMessages!cam": raw_messages(T_CAMSTATS),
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
    """整块画面的拼接（视觉部分仿 tracker_part.json：左列「标注图 over 3D」）。

        上 54%
          左列 40%: Image!ann (上 42%) / 3D!vision (下 58%)   ← tracker_part 左列同款
          中列 26%: Plot!pnp (上 46%) / RawMessages!pnp (下 54%) ← PnP 距离主看板
          右列 34%: 3D!map (上 58%) / Image!map (下 42%)      ← 雷达保留
        中 20%  ← 一行四张曲线：雷达 / 位姿 / 导航 / 视觉
        下 26%  ← 一行五张：性能 / 下发 / IMU 时间戳 / 相机曲线 / 相机原图
        底 ~7%  ← 六个状态灯 + 三路 RawMessages
    """
    # 上：三列（视觉 tracker 风格 + PnP 看板 + 雷达）
    col_a = ladder(["Image!ann", "3D!vision"], [42])
    col_b = ladder(["Plot!pnp", "RawMessages!pnp"], [46])
    col_c = ladder(["3D!map", "Image!map"], [58])
    top_right = split(col_b, col_c, "row", 26.0 / 60.0 * 100.0)
    top = split(col_a, top_right, "row", 40)

    # 中：曲线一行四列 + 一行三列
    plots_a = row_of(["Plot!lidar", "Plot!pose", "Plot!nav", "Plot!sentry"])
    # 第二行：性能 / 下发 / IMU 时间戳 / 相机帧率带宽曲线 / 相机原图
    plots_b = row_of(["Plot!perf", "Plot!tx", "Plot!imu", "Plot!cam", "Image!raw"])
    plots = split(plots_a, plots_b, "column", 50)

    status = row_of(["Indicator!lidar", "Indicator!mode", "Indicator!cam",
                     "Indicator!ser", "Indicator!lock", "Indicator!fire",
                     "RawMessages!nav", "RawMessages!raw", "RawMessages!cam"])

    lower = split(plots, status, "column", 84)
    return split(top, lower, "column", 54)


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
    ap = argparse.ArgumentParser(description="生成功能13 的 Foxglove 布局（功能7 + 相机 USB 传输面板）")
    ap.add_argument("-o", "--out", default=os.path.join(HERE, "Youhua.json"))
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
