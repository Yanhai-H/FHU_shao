#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""lidar_bridge.py —— 功能7 的雷达/建图/导航发布器

数据链（全部真实值，没有任何仿真或占位）：
  Livox Mid-360S ──UDP 56301──> livox_mid360.Receiver
      └─ 每帧带真实收包时刻 stamp_ns
          └─ slam2d.Mapper（ICP 定位 + 占据栅格）
              └─ slam2d.Navigator（A* 路径 + 路径跟踪）
                  └─> Foxglove WebSocket：
                       /lidar/points   foxglove.PointCloud   （真实点云，map 系）
                       /map/cells      foxglove.PointCloud   （真实障碍栅格）
                       /map/image      foxglove.CompressedImage（占地图 + 路径 + 位姿）
                       /nav/scene      foxglove.SceneUpdate   （位姿/路径/轨迹/目标）
                       /nav/status     JSON                  （含 stamp/age，一眼看是不是新鲜数据）
                       以及一堆数值曲线 topic

时间戳规则（本功能的核心要求之一）：
  * 每条消息的 header.timestamp 与 WS 帧时间戳都用"该数据所属点云帧的真实到达时刻"；
  * /nav/status 额外给出 age_ms = 现在 - stamp，看界面是不是在放旧数据；
  * 没有任何"用发布时刻冒充测量时刻"的地方。
"""
import base64
import json
import math
import os
import queue
import socket
import termios
import threading
import time

import numpy as np

from elec_protocol import RM_NAV_LEN, RM_NAV_SCALE, encode_rm_nav
from nav_scene import build as build_nav_scene
from robot_model import (BODY_HEIGHT, BODY_LEN, BODY_WIDTH, FOOTPRINT_RADIUS,
                         LIDAR_HEIGHT, LIDAR_X, LIDAR_Y, SELF_FILTER_MARGIN,
                         base_from_lidar)
from slam2d import (CENTER, RES, SIZE, Mapper, Navigator, _plan_grid,
                    frontier_target, rotation)

# foxglove.PointCloud 的 Field.type：1=uint8 2=int8 3=uint16 4=int16 5=uint32 6=int32 7=float32 8=float64
F32 = 7

# 只有 x/y/z 三个字段：3D 面板靠字段名识别坐标，多余的 intensity 需要配色设置才不会干扰
POINT_SCHEMA = {
    "type": "object",
    "properties": {
        "timestamp": {"type": "object", "properties": {
            "sec": {"type": "integer"}, "nsec": {"type": "integer"}}},
        "frame_id": {"type": "string"},
        "pose": {"type": "object", "properties": {
            "position": {"type": "object", "properties": {
                "x": {"type": "number"}, "y": {"type": "number"}, "z": {"type": "number"}}},
            "orientation": {"type": "object", "properties": {
                "x": {"type": "number"}, "y": {"type": "number"},
                "z": {"type": "number"}, "w": {"type": "number"}}}}},
        "point_stride": {"type": "integer"},
        "fields": {"type": "array", "items": {"type": "object", "properties": {
            "name": {"type": "string"}, "offset": {"type": "integer"},
            "type": {"type": "integer"}, "count": {"type": "integer"}}}},
        # contentEncoding=base64 是必须的：Foxglove 见到它才会把字符串解成 Uint8Array
        "data": {"type": "string", "contentEncoding": "base64"},
    },
}

FIELDS3 = [{"name": "x", "offset": 0, "type": F32, "count": 1},
           {"name": "y", "offset": 4, "type": F32, "count": 1},
           {"name": "z", "offset": 8, "type": F32, "count": 1}]


def _hdr(stamp_ns):
    return {"sec": int(stamp_ns // 1_000_000_000), "nsec": int(stamp_ns % 1_000_000_000)}


def encode_points(points, stamp_ns, frame_id="map"):
    """(N,3) float32 → foxglove.PointCloud 消息体。点是自己算的，只做打包。"""
    arr = np.ascontiguousarray(np.asarray(points, dtype=np.float32).reshape(-1, 3))
    return {
        "timestamp": _hdr(stamp_ns),
        "frame_id": frame_id,
        "pose": {"position": {"x": 0.0, "y": 0.0, "z": 0.0},
                 "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}},
        "point_stride": 12,
        "fields": FIELDS3,
        "data": base64.b64encode(arr.astype("<f4").tobytes()).decode(),
    }


def subsample(points, limit):
    """超过 limit 就等间隔抽稀——抽的是真实点，不插值、不造点。"""
    n = len(points)
    if n <= limit:
        return points
    idx = np.linspace(0, n - 1, limit).astype(np.int64)
    return points[idx]


HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
DEFAULT_MAPS_DIR = os.path.join(HERE, "maps")


# --------------------------------------------------------------------- 地图目录/导入
def list_map_files(maps_dir):
    """扫描地图目录，返回可导入文件列表（.yaml/.yml 优先；无同名 yaml 的 .pgm 也算）。"""
    out = []
    try:
        names = sorted(os.listdir(maps_dir))
    except OSError:
        return out
    stems_with_yaml = set()
    for name in names:
        low = name.lower()
        if (low.endswith(".yaml") or low.endswith(".yml")) and os.path.isfile(os.path.join(maps_dir, name)):
            stems_with_yaml.add(os.path.splitext(name)[0].lower())
    for name in names:
        full = os.path.join(maps_dir, name)
        if not os.path.isfile(full):
            continue
        low = name.lower()
        if low.endswith(".yaml") or low.endswith(".yml"):
            out.append({"name": name, "kind": "yaml", "size": os.path.getsize(full)})
        elif low.endswith(".pgm"):
            stem = os.path.splitext(name)[0].lower()
            if stem in stems_with_yaml:
                continue  # 有同名 yaml 时只列 yaml（加载时会读同名 pgm）
            out.append({"name": name, "kind": "pgm", "size": os.path.getsize(full)})
    return out


# --------------------------------------------------------------------- 地图渲染
MAP_VIEWS = ("grid", "cost", "cloud")   # 栅格 / 代价（A*贴墙代价）/ 点云投影


def render_map_png(mapper, nav, scale=2, view="grid", cloud_xy=None,
                   waypoints=None, tour_index=-1, tour_active=False,
                   auto_target=None, auto_speed=None):
    """地图底图 + 路径 + 机器人 + 目标 + 标记点位 → PNG。

    view：
      * grid  占据栅格：未知=深灰、空闲=浅灰、障碍=近黑（默认，与旧版一致）；
      * cost  A* 贴墙代价热力图：可通行=蓝→绿→黄→红（离障碍越近代价越高），
              净空不足/障碍=暗黑/深红；
      * cloud 点云投影：map 系真实点云打成青色点，障碍淡灰作底。
    叠加层（三种模式一致）：A* 路径=橙、航迹=棕、目标=红圈、车体足迹=黄箭头、
      雷达中心=青点、标记点位= numbered 圆点+顺序连线、自动探索目标=品红菱形。
    栅格 grid[y][x]，y 向上；图像行向下，所以最后 flipud 一次。
    """
    import cv2

    g = mapper.grid
    view = view if view in MAP_VIEWS else "grid"
    if view == "cost":
        cache = _plan_grid(mapper, nav.clearance)
        walk, weight = cache["walk"], cache["weight"]
        # 代价 1.0..3.2 → 蓝(低)→绿→黄→红(高)
        t = np.clip((weight - 1.0) / 2.2, 0.0, 1.0)
        img = np.empty((SIZE, SIZE, 3), np.uint8)
        img[:, :, 0] = (40 + 215 * t).astype(np.uint8)                      # B
        img[:, :, 1] = (120 + 100 * np.sin(t * math.pi)).astype(np.uint8)   # G
        img[:, :, 2] = (220 - 190 * t).astype(np.uint8)                     # R
        img[~walk] = (35, 20, 45)                                           # 净空不足/障碍：暗紫黑
        img[g > 0] = (12, 12, 14)                                           # 障碍：近黑
    elif view == "cloud":
        img = np.full((SIZE, SIZE, 3), (28, 30, 36), np.uint8)              # 深底
        img[g > 0] = (58, 58, 64)                                           # 障碍淡灰作参照
        cld = np.asarray(cloud_xy, dtype=float).reshape(-1, 2) if cloud_xy is not None else np.empty((0, 2))
        if len(cld):
            cc = np.rint(cld / RES).astype(int) + CENTER
            okc = (cc[:, 0] >= 0) & (cc[:, 0] < SIZE) & (cc[:, 1] >= 0) & (cc[:, 1] < SIZE)
            img[cc[okc, 1], cc[okc, 0]] = (235, 220, 110)                   # 点云：青黄
    else:
        img = np.full((SIZE, SIZE, 3), (46, 46, 52), np.uint8)              # 未知
        img[g < 0] = (196, 200, 200)                                        # 空闲
        img[g > 0] = (18, 18, 20)                                           # 障碍

    def to_px(pt):
        c = (np.asarray(pt) / RES).round().astype(int) + CENTER
        return int(c[0]), int(c[1])

    if len(nav.path) >= 2:
        pts = np.array([to_px(p) for p in nav.path], np.int32)
        cv2.polylines(img, [pts], False, (255, 150, 40), 1, cv2.LINE_8)
    if mapper.trail and len(mapper.trail) >= 2:
        pts = np.array([to_px(p) for p in mapper.trail], np.int32)
        cv2.polylines(img, [pts], False, (120, 90, 60), 1, cv2.LINE_8)

    # 标记点位（按序连线 + 编号圆点）；巡逻中当前目标加亮
    wps = waypoints or []
    if wps:
        valid = []
        for p in wps:
            try:
                x, y = float(p[0]), float(p[1])
            except (TypeError, ValueError, IndexError):
                continue
            if math.isfinite(x) and math.isfinite(y):
                valid.append((x, y))
        if len(valid) >= 2:
            pts = np.array([to_px(p) for p in valid], np.int32)
            cv2.polylines(img, [pts], False, (90, 210, 90), 1, cv2.LINE_AA)
        for i, p in enumerate(valid):
            px, py = to_px(p)
            active = bool(tour_active) and i == tour_index
            col = (80, 255, 80) if active else (60, 220, 90)
            cv2.circle(img, (px, py), 6 if active else 4, col, 2 if active else 1, cv2.LINE_AA)
            cv2.putText(img, str(i + 1), (px + 6, py - 6), cv2.FONT_HERSHEY_SIMPLEX,
                        0.35, (255, 255, 255), 1, cv2.LINE_AA)

    if nav.goal is not None:
        gx, gy = to_px(nav.goal)
        cv2.circle(img, (gx, gy), 4, (60, 60, 240), 1, cv2.LINE_AA)
        cv2.drawMarker(img, (gx, gy), (60, 60, 240), cv2.MARKER_CROSS, 10, 1)
    if auto_target is not None:
        ax, ay = to_px(auto_target)
        cv2.drawMarker(img, (ax, ay), (230, 60, 230), cv2.MARKER_DIAMOND, 12, 2, cv2.LINE_AA)
        label = "AUTO %.2f" % auto_speed if auto_speed is not None else "AUTO"
        cv2.putText(img, label, (ax + 8, ay - 8), cv2.FONT_HERSHEY_SIMPLEX,
                    0.35, (230, 120, 230), 1, cv2.LINE_AA)

    # 车体足迹（实测 0.57225×0.53631 m，中心在底盘中心随 yaw 旋转）+ 中心箭头
    bx, by, heading = mapper.base_pose()
    rx, ry = to_px((bx, by))
    c, s = math.cos(heading), math.sin(heading)
    corners = []
    for lx, ly in ((BODY_LEN / 2, BODY_WIDTH / 2), (-BODY_LEN / 2, BODY_WIDTH / 2),
                   (-BODY_LEN / 2, -BODY_WIDTH / 2), (BODY_LEN / 2, -BODY_WIDTH / 2)):
        corners.append(to_px((bx + lx * c - ly * s, by + lx * s + ly * c)))
    cv2.polylines(img, [np.array(corners, np.int32)], True, (230, 210, 60), 1, cv2.LINE_AA)
    tip = (int(rx + 7 * math.cos(heading)), int(ry + 7 * math.sin(heading)))
    cv2.arrowedLine(img, (rx, ry), tip, (230, 210, 60), 2, cv2.LINE_AA, tipLength=0.45)
    # 雷达中心位置（相对底盘中心偏后 86.87 mm）：实心点
    lrx, lry = to_px(mapper.pose[:2])
    cv2.circle(img, (lrx, lry), 2, (0, 230, 255), -1)

    # 原点十字（地图系原点 = 开机时的雷达位置）
    cv2.drawMarker(img, (CENTER, CENTER), (90, 90, 90), cv2.MARKER_TILTED_CROSS, 9, 1)

    img = np.flipud(img)  # 世界 +y 朝上 → 图像行号增大方向朝下
    if scale != 1:
        img = cv2.resize(img, (SIZE * scale, SIZE * scale), interpolation=cv2.INTER_NEAREST)
    ok, buf = cv2.imencode(".png", img)
    if not ok:
        return None
    return buf.tobytes()


def _parse_map_pose(text):
    """--map-pose "x,y,yaw_deg" → (x, y, yaw_rad)；空/非法返回 None。"""
    if not text:
        return None
    try:
        parts = [float(v) for v in str(text).replace(" ", "").split(",") if v != ""]
    except ValueError:
        return None
    if len(parts) < 2:
        return None
    return (parts[0], parts[1], math.radians(parts[2]) if len(parts) > 2 else 0.0)


# --------------------------------------------------------------------- 直发底盘串口
def open_nav_serial(path, baud=termios.B115200):
    """打开直发底盘导航帧的串口：8N1 raw、非阻塞。返回 fd。

    只写导航帧（shaobing rm_serial_driver 59 B，0xA5），不读上层回报；
    打不开由调用方定时重试（设备号可能还没出现/被别的程序占着）。
    """
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        attr = termios.tcgetattr(fd)
        iflag, oflag, cflag, lflag = attr[0], attr[1], attr[2], attr[3]
        iflag &= ~(termios.IGNBRK | termios.BRKINT | termios.PARMRK | termios.ISTRIP |
                   termios.INLCR | termios.IGNCR | termios.ICRNL | termios.IXON | termios.IXOFF)
        oflag &= ~termios.OPOST
        lflag &= ~(termios.ECHO | termios.ECHONL | termios.ICANON | termios.ISIG | termios.IEXTEN)
        cflag &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB)
        cflag |= termios.CS8 | termios.CLOCAL | termios.CREAD
        attr[0], attr[1], attr[2], attr[3] = iflag, oflag, cflag, lflag
        attr[4] = baud
        attr[5] = baud
        attr[6][termios.VMIN] = 0
        attr[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, attr)
    except Exception:
        os.close(fd)
        raise
    return fd


# --------------------------------------------------------------------- 发布器
class LidarPublisher:
    """把雷达/建图/导航真实数据推进 Foxglove 的 Hub。

    hub 由 foxglove_sentry.py 提供（同一个 WebSocket 服务，不额外占端口）。
    """

    def __init__(self, hub, opts):
        self.hub = hub
        self.o = opts
        self.map_lock = threading.RLock()
        self.maps_dir = os.path.abspath(getattr(opts, "maps_dir", "") or DEFAULT_MAPS_DIR)
        self.map_msg = ""
        self.map_msg_ok = True
        self.map_msg_at = 0.0
        self._map_files = []
        self._map_list_at = 0.0
        self.current_map_path = ""
        self.mapper = self._make_mapper()
        # 净空默认取车体水平外接圆半径（底盘中心，≈0.392 m）；显式 --clearance 小于它时仅告警
        raw_clear = float(getattr(opts, "clearance", 0.0) or 0.0)
        clearance = FOOTPRINT_RADIUS if raw_clear <= 0 else raw_clear
        if raw_clear > 0 and raw_clear < FOOTPRINT_RADIUS:
            print("[nav] --clearance=%.3f 小于车体外接圆半径 %.3f m"
                  "（车体 %.0f×%.0f mm），可能擦碰"
                  % (raw_clear, FOOTPRINT_RADIUS, BODY_LEN * 1e3, BODY_WIDTH * 1e3),
                  flush=True)
        self.clearance = clearance
        vm = getattr(opts, "self_margin", SELF_FILTER_MARGIN)
        self.self_margin = SELF_FILTER_MARGIN if vm is None else float(vm)
        self.lidar_flip = getattr(opts, "lidar_flip", "yz")
        self.lidar_yaw = float(getattr(opts, "lidar_yaw", 0.0) or 0.0)
        # 运动选项 nav_fix_yaw：车体朝向（大 yaw）是否固定
        #   true（默认）：全向平移不转车体，输出 vx/vy、wz 恒 0（4 轮全向轮布局）；
        #   false：回退 13.1 差速转向（vy=0，靠 wz 转车体）。
        # 初值取 control.json 的 nav_fix_yaw（有则优先）→ 否则 --nav-rotate 推导（默认固定）。
        # 运行中在 tune.html 导航组改 → Bridge.on_publish → set_nav_fix_yaw() 热切。
        self.nav_fix_yaw = not bool(getattr(opts, "nav_rotate", False))
        self.nav_fix_yaw_src = "--nav-rotate" if getattr(opts, "nav_rotate", False) else "default"
        # 实车标定：当前底盘左右正确、前后相反，因此默认只把下发 vx 取反。
        # 规划器内部仍保持“+vx=车体前方”，仅在真正写 UDP/串口前做轴映射。
        self.nav_vx_sign = self._normalize_vx_sign(getattr(opts, "nav_vx_sign", -1))
        self.nav_vx_sign_src = "--nav-vx-sign"
        cpath = str(getattr(opts, "control", "") or "")
        if cpath:
            try:
                with open(cpath, "r", encoding="utf-8") as f:
                    cj = json.load(f)
                if isinstance(cj, dict) and isinstance(cj.get("nav_fix_yaw"), bool):
                    self.nav_fix_yaw = bool(cj["nav_fix_yaw"])
                    self.nav_fix_yaw_src = "control.json"
                if isinstance(cj, dict) and cj.get("nav_vx_sign") in (-1, 1):
                    self.nav_vx_sign = int(cj["nav_vx_sign"])
                    self.nav_vx_sign_src = "control.json"
            except (OSError, ValueError):
                pass
        self.nav_rotate = not self.nav_fix_yaw
        max_vx = float(getattr(opts, "nav_max_vx", 0.75))
        max_vy = float(getattr(opts, "nav_max_vy", max_vx) or max_vx)
        self.nav = Navigator(clearance=clearance,
                             max_vx=max_vx,
                             max_vy=max_vy,
                             max_w=getattr(opts, "nav_max_wz", 1.5),
                             holonomic=self.nav_fix_yaw)
        self.receiver = None
        self.stop = threading.Event()
        self.last_stamp = 0
        self.start_wall = time.time()
        self.last_png_stamp = 0
        self.last_cloud_stamp = 0
        self.last_status = 0
        self.last_ids = set()
        self.frames_seen = 0
        self.hz_hist = []
        self.state = ("静态地图已加载，等待雷达" if getattr(self.mapper, "static", False)
                      else ("扫描模式（--no-map），等待雷达"
                            if getattr(self.mapper, "scan_only", False) else "等待雷达"))
        self.generation = 0
        self._last_idle_map = 0.0
        # ---- 导航下发（C++ 收 UDP 转 'S','Y' 帧写 /dev/gimbal；另可直发底盘串口）
        self.nav_out_seq = 0
        self.nav_out_hz = 0.0
        self.nav_out_mode = 0
        self.nav_out_why = "未启动"
        self.nav_out_vx = 0.0
        self.nav_out_vy = 0.0
        self.nav_out_wz = 0.0
        # 直发底盘：shaobing 导航仓 rm_serial 59 B 帧（0xA5）。专用串口，和 /dev/gimbal 分开。
        self.nav_serial_path = str(getattr(opts, "nav_serial", "") or "").strip()
        self.nav_proto = str(getattr(opts, "nav_proto", "rm") or "rm").strip().lower()
        self.nav_serial_fd = None
        self.nav_serial_ok = False
        self.nav_serial_err = ""
        self.nav_serial_tx = 0
        self.nav_serial_retry_at = 0.0
        # 手动点动通道：(vx, vy, wz, 到期 monotonic 时刻)。绕过规划器，给台架试底盘/
        # 电控联调用；带死区超时，停发就自动停车。
        self.manual = None
        self.manual_seq = 0
        self._manual_timeout_logged = False
        # ---- 地图工作台：显示模式 / 标记点位 / 按序巡逻 / 自动探索建图 / 导出 ----
        self.map_view = "grid"              # grid 栅格 / cost 代价 / cloud 点云
        self.waypoints = []                 # [[x, y], ...] map 系，米
        self.tour_active = False
        self.tour_index = -1
        self.tour_loop = False
        self.tour_point_since = 0.0         # 当前点开始计时（超时防卡死）
        self.auto_map_active = False
        self.auto_map_speed = 0.45          # m/s，自动探索建图速度上限
        self.auto_map_target = None
        self.auto_map_blacklist = set()     # 判定不可达的候选点
        self._auto_point_since = 0.0
        self._last_cloud_xy = None          # 最近一帧 map 系 2D 点云（cloud 模式渲染）
        self._wp_file = os.path.join(self.maps_dir, "waypoints.json")
        self._load_workbench()

    def _resolve_map_path(self, path):
        """把地图路径解析成绝对路径：绝对路径原样；否则依次试 地图目录 / 项目根 / 13.2目录 / cwd。"""
        if not path:
            return None
        path = os.path.expanduser(str(path).strip())
        if os.path.isabs(path):
            return path if os.path.exists(path) else None
        cands = [os.path.join(self.maps_dir, path),
                 os.path.join(ROOT, path),
                 os.path.join(HERE, path),
                 os.path.abspath(path)]
        for c in cands:
            if os.path.exists(c):
                return os.path.abspath(c)
        return None

    def _new_online_mapper(self):
        """非静态地图模式的 Mapper：--scan-only/--no-map → 一直扫描；否则在线建图。"""
        return Mapper(scan_only=bool(getattr(self.o, "scan_only", False)))

    def _make_mapper(self, map_path=None):
        """建 Mapper：--map 有值 → 静态地图；--scan-only/--no-map → 一直扫描；否则在线建图。"""
        path = (getattr(self.o, "map", "") or "") if map_path is None else map_path
        if not path:
            self.current_map_path = ""
            return self._new_online_mapper()
        m = Mapper()
        full = self._resolve_map_path(path) or path
        self.current_map_path = full
        init = _parse_map_pose(getattr(self.o, "map_pose", "") or "")
        meta = m.load_map(full, init_pose=init, auto_locate=(init is None))
        print("[map] 预建地图 %s：%d×%d @ %.3f m，origin=(%.2f, %.2f, %.0f°) → "
              "障碍 %d 格 / 空闲 %d 格（原图障碍 %d px）；%s"
              % (meta["name"], meta["width"], meta["height"], meta["resolution"],
                 meta["origin"][0], meta["origin"][1], math.degrees(meta["origin"][2]),
                 meta["cells_obs"], meta["cells_free"], meta["map_pixels"],
                 "首帧自动全局定位（失败可加 --map-pose x,y,yaw）" if init is None
                 else "初始位姿 (%.2f, %.2f, %.0f°)" % (init[0], init[1], math.degrees(init[2]))),
              flush=True)
        return m

    # ---------------------------------------------------------------- 运行时地图管理
    def _set_map_msg(self, ok, msg):
        self.map_msg = str(msg)
        self.map_msg_ok = bool(ok)
        self.map_msg_at = time.time()
        print("[map] %s%s" % ("OK " if ok else "失败 ", self.map_msg), flush=True)

    def _scan_maps(self, force=False):
        now = time.monotonic()
        if force or now - self._map_list_at >= 1.0:
            self._map_list_at = now
            self._map_files = list_map_files(self.maps_dir)
        return [dict(x) for x in self._map_files]

    def get_map_info(self, include_files=True):
        """当前地图状态（给调参页 / /tuning/state / /map/status 用）。"""
        st = self.mapper.stats()
        meta = self.mapper.map_meta or {}
        static = bool(getattr(self.mapper, "static", False))
        info = {
            "available": True,
            "maps_dir": self.maps_dir,
            "maps": self._scan_maps() if include_files else [],
            "static": static,
            "scan_only": bool(getattr(self.mapper, "scan_only", False)),
            "file": ((meta.get("yaml") or meta.get("pgm")) if static else None),
            "name": meta.get("name") if static else None,
            "origin": ([round(float(v), 3) for v in meta.get("origin", [])[:2]] if static else None),
            "resolution": (meta.get("resolution") if static else None),
            "pose": [round(float(v), 3) for v in self.mapper.pose],
            "state": self.state,
            "cells_obs": int(st["cells_obs"]),
            "cells_free": int(st["cells_free"]),
            "msg": self.map_msg,
            "msg_ok": bool(self.map_msg_ok),
            "msg_at": self.map_msg_at,
            # 地图工作台状态
            "map_view": self.map_view,
            "waypoints": [[round(float(p[0]), 3), round(float(p[1]), 3)] for p in self.waypoints],
            "tour_active": bool(self.tour_active),
            "tour_index": self.tour_index,
            "tour_loop": bool(self.tour_loop),
            "auto_map_active": bool(self.auto_map_active),
            "auto_map_speed": round(float(self.auto_map_speed), 3),
            "auto_map_target": (None if self.auto_map_target is None
                                else [round(float(self.auto_map_target[0]), 2),
                                      round(float(self.auto_map_target[1]), 2)]),
        }
        return info

    def set_maps_dir(self, dirpath):
        """更改地图文件夹（相对路径按 项目根 / 13.2目录 / cwd 解析）。"""
        text = os.path.expanduser(str(dirpath or "").strip())
        if not text:
            self._set_map_msg(False, "地图文件夹不能为空")
            return False
        cands = [text] if os.path.isabs(text) else [
            os.path.join(ROOT, text), os.path.join(HERE, text), os.path.abspath(text)]
        found = next((os.path.abspath(c) for c in cands if os.path.isdir(c)), None)
        if not found:
            self._set_map_msg(False, "地图文件夹不存在: %s" % text)
            return False
        self.maps_dir = found
        self._wp_file = os.path.join(found, "waypoints.json")
        self._map_list_at = 0.0
        self._map_files = list_map_files(found)
        self._load_workbench()
        self._set_map_msg(True, "地图文件夹已切换为 %s（%d 个地图文件，%d 个点位）"
                          % (found, len(self._map_files), len(self.waypoints)))
        return True

    def load_map_runtime(self, path, pose_text=""):
        """运行时导入预建地图（.yaml/.pgm）→ 静态地图定位；失败保留当前地图。"""
        name = str(path or "").strip()
        if not name:
            self._set_map_msg(False, "未指定地图文件")
            return False
        full = self._resolve_map_path(name)
        if not full:
            self._set_map_msg(False, "找不到地图文件 %s（当前目录 %s）" % (name, self.maps_dir))
            return False
        init = None
        if str(pose_text or "").strip():
            init = _parse_map_pose(pose_text)
            if init is None:
                self._set_map_msg(False, "初始位姿格式应为 x,y,yaw_deg，例如 3.4,0.6,0")
                return False
        try:
            m = Mapper()
            meta = m.load_map(full, init_pose=init, auto_locate=(init is None))
        except Exception as e:
            self._set_map_msg(False, "导入地图 %s 失败: %s" % (name, e))
            return False
        with self.map_lock:
            self.mapper = m
            self.current_map_path = full
            self.nav.clear()
            self.tour_active = False
            self.tour_index = -1
            self.auto_map_active = False
            self.auto_map_target = None
            self.last_png_stamp = 0
            self._last_idle_map = 0.0
            self.state = "静态地图已加载，等待雷达"
        self._set_map_msg(True, "已导入 %s：%d×%d @ %.3f m，障碍 %d 格 / 空闲 %d 格；%s"
                          % (meta["name"], meta["width"], meta["height"], meta["resolution"],
                             meta["cells_obs"], meta["cells_free"],
                             "初始位姿 (%s)" % pose_text.strip() if init is not None
                             else "首帧自动全局定位"))
        self._publish_map(time.time_ns())
        self._publish_map_status()
        return True

    def clear_map_runtime(self):
        """运行时清除地图：清空栅格/参考点/位姿/目标；--no-map 回一直扫描，否则在线建图。"""
        with self.map_lock:
            self.mapper = self._new_online_mapper()
            self.current_map_path = ""
            self.mapper.status = ("扫描模式（--no-map）：等待雷达扫描"
                                  if self.mapper.scan_only else "地图已清除，等待扫描")
            self.nav.clear()
            self.tour_active = False
            self.tour_index = -1
            self.auto_map_active = False
            self.auto_map_target = None
            self.last_png_stamp = 0
            self._last_idle_map = 0.0
            if self.receiver is None:
                self.state = ("扫描模式（--no-map），等待雷达" if self.mapper.scan_only
                              else "等待雷达")
            else:
                self.state = "扫描中（--no-map 仅实时扫描）" if self.mapper.scan_only else "建图中"
        self._set_map_msg(True, "地图已清除（栅格/参考点/位姿/目标全清，回到%s）"
                          % ("一直扫描模式（--no-map）" if self.mapper.scan_only else "在线建图"))
        self._publish_map(time.time_ns())
        self._publish_map_status()
        return True

    def handle_map_command(self, data):
        """运行时地图命令（WS publish /map/control）：
        {"action":"list"} / {"action":"refresh"}
        {"action":"set_dir","dir":".../maps"}
        {"action":"load","file":"my_map.yaml","pose":"3.4,0.6,0"}
        {"action":"clear"}
        也支持省略 action：含 clear / dir / file 自动推断。
        """
        if not isinstance(data, dict):
            self._set_map_msg(False, "地图命令必须是 JSON 对象")
            self._publish_map_status()
            return {"ok": False, "message": self.map_msg}
        action = str(data.get("action") or "").strip().lower()
        if not action:
            if data.get("clear"):
                action = "clear"
            elif data.get("dir") is not None or data.get("maps_dir") is not None:
                action = "set_dir"
            elif data.get("file") or data.get("map") or data.get("name"):
                action = "load"
            else:
                action = "list"
        ok = True
        if action in ("list", "refresh"):
            self._map_files = self._scan_maps(force=True)
            self._set_map_msg(True, "地图列表已刷新：%s（%d 个文件）"
                              % (self.maps_dir, len(self._map_files)))
        elif action in ("set_dir", "dir", "folder", "set_folder"):
            path = data.get("dir") if data.get("dir") is not None else data.get("maps_dir", data.get("path", ""))
            ok = self.set_maps_dir(path)
            if ok and (data.get("file") or data.get("map")):
                ok = self.load_map_runtime(data.get("file") or data.get("map"),
                                           data.get("pose") or data.get("map_pose") or "")
        elif action in ("load", "import", "open"):
            f = data.get("file") or data.get("map") or data.get("name") or ""
            ok = self.load_map_runtime(f, data.get("pose") or data.get("map_pose") or "")
        elif action == "clear":
            ok = self.clear_map_runtime()
        elif action in ("view", "map_view"):
            ok = self.set_map_view(data.get("mode") or data.get("view") or data.get("map_view"))
        elif action in ("wp_add", "add_point", "add_wp"):
            pt = data.get("point") or data.get("xy")
            if isinstance(pt, (list, tuple)) and len(pt) >= 2:
                ok = self.wp_add(pt[0], pt[1])
            else:
                ok = self.wp_add(data.get("x"), data.get("y"))
        elif action in ("wp_set", "set_points", "set_wp"):
            ok = self.wp_set(data.get("points") if data.get("points") is not None
                             else data.get("waypoints"))
        elif action in ("wp_del", "del_point", "remove_point"):
            ok = self.wp_del(data.get("index"))
        elif action in ("wp_move", "move_point"):
            idx = data.get("index")
            if data.get("to") is not None:
                try:
                    ok = self.wp_move(idx, int(data["to"]) - int(idx))
                except (TypeError, ValueError):
                    ok = False
            else:
                ok = self.wp_move(idx, data.get("delta", 0))
        elif action in ("wp_clear", "clear_points"):
            ok = self.wp_clear()
        elif action in ("tour_start", "start_tour"):
            ok = self.start_tour(loop=data.get("loop", False))
        elif action in ("tour_stop", "stop_tour"):
            self.stop_tour()
            ok = True
        elif action in ("auto_map_start", "start_auto_map", "auto_map"):
            ok = self.start_auto_map(data.get("speed"))
        elif action in ("auto_map_stop", "stop_auto_map"):
            self.stop_auto_map()
            ok = True
        elif action in ("auto_map_speed", "set_auto_speed"):
            ok = self.set_auto_map_speed(data.get("speed"))
        elif action in ("export", "export_map", "save_map"):
            res = self.export_map(data.get("name") or data.get("file") or "")
            ok = bool(res.get("ok"))
        else:
            self._set_map_msg(False, "未知地图命令 action=%s（可用 list/set_dir/load/clear/"
                                    "view/wp_add/wp_set/wp_del/wp_move/wp_clear/"
                                    "tour_start/tour_stop/auto_map_start/auto_map_stop/"
                                    "auto_map_speed/export）" % action)
            ok = False
        self._publish_map_status()
        return {"ok": bool(ok), "message": self.map_msg, "map": self.get_map_info(False)}

    def _publish_map_status(self):
        """把地图状态发到 /map/status（Foxglove RawMessages / Indicator 可见）。"""
        try:
            info = self.get_map_info(True)
            info["stamp_ns"] = time.time_ns()
            self.hub.publish("/map/status", info, ts_ns=info["stamp_ns"])
        except Exception as e:
            print("[map] 发布 /map/status 失败:", e, flush=True)

    # ---------------------------------------------------------------- 地图工作台
    def _load_workbench(self):
        """从地图文件夹的 waypoints.json 恢复点位 / 显示模式 / 自动建图速度。"""
        try:
            with open(self._wp_file, "r", encoding="utf-8") as f:
                d = json.load(f)
            if isinstance(d, dict):
                pts = d.get("waypoints")
                if isinstance(pts, list):
                    self.waypoints = [p for p in pts
                                      if isinstance(p, (list, tuple)) and len(p) >= 2
                                      and all(isinstance(v, (int, float)) and math.isfinite(v)
                                              for v in p[:2])]
                v = d.get("map_view")
                if v in MAP_VIEWS:
                    self.map_view = v
                sp = d.get("auto_map_speed")
                if isinstance(sp, (int, float)) and not isinstance(sp, bool):
                    self.auto_map_speed = float(np.clip(sp, 0.10, 2.0))
        except (OSError, ValueError):
            pass

    def _save_workbench(self):
        """把点位 / 显示模式 / 自动建图速度写盘（随地图文件夹走，重启可恢复）。"""
        try:
            os.makedirs(self.maps_dir, exist_ok=True)
            tmp = self._wp_file + ".tmp"
            with open(tmp, "w", encoding="utf-8") as f:
                json.dump({"waypoints": [[round(float(p[0]), 3), round(float(p[1]), 3)]
                                         for p in self.waypoints],
                           "map_view": self.map_view,
                           "auto_map_speed": self.auto_map_speed}, f, ensure_ascii=False, indent=2)
            os.replace(tmp, self._wp_file)
            return True
        except OSError as e:
            print("[map] 保存点位失败:", e, flush=True)
            return False

    def _refresh_map(self):
        """地图/点位/模式变化后重发图像与状态。"""
        self._publish_map(time.time_ns())
        self._publish_map_status()

    def set_map_view(self, mode):
        mode = str(mode or "grid").strip().lower()
        if mode not in MAP_VIEWS:
            self._set_map_msg(False, "未知显示模式 %s（可用 grid/cost/cloud）" % mode)
            return False
        self.map_view = mode
        self._save_workbench()
        names = {"grid": "栅格", "cost": "代价（A*贴墙代价）", "cloud": "点云投影"}
        self._set_map_msg(True, "地图显示模式 → %s" % names[mode])
        self._refresh_map()
        return True

    @staticmethod
    def _norm_xy(x, y):
        try:
            x, y = float(x), float(y)
        except (TypeError, ValueError):
            return None
        return (x, y) if math.isfinite(x) and math.isfinite(y) else None

    def wp_add(self, x, y):
        pt = self._norm_xy(x, y)
        if pt is None:
            self._set_map_msg(False, "点位需要有限数值 x/y")
            return False
        self.waypoints.append([round(pt[0], 3), round(pt[1], 3)])
        self._save_workbench()
        self._set_map_msg(True, "新增点位 #%d (%.2f, %.2f)" % (len(self.waypoints), pt[0], pt[1]))
        self._refresh_map()
        return True

    def wp_set(self, points):
        if not isinstance(points, list):
            self._set_map_msg(False, "points 必须是 [[x,y], ...]")
            return False
        out = []
        for p in points:
            if not isinstance(p, (list, tuple)) or len(p) < 2:
                self._set_map_msg(False, "点位格式应为 [x, y]")
                return False
            pt = self._norm_xy(p[0], p[1])
            if pt is None:
                self._set_map_msg(False, "点位需要有限数值 x/y")
                return False
            out.append([round(pt[0], 3), round(pt[1], 3)])
        self.waypoints = out
        self._save_workbench()
        self._set_map_msg(True, "已设置 %d 个标记点位" % len(out))
        self._refresh_map()
        return True

    def wp_del(self, index):
        try:
            i = int(index)
        except (TypeError, ValueError):
            i = -1
        if not (0 <= i < len(self.waypoints)):
            self._set_map_msg(False, "点位序号 %s 越界" % index)
            return False
        removed = self.waypoints.pop(i)
        if self.tour_active:
            self.stop_tour()
        self._save_workbench()
        self._set_map_msg(True, "已删除点位 #%d (%.2f, %.2f)" % (i + 1, removed[0], removed[1]))
        self._refresh_map()
        return True

    def wp_move(self, index, delta):
        try:
            i, d = int(index), int(delta)
        except (TypeError, ValueError):
            return False
        j = i + d
        if not (0 <= i < len(self.waypoints) and 0 <= j < len(self.waypoints)):
            return False
        self.waypoints[i], self.waypoints[j] = self.waypoints[j], self.waypoints[i]
        self._save_workbench()
        self._refresh_map()
        return True

    def wp_clear(self):
        self.waypoints = []
        self.stop_tour()
        self._save_workbench()
        self._set_map_msg(True, "标记点位已清空")
        self._refresh_map()
        return True

    def start_tour(self, loop=False):
        """按标记点位顺序依次走；到点自动切下一个。与自动建图/手动目标互斥。"""
        if getattr(self.mapper, "scan_only", False):
            self._set_map_msg(False, "一直扫描模式（--no-map）不能导航，先导入地图")
            return False
        if not self.waypoints:
            self._set_map_msg(False, "没有标记点位，无法按序巡逻")
            return False
        self.stop_auto_map(silent=True)
        self.tour_active = True
        self.tour_loop = bool(loop)
        self.tour_index = 0
        self.tour_point_since = time.monotonic()
        self.nav.set_goal(self.waypoints[0])
        self._set_map_msg(True, "按序巡逻已启动：共 %d 个点%s"
                          % (len(self.waypoints), "（循环）" if self.tour_loop else ""))
        self._publish_map_status()
        return True

    def stop_tour(self, silent=False):
        changed = self.tour_active
        self.tour_active = False
        self.tour_index = -1
        if changed:
            self.nav.clear()
            if not silent:
                self._set_map_msg(True, "按序巡逻已停止")
                self._publish_map_status()
        return changed

    def _tour_tick(self):
        """每帧检查巡逻点是否到达/超时，若是则切下一个点。"""
        if not self.tour_active or not self.waypoints:
            return
        now = time.monotonic()
        arrived = (self.nav.goal is None or self.nav.dist <= self.o.nav_arrive)
        timed_out = now - self.tour_point_since > 90.0
        if not (arrived or timed_out):
            return
        nxt = self.tour_index + 1
        if nxt >= len(self.waypoints):
            if self.tour_loop:
                nxt = 0
            else:
                self.stop_tour()
                self._set_map_msg(True, "按序巡逻完成（%d 个点）" % len(self.waypoints))
                self._publish_map_status()
                return
        self.tour_index = nxt
        self.tour_point_since = now
        self.nav.set_goal(self.waypoints[nxt])
        print("[nav] 巡逻 → 点位 #%d/%d (%.2f, %.2f)%s"
              % (nxt + 1, len(self.waypoints), self.waypoints[nxt][0],
                 self.waypoints[nxt][1], "（超时跳过）" if timed_out else ""), flush=True)

    def set_auto_map_speed(self, speed):
        try:
            v = float(speed)
        except (TypeError, ValueError):
            self._set_map_msg(False, "自动建图速度需要数值")
            return False
        v = float(np.clip(v, 0.10, 2.0))
        self.auto_map_speed = v
        self._save_workbench()
        self._set_map_msg(True, "自动建图速度 → %.2f m/s" % v)
        self._publish_map_status()
        return True

    def start_auto_map(self, speed=None):
        """在线建图模式下自动探索未知区；速度可控，按 frontier 逐点走。"""
        if getattr(self.mapper, "scan_only", False):
            self._set_map_msg(False, "一直扫描模式（--no-map）不建图，无法自动建图")
            return False
        if speed is not None:
            self.set_auto_map_speed(speed)
        self.stop_tour(silent=True)
        self.auto_map_active = True
        self.auto_map_target = None
        self.auto_map_blacklist.clear()
        self._auto_point_since = time.monotonic()
        self.nav.clear()
        self._set_map_msg(True, "自动移动建图已启动（速度 %.2f m/s）" % self.auto_map_speed)
        self._publish_map_status()
        return True

    def stop_auto_map(self, silent=False):
        changed = self.auto_map_active
        self.auto_map_active = False
        self.auto_map_target = None
        if changed:
            self.nav.clear()
            if not silent:
                self._set_map_msg(True, "自动移动建图已停止")
                self._publish_map_status()
        return changed

    def _auto_map_tick(self, info):
        """每帧驱动自动探索：定位失败停车；无目标则选 frontier；卡住则换点。"""
        if not self.auto_map_active:
            return
        if getattr(self.mapper, "scan_only", False) or not info["ok"]:
            self.nav.vx = self.nav.vy = self.nav.w = 0.0
            return
        now = time.monotonic()
        if self.nav.goal is not None:
            if self.nav.dist <= self.o.nav_arrive or now - self._auto_point_since > 60.0:
                if now - self._auto_point_since > 60.0 and self.auto_map_target is not None:
                    self.auto_map_blacklist.add((round(self.auto_map_target[0], 1),
                                                 round(self.auto_map_target[1], 1)))
                self.nav.clear()
                self.auto_map_target = None
            else:
                return
        target = frontier_target(self.mapper, self.nav.clearance,
                                 exclude=self.auto_map_blacklist)
        if target is None and self.auto_map_blacklist:
            # 黑名单过严时放宽一次，避免误判"建图完成"
            target = frontier_target(self.mapper, self.nav.clearance)
        if target is None:
            self.stop_auto_map(silent=True)
            self._set_map_msg(True, "自动建图完成：未发现可通行未知边界")
            self._refresh_map()
            return
        self.auto_map_target = target
        self._auto_point_since = now
        self.nav.set_goal(target)
        print("[auto_map] 探索目标 (%.2f, %.2f)，速度 %.2f m/s"
              % (target[0], target[1], self.auto_map_speed), flush=True)

    def export_map(self, name=""):
        """导出当前栅格为 ROS map_server 格式 .yaml/.pgm + 标记点位 .waypoints.json。

        栅格 600×600 @0.10 m，原点 [-30.05,-30.05,0]：导出再导入逐格一致。
        返回 {"ok", "name", "dir", "files", "message"}；失败保留原样。
        """
        import re
        stem = re.sub(r"[^A-Za-z0-9_.-]", "_", str(name or "").strip())
        if not stem:
            stem = "map_" + time.strftime("%Y%m%d_%H%M%S")
        if stem.lower().endswith((".yaml", ".yml", ".pgm")):
            stem = os.path.splitext(stem)[0]
        try:
            os.makedirs(self.maps_dir, exist_ok=True)
            pgm = os.path.join(self.maps_dir, stem + ".pgm")
            yaml_path = os.path.join(self.maps_dir, stem + ".yaml")
            wp_path = os.path.join(self.maps_dir, stem + ".waypoints.json")
            with self.map_lock:
                g = self.mapper.grid.copy()
            # grid>0 障碍→0(黑)、<0 空闲→254(白)、==0 未知→205(灰)
            pix = np.full((SIZE, SIZE), 205, np.uint8)
            pix[g < 0] = 254
            pix[g > 0] = 0
            pix = np.flipud(pix)   # grid[y][x] y 向上 → PGM 行 0 在顶(+y)
            with open(pgm, "wb") as f:
                f.write(("P5\n%d %d\n255\n" % (SIZE, SIZE)).encode("ascii"))
                f.write(np.ascontiguousarray(pix).tobytes())
            ox = -CENTER * RES - RES / 2
            with open(yaml_path, "w", encoding="utf-8") as f:
                f.write("image: %s.pgm\nresolution: %.3f\norigin: [%.3f, %.3f, 0.000]\n"
                        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\nmode: trinary\n"
                        % (stem, RES, ox, ox))
            with open(wp_path, "w", encoding="utf-8") as f:
                json.dump({"waypoints": [[round(float(p[0]), 3), round(float(p[1]), 3)]
                                         for p in self.waypoints],
                           "map_view": self.map_view,
                           "auto_map_speed": self.auto_map_speed},
                          f, ensure_ascii=False, indent=2)
            self._map_list_at = 0.0
            self._scan_maps(force=True)
            res = {"ok": True, "name": stem, "dir": self.maps_dir,
                   "files": [os.path.basename(pgm), os.path.basename(yaml_path),
                             os.path.basename(wp_path)],
                   "obstacles": int(np.count_nonzero(g > 0)),
                   "waypoints": len(self.waypoints),
                   "message": "已导出 %s（栅格 %d×%d @%.2fm，障碍 %d 格，点位 %d 个）"
                              % (stem, SIZE, SIZE, RES, int(np.count_nonzero(g > 0)),
                                 len(self.waypoints))}
            self._set_map_msg(True, res["message"])
            self._publish_map_status()
            return res
        except OSError as e:
            self._set_map_msg(False, "导出地图失败: %s" % e)
            self._publish_map_status()
            return {"ok": False, "message": self.map_msg}

    # ---------------------------------------------------------------- 生命周期
    def start(self):
        if self.o.lidar:
            from livox_mid360 import Receiver
            self.receiver = Receiver(host=self.o.lidar_host, lidar=self.o.lidar_ip,
                                     z_min=self.o.z_min, z_max=self.o.z_max,
                                     self_margin=self.self_margin,
                                     flip=self.lidar_flip,
                                     yaw_deg=self.lidar_yaw)
            self.receiver.start()
            self_filter = ("关闭" if self.self_margin < 0
                           else "外廓+%.0f cm" % (self.self_margin * 100))
            print("[lidar] 已启动探测（z 带 %.2f~%.2f m，坐标翻转 %s，航向旋转 %.0f°，自反射过滤 %s，净空 %.2f m）"
                  % (self.o.z_min, self.o.z_max, self.lidar_flip or "none",
                     self.lidar_yaw, self_filter, self.clearance), flush=True)
        threading.Thread(target=self._loop, name="lidar-pub", daemon=True).start()
        threading.Thread(target=self._goal_udp, name="goal-udp", daemon=True).start()
        if (self.o.nav_port or self.nav_serial_path) and self.o.nav_send:
            threading.Thread(target=self._nav_out, name="nav-out", daemon=True).start()
            limits = ("%.0f Hz（上限 vx %.2f / vy %.2f m/s，wz %.2f rad/s；%s）"
                      % (self.o.nav_rate, self.o.nav_max_vx,
                         getattr(self.o, "nav_max_vy", self.o.nav_max_vx) or self.o.nav_max_vx,
                         self.o.nav_max_wz,
                         "差速转向" if self.nav_rotate else "全向平移不旋转"))
            if self.o.nav_port:
                print("[nav] 速度指令 → UDP 127.0.0.1:%d，%s"
                      % (self.o.nav_port, limits), flush=True)
            if self.nav_serial_path:
                print("[nav] 速度指令 → 直发底盘 %s（shaobing rm_serial %d B 帧头 0xA5，%s）"
                      % (self.nav_serial_path, RM_NAV_LEN, limits), flush=True)
        else:
            self.nav_out_why = ("已关闭（--no-nav-send）" if not self.o.nav_send
                                else "已关闭（--nav-port 0 且未指定 --nav-serial）")
            print("[nav] 不下发速度指令：%s" % self.nav_out_why, flush=True)
        return self

    def shutdown(self):
        self.stop.set()
        if self.receiver:
            self.receiver.stop()
        if self.nav_serial_fd is not None:
            try:
                os.close(self.nav_serial_fd)
            except OSError:
                pass
            self.nav_serial_fd = None

    # ---------------------------------------------------------------- 目标入口
    def set_goal_text(self, text):
        """给 Foxglove 的 Publish 面板/UDP 用：{"x":1.5,"y":-0.4} / {"clear":true}"""
        try:
            j = json.loads(text) if isinstance(text, (str, bytes)) else dict(text)
        except (ValueError, TypeError):
            print("[nav] 目标 JSON 解析失败:", text, flush=True)
            return False
        # ---- 手动直发速度（不走规划器）------------------------------------
        # {"vx":0.30,"wz":-0.20}            一次性点动，默认 300 ms 后自动停车
        # {"vx":0.30,"wz":0,"ttl_ms":1000}  自定义保活时长（上限 3000 ms）
        # {"stop":true}                     立刻停手动通道
        # 为什么要 ttl：这是"丢掉最后一条停止指令"的兜底。持续发就用持续发的
        # 方式（循环每 100 ms 发一次），不要靠一条大 ttl 走一路。
        if "vx" in j or "vy" in j or "wz" in j:
            try:
                vx = float(j.get("vx", 0.0))
                vy = float(j.get("vy", 0.0))
                wz = float(j.get("wz", 0.0))
                ttl_ms = min(max(float(j.get("ttl_ms", 300.0)), 50.0), 3000.0)
            except (TypeError, ValueError):
                print("[nav] 手动速度需要数值 vx/vy/wz:", text, flush=True)
                return False
            self.manual = (vx, vy, wz, time.monotonic() + ttl_ms / 1e3)
            self.manual_seq += 1
            self._manual_timeout_logged = False
            print("[nav] 手动速度 vx=%+.2f vy=%+.2f m/s wz=%+.2f rad/s（%.0f ms 后自动停车）"
                  % (vx, vy, wz, ttl_ms), flush=True)
            return True
        if j.get("stop"):
            self.manual = None
            print("[nav] 手动速度已停（车速按 mode=0 停，目标点未清）", flush=True)
            return True
        if j.get("clear"):
            self.stop_tour(silent=True)
            self.stop_auto_map(silent=True)
            self.nav.clear()
            print("[nav] 目标已清除", flush=True)
            return True
        try:
            if "goal" in j:
                gx, gy = float(j["goal"][0]), float(j["goal"][1])
            else:
                gx, gy = float(j["x"]), float(j["y"])
        except (KeyError, TypeError, ValueError, IndexError):
            print("[nav] 目标需要 x/y（米，map 系）:", text, flush=True)
            return False
        if getattr(self.mapper, "scan_only", False):
            print("[nav] 当前为一直扫描模式（--no-map）：不建图/不定位/不规划，目标被忽略"
                  "（可先在 tune.html 导入地图）", flush=True)
            return False
        # 手动指定目标 → 退出按序巡逻/自动建图，避免抢目标
        self.stop_tour(silent=True)
        self.stop_auto_map(silent=True)
        self.nav.set_goal((gx, gy))
        print("[nav] 目标设为 (%.2f, %.2f)" % (gx, gy), flush=True)
        return True

    def set_nav_fix_yaw(self, fix):
        """运动选项：车体朝向（大 yaw）是否固定。运行中可热切（tune.html 导航组 → control.json）。

        True  = 固定（默认）：全向平移，wz 恒 0，移动时车体朝向不变；
        False = 不固定：回退 13.1 差速转向（vy=0，靠 wz 转向）。
        返回是否真的发生了变化；已有路径保留，下一拍按新模式重算速度。
        """
        fix = bool(fix)
        if fix == self.nav_fix_yaw:
            return False
        self.nav_fix_yaw = fix
        self.nav_fix_yaw_src = "control.json"
        self.nav_rotate = not fix
        self.nav.holonomic = fix
        # 清掉上一模式残留分量，避免切换那一拍把旧 vy/wz 发出去
        self.nav.vx = 0.0
        self.nav.vy = 0.0
        self.nav.w = 0.0
        print("[nav] 车体朝向（大 yaw）%s → %s"
              % ("固定" if fix else "不固定",
                 "全向平移 wz=0（vx/vy）" if fix else "差速转向 vy=0（vx/wz）"), flush=True)
        return True

    @staticmethod
    def _normalize_vx_sign(sign):
        """只接受 +1/-1；非法值回退到实车标定值 -1，避免静默变成错误方向。"""
        try:
            value = int(sign)
        except (TypeError, ValueError):
            return -1
        return value if value in (-1, 1) else -1

    def set_nav_vx_sign(self, sign):
        """热调底盘前后轴：-1=反发（当前实车），+1=正发；vy 始终不动。"""
        sign = self._normalize_vx_sign(sign)
        if sign == self.nav_vx_sign:
            return False
        self.nav_vx_sign = sign
        self.nav_vx_sign_src = "control.json"
        self.nav_out_vx = 0.0       # 切换当拍先停车，下一拍按新符号发
        print("[nav] 下发 vx 符号 → %s（vy 不变）" % ("反发 -1" if sign < 0 else "正发 +1"),
              flush=True)
        return True

    # ---------------------------------------------------------------- 导航下发
    def _nav_command(self):
        """算导航语义速度并做底盘轴映射，返回真正下发的 (mode, vx, vy, wz, 说明)。

        规划器内部始终是 +vx=车体前方；当前实车在 42 B 'S','Y' 中前后相反，
        因此默认 nav_vx_sign=-1，只反转最终下发 vx。左右已正确，vy 不取反。
        """
        mode, vx, vy, wz, why = self._nav_command_semantic()
        vx = self.nav_vx_sign * vx
        if self.nav_vx_sign < 0:
            why += " · vx反发"
        return mode, vx, vy, wz, why

    def _nav_command_semantic(self):
        """算出这一拍规划器语义的 (mode, vx, vy, wz, 说明)。

        全向底盘：vx=车体前向 m/s、vy=车体左向 m/s；默认 holonomic 时 wz=0（不旋转）。
        安全优先：
          * 手动点动有最高优先级，但只在 ttl 内有效（台架试底盘用，不需要地图）；
          * 没目标 / 没雷达 / 已到达 → mode=0（停车），不靠"上次的速度"继续走；
          * 有目标才 mode=1，并在视觉侧再限幅一次（电控那边还有自己的限幅）。
        """
        max_vy = float(getattr(self.o, "nav_max_vy", self.o.nav_max_vx) or self.o.nav_max_vx)
        # 手动点动优先：不经规划器，也不要求有地图/路径（台架就是要"没地图也能动"）。
        # 超时立刻失效，随后按下面的常规逻辑（有目标继续导航，没目标停车）。
        if self.manual is not None:
            mvx, mvy, mwz, t_end = self.manual
            left = t_end - time.monotonic()
            if left > 0:
                return (1,
                        float(np.clip(mvx, -self.o.nav_max_vx, self.o.nav_max_vx)),
                        float(np.clip(mvy, -max_vy, max_vy)),
                        float(np.clip(mwz, -self.o.nav_max_wz, self.o.nav_max_wz)),
                        "手动 剩%.1fs" % left)
            self.manual = None
            if not self._manual_timeout_logged:
                print("[nav] 手动速度超时 → 自动停车", flush=True)
                self._manual_timeout_logged = True
        if self.receiver is None:
            return 0, 0.0, 0.0, 0.0, "无雷达"
        if getattr(self.mapper, "scan_only", False):
            return 0, 0.0, 0.0, 0.0, "一直扫描模式（--no-map，不导航）"
        if self.nav.goal is None:
            return 0, 0.0, 0.0, 0.0, "无目标"
        if math.isfinite(self.nav.dist) and self.nav.dist <= self.o.nav_arrive:
            return 0, 0.0, 0.0, 0.0, "已到达 %.2fm" % self.nav.dist
        # 有目标但还没规划出路径（没地图 / 目标在未知区 / 净空不足）：
        # 这时 nav.vx/nav.vy/nav.w 还是上一拍的残留或 0，绝不能发 mode=1 让电控以为是"正在导航"。
        if len(self.nav.path) < 2:
            return 0, 0.0, 0.0, 0.0, "无路径（%s）" % (self.nav.guide or "未规划")
        lim_vx = self.o.nav_max_vx
        lim_vy = max_vy
        if self.auto_map_active:
            # 自动探索建图：限速到 auto_map_speed（同时不超过导航上限）
            lim_vx = min(lim_vx, self.auto_map_speed)
            lim_vy = min(lim_vy, self.auto_map_speed)
        vx = float(np.clip(self.nav.vx, -lim_vx, lim_vx))
        vy = float(np.clip(getattr(self.nav, "vy", 0.0), -lim_vy, lim_vy))
        wz = float(np.clip(self.nav.w, -self.o.nav_max_wz, self.o.nav_max_wz))
        if self.nav_fix_yaw:
            # 车体朝向固定：只平移，wz 恒 0（即使规划器残留了 w 也不许转）
            wz = 0.0
        else:
            # 朝向不固定（差速转向）：不横移
            vy = 0.0
        why = "自动建图 %.2fm/s" % self.auto_map_speed if self.auto_map_active else (
            "导航(全向·朝向固定)" if self.nav_fix_yaw else "导航(差速·朝向可转)")
        return 1, vx, vy, wz, why

    def _nav_serial_send(self):
        """把当前 nav_out_* 编成一帧 shaobing rm_serial 59 B 写到底盘串口。

        打不开/写失败不退出：1 s 后重试打开，期间 nav_serial_err 记录原因（/nav/status 可见）。
        """
        if self.nav_proto != "rm":
            self.nav_serial_ok = False
            self.nav_serial_err = "未知 --nav-proto %s" % self.nav_proto
            return
        now = time.monotonic()
        if self.nav_serial_fd is None:
            if now < self.nav_serial_retry_at:
                return
            try:
                self.nav_serial_fd = open_nav_serial(self.nav_serial_path, termios.B115200)
                self.nav_serial_ok = True
                self.nav_serial_err = ""
                print("[nav] 已打开底盘串口 %s（rm_serial %d B，115200 8N1）"
                      % (self.nav_serial_path, RM_NAV_LEN), flush=True)
            except OSError as e:
                self.nav_serial_retry_at = now + 1.0
                self.nav_serial_ok = False
                self.nav_serial_err = str(e)
                return
        frame = encode_rm_nav(self.nav_out_vx, self.nav_out_vy, self.nav_out_wz)
        try:
            os.write(self.nav_serial_fd, frame)
            self.nav_serial_tx += len(frame)
            self.nav_serial_ok = True
            self.nav_serial_err = ""
        except BlockingIOError:
            pass                     # 串口发送缓冲满：下一拍再发，不丢帧也不重开
        except OSError as e:
            self.nav_serial_ok = False
            self.nav_serial_err = str(e)
            try:
                os.close(self.nav_serial_fd)
            except OSError:
                pass
            self.nav_serial_fd = None
            self.nav_serial_retry_at = now + 1.0

    def _nav_out(self):
        """20 Hz 把最新指令发出去：
          * UDP 给 C++（C++ 再组 'S','Y' 帧写 /dev/gimbal）；
          * 直发串口（shaobing rm_serial 59 B 0xA5）给底盘导航板（--nav-serial）。

        超时兜底在 C++ 侧（nav_timeout_ms，默认 500 ms）：本进程挂掉/卡住时，
        C++ 会自己发停车帧，不需要这边保活心跳。
        """
        port = int(self.o.nav_port)
        sock = None
        target = ("127.0.0.1", port)
        if port:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        period = 1.0 / max(1.0, float(self.o.nav_rate))
        last = time.monotonic()
        n = 0
        while not self.stop.is_set():
            mode, vx, vy, wz, why = self._nav_command()
            self.nav_out_seq += 1
            self.nav_out_mode, self.nav_out_why = mode, why
            self.nav_out_vx, self.nav_out_vy, self.nav_out_wz = (
                (vx, vy, wz) if mode else (0.0, 0.0, 0.0))
            if sock is not None:
                pkt = {"mode": mode, "vx": round(self.nav_out_vx, 3),
                       "vy": round(self.nav_out_vy, 3),
                       "wz": round(self.nav_out_wz, 3), "seq": self.nav_out_seq & 0xFFFF}
                try:
                    sock.sendto(json.dumps(pkt).encode(), target)
                except OSError as e:
                    self.nav_out_why = "发送失败 %s" % e
            if self.nav_serial_path:
                self._nav_serial_send()
            n += 1
            now = time.monotonic()
            if now - last >= 1.0:
                self.nav_out_hz = n / (now - last)
                last, n = now, 0
            self.stop.wait(period)

    def _goal_udp(self):
        port = self.o.goal_port
        if not port:
            return
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            s.bind((self.o.goal_host, port))
        except OSError as e:
            print("[nav] 绑定目标端口 %d 失败: %s" % (port, e), flush=True)
            return
        s.settimeout(0.5)
        print("[nav] 目标端口 UDP %d 已开（{\"x\":..,\"y\":..} 或 {\"clear\":true}）" % port, flush=True)
        while not self.stop.is_set():
            try:
                data, _ = s.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError:
                break
            self.set_goal_text(data.decode("utf-8", "replace"))

    # ---------------------------------------------------------------- 主循环
    def _loop(self):
        while not self.stop.is_set():
            frame = None
            if self.receiver is not None:
                try:
                    frame = self.receiver.frames.get(timeout=0.2)
                except queue.Empty:
                    frame = None
                if frame is not None and frame["gen"] != self.generation:
                    # 设备重连：地图与位姿必须重来，否则旧栅格会被新位置"掰弯"
                    self.generation = frame["gen"]
                    # 预建地图：重连后重新加载当前静态地图；扫描模式/在线建图：重建空/扫描 Mapper
                    self.mapper = (self._make_mapper(self.current_map_path)
                                   if self.current_map_path else self._new_online_mapper())
                    self.nav.clear()
                    self.tour_active = False
                    self.tour_index = -1
                    self.auto_map_active = False
                    self.auto_map_target = None
                    print("[lidar] 设备代数 %d，%s" % (
                        self.generation,
                        "重新加载静态地图" if getattr(self.mapper, "static", False)
                        else ("保持一直扫描（--no-map）" if self.mapper.scan_only
                              else "重建地图")), flush=True)
            if frame is not None:
                self._on_frame(frame)
            else:
                self._on_idle()
            time.sleep(0.001)

    def _on_idle(self):
        """没有新点云：只报状态，绝不重发旧点云/旧图（那才是假数据）。"""
        now = time.time()
        age = (now - self.last_stamp / 1e9) if self.last_stamp else float("inf")
        if self.receiver is not None:
            if age < 60:
                self.state = "点云中断 %.1fs" % age
            elif getattr(self.mapper, "scan_only", False):
                self.state = "扫描模式（--no-map），等待雷达"
            else:
                self.state = "等待雷达"
        if now - self.last_status >= 1.0:
            self.last_status = now
            self.hub.push("/lidar/online", 0, time.time_ns())
            # stamp 保持"最后一次真实点云的时刻"，从来没来过就是 0 —— 不拿当前时间冒充测量时刻
            self._publish_status(self.last_stamp, age, stale=True)
        # 静态地图：没雷达点云时也定期重发地图（晚连上来的 Foxglove 才能看到）
        if (getattr(self.mapper, "static", False)
                and now - getattr(self, "_last_idle_map", 0.0) >= 1.5):
            self._last_idle_map = now
            self._publish_map(self.last_stamp or time.time_ns())

    def _publish_map(self, stamp):
        """发 /map/cells（障碍栅格点云）+ /map/image（占地图 PNG + 路径/位姿/目标）。"""
        rows, cols = np.nonzero(self.mapper.grid > 0)   # rows=y  cols=x
        if len(rows):
            cells = np.column_stack(((cols - CENTER) * RES, (rows - CENTER) * RES,
                                     np.full(len(rows), 0.05)))
            cells = subsample(cells, 6000)
        else:
            cells = np.empty((0, 3), dtype=np.float32)
        self.hub.publish("/map/cells", encode_points(cells, stamp),
                         ts_ns=stamp, schema_name="foxglove.PointCloud",
                         schema_obj=POINT_SCHEMA)
        png = render_map_png(self.mapper, self.nav, scale=self.o.map_scale,
                             view=self.map_view, cloud_xy=self._last_cloud_xy,
                             waypoints=self.waypoints, tour_index=self.tour_index,
                             tour_active=self.tour_active,
                             auto_target=(self.auto_map_target if self.auto_map_active else None),
                             auto_speed=(self.auto_map_speed if self.auto_map_active else None))
        if png:
            self.hub.publish("/map/image", {
                "timestamp": _hdr(stamp), "frame_id": "map", "format": "png",
                "data": base64.b64encode(png).decode(),
            }, ts_ns=stamp, schema_name="foxglove.CompressedImage",
                schema_obj=_IMAGE_SCHEMA_HOLDER[0])

    def _on_frame(self, frame):
        stamp = int(frame["stamp_ns"])
        pts3 = frame["pts3d"]        # Mapper 内部取 [:, :2] 做 2D 投影，这里不用再切

        info = self.mapper.update(pts3)
        self.last_stamp = stamp
        self.frames_seen += 1
        self.hz_hist.append(stamp / 1e9)
        if len(self.hz_hist) > 40:
            self.hz_hist.pop(0)
        hz = 0.0
        if len(self.hz_hist) >= 2:
            span = self.hz_hist[-1] - self.hz_hist[0]
            if span > 0:
                hz = (len(self.hz_hist) - 1) / span

        scan_only = bool(getattr(self.mapper, "scan_only", False))
        # ---- 导航：定位成功才跟踪路径，定位失败就停车（不给基于旧位姿的指令）
        # 一直扫描模式（--no-map）不建图/不定位/不规划，只持续出实时点云
        if scan_only:
            self.nav.vx = self.nav.vy = self.nav.w = 0.0
            self.state = "扫描中（--no-map 仅实时扫描）"
        elif info["ok"]:
            self.nav.tick(self.mapper)
            self._tour_tick()
            self._auto_map_tick(info)
            if self.auto_map_active:
                self.state = "自动建图中（%.2f m/s）" % self.auto_map_speed
            elif self.tour_active:
                self.state = "按序巡逻中（#%d/%d）" % (self.tour_index + 1, len(self.waypoints))
            elif self.nav.goal is not None:
                self.state = "导航中"
            elif getattr(self.mapper, "static", False):
                self.state = "定位中(静态地图)"
            else:
                self.state = "建图中"
        else:
            self.nav.vx = self.nav.vy = self.nav.w = 0.0
            self.state = "地图定位中" if getattr(self.mapper, "static", False) else "定位暂停"

        # ---- 点云（真实点，转到 map 系；抽稀到 cloud_max 点）
        # 一直扫描模式不限 cloud_fps：每来一帧点云就持续推送（真·一直扫描）
        if (scan_only or (stamp - self.last_cloud_stamp) >= 1e9 / max(self.o.cloud_fps, 1)) and len(pts3):
            self.last_cloud_stamp = stamp
            # 与 slam2d 里同一套旋转：lidar->map 是 pts @ R(yaw) + t
            world = pts3[:, :2] @ rotation(float(self.mapper.pose[2])) + self.mapper.pose[:2]
            self._last_cloud_xy = subsample(world, 8000)
            cloud = np.column_stack((world, pts3[:, 2] + LIDAR_HEIGHT))
            cloud = subsample(cloud, self.o.cloud_max)
            self.hub.publish("/lidar/points", encode_points(cloud, stamp),
                             ts_ns=stamp, schema_name="foxglove.PointCloud",
                             schema_obj=POINT_SCHEMA)

        # ---- 障碍栅格（真实被命中的格子，2 Hz 足够）
        if (stamp - self.last_png_stamp) >= 1e9 / max(self.o.map_fps, 1):
            self.last_png_stamp = stamp
            self._publish_map(stamp)

        # ---- 3D 导航场景（每帧，8Hz）
        scene = build_nav_scene(stamp, self.mapper.pose, self.nav.path, self.mapper.trail,
                               self.nav.goal)
        ids = {e["id"] for e in scene["entities"]}
        scene["deletions"] = sorted(self.last_ids - ids)
        self.last_ids = ids
        self.hub.publish("/nav/scene", scene, ts_ns=stamp, schema_name="foxglove.SceneUpdate")

        # ---- 数值曲线（每条都对应一次真实匹配）
        push = self.hub.push
        if info["ok"]:
            push("/lidar/pts", info["pts"], stamp)
            push("/lidar/matched", info["matched"], stamp)
            push("/lidar/icp_iters", info["iters"], stamp)
            push("/lidar/icp_ms", info["ms"], stamp)
            if info["res"] == info["res"]:          # 不是 nan
                push("/lidar/icp_res", info["res"], stamp)
            push("/slam/x", float(self.mapper.pose[0]), stamp)
            push("/slam/y", float(self.mapper.pose[1]), stamp)
            push("/slam/yaw_deg", math.degrees(float(self.mapper.pose[2])), stamp)
            push("/slam/step_m", math.hypot(info["dx"], info["dy"]), stamp)
        push("/lidar/hz", hz, stamp)
        push("/lidar/online", 1, stamp)
        if math.isfinite(self.nav.dist):      # 没目标/刚设目标时是 nan，不推（推 nan 会被 JSON.parse 拒掉）
            push("/nav/dist_m", self.nav.dist, stamp)
        push("/nav/path_m", self.nav.path_len, stamp)
        push("/nav/vx", self.nav.vx, stamp)
        push("/nav/vy", getattr(self.nav, "vy", 0.0), stamp)
        push("/nav/w", self.nav.w, stamp)

        # ---- 状态（2 Hz）
        now = time.time()
        if now - self.last_status >= 0.5:
            self.last_status = now
            self._publish_status(stamp, now - stamp / 1e9, stale=False)

    def _publish_status(self, stamp, age, stale=False):
        st = self.mapper.stats()
        goal = self.nav.goal
        # ⚠ 不能把 inf/nan 塞进 JSON：Foxglove 用 JSON.parse，
        #   {"age_ms": Infinity} 会让整条消息解析失败、RawMessages 直接空白。
        #   没有测量过就给 null，让界面自己显示 "—"。
        age_ms = round(age * 1e3, 1) if math.isfinite(age) else None
        stamp_iso = (time.strftime("%H:%M:%S", time.localtime(stamp / 1e9)) + ".%03d"
                     % (int(stamp) // 1_000_000 % 1000)) if stamp else ""
        self.hub.publish("/nav/status", {
            "stamp_ns": int(stamp),
            "stamp_iso": stamp_iso,
            "now_ns": time.time_ns(),
            "age_ms": age_ms,
            "stale": bool(stale),
            "state": self.state,
            "map_static": bool(getattr(self.mapper, "static", False)),
            "scan_only": bool(getattr(self.mapper, "scan_only", False)),
            "map_file": ((self.mapper.map_meta or {}).get("pgm")
                         if getattr(self.mapper, "static", False) else None),
            "map_origin": ([round(float(v), 3) for v in self.mapper.map_meta["origin"][:2]]
                           if getattr(self.mapper, "static", False) else None),
            "map_resolution": (self.mapper.map_meta["resolution"]
                               if getattr(self.mapper, "static", False) else None),
            "lidar_status": (self.receiver.status if self.receiver else "未启用雷达"),
            "gen": self.generation,
            "frames": self.frames_seen,
            "map_frames": st["frames"],
            "cells_obs": st["cells_obs"],
            "cells_free": st["cells_free"],
            "pose": [round(float(v), 3) for v in self.mapper.pose],
            "base_pose": [round(float(v), 3) for v in self.mapper.base_pose()],
            "clearance": round(float(self.nav.clearance), 3),
            "robot_size": [BODY_LEN, BODY_WIDTH, BODY_HEIGHT],
            "lidar_offset": [LIDAR_X, LIDAR_Y, LIDAR_HEIGHT],
            "goal": None if goal is None else [round(float(goal[0]), 2), round(float(goal[1]), 2)],
            "goal_dist": (None if goal is None or not math.isfinite(self.nav.dist)
                          else round(float(self.nav.dist), 2)),
            "path_len": round(float(self.nav.path_len), 2),
            "vx": round(float(self.nav.vx), 3),
            "vy": round(float(getattr(self.nav, "vy", 0.0)), 3),
            "w": round(float(self.nav.w), 3),
            "holonomic": bool(getattr(self.nav, "holonomic", False)),
            # 运动选项：车体朝向（大 yaw）是否固定（nav_fix_yaw；true=平移不转车体）
            "nav_fix_yaw": bool(self.nav_fix_yaw),
            "nav_fix_yaw_src": self.nav_fix_yaw_src,
            "nav_vx_sign": self.nav_vx_sign,
            "nav_vx_sign_src": self.nav_vx_sign_src,
            "guide": self.nav.guide,
            # 实际往 C++ 发了什么（C++ 那边还会再限幅一次，最终值看 /sentry/nav_*）
            "nav_tx_mode": self.nav_out_mode,
            "nav_tx_vx": round(float(self.nav_out_vx), 3),
            "nav_tx_vy": round(float(self.nav_out_vy), 3),
            "nav_tx_wz": round(float(self.nav_out_wz), 3),
            "nav_tx_hz": round(float(self.nav_out_hz), 1),
            "nav_tx_seq": self.nav_out_seq,
            "nav_why": self.nav_out_why,
            # 直发底盘（shaobing rm_serial 59 B）的状态
            "nav_serial": self.nav_serial_path,
            "nav_serial_ok": bool(self.nav_serial_ok),
            "nav_serial_tx": self.nav_serial_tx,
            "nav_serial_err": self.nav_serial_err,
            # 手动点动通道状态：1 = 正在执行手动速度，left_ms = 还能持续多久
            "nav_manual": 1 if self.manual is not None else 0,
            "nav_manual_seq": self.manual_seq,
            "nav_manual_left_ms": (round((self.manual[3] - time.monotonic()) * 1e3, 0)
                                   if self.manual is not None else 0),
            # 地图工作台：显示模式 / 标记点位 / 按序巡逻 / 自动探索建图
            "map_view": self.map_view,
            "waypoints": [[round(float(p[0]), 3), round(float(p[1]), 3)] for p in self.waypoints],
            "tour_active": bool(self.tour_active),
            "tour_index": self.tour_index,
            "tour_loop": bool(self.tour_loop),
            "auto_map_active": bool(self.auto_map_active),
            "auto_map_speed": round(float(self.auto_map_speed), 3),
            "auto_map_target": (None if self.auto_map_target is None
                                else [round(float(self.auto_map_target[0]), 2),
                                      round(float(self.auto_map_target[1]), 2)]),
        }, ts_ns=int(stamp) if stamp else time.time_ns())


# 图像 schema 由调用方（foxglove_sentry.py）注入，避免两处定义漂移
_IMAGE_SCHEMA_HOLDER = [None]


def set_image_schema(schema):
    _IMAGE_SCHEMA_HOLDER[0] = schema
