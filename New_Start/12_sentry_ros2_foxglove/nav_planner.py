#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""功能12 导航规划器：HTML 选点顶点列表 → 逐段追踪 → 20Hz 下发 (mode, vx, wz)

职责（全部在 Python 侧，不碰串口；串口只由 C++ 的 sentry_ros2 持有）：
  * 接收 HTML 查看器 / Foxglove Publish 面板发来的导航指令（WS publish）：
      {"x":1.5,"y":-0.4}                  设单个目标（替换顶点表）
      {"path":[[x,y],...]}                设顶点列表（按顺序走）
      {"append":[[x,y],...]}              追加顶点
      {"clear":true}                      清空顶点/目标
      {"vx":0.3,"wz":-0.2,"ttl_ms":300}   手动点动（最高优先级，ttl 后自动停车）
      {"stop":true}                       立即停手动通道
      {"vx_max":0.8,"wz_max":1.5}         限幅（也写进 control.json）
  * 每拍按当前顶点算出 (mode, vx, wz)：
      - 到达半径 arrive_r 内 → 切下一个顶点；全部走完 → mode=0 停车；
      - 否则纯追踪：朝当前顶点转（wz 限幅），朝向误差 < head_tol 才给 vx（前进）；
      - 没顶点 / 没手动速度 → mode=0（绝不沿用旧速度）；
      - 超时兜底在 C++ 侧（nav_timeout_ms），本进程挂掉时 C++ 会自己发停车帧。
  * 20 Hz UDP 发 {"mode","vx","wz","seq"} 到 127.0.0.1:nav_port（C++ --nav-port，默认 9877）。
  * 推送 /nav/status（JSON）与 /nav/scene（SceneUpdate：顶点、路径、目标球）给 Foxglove/HTML。

坐标约定（与功能13 一致）：地图系 x 向前、y 向左（右手系，z 向上），单位 m；
云台/自瞄目标在 /sentry/raw 里的 tg_x/tg_y 也是同一平面系（近似）。
"""

import json
import math
import time

try:
    import numpy as np
except ImportError:  # 极简环境：用 math 兜底
    np = None


def _clip(v, lo, hi):
    return max(lo, min(hi, v))


def _wrap(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


class NavPlanner:
    """顶点列表追踪 + 手动点动 + 20Hz UDP 下发。线程安全由调用方（Bridge）串行保证。"""

    def __init__(self, nav_port=9877, max_vx=0.8, max_wz=1.5, arrive_r=0.35,
                 k_w=1.6, k_v=0.8, head_tol=0.35, rate_hz=20.0):
        self.nav_port = int(nav_port)
        self.max_vx = float(max_vx)
        self.max_wz = float(max_wz)
        self.arrive_r = float(arrive_r)
        self.k_w = float(k_w)
        self.k_v = float(k_v)
        self.head_tol = float(head_tol)
        self.rate_hz = float(rate_hz)

        self.vertices = []          # [[x, y], ...] 待走顶点（按顺序）
        self.idx = 0                # 当前要去的顶点下标
        self.manual = None          # (vx, wz, t_end_monotonic)
        self.manual_seq = 0
        self._manual_timeout_logged = False

        self.seq = 0
        self.tx_mode = 0
        self.tx_vx = 0.0
        self.tx_wz = 0.0
        self.why = "无目标"
        self.pose = None            # (x, y, yaw) 机器人当前位姿；无定位时 None（只用距离/方向）
        self.goal_dist = None
        self.goal_bearing = None
        self.last_goal = None
        self.log = []               # 最近 8 条事件，HTML/调试面板看
        self.stop = None            # threading.Event
        self._sock = None
        self._last_udp = 0.0
        self._udp_ok = True

    # ---------------------------------------------------------------- 工具
    def _event(self, msg):
        self.log.append("%s %s" % (time.strftime("%H:%M:%S"), msg))
        if len(self.log) > 8:
            self.log = self.log[-8:]
        print("[nav12] %s" % msg, flush=True)

    def set_pose(self, x, y, yaw):
        self.pose = (float(x), float(y), float(yaw))

    def clear_pose(self):
        self.pose = None

    # ---------------------------------------------------------------- 指令入口
    def set_goal_text(self, text):
        """解析并执行一条导航指令（dict 或 JSON 字符串）。返回 True 表示已处理。"""
        try:
            j = json.loads(text) if isinstance(text, (str, bytes)) else dict(text)
        except (ValueError, TypeError):
            self._event("指令 JSON 解析失败: %r" % (text,))
            return False
        if not isinstance(j, dict):
            return False

        # ---- 手动直发速度（最高优先级，不走顶点） ----
        if "vx" in j or "wz" in j:
            try:
                vx = float(j.get("vx", 0.0))
                wz = float(j.get("wz", 0.0))
                ttl_ms = _clip(float(j.get("ttl_ms", 300.0)), 50.0, 3000.0)
            except (TypeError, ValueError):
                self._event("手动速度需要数值 vx/wz")
                return False
            self.manual = (vx, wz, time.monotonic() + ttl_ms / 1e3)
            self.manual_seq += 1
            self._manual_timeout_logged = False
            self._event("手动速度 vx=%+.2f m/s wz=%+.2f rad/s（%.0f ms 后自动停车）"
                        % (vx, wz, ttl_ms))
            return True
        if j.get("stop"):
            self.manual = None
            self._event("手动速度已停（顶点目标保留）")
            return True

        # ---- 限幅热调 ----
        if "vx_max" in j or "wz_max" in j:
            try:
                if "vx_max" in j:
                    self.max_vx = _clip(float(j["vx_max"]), 0.05, 3.0)
                if "wz_max" in j:
                    self.max_wz = _clip(float(j["wz_max"]), 0.05, 6.0)
            except (TypeError, ValueError):
                self._event("vx_max/wz_max 需要数值")
                return False
            self._event("限幅 vx_max=%.2f m/s wz_max=%.2f rad/s" % (self.max_vx, self.max_wz))

        if j.get("clear"):
            self.vertices = []
            self.idx = 0
            self.last_goal = None
            self._event("顶点/目标已清空")
            return True

        # ---- 顶点列表 ----
        if "path" in j or "append" in j or "vertices" in j:
            raw = j.get("path", j.get("vertices", j.get("append")))
            if not isinstance(raw, (list, tuple)):
                self._event("path 需要 [[x,y],...]")
                return False
            pts = []
            for p in raw:
                try:
                    if isinstance(p, dict):
                        pts.append([float(p["x"]), float(p["y"])])
                    else:
                        pts.append([float(p[0]), float(p[1])])
                except (KeyError, TypeError, ValueError, IndexError):
                    self._event("path 里有非法点: %r" % (p,))
                    return False
            if j.get("append"):
                self.vertices.extend(pts)
                self._event("追加 %d 个顶点（共 %d）" % (len(pts), len(self.vertices)))
            else:
                self.vertices = pts
                self.idx = 0
                self._event("设置 %d 个顶点: %s" % (len(pts), " → ".join(
                    "(%.2f,%.2f)" % (p[0], p[1]) for p in pts[:6]) + ("…" if len(pts) > 6 else "")))
            self.last_goal = self.vertices[-1] if self.vertices else None
            return True

        # ---- 单目标 ----
        try:
            if "goal" in j:
                gx, gy = float(j["goal"][0]), float(j["goal"][1])
            else:
                gx, gy = float(j["x"]), float(j["y"])
        except (KeyError, TypeError, ValueError, IndexError):
            self._event("目标需要 x/y（米，map 系）")
            return False
        self.vertices = [[gx, gy]]
        self.idx = 0
        self.last_goal = [gx, gy]
        self._event("目标设为 (%.2f, %.2f)" % (gx, gy))
        return True

    # ---------------------------------------------------------------- 追踪计算
    def _current_goal(self):
        if 0 <= self.idx < len(self.vertices):
            return self.vertices[self.idx]
        return None

    def _skip_arrived(self):
        """按距离逐个跳过已到达的顶点；返回是否有剩余顶点。"""
        if self.pose is None:
            return len(self.vertices) > 0
        px, py, _ = self.pose
        while self.idx < len(self.vertices):
            gx, gy = self.vertices[self.idx]
            if math.hypot(gx - px, gy - py) > self.arrive_r:
                break
            self.idx += 1
        return self.idx < len(self.vertices)

    def _compute(self):
        """返回 (mode, vx, wz, why)。纯函数式：只读当前状态。"""
        # 1) 手动点动优先（ttl 内）
        if self.manual is not None:
            mvx, mwz, t_end = self.manual
            left = t_end - time.monotonic()
            if left > 0:
                return (1, _clip(mvx, -self.max_vx, self.max_vx),
                        _clip(mwz, -self.max_wz, self.max_wz), "手动 剩%.1fs" % left)
            self.manual = None
            if not self._manual_timeout_logged:
                self._event("手动速度超时 → 自动停车")
                self._manual_timeout_logged = True

        # 2) 没有顶点 → 停车
        if not self.vertices:
            return 0, 0.0, 0.0, "无目标"

        # 3) 跳过已到达顶点
        if not self._skip_arrived():
            self._event("全部顶点已到达（共 %d 个）→ 停车" % len(self.vertices))
            self.vertices = []
            self.idx = 0
            return 0, 0.0, 0.0, "已到达"

        gx, gy = self.vertices[self.idx]
        if self.pose is None:
            # 没有底盘定位（没雷达/没里程计）：无法算航向，只能停车并提示
            self.goal_dist = None
            return 0, 0.0, 0.0, "无定位（%d 顶点待走）" % (len(self.vertices) - self.idx)
        px, py, pyaw = self.pose
        dx, dy = gx - px, gy - py
        dist = math.hypot(dx, dy)
        self.goal_dist = dist
        bearing = math.atan2(dy, dx)
        self.goal_bearing = bearing
        err = _wrap(bearing - pyaw)
        wz = _clip(self.k_w * err, -self.max_wz, self.max_wz)
        if abs(err) > self.head_tol:
            vx = 0.0
        else:
            vx = _clip(self.k_v * dist, 0.0, self.max_vx)
        return 1, vx, wz, "顶点 %d/%d 剩%.2fm 偏%.0f°" % (
            self.idx + 1, len(self.vertices), dist, math.degrees(err))

    # ---------------------------------------------------------------- UDP 下发
    def _open_udp(self):
        import socket
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def step(self, now=None):
        """推进一步：算指令、发 UDP、记状态。返回 (mode, vx, wz, why)。"""
        mode, vx, wz, why = self._compute()
        self.tx_mode, self.tx_vx, self.tx_wz, self.why = int(mode), float(vx), float(wz), why
        self.seq = (self.seq + 1) & 0xFFFF
        if self._sock is not None and self.nav_port > 0:
            pkt = {"mode": int(mode), "vx": round(float(vx), 3),
                   "wz": round(float(wz), 3), "seq": self.seq}
            try:
                self._sock.sendto(json.dumps(pkt).encode(), ("127.0.0.1", self.nav_port))
                self._udp_ok = True
            except OSError as e:
                self._udp_ok = False
                if self.why != "发送失败":
                    self.why = "发送失败 %s" % e
        return mode, vx, wz, why

    def status(self):
        g = self._current_goal()
        return {
            "vertices": [[round(p[0], 3), round(p[1], 3)] for p in self.vertices],
            "idx": int(self.idx),
            "n": len(self.vertices),
            "goal": ([round(g[0], 3), round(g[1], 3)] if g else None),
            "goal_dist": (round(self.goal_dist, 3) if self.goal_dist is not None else None),
            "goal_bearing_deg": (round(math.degrees(self.goal_bearing), 1)
                                 if self.goal_bearing is not None else None),
            "tx_mode": self.tx_mode, "tx_vx": round(self.tx_vx, 3), "tx_wz": round(self.tx_wz, 3),
            "why": self.why,
            "manual": (self.manual is not None),
            "max_vx": self.max_vx, "max_wz": self.max_wz,
            "arrive_r": self.arrive_r,
            "udp_port": self.nav_port, "udp_ok": self._udp_ok, "seq": self.seq,
            "log": self.log[-4:],
        }

    # ---------------------------------------------------------------- 3D 场景
    def scene_entities(self, stamp_ns, frame_id="world"):
        """SceneUpdate：顶点球 + 顶点连线 + 当前目标球。空列表时返回 deletions 由调用方处理。"""
        ents = []
        ts = {"sec": stamp_ns // 1_000_000_000, "nsec": stamp_ns % 1_000_000_000}

        def hdr():
            return {"timestamp": ts, "frame_id": frame_id}

        pts = self.vertices
        for i, (x, y) in enumerate(pts):
            cur = (i == self.idx)
            col = {"r": 1.0, "g": 0.15, "b": 0.15, "a": 1.0} if cur else \
                  {"r": 1.0, "g": 0.62, "b": 0.15, "a": 1.0}
            ents.append({"id": "nav_v%d" % i, "timestamp": ts, "frame_id": frame_id,
                         "spheres": [{"pose": {"position": {"x": float(x), "y": float(y), "z": 0.05}},
                                      "size": 0.16, "color": col}]})
            ents.append({"id": "nav_v%d_t" % i, "timestamp": ts, "frame_id": frame_id,
                         "texts": [{"pose": {"position": {"x": float(x), "y": float(y), "z": 0.35}},
                                    "billboard": True, "fontSize": 14,
                                    "scaleInvariant": True,
                                    "color": col, "text": "%d" % (i + 1)}]})
        if len(pts) >= 2:
            # SceneUpdate 的 lines 里每条线只能有一个 pose，所以整条路径一条折线：
            # 点坐标相对第一个顶点，pose 放在第一个顶点处。
            ox, oy = pts[0]
            pts_xyz = [{"x": float(p[0] - ox), "y": float(p[1] - oy), "z": 0.02} for p in pts]
            ents.append({"id": "nav_path", "timestamp": ts, "frame_id": frame_id,
                         "lines": [{"type": 0,
                                    "pose": {"position": {"x": float(ox), "y": float(oy), "z": 0.0}},
                                    "points": pts_xyz, "scaleInvariant": False,
                                    "color": {"r": 1.0, "g": 0.62, "b": 0.15, "a": 0.9},
                                    "lineWidth": 2.0}]})
        g = self._current_goal()
        if g is not None:
            ents.append({"id": "nav_goal", "timestamp": ts, "frame_id": frame_id,
                         "spheres": [{"pose": {"position": {"x": float(g[0]), "y": float(g[1]), "z": 0.05}},
                                      "size": 0.24, "color": {"r": 1.0, "g": 0.1, "b": 0.1, "a": 1.0}}]})
        return ents
