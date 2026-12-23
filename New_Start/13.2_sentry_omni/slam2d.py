#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""slam2d.py —— 功能7 的二维建图 / 定位 / 路径规划（纯 numpy+scipy，不需要 ROS）

算法来自 /home/feihu/FHU_26.12LeiDa/FHU/mapping.py（同一套：极角降采样 → 关键帧
点-面 ICP → 射线打栅格 → A*），这里做的改动只有：

  * Simulator（仿真房间）整段删掉 —— 功能7 只允许真实数据；
  * update() 不再只返回 bool，而是返回一帧**真实的可观测量**：
      点数、匹配点数、ICP 迭代次数、残差中位数、位移/转角增量、耗时；
    这些直接进 Foxglove 的 Plot 面板，界面上的每条曲线都对应一次真实匹配；
  * 位姿、路径、栅格都能被外部只读访问，方便渲染与发布。

坐标约定（沿用原实现）：
  地图以"第一次成功定位时的雷达位置"为原点，x 为雷达初始正前方，y 向左（右手系）；
  栅格 SIZE=600 × RES=0.10 m，覆盖 ±30 m；grid[y][x]：
      >0 命中（障碍）     <0 穿过（空闲）       ==0 未知
"""
import heapq
import math
import os
import re
import time

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.spatial import cKDTree

from robot_model import (FOOTPRINT_RADIUS, SELF_FILTER_MARGIN, base_from_lidar,
                         self_point_mask)

SIZE = 600          # 栅格边长（格）
RES = 0.10          # 每格 0.10 m
CENTER = SIZE // 2  # 原点落在正中


def rotation(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, s], [-s, c]])


def cell(xy):
    return np.rint(np.asarray(xy) / RES).astype(int) + CENTER


def world(ij):
    return (np.asarray(ij) - CENTER) * RES


def project(points, self_margin=SELF_FILTER_MARGIN):
    """每 0.5° 一个方位桶取最近回波（2D 扫描化）；裁掉 0.3~25 m 之外与车体自身反射。"""
    points = np.asarray(points, dtype=np.float32)[:, :2]
    radii = np.linalg.norm(points, axis=1)
    valid = (radii >= 0.3) & (radii <= 25)
    if self_margin is not None and self_margin >= 0:
        valid &= ~self_point_mask(points[:, 0], points[:, 1], self_margin)
    points, radii = points[valid], radii[valid]
    bins = np.floor((np.arctan2(points[:, 1], points[:, 0]) + np.pi) * 360 / np.pi).astype(int) % 720
    order = radii.argsort()
    _, first = np.unique(bins[order], return_index=True)
    return points[order[first]]


# ---------------------------------------------------------------------- 预建地图（ROS map_server）
def _parse_map_yaml(path):
    """读 map_server 风格 yaml（image/resolution/origin/negate/thresholds），不依赖 PyYAML。"""
    meta = {}
    with open(path, "r", encoding="utf-8") as f:
        for line in f:
            line = line.split("#", 1)[0].strip()
            if not line or ":" not in line:
                continue
            k, v = line.split(":", 1)
            meta[k.strip()] = v.strip().strip('"').strip("'")

    def _nums(text):
        m = re.search(r"\[(.*?)\]", text)
        if m:
            text = m.group(1)
        return [float(x) for x in text.replace(",", " ").split() if x]

    origin = _nums(meta["origin"]) if "origin" in meta else [0.0, 0.0, 0.0]
    while len(origin) < 3:
        origin.append(0.0)
    return {
        "image": meta.get("image", ""),
        "resolution": float(meta.get("resolution", 0.05)),
        "origin": origin[:3],
        "negate": int(float(meta.get("negate", 0))),
        "occupied_thresh": float(meta.get("occupied_thresh", 0.65)),
        "free_thresh": float(meta.get("free_thresh", 0.25)),
        "mode": meta.get("mode", "trinary"),
    }


def read_pgm(path):
    """读 P5/P2 PGM → (H,W) uint8。支持 # 注释；只依赖 numpy。"""
    with open(path, "rb") as f:
        data = f.read()
    tokens = []
    i, n = 0, len(data)
    while len(tokens) < 4 and i < n:
        while i < n and data[i] in b" \t\r\n":
            i += 1
        if i < n and data[i:i + 1] == b"#":
            while i < n and data[i] not in b"\r\n":
                i += 1
            continue
        j = i
        while j < n and data[j] not in b" \t\r\n":
            j += 1
        tokens.append(data[i:j])
        i = j
    if len(tokens) < 4:
        raise ValueError("PGM 头部不完整: %s" % path)
    magic = tokens[0].decode("ascii", "replace")
    if magic not in ("P5", "P2"):
        raise ValueError("不支持的 PGM 格式 %s（只支持 P5/P2）: %s" % (magic, path))
    w, h, maxv = int(tokens[1]), int(tokens[2]), int(tokens[3])
    if magic == "P5":
        if i >= n or data[i] not in b" \t\r\n":
            raise ValueError("PGM 头与数据之间缺少空白: %s" % path)
        i += 1
        raw = np.frombuffer(data[i:i + w * h], dtype=np.uint8)
        if len(raw) < w * h:
            raise ValueError("PGM 数据不足（期望 %d 字节，只有 %d）" % (w * h, len(raw)))
        img = raw.reshape(h, w).astype(np.uint8)
        if maxv != 255:
            img = np.clip(img.astype(np.float32) * 255.0 / maxv, 0, 255).astype(np.uint8)
    else:
        vals = np.array(data[i:].split()[:w * h], dtype=np.float32)
        if len(vals) < w * h:
            raise ValueError("PGM 数据不足（P2 期望 %d 个值，只有 %d）" % (w * h, len(vals)))
        img = np.clip(vals * 255.0 / maxv, 0, 255).astype(np.uint8).reshape(h, w)
    return img


def load_ros_map(path):
    """读 .yaml 或 .pgm（.pgm 自动找同名 .yaml）→ (occupied, free, unknown, meta)。

    分类遵循 map_server trinary：occ=(255-pixel)/255（negate=1 时 1-occ），
    occ>occupied_thresh 障碍、occ<free_thresh 空闲、其余未知。
    注意：map_saver 的未知灰是 205，公式值 0.196 在 free_thresh=0.25 时会被误判成
    空闲，这里显式把 205 归为未知（避免把未探索区域当可通行）。
    """
    path = os.path.abspath(path)
    meta = None
    if path.lower().endswith(".pgm"):
        img_path = path
        for ext in (".yaml", ".yml"):
            cand = os.path.splitext(path)[0] + ext
            if os.path.exists(cand):
                meta = _parse_map_yaml(cand)
                meta["yaml"] = cand
                break
        if meta is None:
            meta = {"image": os.path.basename(path), "resolution": 0.05,
                    "origin": [0.0, 0.0, 0.0], "negate": 0,
                    "occupied_thresh": 0.65, "free_thresh": 0.25, "mode": "trinary"}
    else:
        meta = _parse_map_yaml(path)
        meta["yaml"] = path
        ip = meta.get("image") or (os.path.splitext(os.path.basename(path))[0] + ".pgm")
        img_path = ip if os.path.isabs(ip) else os.path.join(os.path.dirname(path), ip)
    img = read_pgm(img_path)
    pix = img.astype(np.float32)
    occ = (255.0 - pix) / 255.0
    if meta["negate"]:
        occ = 1.0 - occ
    occupied = occ > meta["occupied_thresh"]
    free = occ < meta["free_thresh"]
    unknown = ~(occupied | free)
    if not meta["negate"]:
        gray_unknown = (np.abs(pix - 205.0) <= 1.0) & ~occupied
        unknown |= gray_unknown
        free &= ~unknown
    meta.update({"width": int(img.shape[1]), "height": int(img.shape[0]),
                 "pgm": img_path, "name": os.path.basename(img_path)})
    return occupied, free, unknown, meta


class Mapper:
    """一帧 2D 扫描 → 位姿 + 占据栅格。所有对外字段都是真实计算出来的，没有占位值。"""

    def __init__(self, scan_only=False):
        self.grid = np.zeros((SIZE, SIZE), dtype=np.int16)
        self.grid_ver = 0          # 栅格变更版本（规划缓存失效用）
        self._plan_cache = None    # A* 可通行区/贴墙代价缓存
        self.pose = np.zeros(3)
        self.reference = None
        self.normals = None
        self.key_pose = np.zeros(3)
        self.trail = []
        self.status = "等待扫描"
        self.frames = 0
        self.route_cells = []
        # 预建地图（load_map 后 static=True）：静态栅格 + 地图系位姿 + 对地图 ICP 定位
        self.static = False
        self.map_meta = None
        self._need_locate = False
        # 一直扫描模式（--no-map）：只统计/透传实时扫描，不建图、不定位、不写栅格
        self.scan_only = bool(scan_only)
        if self.scan_only:
            self.status = "扫描模式（--no-map）：等待雷达扫描"
        # 最近一帧的真实观测量
        self.last = {
            "ok": False, "pts": 0, "matched": 0, "iters": 0, "res": float("nan"),
            "dx": 0.0, "dy": 0.0, "dyaw": 0.0, "ms": 0.0,
        }

    def base_pose(self):
        """底盘中心位姿 (x, y, yaw)：雷达安装偏移换算后的规划/到达/显示参考点。"""
        return base_from_lidar(float(self.pose[0]), float(self.pose[1]),
                               float(self.pose[2]), return_yaw=True)

    # ---------------------------------------------------------------- 预建地图导入
    def load_map(self, yaml_or_pgm, init_pose=None, auto_locate=True):
        """加载 ROS map_server 风格的 .yaml/.pgm 作为静态地图（替代在线建图）。

        * 栅格重采样进本类固定的 600×600 / 0.10 m 世界（任何地图，只要范围 ≤ ±30 m）；
        * 地图系 = 原 yaml 的 map 坐标系（origin/resolution/yaw 全部生效），
          不是在线建图时的“首次定位处为原点”——goal 也要按这个 map 系给；
        * 静态地图模式不写栅格（不做在线建图），每帧只对准地图做 ICP 定位；
        * init_pose=(x, y, yaw_rad) 给定初值；为 None 且 auto_locate=True 时首帧全局粗定位；
        * 返回地图信息 dict（供日志/状态显示）。
        """
        occupied, free, unknown, meta = load_ros_map(yaml_or_pgm)
        H, W = meta["height"], meta["width"]
        res = float(meta["resolution"])
        ox, oy, oyaw = meta["origin"][:3]
        c, s = math.cos(oyaw), math.sin(oyaw)
        # 每个地图像素中心 → map 系世界坐标（图像行 0 在顶，flip 到 y 向上）
        cc, rr = np.meshgrid(np.arange(W), np.arange(H))
        mx = (cc + 0.5) * res
        my = ((H - 1 - rr) + 0.5) * res
        wx = ox + c * mx - s * my
        wy = oy + s * mx + c * my
        gx = np.floor(wx / RES + 0.5).astype(int) + CENTER
        gy = np.floor(wy / RES + 0.5).astype(int) + CENTER
        inside = (gx >= 0) & (gx < SIZE) & (gy >= 0) & (gy < SIZE)
        grid = np.zeros((SIZE, SIZE), dtype=np.int16)
        covered = np.zeros((SIZE, SIZE), dtype=np.int16)
        nfree = np.zeros((SIZE, SIZE), dtype=np.int16)
        np.add.at(covered, (gy[inside], gx[inside]), 1)
        m_free = free & inside
        np.add.at(nfree, (gy[m_free], gx[m_free]), 1)
        # 一个 0.1 m 格覆盖 ≥75% 地图空闲像素才算空闲（边界/未知侧保持未知）
        grid[(covered > 0) & (nfree * 4 >= covered * 3)] = -20
        # 任何障碍像素覆盖的格必为障碍（0.05 m 薄的墙重采样到 0.1 m 不会丢）
        m_occ = occupied & inside
        grid[gy[m_occ], gx[m_occ]] = 40
        self.grid = grid
        self.grid_ver += 1
        self._plan_cache = None
        # ICP 参考点：直接用原图障碍像素世界坐标（保持原始间隔，别用 0.1 m 粗格）
        w_occ = np.column_stack((wx[occupied], wy[occupied]))
        if len(w_occ) > 20000:
            pick = np.linspace(0, len(w_occ) - 1, 20000).astype(int)
            w_occ = w_occ[pick]
        if len(w_occ) >= 8:
            self.reference = cKDTree(w_occ)
            _, neighbors = self.reference.query(w_occ, k=min(7, len(w_occ)))
            groups = w_occ[neighbors]
            groups = groups - groups.mean(axis=1, keepdims=True)
            _, axes = np.linalg.eigh(groups.transpose(0, 2, 1) @ groups)
            self.normals = axes[:, :, 0]
        else:
            self.reference = None
            self.normals = None
        self.static = True
        self.scan_only = False
        self.map_meta = meta
        meta.update({"cells_obs": int(np.count_nonzero(grid > 0)),
                     "cells_free": int(np.count_nonzero(grid < 0)),
                     "map_pixels": int(np.count_nonzero(occupied))})
        self.pose = (np.array([0.0, 0.0, 0.0]) if init_pose is None
                     else np.asarray(init_pose, dtype=float).copy())
        self.key_pose = self.pose.copy()
        self._need_locate = bool(init_pose is None and auto_locate)
        self.route_cells = []
        self.grid_ver += 1
        self._plan_cache = None
        self.frames = 0
        self.trail = []
        self.status = "已加载地图，等待首帧定位" if self._need_locate else "已加载地图，等待扫描"
        return meta

    def _global_locate(self, pts):
        """首帧全局粗定位：空闲区 0.4 m × 15° 网格搜索，返回最佳 (x, y, yaw)；失败 None。"""
        free = self.grid < 0
        sub = pts[::max(1, len(pts) // 64)][:64]
        if len(sub) < 12 or not free.any() or self.reference is None:
            return None
        yy, xx = np.nonzero(free[::4, ::4])
        if not len(xx):
            return None
        cx = (xx * 4 - CENTER) * RES
        cy = (yy * 4 - CENTER) * RES
        cand = np.column_stack((cx, cy))
        best_score, best_pose = -1.0, None
        for yaw in np.linspace(-np.pi, np.pi, 24, endpoint=False):
            rot = sub @ rotation(yaw)
            q = (rot[None, :, :] + cand[:, None, :]).reshape(-1, 2)
            dist, _ = self.reference.query(q)
            score = np.exp(-(dist / 0.15) ** 2).reshape(len(cand), len(sub)).sum(axis=1)
            k = int(np.argmax(score))
            if score[k] > best_score:
                best_score = float(score[k])
                best_pose = np.array([cx[k], cy[k], yaw])
        if best_score < 0.15 * len(sub):
            return None
        return best_pose

    # ---------------------------------------------------------------- 定位 + 建图
    def update(self, raw):
        """raw: (N,3) 或 (N,2) 雷达系点云（米）。返回 self.last（真实观测量）。"""
        t0 = time.perf_counter()
        pts = project(np.asarray(raw, dtype=np.float32)[:, :2])
        info = {"ok": False, "pts": len(pts), "matched": 0, "iters": 0,
                "res": float("nan"), "dx": 0.0, "dy": 0.0, "dyaw": 0.0, "ms": 0.0}
        self.last = info
        if self.scan_only:
            # 一直扫描：每帧原样透传（位姿恒为 0 → 点云保持雷达系/开机系），不建图不定位
            self.frames += 1
            info["ok"] = True
            info["ms"] = (time.perf_counter() - t0) * 1e3
            self.status = "扫描中（--no-map）· %d 束" % len(pts)
            return info
        if len(pts) < 35:
            self.status = "有效扫描不足（%d 束），定位暂停" % len(pts)
            info["ms"] = (time.perf_counter() - t0) * 1e3
            return info

        pose = self.pose.copy()
        residual = float("nan")
        iters = 0
        locating = bool(self.static and self._need_locate)
        if locating:
            cand = self._global_locate(pts)
            if cand is not None:
                pose = cand
        if self.reference is not None:
            for iters in range(1, 15):
                aligned = pts @ rotation(pose[2]) + pose[:2]
                dist, idx = self.reference.query(aligned)
                keep = dist < min(0.55, max(0.10, np.quantile(dist, 0.83)))
                if keep.sum() < max(24, 0.48 * len(pts)):
                    self.status = ((("地图定位中（首帧内点 %d/%d），下一帧重试"
                                     % (keep.sum(), len(pts))) if locating else
                                    ("扫描匹配失败（内点 %d/%d），定位暂停"
                                     % (keep.sum(), len(pts)))))
                    info["iters"], info["matched"] = iters, int(keep.sum())
                    info["ms"] = (time.perf_counter() - t0) * 1e3
                    return info
                a, b = aligned[keep], self.reference.data[idx[keep]]
                normals = self.normals[idx[keep]]
                local = a - pose[:2]
                yaw_column = local[:, 0] * normals[:, 1] - local[:, 1] * normals[:, 0]
                jacobian = np.column_stack((normals, yaw_column))
                residual_vec = ((b - a) * normals).sum(axis=1)
                change, _, rank, _ = np.linalg.lstsq(jacobian, residual_vec, rcond=1e-3)
                if rank < 3:
                    self.status = ("地图定位中（特征不足），下一帧重试" if locating
                                   else "扫描特征不足（退化），定位暂停")
                    info["iters"], info["matched"] = iters, int(keep.sum())
                    info["ms"] = (time.perf_counter() - t0) * 1e3
                    return info
                angle = change[2]
                pose[:2] += change[:2]
                pose[2] += angle
                residual = float(np.median(dist[keep]))
                info["matched"] = int(keep.sum())
                if abs(angle) < 0.0003 and np.linalg.norm(change[:2]) < 0.002:
                    break
            med = float(np.median(dist))
            moved = float(np.linalg.norm(pose[:2] - self.pose[:2]))
            if med > 0.2 or (not locating and moved > 0.65):
                if locating:
                    # 首帧自动定位没对好：不写位姿，下一帧换扫描再试
                    self.status = "地图定位中（粗定位未收敛，下一帧重试）"
                else:
                    self.status = "位姿跳变（%.2f m），定位暂停" % moved
                info["iters"], info["res"] = iters, residual
                info["ms"] = (time.perf_counter() - t0) * 1e3
                return info
            if locating:
                self._need_locate = False

        origin = cell(pose[:2])
        if np.any((origin < 1) | (origin >= SIZE - 1)):
            self.status = "到达地图边界"
            info["ms"] = (time.perf_counter() - t0) * 1e3
            return info

        info["dx"] = float(pose[0] - self.pose[0])
        info["dy"] = float(pose[1] - self.pose[1])
        info["dyaw"] = float(pose[2] - self.pose[2])
        info["iters"] = iters
        info["res"] = residual
        self.pose = pose

        endpoints = pts @ rotation(pose[2]) + pose[:2]
        if not self.static:
            # 在线建图：关键帧更新参考 + 射线写栅格
            if (self.reference is None or np.linalg.norm(pose[:2] - self.key_pose[:2]) > 0.35
                    or abs(pose[2] - self.key_pose[2]) > 0.16):
                self.reference = cKDTree(endpoints)
                _, neighbors = self.reference.query(endpoints, k=min(7, len(endpoints)))
                groups = endpoints[neighbors]
                groups -= groups.mean(axis=1, keepdims=True)
                _, axes = np.linalg.eigh(groups.transpose(0, 2, 1) @ groups)
                self.normals = axes[:, :, 0]
                self.key_pose = pose.copy()

            end = cell(endpoints)
            offsets = end - origin
            steps = max(1, int(np.abs(offsets).max()))
            fraction = np.arange(steps) / steps
            x = origin[0] + np.rint(offsets[:, 0, None] * fraction).astype(int)
            y = origin[1] + np.rint(offsets[:, 1, None] * fraction).astype(int)
            if np.any((end < 0) | (end >= SIZE)):
                inside = (x >= 0) & (x < SIZE) & (y >= 0) & (y < SIZE)
                x, y = x[inside], y[inside]
            self.grid[y, x] = np.maximum(-30, self.grid[y, x] - 2)
            hits = end[((end >= 0) & (end < SIZE)).all(axis=1)]
            hx, hy = hits.T
            self.grid[hy, hx] = np.minimum(40, self.grid[hy, hx] + 8)
            self.grid_ver += 1
            self._plan_cache = None
            self.route_cells = []

        self.frames += 1
        if not self.trail or np.linalg.norm(self.trail[-1] - pose[:2]) > 0.08:
            self.trail.append(pose[:2].copy())
            if len(self.trail) > 4000:
                self.trail.pop(0)
        self.status = ("定位中(静态地图) · %d 束 / 匹配 %d" if self.static
                       else "定位中 · %d 束 / 匹配 %d") % (len(pts), info["matched"])
        info["ok"] = True
        info["ms"] = (time.perf_counter() - t0) * 1e3
        return info

    def clear(self):
        """清空地图（栅格 / ICP 参考 / 位姿 / 航迹），回到在线建图初始状态。"""
        self.grid = np.zeros((SIZE, SIZE), dtype=np.int16)
        self.grid_ver += 1
        self._plan_cache = None
        self.pose = np.zeros(3)
        self.reference = None
        self.normals = None
        self.key_pose = np.zeros(3)
        self.trail = []
        self.frames = 0
        self.route_cells = []
        self.static = False
        self.scan_only = False
        self.map_meta = None
        self._need_locate = False
        self.status = "地图已清除，等待扫描"
        self.last = {
            "ok": False, "pts": 0, "matched": 0, "iters": 0, "res": float("nan"),
            "dx": 0.0, "dy": 0.0, "dyaw": 0.0, "ms": 0.0,
        }

    # ---------------------------------------------------------------- 统计
    def stats(self):
        return {
            "frames": self.frames,
            "cells_obs": int(np.count_nonzero(self.grid > 0)),
            "cells_free": int(np.count_nonzero(self.grid < 0)),
            "cells": int(SIZE * SIZE),
            "map_static": bool(self.static),
            "scan_only": bool(self.scan_only),
            "map_name": (self.map_meta or {}).get("name") if self.static else None,
        }

    # ---------------------------------------------------------------- 规划
_DIRS8 = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
          (1, 1, 1.41421356), (-1, 1, 1.41421356), (1, -1, 1.41421356), (-1, -1, 1.41421356))


def _plan_grid(mapper, clearance):
    """按当前栅格（0.25 s 节流）构建/复用 A* 可通行区 walk 与贴墙代价 weight。"""
    now = time.monotonic()
    cache = getattr(mapper, "_plan_cache", None)
    if cache is not None:
        if (abs(cache["clearance"] - float(clearance)) < 1e-9
                and (cache["ver"] == getattr(mapper, "grid_ver", -1)
                     or now - cache["t"] < 0.25)):
            return cache
    free = mapper.grid < 0
    xs = np.flatnonzero(free.any(axis=0))
    ys = np.flatnonzero(free.any(axis=1))
    walk = np.zeros_like(free)
    weight = np.ones((SIZE, SIZE), dtype=np.float32)
    if len(xs) and len(ys):
        region = np.s_[ys[0]:ys[-1] + 1, xs[0]:xs[-1] + 1]
        distance = distance_transform_edt(np.pad(free[region], 1))[1:-1, 1:-1] * RES
        walk[region] = distance > clearance
        # 贴墙代价：离障碍越近代价越高 → 路径走走廊中线，不贴障碍蛇行
        margin = max(0.35, 0.6 * float(clearance))
        near = np.clip(1.0 - (distance - clearance) / margin, 0.0, 1.0)
        weight[region] = (1.0 + 2.2 * near * near).astype(np.float32)
    cache = {"ver": getattr(mapper, "grid_ver", -1), "clearance": float(clearance),
             "walk": walk, "weight": weight, "t": now}
    mapper._plan_cache = cache
    return cache


def _line_walkable(walk, a, b):
    """栅格线段 a→b（格坐标 int）经过的格是否全部满足 walk（0.4 格采样）。"""
    x0, y0 = int(a[0]), int(a[1])
    x1, y1 = int(b[0]), int(b[1])
    steps = max(1, int(math.ceil(max(abs(x1 - x0), abs(y1 - y0)) * 2.5)))
    t = np.linspace(0.0, 1.0, steps + 1)
    xs = np.rint(x0 + (x1 - x0) * t).astype(int)
    ys = np.rint(y0 + (y1 - y0) * t).astype(int)
    return bool(walk[ys, xs].all())


def _smooth_cells(cells, walk):
    """视线拉直（字符串拉直）：保留首尾，去掉 8 邻域阶梯 → 世界坐标 (M,2)。"""
    pts = [(int(c[0]), int(c[1])) for c in cells]
    if len(pts) <= 2:
        return world(np.asarray(pts))
    out = [pts[0]]
    i = 0
    n = len(pts)
    while i < n - 1:
        j = n - 1
        while j > i + 1 and not _line_walkable(walk, pts[i], pts[j]):
            j -= 1
        out.append(pts[j])
        i = j
    return world(np.asarray(out))


def _nearest_on_path(path, x, y):
    """点到折线最近距离（米）与最近点沿路径弧长（米）。"""
    if len(path) < 2:
        if len(path):
            return float(np.hypot(path[0][0] - x, path[0][1] - y)), 0.0
        return math.inf, 0.0
    p = np.array([x, y], dtype=float)
    best_d2 = math.inf
    best_s = 0.0
    acc = 0.0
    for k in range(len(path) - 1):
        a = path[k]
        seg = path[k + 1] - a
        l = float(np.hypot(seg[0], seg[1]))
        if l < 1e-9:
            d2 = float(np.sum((p - a) ** 2))
            if d2 < best_d2:
                best_d2, best_s = d2, acc
            continue
        t = float(np.clip(((p - a) @ seg) / (l * l), 0.0, 1.0))
        proj = a + t * seg
        d2 = float(np.sum((p - proj) ** 2))
        if d2 < best_d2:
            best_d2, best_s = d2, acc + t * l
        acc += l
    return math.sqrt(best_d2), best_s


def _point_at(path, s):
    """沿折线路径前进 s 米处的点（超出返回终点）。"""
    left = float(s)
    for k in range(len(path) - 1):
        a = path[k]
        seg = path[k + 1] - a
        l = float(np.hypot(seg[0], seg[1]))
        if l < 1e-9:
            continue
        if left <= l:
            return a + seg * (left / l)
        left -= l
    return path[-1]


def _route(self, goal, clearance):
    """A*：从底盘中心到 goal（底盘中心，米，地图系），返回 (M,2) 世界坐标路径；无路返回空数组。

    mapper.pose 是雷达中心位姿；这里按 robot_model 的安装偏移（雷达偏后 86.87 mm）
    换到底盘中心再规划，goal 也按底盘中心理解。
    优化：规划图/EDT 缓存（0.25 s 节流）；A* 贴墙加权（走廊中线）；出口视线拉直。
    """
    bx, by, _ = self.base_pose()
    start = tuple(map(int, cell((bx, by))))
    target = tuple(map(int, cell(goal)))
    if any(v < 0 or v >= SIZE for v in start + target):
        return np.empty((0, 2))
    cache = _plan_grid(self, clearance)
    walk, weight = cache["walk"], cache["weight"]
    if not walk[target[1], target[0]] or not walk[start[1], start[0]]:
        return np.empty((0, 2))
    if self.route_cells and self.route_cells[-1] == target and start in self.route_cells:
        tail = self.route_cells[self.route_cells.index(start):]
        x, y = np.asarray(tail).T
        if walk[y, x].all() and walk[y[:-1], x[1:]].all() and walk[y[1:], x[:-1]].all():
            self.route_cells = tail
            return _smooth_cells(tail, walk)
    frontier = [(math.dist(start, target), 0.0, start)]
    parent = {start: None}
    cost = {start: 0.0}
    while frontier:
        _, length, here = heapq.heappop(frontier)
        if here == target:
            path = []
            while here is not None:
                path.append(here)
                here = parent[here]
            self.route_cells = path[::-1]
            return _smooth_cells(self.route_cells, walk)
        if length > cost[here]:
            continue
        x, y = here
        for dx, dy, step in _DIRS8:
            nx, ny = x + dx, y + dy
            if not (0 <= nx < SIZE and 0 <= ny < SIZE and walk[ny, nx]):
                continue
            if dx and dy and not (walk[y, nx] and walk[ny, x]):
                continue
            new = length + step * float(weight[ny, nx])
            if new < cost.get((nx, ny), math.inf):
                cost[(nx, ny)] = new
                parent[(nx, ny)] = here
                heapq.heappush(frontier, (new + math.dist((nx, ny), target), new, (nx, ny)))
    return np.empty((0, 2))


Mapper.route = _route


def frontier_target(mapper, clearance=None, exclude=None, min_dist=0.9):
    """自动探索建图：从「未知格 ∩ 紧邻可通行空闲区」的边界里挑一个目标点。

    返回 (x, y)（map 系底盘中心目标，米）；没有可探索边界返回 None。
    * 只用真实栅格：未知=0、空闲<0、障碍>0；可通行区由 _plan_grid 的 walk（净空）决定；
    * 边界格 = 未知格，8 邻域内有 walk 空闲格；按 0.5 m 桶聚类，桶心作为候选；
    * 过滤离底盘中心太近（避免原地打转）与 exclude 里已判定不可达的点；
    * 评分 = 距离 - 0.04×桶内边界格数（兼顾"就近探索"与"信息量大的大边界"）。
    """
    grid = mapper.grid
    unknown = grid == 0
    free = grid < 0
    if not unknown.any() or not free.any():
        return None
    cl = FOOTPRINT_RADIUS if clearance is None or float(clearance) <= 0 else float(clearance)
    # 探索时未知区不是硬障碍：净空只相对真实障碍（grid>0）算，否则紧邻未知界的
    # 空闲格会被误判为净空不足，frontier 全被过滤掉。
    open_space = grid <= 0
    xs = np.flatnonzero(open_space.any(axis=0))
    ys = np.flatnonzero(open_space.any(axis=1))
    walk = np.zeros_like(open_space)
    if len(xs) and len(ys):
        region = np.s_[ys[0]:ys[-1] + 1, xs[0]:xs[-1] + 1]
        dist = distance_transform_edt(np.pad(open_space[region], 1))[1:-1, 1:-1] * RES
        walk[region] = dist > cl
    # 边界格 = 可通行空闲格（满足净空）且 8 邻域内有未知格 → 目标一定可达
    near_unknown = np.zeros_like(unknown)
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            if dx == 0 and dy == 0:
                continue
            ys = slice(max(0, dy), SIZE + min(0, dy))
            xs = slice(max(0, dx), SIZE + min(0, dx))
            yt = slice(max(0, -dy), SIZE + min(0, -dy))
            xt = slice(max(0, -dx), SIZE + min(0, -dx))
            near_unknown[ys, xs] |= unknown[yt, xt]
    fy, fx = np.nonzero(walk & near_unknown & free)
    if not len(fx):
        return None
    bx, by, _ = mapper.base_pose()
    # 0.5 m 桶（5 格）聚类：把边界格归桶，桶内选离桶心最近的可通行格作候选
    bucket = 5
    key = (fx // bucket).astype(np.int64) * 10000 + (fy // bucket).astype(np.int64)
    order = np.argsort(key, kind="stable")
    ks, starts = np.unique(key[order], return_index=True)
    counts = np.diff(np.append(starts, len(key)))
    cand = []
    skip = set(exclude or ())
    for k, st, cnt in zip(ks, starts, counts):
        idx = order[st:st + cnt]
        mx, my = float(fx[idx].mean()), float(fy[idx].mean())
        j = int(np.argmin((fx[idx] - mx) ** 2 + (fy[idx] - my) ** 2))
        gx, gy = int(fx[idx[j]]), int(fy[idx[j]])
        if not (0 <= gx < SIZE and 0 <= gy < SIZE) or not walk[gy, gx]:
            continue
        pt = world((gx, gy))
        d = math.hypot(float(pt[0]) - bx, float(pt[1]) - by)
        if d < min_dist:
            continue
        grid_key = (round(float(pt[0]), 1), round(float(pt[1]), 1))
        if grid_key in skip:
            continue
        score = d - 0.04 * int(cnt)
        cand.append((score, float(pt[0]), float(pt[1])))
    if not cand:
        return None
    cand.sort(key=lambda t: t[0])
    return (cand[0][1], cand[0][2])


class Navigator:
    """沿路径跟踪，输出建议速度。只算不执行——底盘由电控决定收不收。

    两种底盘模式：
      * 全向（默认，4 轮全向轮/万向轮正方形布局）：纯平移，**不旋转车体**，
        输出车体系 (vx, vy)，wz 恒 0；到点后 mode=0，不会原地打转；
      * 转向（holonomic=False，--nav-rotate 回退，老差速/13.1 行为）：输出 (vx, w)，
        纯追踪 + PD，大角度才原地转。

    共用部分：
      * 路径已做 A* 贴墙代价 + 视线拉直，走走廊中线、没有栅格阶梯；
      * 取路径前方 0.55 m 处的点作追踪目标（前视），抑制左右摆动；
      * 每帧更新 dist/到达判定；地图变化（0.4 s 节流）或偏离路径才重规划，
        静态地图不重复跑 A*/EDT（响应快、CPU 低）。
    """

    LOOKAHEAD = 0.55

    def __init__(self, clearance=None, arrive=0.20, max_vx=0.75, max_w=1.5,
                 holonomic=True, max_vy=None):
        # 净空默认取车体水平外接圆半径（以底盘中心为圆心，≈0.392 m）；显式传入 >0 则按传入值
        clearance = FOOTPRINT_RADIUS if clearance is None or float(clearance) <= 0 else float(clearance)
        self.clearance = clearance
        self.arrive = float(arrive)
        self.max_vx = float(max_vx)
        self.max_vy = float(max_vx if max_vy is None else max_vy)
        self.max_w = float(max_w)
        self.holonomic = bool(holonomic)
        self.goal = None
        self.path = np.empty((0, 2))
        self.path_len = 0.0
        self.dist = float("nan")
        self.bearing_deg = float("nan")
        self.vx = 0.0
        self.vy = 0.0
        self.w = 0.0
        self.guide = "未设目标"
        self.target = None
        self._t_plan = 0.0
        self._plan_ver = -1
        self._last_yaw = None
        self._last_t = None
        self._yaw_rate = 0.0

    def set_goal(self, xy):
        self.goal = np.asarray(xy, dtype=float)
        self.path = np.empty((0, 2))
        self.path_len = 0.0
        self.dist = float("nan")
        self.target = None
        self._t_plan = 0.0          # 下一 tick 立即规划
        self._plan_ver = -1
        self.vx = self.vy = self.w = 0.0
        self.guide = "目标已设，等待规划"

    def clear(self):
        self.goal = None
        self.path = np.empty((0, 2))
        self.path_len = 0.0
        self.dist = float("nan")
        self.bearing_deg = float("nan")
        self.vx = self.vy = self.w = 0.0
        self.guide = "未设目标"
        self.target = None
        self._t_plan = 0.0
        self._plan_ver = -1
        self._last_yaw = None
        self._last_t = None
        self._yaw_rate = 0.0

    @staticmethod
    def _move_label(angle):
        """车体系运动方向角（0=前，+左）→ 中文方位词。"""
        a = abs(angle)
        s = math.pi / 8
        if a < s:
            return "前行"
        if a > 7 * s:
            return "后退"
        if abs(a - math.pi / 2) < s:
            return "左移" if angle > 0 else "右移"
        if angle > 0:
            return "左前" if a < math.pi / 2 else "左后"
        return "右前" if a < math.pi / 2 else "右后"

    def _track(self, bx, by, yaw, dt):
        """按当前位姿算追踪速度（更新 bearing/target/vx/vy/w/guide）。"""
        path = self.path
        cross, s_now = _nearest_on_path(path, bx, by)
        total = self.path_len
        s_look = min(total, s_now + self.LOOKAHEAD)
        tgt = _point_at(path, s_look) if s_look < total - 1e-9 else path[-1]
        self.target = (float(tgt[0]), float(tgt[1]))
        dx, dy = float(tgt[0]) - bx, float(tgt[1]) - by
        if math.hypot(dx, dy) < 0.05 and self.goal is not None:
            dx, dy = float(self.goal[0]) - bx, float(self.goal[1]) - by
        angle = (math.atan2(dy, dx) - yaw + np.pi) % (2 * np.pi) - np.pi
        self.bearing_deg = math.degrees(angle)
        if dt is not None and dt > 0.004 and self._last_yaw is not None:
            raw_rate = ((yaw - self._last_yaw + np.pi) % (2 * np.pi) - np.pi) / dt
            raw_rate = float(np.clip(raw_rate, -4.0, 4.0))
            self._yaw_rate = 0.55 * self._yaw_rate + 0.45 * raw_rate
        self._last_yaw, self._last_t = yaw, time.monotonic()
        a = abs(angle)

        if self.holonomic:
            # 全向平移：不转车体（wz=0），把世界系期望速度转到车体系 (vx 前, vy 左)
            d = math.hypot(dx, dy)
            if d < 1e-6:
                self.vx = self.vy = self.w = 0.0
                self.guide = "已到达目标"
                return
            slow = 1.0
            if math.isfinite(self.dist):
                slow = float(np.clip((self.dist - 0.10) / 0.50, 0.0, 1.0))
            speed = self.max_vx * (0.30 + 0.70 * slow)
            wx, wy = dx / d * speed, dy / d * speed
            c, s = math.cos(yaw), math.sin(yaw)
            self.vx = float(np.clip(c * wx + s * wy, -self.max_vx, self.max_vx))
            self.vy = float(np.clip(-s * wx + c * wy, -self.max_vy, self.max_vy))
            self.w = 0.0
            self.guide = "平移 %s · 剩余 %.2f m" % (self._move_label(angle), self.dist)
            return

        self.vy = 0.0
        if a >= 1.50:                 # > ~86° 才原地快转，避免一有角度就停住打转
            self.vx = 0.0
            self.w = math.copysign(self.max_w, angle)
        else:
            # 边走边转：角度越小速度越快；接近目标缓速
            slow = 1.0
            if math.isfinite(self.dist):
                slow = float(np.clip((self.dist - 0.10) / 0.50, 0.0, 1.0))
            speed = self.max_vx * max(0.28, 1.0 - a / 1.90) * (0.35 + 0.65 * slow)
            self.vx = float(speed)
            if a < 0.025:             # 死区：抑制定位噪声造成的左右微摆
                self.w = 0.0
            else:
                w = 3.4 * angle - 0.18 * self._yaw_rate
                self.w = float(np.clip(w, -self.max_w, self.max_w))
        if a < 0.10:
            direction = "前行"
        else:
            direction = "%s转 %.0f°" % ("左" if angle > 0 else "右", abs(self.bearing_deg))
        self.guide = "%s · 剩余 %.2f m" % (direction, self.dist)

    def replan(self, mapper):
        """重新规划；返回是否拿到了可用路径。"""
        self.path = np.empty((0, 2))
        self.path_len = 0.0
        self.dist = float("nan")
        self.target = None
        self._t_plan = time.monotonic()
        self._plan_ver = getattr(mapper, "grid_ver", -1)
        if self.goal is None:
            self.vx = self.vy = self.w = 0.0
            return False
        bx, by, byaw = mapper.base_pose()
        self.dist = float(np.linalg.norm(self.goal - (bx, by)))
        if self.dist < self.arrive:
            self.goal = None
            self.vx = self.vy = self.w = 0.0
            self.guide = "已到达目标"
            return False
        path = mapper.route(self.goal, self.clearance)
        if len(path) < 2:
            self.vx = self.vy = self.w = 0.0
            self.bearing_deg = float("nan")
            self.guide = "暂无可通行路径（目标在未知区或净空不足）"
            return False
        self.path = path
        self.path_len = float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum())
        self._track(bx, by, byaw, None)
        return True

    def tick(self, mapper, min_period=0.5):
        """每帧调用；返回 (vx, w)。每帧刷新跟踪输出，只在必要时重规划。"""
        if self.goal is None:
            self.vx = self.vy = self.w = 0.0
            return 0.0, 0.0
        bx, by, byaw = mapper.base_pose()
        self.dist = float(np.linalg.norm(self.goal - (bx, by)))
        if self.dist < self.arrive:
            self.goal = None
            self.path = np.empty((0, 2))
            self.path_len = 0.0
            self.vx = self.vy = self.w = 0.0
            self.guide = "已到达目标"
            return 0.0, 0.0
        now = time.monotonic()
        # 上一帧到这一帧的间隔（yaw 阻尼用）
        dt = None if self._last_t is None else max(0.0, now - self._last_t)
        need = len(self.path) < 2
        if not need:
            cross, _ = _nearest_on_path(self.path, bx, by)
            map_changed = (getattr(mapper, "grid_ver", -1) != self._plan_ver
                           and now - self._t_plan >= 0.40)
            need = (cross > 0.45) or map_changed or (now - self._t_plan > max(1.5, min_period * 3))
        if need:
            # 无路时也限频重试，不在每帧上重复跑 A*
            if len(self.path) < 2 and self._t_plan and now - self._t_plan < min_period:
                self.vx = self.vy = self.w = 0.0
                return 0.0, 0.0
            ok = self.replan(mapper)
            if not ok:
                return self.vx, self.w
            bx, by, byaw = mapper.base_pose()
            dt = 0.0
        self._track(bx, by, byaw, dt)
        return self.vx, self.w
