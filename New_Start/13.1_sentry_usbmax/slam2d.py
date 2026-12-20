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
    def route(self, goal, clearance):
        """A*：从底盘中心到 goal（底盘中心，米，地图系），返回 (M,2) 世界坐标路径；无路返回空数组。

        mapper.pose 是雷达中心位姿；这里按 robot_model 的安装偏移（雷达偏后 86.87 mm）
        换到底盘中心再规划，goal 也按底盘中心理解。
        """
        free = self.grid < 0
        bx, by, _ = self.base_pose()
        start = tuple(map(int, cell((bx, by))))
        target = tuple(map(int, cell(goal)))
        if any(v < 0 or v >= SIZE for v in target) or not free[target[1], target[0]]:
            return np.empty((0, 2))
        xs = np.flatnonzero(free.any(axis=0))
        ys = np.flatnonzero(free.any(axis=1))
        region = np.s_[ys[0]:ys[-1] + 1, xs[0]:xs[-1] + 1]
        distance = distance_transform_edt(np.pad(free[region], 1))
        walk = np.zeros_like(free)
        walk[region] = distance[1:-1, 1:-1] * RES > clearance
        if not walk[target[1], target[0]] or not walk[start[1], start[0]]:
            return np.empty((0, 2))
        if self.route_cells and self.route_cells[-1] == target and start in self.route_cells:
            tail = self.route_cells[self.route_cells.index(start):]
            x, y = np.asarray(tail).T
            if walk[y, x].all() and walk[y[:-1], x[1:]].all() and walk[y[1:], x[:-1]].all():
                self.route_cells = tail
                return world(tail)
        frontier = [(math.dist(start, target), 0, start)]
        parent = {start: None}
        cost = {start: 0}
        while frontier:
            _, length, here = heapq.heappop(frontier)
            if here == target:
                path = []
                while here is not None:
                    path.append(here)
                    here = parent[here]
                self.route_cells = path[::-1]
                return world(self.route_cells)
            if length > cost[here]:
                continue
            x, y = here
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, 1), (1, -1), (-1, -1)):
                nx, ny = x + dx, y + dy
                if not (0 <= nx < SIZE and 0 <= ny < SIZE and walk[ny, nx]):
                    continue
                if dx and dy and not (walk[y, nx] and walk[ny, x]):
                    continue
                new = length + math.hypot(dx, dy)
                if new < cost.get((nx, ny), math.inf):
                    cost[nx, ny] = new
                    parent[nx, ny] = here
                    heapq.heappush(frontier, (new + math.dist((nx, ny), target), new, (nx, ny)))
        return np.empty((0, 2))


class Navigator:
    """沿路径跟踪，输出建议速度（vx m/s, w rad/s）。只算不执行——底盘由电控决定收不收。"""

    def __init__(self, clearance=None, arrive=0.20):
        # 净空默认取车体水平外接圆半径（以底盘中心为圆心，≈0.392 m）；显式传入 >0 则按传入值
        clearance = FOOTPRINT_RADIUS if clearance is None or float(clearance) <= 0 else float(clearance)
        self.clearance = clearance
        self.arrive = arrive
        self.goal = None
        self.path = np.empty((0, 2))
        self.path_len = 0.0
        self.dist = float("nan")
        self.bearing_deg = float("nan")
        self.vx = 0.0
        self.w = 0.0
        self.guide = "未设目标"
        self._t_plan = 0.0

    def set_goal(self, xy):
        self.goal = np.asarray(xy, dtype=float)
        self.path = np.empty((0, 2))
        self.guide = "目标已设，等待规划"

    def clear(self):
        self.goal = None
        self.path = np.empty((0, 2))
        self.path_len = 0.0
        self.dist = float("nan")
        self.bearing_deg = float("nan")
        self.vx = self.w = 0.0
        self.guide = "未设目标"

    def replan(self, mapper):
        """重新规划；返回是否拿到了可用路径。"""
        self.path = np.empty((0, 2))
        self.path_len = 0.0
        self.dist = float("nan")
        self._t_plan = time.monotonic()
        if self.goal is None:
            self.vx = self.w = 0.0
            return False
        pose = mapper.base_pose()          # 底盘中心（雷达中心按安装偏移换算）
        self.dist = float(np.linalg.norm(self.goal - pose[:2]))
        if self.dist < self.arrive:
            self.goal = None
            self.vx = self.w = 0.0
            self.guide = "已到达目标"
            return False
        path = mapper.route(self.goal, self.clearance)
        if len(path) < 2:
            self.vx = self.w = 0.0
            self.guide = "暂无可通行路径（目标在未知区或净空不足）"
            return False
        self.path = path
        self.path_len = float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum())
        vector = path[min(2, len(path) - 1)] - pose[:2]
        angle = (math.atan2(vector[1], vector[0]) - pose[2] + np.pi) % (2 * np.pi) - np.pi
        self.bearing_deg = math.degrees(angle)
        # 与 FHU 原实现同一条控制律：转角限幅 0.9 rad/s，正对时 0.55 m/s
        self.w = float(np.clip(2.5 * angle, -0.9, 0.9))
        self.vx = 0.55 * max(0.0, 1 - abs(angle) / 0.6)
        direction = "前行" if abs(angle) < 0.13 else "%s转 %.0f°" % (
            "左" if angle > 0 else "右", abs(self.bearing_deg))
        self.guide = "%s · 剩余 %.2f m" % (direction, self.path_len)
        return True

    def tick(self, mapper, min_period=0.5):
        """每帧调用：偏离路径、走过路点或超时(0.5s)就重规划，返回 (vx, w)。

        A* 在 600×600 栅格上不是免费的，所以重规划做了三重门槛，
        但 vx/w 每帧都用**最新位姿**重算，不会因为不重规划而变成旧值。
        """
        if self.goal is None:
            self.vx = self.w = 0.0
            return 0.0, 0.0
        need = len(self.path) < 2
        if not need:
            bx, by, byaw = mapper.base_pose()
            nearest = float(np.min(np.linalg.norm(self.path - (bx, by), axis=1)))
            idx = int(np.argmin(np.linalg.norm(self.path - (bx, by), axis=1)))
            need = (nearest > 0.35) or (idx >= 3) or (time.monotonic() - self._t_plan > min_period)
        if need:
            self.replan(mapper)
        else:
            # 不重规划也把朝向指令刷新成当前位姿的结果
            vector = self.path[min(1, len(self.path) - 1)] - (bx, by)
            angle = (math.atan2(vector[1], vector[0]) - byaw + np.pi) % (2 * np.pi) - np.pi
            self.bearing_deg = math.degrees(angle)
            self.w = float(np.clip(2.5 * angle, -0.9, 0.9))
            self.vx = 0.55 * max(0.0, 1 - abs(angle) / 0.6)
        return self.vx, self.w
