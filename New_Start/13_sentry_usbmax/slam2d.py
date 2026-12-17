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
import time

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.spatial import cKDTree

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


def project(points):
    """每 0.5° 一个方位桶取最近回波（2D 扫描化），并裁掉 0.3~25 m 之外的点。"""
    radii = np.linalg.norm(points, axis=1)
    valid = (radii >= 0.3) & (radii <= 25)
    points, radii = points[valid], radii[valid]
    bins = np.floor((np.arctan2(points[:, 1], points[:, 0]) + np.pi) * 360 / np.pi).astype(int) % 720
    order = radii.argsort()
    _, first = np.unique(bins[order], return_index=True)
    return points[order[first]]


class Mapper:
    """一帧 2D 扫描 → 位姿 + 占据栅格。所有对外字段都是真实计算出来的，没有占位值。"""

    def __init__(self):
        self.grid = np.zeros((SIZE, SIZE), dtype=np.int16)
        self.pose = np.zeros(3)
        self.reference = None
        self.normals = None
        self.key_pose = np.zeros(3)
        self.trail = []
        self.status = "等待扫描"
        self.frames = 0
        self.route_cells = []
        # 最近一帧的真实观测量
        self.last = {
            "ok": False, "pts": 0, "matched": 0, "iters": 0, "res": float("nan"),
            "dx": 0.0, "dy": 0.0, "dyaw": 0.0, "ms": 0.0,
        }

    # ---------------------------------------------------------------- 定位 + 建图
    def update(self, raw):
        """raw: (N,3) 或 (N,2) 雷达系点云（米）。返回 self.last（真实观测量）。"""
        t0 = time.perf_counter()
        pts = project(np.asarray(raw, dtype=np.float32)[:, :2])
        info = {"ok": False, "pts": len(pts), "matched": 0, "iters": 0,
                "res": float("nan"), "dx": 0.0, "dy": 0.0, "dyaw": 0.0, "ms": 0.0}
        self.last = info
        if len(pts) < 35:
            self.status = "有效扫描不足（%d 束），定位暂停" % len(pts)
            info["ms"] = (time.perf_counter() - t0) * 1e3
            return info

        pose = self.pose.copy()
        residual = float("nan")
        iters = 0
        if self.reference is not None:
            for iters in range(1, 15):
                aligned = pts @ rotation(pose[2]) + pose[:2]
                dist, idx = self.reference.query(aligned)
                keep = dist < min(0.55, max(0.10, np.quantile(dist, 0.83)))
                if keep.sum() < max(24, 0.48 * len(pts)):
                    self.status = "扫描匹配失败（内点 %d/%d），定位暂停" % (keep.sum(), len(pts))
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
                    self.status = "扫描特征不足（退化），定位暂停"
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
            if np.median(dist) > 0.2 or np.linalg.norm(pose[:2] - self.pose[:2]) > 0.65:
                self.status = "位姿跳变，定位暂停"
                info["iters"], info["res"] = iters, residual
                info["ms"] = (time.perf_counter() - t0) * 1e3
                return info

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
        self.status = "定位中 · %d 束 / 匹配 %d" % (len(pts), info["matched"])
        info["ok"] = True
        info["ms"] = (time.perf_counter() - t0) * 1e3
        return info

    # ---------------------------------------------------------------- 统计
    def stats(self):
        return {
            "frames": self.frames,
            "cells_obs": int(np.count_nonzero(self.grid > 0)),
            "cells_free": int(np.count_nonzero(self.grid < 0)),
            "cells": int(SIZE * SIZE),
        }

    # ---------------------------------------------------------------- 规划
    def route(self, goal, clearance):
        """A*：从当前位姿到 goal（米，地图系），返回 (M,2) 世界坐标路径；无路返回空数组。"""
        free = self.grid < 0
        start = tuple(map(int, cell(self.pose[:2])))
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

    def __init__(self, clearance=0.28, arrive=0.20):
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
        pose = mapper.pose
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
            nearest = float(np.min(np.linalg.norm(self.path - mapper.pose[:2], axis=1)))
            idx = int(np.argmin(np.linalg.norm(self.path - mapper.pose[:2], axis=1)))
            need = (nearest > 0.35) or (idx >= 3) or (time.monotonic() - self._t_plan > min_period)
        if need:
            self.replan(mapper)
        else:
            # 不重规划也把朝向指令刷新成当前位姿的结果
            vector = self.path[min(1, len(self.path) - 1)] - mapper.pose[:2]
            angle = (math.atan2(vector[1], vector[0]) - mapper.pose[2] + np.pi) % (2 * np.pi) - np.pi
            self.bearing_deg = math.degrees(angle)
            self.w = float(np.clip(2.5 * angle, -0.9, 0.9))
            self.vx = 0.55 * max(0.0, 1 - abs(angle) / 0.6)
        return self.vx, self.w
