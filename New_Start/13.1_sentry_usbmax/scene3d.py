#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""功能6 的 3D 场景构建（重写版）。

与功能5 那一版的差别，基本都是从踩过的坑换来的：

  1. 机器人本体画出来     底座 / 摇头 / 枪管，一眼看出云台朝哪、枪口在哪
  2. 一律线框，不用实心块  Foxglove 的 cube 是不透明实体，几个叠在原点就把视野糊死
  3. 地面用 1m 网格线     不再用 10×10 的深色方块盖住 3D 面板自带的 Grid 层
  4. 弹道按抛体算         真实抛物线（低伸解），直观看出为什么要抬枪口
  5. 目标轨迹拖尾         看它是原地转还是直冲过来
  6. 实体增量删除         目标消失时不会在世界系里留一坨残影（由调用方比对 id 后填 deletions）

坐标系：世界系 x 前 / y 左 / z 上（右手），与项目一致，Foxglove 3D 默认 z-up。
所有位置量（cam_* / tg_* / a*_*）在 C++ 侧已经算到世界系，这里不再做坐标变换。

本模块只依赖 math / time，不 import foxglove_sentry，避免循环引用。
"""

import math
import time

RAD2DEG = 57.29577951308232

# ---- 尺寸常量（米）。都在这里改，别散在 build() 里 ----
BASE_SIZE = (0.17, 0.17, 0.10)      # 云台底座
YAW_SIZE = (0.13, 0.13, 0.11)       # 摇头部分
BARREL = (0.36, 0.05, 0.05)         # 枪管 长/宽/高
BARREL_X = 0.21                     # 枪管中心相对云台原点的 x（沿前向）
HEAD_Z = 0.14                       # 摇头/枪管所在的 z 高度
CAM_SIZE = (0.07, 0.06, 0.05)       # 相机本体
FOV_LEN = 4.0                       # 视锥远端长度（固定，别跟目标距离跳）
GRID_HALF = 3                       # 地面网格半径（格数，1m 一格）
GRAVITY = 9.8


def quat_z(yaw):
    """绕 z 轴转 yaw 的四元数，返回 (x, y, z, w)。"""
    return (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))


def _pose(x, y, z, quat=(0.0, 0.0, 0.0, 1.0)):
    qx, qy, qz, qw = quat
    return {
        "position": {"x": float(x), "y": float(y), "z": float(z)},
        "orientation": {"x": float(qx), "y": float(qy), "z": float(qz), "w": float(qw)},
    }


def _color(r, g, b, a=1.0):
    return {"r": float(r), "g": float(g), "b": float(b), "a": float(a)}


class SceneBuilder:
    """一帧 plotter 数据 → 一个 foxglove.SceneUpdate。"""

    def __init__(self):
        self.t = 0
        # 相机内参（push_calibration 写入），用来算真实视锥张角
        self.fx = self.fy = self.cx = self.cy = None
        self.cam_w = self.cam_h = 0

    # ------------------------------------------------------------------ 内参
    def set_intrinsics(self, K, w, h):
        """K = [fx,0,cx, 0,fy,cy, 0,0,1]（行优先，与 yaml 一致）。"""
        try:
            self.fx, self.cx = float(K[0]), float(K[2])
            self.fy, self.cy = float(K[4]), float(K[5])
            self.cam_w, self.cam_h = int(w), int(h)
        except (IndexError, TypeError, ValueError):
            self.fx = None

    # ------------------------------------------------------------------ 主入口
    def build(self, j, trail=None):
        """返回 {"deletions": [], "entities": [...]}。

        trail 是目标中心的历史点列表 [(x,y,z), ...]，由调用方维护；
        本函数只负责把它画成一条渐隐的折线。
        """
        ts = time.time_ns()
        sec, nsec = ts // 1_000_000_000, ts % 1_000_000_000
        ents = []

        def ent(eid, **kw):
            e = {
                "id": eid,
                "frame_id": "world",
                "timestamp": {"sec": sec, "nsec": nsec},
                "frame_locked": False,
            }
            e.update(kw)
            ents.append(e)

        def ln(eid, pts, col, thick=1.5, list_type=1):
            """list_type: 0=LINE_LIST（每两点一段） 1=LINE_STRIP（首尾相连）"""
            if not pts or len(pts) < 2:
                return
            ent(eid, lines=[{
                "type": int(list_type),
                "pose": _pose(0, 0, 0),
                "thickness": float(thick),
                "scale_invariant": False,
                "color": col,
                "points": [{"x": float(p[0]), "y": float(p[1]), "z": float(p[2])} for p in pts],
            }])

        def txt(eid, p, s, col, size=13):
            ent(eid, texts=[{
                "pose": _pose(p[0], p[1], p[2]),
                "billboard": True,
                "font_size": int(size),
                "scale_invariant": True,
                "color": col,
                "text": str(s),
            }])

        dist = float(j.get("tg_dist", 0) or 0)
        has_target = bool(j.get("target_lock", 0))

        # ---- 1. 地面：1m 网格 + 世界系主轴 -----------------------------------
        grid = []
        for i in range(-GRID_HALF, GRID_HALF + 1):
            grid += [(-GRID_HALF, i, 0.0), (GRID_HALF, i, 0.0)]
            grid += [(i, -GRID_HALF, 0.0), (i, GRID_HALF, 0.0)]
        ln("ground_grid", grid, _color(0.38, 0.42, 0.50, 0.30), 1.0, 0)
        # 主轴抬高 1mm，避免和网格线共面闪烁
        ln("ground_x", [(-GRID_HALF, 0, 0.001), (GRID_HALF, 0, 0.001)],
           _color(0.85, 0.32, 0.32, 0.55), 2.0, 0)
        ln("ground_y", [(0, -GRID_HALF, 0.001), (0, GRID_HALF, 0.001)],
           _color(0.32, 0.85, 0.42, 0.55), 2.0, 0)

        # ---- 2. 云台本体：底座 / 摇头 / 枪管 / 三轴 -------------------------
        qw = float(j.get("qw", 1.0) or 1.0)
        qx = float(j.get("qx", 0.0) or 0.0)
        qy = float(j.get("qy", 0.0) or 0.0)
        qz = float(j.get("qz", 0.0) or 0.0)
        R = self._quat2mat(qw, qx, qy, qz)
        yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        Rz = self._quat2mat(math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))

        # 底座只跟 yaw 转，不跟 pitch 点头
        ln("base", self._box_edges((0, 0, BASE_SIZE[2] / 2), BASE_SIZE, None, True),
           _color(0.55, 0.60, 0.68, 0.85), 1.4, 0)
        ln("yaw_body", self._box_edges((0, 0, HEAD_Z), YAW_SIZE, Rz, True),
           _color(0.78, 0.82, 0.88, 0.95), 1.4, 0)
        # 枪管：完整姿态（yaw + pitch），前端就是枪口
        ln("barrel", self._box_edges((BARREL_X, 0, HEAD_Z), BARREL, R, True),
           _color(0.95, 0.70, 0.22, 0.95), 1.6, 0)

        # 云台三轴，0.3m，看朝向对不对
        for nm, ax, col in (
            ("X", (1.0, 0.0, 0.0), _color(0.95, 0.35, 0.35, 0.9)),
            ("Y", (0.0, 1.0, 0.0), _color(0.35, 0.95, 0.45, 0.9)),
            ("Z", (0.0, 0.0, 1.0), _color(0.40, 0.62, 1.00, 0.9)),
        ):
            v = self._apply(R, ax)
            ln("gaxis_" + nm,
               [(0, 0, HEAD_Z), (v[0] * 0.30, v[1] * 0.30, HEAD_Z + v[2] * 0.30)],
               col, 1.5, 0)

        muzzle_local = (BARREL_X + BARREL[0] / 2, 0.0, HEAD_Z)
        muzzle = self._apply(R, muzzle_local)

        # ---- 3. 相机本体 + 视锥 ---------------------------------------------
        cam = (float(j.get("cam_x", 0) or 0),
               float(j.get("cam_y", 0) or 0),
               float(j.get("cam_z", 0) or 0))
        cqw = float(j.get("cqw", 1.0) or 1.0)
        cqx = float(j.get("cqx", 0.0) or 0.0)
        cqy = float(j.get("cqy", 0.0) or 0.0)
        cqz = float(j.get("cqz", 0.0) or 0.0)
        Rc = self._quat2mat(cqw, cqx, cqy, cqz)

        ln("cam_body", self._box_edges(cam, CAM_SIZE, Rc, False),
           _color(0.45, 0.85, 0.95, 0.9), 1.3, 0)

        fov = self._frustum(cqw, cqx, cqy, cqz, cam, FOV_LEN)
        if fov:
            ln("camera_fov", fov, _color(0.15, 0.95, 0.95, 0.85), 1.4, 0)

        # ---- 4. 装甲板 -------------------------------------------------------
        n_armor = int(j.get("armor_count", 0) or 0)
        big = int(j.get("a0_big", 0) or 0)
        for i in range(min(n_armor, 4)):
            try:
                x = float(j["a%d_x" % i])
                y = float(j["a%d_y" % i])
                z = float(j["a%d_z" % i])
                ayaw = float(j["a%d_yaw" % i])
                abig = int(j.get("a%d_big" % i, big) or 0)
            except (KeyError, TypeError, ValueError):
                continue
            w = 0.225 if abig else 0.135
            ent("armor%d" % i, cubes=[{
                "pose": _pose(x, y, z, quat_z(ayaw)),
                "size": {"x": 0.03, "y": w, "z": 0.125},
                "color": _color(0.95, 0.25 + 0.15 * i, 0.25, 0.95),
            }])
            # 描边线框：实心块在远处只剩一个红点，加个框能看出朝向
            ln("armor%d_edge" % i,
               self._box_edges((x, y, z), (0.03, w, 0.125), self._quat2mat(*quat_z(ayaw)), False),
               _color(1.0, 0.75, 0.55, 0.8), 1.0, 0)
            txt("armor%d_label" % i, (x, y, z + 0.12),
                "A%d%s" % (i, "B" if abig else "S"), _color(1, 0.85, 0.4), 12)

        # ---- 5. 目标中心 + 轨迹拖尾 + 地面投影 -------------------------------
        if has_target:
            try:
                tx = float(j["tg_x"])
                ty = float(j["tg_y"])
                tz = float(j["tg_z"])
            except (KeyError, TypeError, ValueError):
                tx = ty = tz = 0.0

            d = 0.09
            ln("target_center", [
                (tx - d, ty, tz), (tx + d, ty, tz),
                (tx, ty - d, tz), (tx, ty + d, tz),
                (tx, ty, tz - d), (tx, ty, tz + d),
            ], _color(0.25, 0.7, 1.0, 0.95), 2.0, 0)
            txt("target_dist", (tx, ty, tz + 0.26), "%.2f m" % dist,
                _color(0.4, 0.85, 1.0), 14)

            # 地面投影：看出俯仰和水平距离
            ln("target_drop", [(tx, ty, tz), (tx, ty, 0.0)],
               _color(0.4, 0.7, 1.0, 0.45), 1.0, 1)
            ln("target_shadow", [
                (tx - 0.06, ty, 0.002), (tx + 0.06, ty, 0.002),
                (tx, ty - 0.06, 0.002), (tx, ty + 0.06, 0.002),
            ], _color(0.4, 0.7, 1.0, 0.7), 1.5, 0)

            # 轨迹：越旧越淡，用两段颜色近似渐隐
            if trail and len(trail) >= 3:
                half = len(trail) // 2
                ln("target_trail_old", trail[:half + 1],
                   _color(0.25, 0.55, 0.95, 0.20), 1.2, 1)
                ln("target_trail_new", trail[half:],
                   _color(0.35, 0.80, 1.00, 0.75), 2.0, 1)

        # ---- 6. 瞄准点 + 弹道 ------------------------------------------------
        if j.get("aim_valid", 0):
            try:
                ax = float(j["aim_x"])
                ay = float(j["aim_y"])
                az = float(j["aim_z"])
            except (KeyError, TypeError, ValueError):
                ax = ay = az = 0.0

            d = 0.06
            ln("aim_point", [
                (ax - d, ay, az), (ax + d, ay, az),
                (ax, ay - d, az), (ax, ay + d, az),
                (ax, ay, az - d), (ax, ay, az + d),
            ], _color(1.0, 0.85, 0.2, 0.95), 2.0, 0)

            v = float(j.get("bullet_speed", 0) or 0)
            arc = self._ballistic(muzzle, (ax, ay, az), v)
            if arc:
                ln("ballistic", arc, _color(1.0, 0.80, 0.20, 0.85), 2.0, 1)
            # 直线参照：两条线分开时说明弹道补偿在起作用
            ln("sight_line", [muzzle, (ax, ay, az)],
               _color(1.0, 1.0, 1.0, 0.18), 1.0, 1)

        # ---- 7. 相机 → 目标 的距离线 ----------------------------------------
        if has_target:
            try:
                tx = float(j["tg_x"])
                ty = float(j["tg_y"])
                tz = float(j["tg_z"])
            except (KeyError, TypeError, ValueError):
                tx = ty = tz = 0.0
            ln("cam_to_target", [cam, (tx, ty, tz)],
               _color(0.3, 0.9, 0.9, 0.25), 1.0, 1)

        # ---- 8. PnP 原始解算的装甲板中心（黄十字 + 相机距离标签）----------
        # 与上面的红色 armor 立方体（EKF 预测）区分开：黄色是每帧 solvePnP 直接
        # 解出的装甲板中心，用来对照实测距离检查内参/手眼标定准不准。
        pnp_hits = j.get("pnp_armors") or []
        if isinstance(pnp_hits, list) and pnp_hits:
            for idx, hit in enumerate(pnp_hits[:4]):
                try:
                    px = float(hit["wx"])
                    py = float(hit["wy"])
                    pz = float(hit["wz"])
                except (KeyError, TypeError, ValueError):
                    continue
                d = 0.10 if idx == 0 else 0.07
                col = _color(1.0, 0.95, 0.15, 0.95 if idx == 0 else 0.55)
                ln("pnp_armor%d" % idx, [
                    (px - d, py, pz), (px + d, py, pz),
                    (px, py - d, pz), (px, py + d, pz),
                    (px, py, pz - d), (px, py, pz + d),
                ], col, 2.0 if idx == 0 else 1.2, 0)
                if idx == 0:
                    try:
                        dcam = float(j.get("pnp_dist", hit.get("dist_cam", 0.0)))
                    except (TypeError, ValueError):
                        dcam = 0.0
                    txt("pnp_dist_label", (px, py, pz + 0.24),
                        "PNP %.3f m" % dcam, _color(1.0, 0.95, 0.15), 14)
                    ln("pnp_cam_line", [cam, (px, py, pz)],
                       _color(1.0, 0.95, 0.15, 0.35), 1.0, 1)

        return {"deletions": [], "entities": ents}

    # ------------------------------------------------------------------ 几何
    @staticmethod
    def _quat2mat(qw, qx, qy, qz):
        """四元数 → 3×3 旋转矩阵（行优先，9 元 tuple）。"""
        n = math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz) or 1.0
        qw, qx, qy, qz = qw / n, qx / n, qy / n, qz / n
        return (
            1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qw * qz), 2 * (qx * qz + qw * qy),
            2 * (qx * qy + qw * qz), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qw * qx),
            2 * (qx * qz - qw * qy), 2 * (qy * qz + qw * qx), 1 - 2 * (qx * qx + qy * qy),
        )

    @staticmethod
    def _apply(R, v):
        """3×3 × 向量。"""
        x, y, z = v
        return (R[0] * x + R[1] * y + R[2] * z,
                R[3] * x + R[4] * y + R[5] * z,
                R[6] * x + R[7] * y + R[8] * z)

    def _box_edges(self, center, size, R, rotate_center):
        """线框长方体的 12 条棱（LINE_LIST 点对）。

        rotate_center=True  : center 也跟着 R 绕原点转 —— 用于"装在云台上、随它动"的部件
                              （枪管中心在局部系里，云台一转它就该跟着跑）。
        rotate_center=False : center 是固定的世界坐标，只有自身朝向随 R —— 用于相机本体。
        """
        hx, hy, hz = size[0] / 2.0, size[1] / 2.0, size[2] / 2.0
        order = [(sx, sy, sz) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
        idx = {k: i for i, k in enumerate(order)}

        base = center
        if rotate_center and R is not None:
            base = self._apply(R, center)

        pts = []
        for (sx, sy, sz) in order:
            v = (sx * hx, sy * hy, sz * hz)
            if R is not None:
                v = self._apply(R, v)
            pts.append((base[0] + v[0], base[1] + v[1], base[2] + v[2]))

        edges = []
        for (sx, sy, sz) in order:
            if sx < 0:
                edges += [idx[(sx, sy, sz)], idx[(1, sy, sz)]]
            if sy < 0:
                edges += [idx[(sx, sy, sz)], idx[(sx, 1, sz)]]
            if sz < 0:
                edges += [idx[(sx, sy, sz)], idx[(sx, sy, 1)]]
        return [pts[i] for i in edges]

    def _frustum(self, qw, qx, qy, qz, cam, L):
        """相机视锥：4 条角射线 + 远平面矩形 + 两条对角线（交点即光轴）。

        只用线，不填面 —— 填面会挡住视锥里面的装甲板。
        """
        if self.fx is None or self.cam_w <= 0 or self.cam_h <= 0:
            return []
        w, h = float(self.cam_w), float(self.cam_h)
        corners = ((0.0, 0.0), (w, 0.0), (w, h), (0.0, h))
        far = []
        for (u, v) in corners:
            dx, dy = (u - self.cx) / self.fx, (v - self.cy) / self.fy
            n = math.sqrt(dx * dx + dy * dy + 1.0)
            r = self._apply(self._quat2mat(qw, qx, qy, qz), (dx / n, dy / n, 1.0 / n))
            far.append((cam[0] + r[0] * L, cam[1] + r[1] * L, cam[2] + r[2] * L))

        seg = []
        for p in far:                       # 光心 → 4 角
            seg += [cam, p]
        for i in range(4):                  # 远平面矩形
            seg += [far[i], far[(i + 1) % 4]]
        seg += [far[0], far[2], far[1], far[3]]   # 对角线，交叉点就是光轴落点
        return seg

    def _ballistic(self, p0, p1, v, n=26):
        """从枪口 p0 打到 p1 的低伸抛物线，返回折线点列。

        斜抛方程：dz = L·tanθ - g·L²·(1+tan²θ) / (2v²)
        解出 tanθ 取小根（低伸弹道），再按时间步进逐点算出弧线。
        打不到（判别式<0）就退化成直线，不报错。
        """
        dx, dy, dz = p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]
        L = math.hypot(dx, dy)
        if L < 0.3 or v < 5.0:
            return [p0, p1] if L > 1e-6 else []

        v2 = v * v
        disc = v2 * v2 - GRAVITY * (GRAVITY * L * L + 2 * dz * v2)
        if disc < 0:
            return [p0, p1]

        tan_t = (v2 - math.sqrt(disc)) / (GRAVITY * L)
        cos_t = 1.0 / math.sqrt(1.0 + tan_t * tan_t)
        T = L / (v * cos_t)
        ux, uy = dx / L, dy / L
        vz = v * tan_t * cos_t

        pts = []
        for i in range(n + 1):
            t = T * i / n
            s = v * cos_t * t
            pts.append((p0[0] + ux * s, p0[1] + uy * s,
                        p0[2] + vz * t - 0.5 * GRAVITY * t * t))
        return pts
