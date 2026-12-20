#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""nav_scene.py —— 功能7 的导航场景（foxglove.SceneUpdate），全部来自真实位姿/真实路径

与 scene3d.py 分开的原因：
  scene3d.py 画的是 **视觉世界系 world**（云台/装甲板/弹道，原点在开机时的云台位置），
  这里画的是 **雷达地图系 map**（原点在雷达首次成功定位的位置）。
  两个原点没有任何标定关系，硬塞进一个 frame 就是假数据 —— 所以拆成两路 SceneUpdate，
  在布局里用两个 3D 面板分别显示。

位姿与几何（robot_model.py 实测参数）：
  mapper.pose 是 **雷达中心** 位姿。3D 里按实测安装偏移（雷达中心相对底盘中心
  前后 -86.87 mm、左右 0，离地 511.9 mm）把车体画在底盘中心，车体尺寸按实测
  外廓 0.57225 × 0.53631 × 0.59086 m；另画一个黄球标出雷达中心实际位置。

实体 id 固定（nav_robot / nav_robot_edge / nav_lidar / nav_heading / nav_path /
nav_trail / nav_goal），补位靠 lidar_bridge 里的 last_ids 差集算 deletions
（SceneUpdate 是增量语义）。
"""
import math

from robot_model import (BODY_HEIGHT, BODY_LEN, BODY_WIDTH, LIDAR_HEIGHT,
                         base_from_lidar)

# 颜色：机器人青色、朝向亮青、路径橙、轨迹暗蓝、目标红（我方/目标按国内习惯区分开）
C_ROBOT = {"r": 0.20, "g": 0.85, "b": 0.95, "a": 0.45}
C_EDGE = {"r": 0.55, "g": 0.95, "b": 1.00, "a": 0.95}
C_LIDAR = {"r": 1.00, "g": 0.85, "b": 0.20, "a": 1.0}
C_HEAD = {"r": 0.55, "g": 1.00, "b": 1.00, "a": 1.0}
C_PATH = {"r": 1.00, "g": 0.62, "b": 0.15, "a": 1.0}
C_TRAIL = {"r": 0.30, "g": 0.45, "b": 0.90, "a": 1.0}
C_GOAL = {"r": 1.00, "g": 0.25, "b": 0.25, "a": 1.0}


def _pose(x, y, z, yaw=0.0):
    return {
        "position": {"x": float(x), "y": float(y), "z": float(z)},
        "orientation": {"x": 0.0, "y": 0.0,
                        "z": float(math.sin(yaw / 2)), "w": float(math.cos(yaw / 2))},
    }


def _hdr(stamp_ns):
    return {"sec": int(stamp_ns // 1_000_000_000), "nsec": int(stamp_ns % 1_000_000_000)}


def _box_edges(cx, cy, zc, size, yaw):
    """车体线框 12 条棱（LINE_LIST：每两点一段），世界系坐标。"""
    hx, hy, hz = size[0] / 2.0, size[1] / 2.0, size[2] / 2.0
    c, s = math.cos(yaw), math.sin(yaw)

    def w(lx, ly, lz):
        return (cx + lx * c - ly * s, cy + lx * s + ly * c, zc + lz)

    vs = [w(sx * hx, sy * hy, sz * hz)
          for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
    edges = []
    for i, a in enumerate(vs):
        for bit in (1, 2, 4):
            j = i ^ bit
            if j > i:
                edges += [a, vs[j]]
    return [{"x": float(p[0]), "y": float(p[1]), "z": float(p[2])} for p in edges]


def build(stamp_ns, pose, path, trail, goal, frame_id="map"):
    """返回 {"entities": [...], "deletions": []}。

    pose   (x, y, yaw)        真实 ICP 位姿（雷达中心，map 系）
    path   (M,2) 或空         真实 A* 路径（底盘中心，map 系，米）
    trail  [(x,y), ...]       真实走过的轨迹（雷达中心）
    goal   (x, y) 或 None     目的地（底盘中心）
    """
    ts = _hdr(stamp_ns)
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    bx, by = base_from_lidar(x, y, yaw)      # 底盘中心（雷达偏后 86.87 mm）
    ents = []

    def ent(eid, **kw):
        e = {"id": eid, "frame_id": frame_id, "timestamp": ts, "frame_locked": False}
        e.update(kw)
        ents.append(e)

    # 机器人：实测外廓 0.57225×0.53631×0.59086 m，中心在底盘中心
    ent("nav_robot", cubes=[{
        "pose": _pose(bx, by, BODY_HEIGHT / 2.0, yaw),
        "size": {"x": BODY_LEN, "y": BODY_WIDTH, "z": BODY_HEIGHT},
        "color": C_ROBOT,
    }])
    ent("nav_robot_edge", lines=[{
        "type": 0, "pose": _pose(0, 0, 0), "thickness": 1.5, "scale_invariant": False,
        "color": C_EDGE,
        "points": _box_edges(bx, by, BODY_HEIGHT / 2.0,
                             (BODY_LEN, BODY_WIDTH, BODY_HEIGHT), yaw),
    }])
    # 雷达中心（相对底盘中心偏后 86.87 mm、离地 511.9 mm）
    ent("nav_lidar", spheres=[{
        "pose": _pose(x, y, LIDAR_HEIGHT),
        "size": {"x": 0.08, "y": 0.08, "z": 0.08},
        "color": C_LIDAR,
    }])
    ent("nav_heading", lines=[{
        "type": 0, "pose": _pose(0, 0, 0), "thickness": 3.0, "scale_invariant": False,
        "color": C_HEAD,
        "points": [{"x": bx, "y": by, "z": BODY_HEIGHT + 0.02},
                   {"x": bx + 0.55 * math.cos(yaw), "y": by + 0.55 * math.sin(yaw),
                    "z": BODY_HEIGHT + 0.02}],
    }])

    # A* 路径：抬高 2 cm 避免和地图点云打架
    if path is not None and len(path) >= 2:
        ent("nav_path", lines=[{
            "type": 1, "pose": _pose(0, 0, 0), "thickness": 3.0, "scale_invariant": False,
            "color": C_PATH,
            "points": [{"x": float(p[0]), "y": float(p[1]), "z": 0.02} for p in path],
        }])

    # 走过的轨迹（每 8 cm 记一个点，最多 4000 点）
    if trail and len(trail) >= 2:
        ent("nav_trail", lines=[{
            "type": 1, "pose": _pose(0, 0, 0), "thickness": 1.5, "scale_invariant": False,
            "color": C_TRAIL,
            "points": [{"x": float(p[0]), "y": float(p[1]), "z": 0.01} for p in trail],
        }])

    # 目的地：球 + 竖线，近距离也好找
    if goal is not None:
        gx, gy = float(goal[0]), float(goal[1])
        ent("nav_goal", spheres=[{
            "pose": _pose(gx, gy, 0.15), "size": {"x": 0.22, "y": 0.22, "z": 0.22},
            "color": C_GOAL,
        }], texts=[{
            "pose": _pose(gx, gy, 0.60), "billboard": True, "font_size": 14.0,
            "scale_invariant": True, "color": C_GOAL, "text": "目标",
        }])

    return {"entities": ents, "deletions": []}
