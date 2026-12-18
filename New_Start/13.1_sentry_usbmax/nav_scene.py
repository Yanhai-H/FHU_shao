#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""nav_scene.py —— 功能7 的导航场景（foxglove.SceneUpdate），全部来自真实位姿/真实路径

与 scene3d.py 分开的原因：
  scene3d.py 画的是 **视觉世界系 world**（云台/装甲板/弹道，原点在开机时的云台位置），
  这里画的是 **雷达地图系 map**（原点在雷达首次成功定位的位置）。
  两个原点没有任何标定关系，硬塞进一个 frame 就是假数据 —— 所以拆成两路 SceneUpdate，
  在布局里用两个 3D 面板分别显示。

实体 id 固定（nav_robot / nav_heading / nav_path / nav_trail / nav_goal），
补位靠 lidar_bridge 里的 last_ids 差集算 deletions（SceneUpdate 是增量语义）。
"""
import math

# 颜色：机器人青色、朝向亮青、路径橙、轨迹暗蓝、目标红（我方/目标按国内习惯区分开）
C_ROBOT = {"r": 0.20, "g": 0.85, "b": 0.95, "a": 1.0}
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


def build(stamp_ns, pose, path, trail, goal, frame_id="map"):
    """返回 {"entities": [...], "deletions": []}。

    pose   (x, y, yaw)        真实 ICP 位姿
    path   (M,2) 或空         真实 A* 路径（世界系，米）
    trail  [(x,y), ...]       真实走过的轨迹
    goal   (x, y) 或 None     目的地
    """
    ts = _hdr(stamp_ns)
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    ents = []

    def ent(eid, **kw):
        e = {"id": eid, "frame_id": frame_id, "timestamp": ts, "frame_locked": False}
        e.update(kw)
        ents.append(e)

    # 机器人：0.45×0.35×0.20 的方块 + 朝向线（都是真实位姿上画出来的）
    ent("nav_robot", cubes=[{
        "pose": _pose(x, y, 0.10, yaw),
        "size": {"x": 0.45, "y": 0.35, "z": 0.20},
        "color": C_ROBOT,
    }])
    ent("nav_heading", lines=[{
        "type": 0, "pose": _pose(0, 0, 0), "thickness": 3.0, "scale_invariant": False,
        "color": C_HEAD,
        "points": [{"x": x, "y": y, "z": 0.22},
                   {"x": x + 0.55 * math.cos(yaw), "y": y + 0.55 * math.sin(yaw), "z": 0.22}],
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
