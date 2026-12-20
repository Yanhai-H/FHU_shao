#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""robot_model.py —— 哨兵整车尺寸与雷达安装偏移（实测，单位：米）

坐标约定：底盘中心为原点，x 向前、y 向左、z 向上（与建图/导航的 map 系同向）。

    | 项目 | 数值 |
    |---|---|
    | 车身前后 BODY_LEN    | 0.57225 |
    | 车身左右 BODY_WIDTH  | 0.53631 |
    | 整车高度 BODY_HEIGHT | 0.59086 |
    | 云台高度 GIMBAL_HEIGHT | 0.11790 |
    | 雷达中心离地 LIDAR_HEIGHT | 0.51190 |
    | 雷达中心相对底盘中心前后 LIDAR_X | -0.08687（负 = 偏后） |
    | 雷达中心相对底盘中心左右 LIDAR_Y | 0.00000 |

建图/定位（slam2d.Mapper.pose）给出的是 **雷达中心** 位姿；路径规划、到达判定
和 3D 机器人显示统一换算到 **底盘中心**：
    base_from_lidar / lidar_from_base 做两者互换（yaw 相同，雷达与底盘刚性固连）。
规划净空取车体水平外接圆半径 FOOTPRINT_RADIUS（以底盘中心为圆心）。
本模块只依赖 math，可被 slam2d / nav_scene / lidar_bridge 共同 import。
"""

import math

BODY_LEN = 0.57225          # 车身前后（x）
BODY_WIDTH = 0.53631        # 车身左右（y）
BODY_HEIGHT = 0.59086       # 整车高度（z，地面起算）
GIMBAL_HEIGHT = 0.1179      # 云台高度
LIDAR_HEIGHT = 0.5119       # 雷达中心离地高度
LIDAR_X = -0.08687          # 雷达中心相对底盘中心前后（+前，负=偏后）
LIDAR_Y = 0.0               # 雷达中心相对底盘中心左右（+左）

# 车体水平外接圆半径（底盘中心到四角）：≈0.392 m，A* 净空的物理下限
FOOTPRINT_RADIUS = math.hypot(BODY_LEN / 2.0, BODY_WIDTH / 2.0)

# ---- 车体自身反射过滤 ------------------------------------------------
# 雷达装在车体上，机身/云台的上沿在雷达高度附近（整车高 590.86 > 雷达高 511.9 mm），
# 高度带内会收到一圈自己的回波；不剔除会在地图/点云里变成“周围一圈障碍”。
# 按实测外廓在雷达系里剔除：底盘中心位于雷达前方 -LIDAR_X = 86.87 mm，车体半长/半宽
# 各向外扩 SELF_FILTER_MARGIN（米，噪声/安装误差余量）。
SELF_FILTER_MARGIN = 0.05
BASE_X_IN_LIDAR = -LIDAR_X      # 底盘中心在雷达系 x（雷达偏后 → 底盘在前 +86.87 mm）
BASE_Y_IN_LIDAR = -LIDAR_Y      # 底盘中心在雷达系 y（0）


def self_point_mask(x, y, margin=SELF_FILTER_MARGIN):
    """雷达系水平坐标 x,y（标量或 numpy 数组）→ True=落在车体自身外廓+边距内（应剔除）。"""
    return ((abs(x - BASE_X_IN_LIDAR) <= BODY_LEN / 2.0 + margin) &
            (abs(y - BASE_Y_IN_LIDAR) <= BODY_WIDTH / 2.0 + margin))


def base_from_lidar(x, y, yaw, return_yaw=False):
    """雷达中心位姿 (x, y, yaw) → 底盘中心 (bx, by)。"""
    c, s = math.cos(yaw), math.sin(yaw)
    bx = x - (LIDAR_X * c - LIDAR_Y * s)
    by = y - (LIDAR_X * s + LIDAR_Y * c)
    return (float(bx), float(by), float(yaw)) if return_yaw else (float(bx), float(by))


def lidar_from_base(x, y, yaw, return_yaw=False):
    """底盘中心位姿 (x, y, yaw) → 雷达中心 (lx, ly)。"""
    c, s = math.cos(yaw), math.sin(yaw)
    lx = x + LIDAR_X * c - LIDAR_Y * s
    ly = y + LIDAR_X * s + LIDAR_Y * c
    return (float(lx), float(ly), float(yaw)) if return_yaw else (float(lx), float(ly))
