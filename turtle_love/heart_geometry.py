# -*- coding: utf-8 -*-
"""心形轨迹的数学描述与航点生成，供协调节点与绘制节点共用。"""
import math

CANVAS_SIZE = 11.09       # turtlesim 画布边长（画布坐标单位）
CENTER = (5.544, 6.20)    # 心形几何中心，置于画布中部
SCALE = 0.25              # 归一化缩放系数
WAYPOINT_COUNT = 60       # 每半心的航点分段数


def heart_point(t, center=CENTER, scale=SCALE):
    """由参数 t 计算心形曲线上一点的画布坐标。"""
    x = 16.0 * math.sin(t) ** 3
    y = (13.0 * math.cos(t) - 5.0 * math.cos(2.0 * t)
         - 2.0 * math.cos(3.0 * t) - math.cos(4.0 * t))
    return (center[0] + scale * x, center[1] + scale * y)


def tangent_theta(t, center=CENTER, scale=SCALE, step=0.02):
    """返回曲线上 t 处沿参数增大方向的切向角，用于设定海龟初始朝向。"""
    x1, y1 = heart_point(t, center, scale)
    x2, y2 = heart_point(t + step, center, scale)
    return math.atan2(y2 - y1, x2 - x1)


def half_waypoints(side, center=CENTER, scale=SCALE, points=WAYPOINT_COUNT):
    """生成半心航点：left 取 t∈[π, 2π]，right 取 t∈[0, π]。"""
    if side == 'left':
        t_start, t_end = math.pi, 2.0 * math.pi
    else:
        t_start, t_end = 0.0, math.pi
    step = (t_end - t_start) / float(points)
    return [heart_point(t_start + step * i, center, scale)
            for i in range(points + 1)]
