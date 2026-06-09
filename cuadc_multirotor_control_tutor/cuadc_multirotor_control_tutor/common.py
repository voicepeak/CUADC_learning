"""各节点共用的小工具函数。

这里保持简单，方便初学者直接阅读，不引入复杂控制或坐标变换库。
"""

from math import sqrt


def clamp(value: float, lower: float, upper: float) -> float:
    """把 value 限制在 [lower, upper] 范围内。"""

    return max(lower, min(upper, value))


def distance_3d(x1: float, y1: float, z1: float, x2: float, y2: float, z2: float) -> float:
    """计算 ENU 简化坐标系下的三维距离。"""

    return sqrt((x1 - x2) ** 2 + (y1 - y2) ** 2 + (z1 - z2) ** 2)


def distance_2d(x1: float, y1: float, x2: float, y2: float) -> float:
    """计算水平面距离。"""

    return sqrt((x1 - x2) ** 2 + (y1 - y2) ** 2)
