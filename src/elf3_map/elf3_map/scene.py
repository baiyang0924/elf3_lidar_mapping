"""可复现的合成室内场景，含顶棚、侧墙、低横梁及两级台阶。"""

import numpy as np
from .geometry import matrix
from scipy.spatial.transform import Rotation


def room():
    x, y = np.meshgrid(np.arange(-2.0, 4.5, 0.08), np.arange(-2.4, 2.4, 0.08))
    z = np.where((x > 2) & (y > 0.7), 0.16 + 0.16 * (x > 2.8), 0.0)
    floor = np.column_stack([x.ravel(), y.ravel(), z.ravel()])
    ceiling = floor.copy()
    ceiling[:, 2] = np.where((floor[:, 0] > 1.0) & (floor[:, 1] < -0.9), 1.2, 2.3)
    y, z = np.meshgrid(np.arange(-2.4, 2.4, 0.08), np.arange(0, 2.31, 0.08))
    wall = np.column_stack([np.full(y.size, 4.42), y.ravel(), z.ravel()])
    x, z = np.meshgrid(np.arange(-2.0, 4.5, 0.08), np.arange(0, 2.31, 0.08))
    side = np.column_stack([x.ravel(), np.full(x.size, -2.4), z.ravel()])
    # 近侧立柱提供三方向几何约束，避免只看到两块平行平面时出现切向漂移。
    a, z = np.meshgrid(
        np.linspace(0.0, 2 * np.pi, 30, endpoint=False), np.arange(0.0, 2.3, 0.07)
    )
    post = np.column_stack(
        [
            (1.7 + 0.18 * np.cos(a)).ravel(),
            (-0.65 + 0.18 * np.sin(a)).ravel(),
            z.ravel(),
        ]
    )
    return np.vstack([floor, ceiling, wall, side, post])


def views():
    pts = room()
    for i in range(5):
        pose = matrix(
            [i * 0.17, i * 0.04, 0.8], Rotation.from_euler("z", i * 0.04).as_matrix()
        )
        scan = (pts - pose[:3, 3]) @ pose[:3, :3]
        yield scan[np.linalg.norm(scan, axis=1) < 4.0], pose
