"""保留未知区的高度栅格与平地支撑净空校验。"""

import numpy as np
from scipy import ndimage as ndi


class Terrain:
    def __init__(
        self, points, ground_z, resolution=0.12, step=0.05, height=1.55, radius=0.33
    ):
        self.res = resolution
        if not len(points) or not np.isfinite(points).all():
            raise ValueError("缺少有效点云")
        ij = np.floor(points[:, :2] / resolution).astype(int)
        bottom = ij.min(axis=0) - 3
        ij -= bottom
        size = ij.max(axis=0) + 4
        if np.prod(size.astype(float)) > 1_200_000:
            raise ValueError("栅格超出内存预算")
        self.origin = bottom * resolution
        shape = tuple(size[::-1])
        row, col = ij[:, 1], ij[:, 0]
        z = points[:, 2]
        floor = np.full(shape, np.inf)
        np.minimum.at(floor, (row, col), z)
        seen = np.isfinite(floor)
        # 从已标定的单层地面出发。孔洞、负障碍和超过阈值的平台均不可落脚。
        floor_ok = seen & (np.abs(floor - ground_z) <= step)
        obstacle = np.zeros(shape, bool)
        rel = z - floor[row, col]
        inside = (rel > step) & (rel < height)
        obstacle[row[inside], col[inside]] = True
        overhead = np.zeros(shape, bool)
        above = rel >= height
        overhead[row[above], col[above]] = True
        # 需要头顶以上的测量证据。室外无顶棚或稀疏回波会降低通过率，保持未知。
        observed = floor_ok & overhead & ~obstacle
        rr = int(np.ceil(radius / resolution))
        y, x = np.ogrid[-rr : rr + 1, -rr : rr + 1]
        foot = np.hypot(x, y) <= radius / resolution + 0.5
        self.safe = ndi.binary_erosion(observed, structure=foot, border_value=0)
        high = ndi.maximum_filter(np.where(floor_ok, floor, -np.inf), footprint=foot)
        low = ndi.minimum_filter(floor, footprint=foot)
        self.safe &= high - low <= step
        self.floor = floor
        self.occupancy = np.full(shape, -1, dtype=np.int8)
        self.occupancy[observed] = 0
        self.occupancy[seen & (~floor_ok | obstacle)] = 100

    def cell(self, xy):
        col, row = np.floor((np.asarray(xy) - self.origin) / self.res).astype(int)
        return int(row), int(col)

    def xy(self, rc):
        return self.origin + (np.array(rc)[::-1] + 0.5) * self.res

    def contains(self, cell):
        return all(0 <= v < n for v, n in zip(cell, self.safe.shape))

    def clear(self, a, b):
        # 采超覆盖栅格，路径恰好经过格角时左右相邻格也要安全。
        a, b = np.array(a), np.array(b)
        n = max(2, int(np.ceil(np.linalg.norm(b - a) / (0.25 * self.res))) + 1)
        coords = np.linspace(a, b, n)
        for offset in ((-0.01, -0.01), (-0.01, 0.01), (0.01, -0.01), (0.01, 0.01)):
            ij = np.floor((coords + offset - self.origin) / self.res).astype(int)
            if (ij < 0).any() or (ij >= np.array(self.safe.shape[::-1])).any():
                return False
            if not self.safe[ij[:, 1], ij[:, 0]].all():
                return False
        return True
