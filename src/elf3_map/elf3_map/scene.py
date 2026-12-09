"""可复现的合成室内场景，含顶棚、侧墙、低横梁及两级台阶。"""
import numpy as np
from .geometry import matrix
from scipy.spatial.transform import Rotation

def room():
    x, y = np.meshgrid(np.arange(-2., 4.5, .08), np.arange(-2.4, 2.4, .08))
    z = np.where((x > 2) & (y > .7), .16 + .16 * (x > 2.8), 0.)
    floor = np.column_stack([x.ravel(), y.ravel(), z.ravel()])
    ceiling = floor.copy()
    ceiling[:, 2] = np.where((floor[:, 0] > 1.) & (floor[:, 1] < -.9), 1.2, 2.3)
    y, z = np.meshgrid(np.arange(-2.4, 2.4, .08), np.arange(0, 2.31, .08))
    wall = np.column_stack([np.full(y.size, 4.42), y.ravel(), z.ravel()])
    x, z = np.meshgrid(np.arange(-2., 4.5, .08), np.arange(0, 2.31, .08))
    side = np.column_stack([x.ravel(), np.full(x.size, -2.4), z.ravel()])
    return np.vstack([floor, ceiling, wall, side])

def views():
    pts = room()
    for i in range(5):
        pose = matrix([i * .17, i * .04, .8], Rotation.from_euler("z", i*.04).as_matrix())
        scan = (pts - pose[:3, 3]) @ pose[:3, :3]
        yield scan[np.linalg.norm(scan, axis=1) < 4.0], pose
