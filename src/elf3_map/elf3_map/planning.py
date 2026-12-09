"""离线候选路径基于 SciPy 连通分量及稀疏最短路，在线也复验外部规划结果。"""

import numpy as np
from scipy import ndimage as ndi
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra


def smooth(terrain, points):
    if not points or not all(terrain.clear(a, b) for a, b in zip(points, points[1:])):
        return []
    result = [points[0]]
    anchor = 0
    while anchor < len(points) - 1:
        end = len(points) - 1
        while end > anchor + 1 and not terrain.clear(points[anchor], points[end]):
            end -= 1
        result.append(points[end])
        anchor = end
    return result


def route(terrain, start, goal=None):
    cell = terrain.cell(start)
    safe = terrain.safe
    if not terrain.contains(cell) or not safe[cell]:
        return []
    # 四连通约束禁止在两个不可通行格子间斜穿，路径简化后再做整段净空检测。
    ids = np.arange(safe.size).reshape(safe.shape)
    left = safe[:, :-1] & safe[:, 1:]
    top = safe[:-1] & safe[1:]
    src = np.r_[ids[:, :-1][left], ids[:-1][top]]
    dst = np.r_[ids[:, 1:][left], ids[1:][top]]
    graph = coo_matrix(
        (np.ones(len(src)), (src, dst)), shape=(safe.size, safe.size)
    ).tocsr()
    cost, parent = dijkstra(
        graph, directed=False, indices=ids[cell], return_predecessors=True
    )
    reachable = safe & np.isfinite(cost.reshape(safe.shape))
    if goal is None:
        border = (terrain.occupancy == 0) & ndi.binary_dilation(terrain.occupancy == -1)
        groups, count = ndi.label(border)
        if not count:
            return []
        distance, nearest = ndi.distance_transform_edt(~border, return_indices=True)
        candidates = (
            reachable
            & (distance <= np.ceil(0.55 / terrain.res))
            & (cost.reshape(safe.shape) >= 3)
        )
        sizes = np.bincount(groups.ravel())
        score = (
            cost.reshape(safe.shape)
            + 2 * distance
            - np.sqrt(sizes[groups[tuple(nearest)]])
        )
    else:
        row, col = terrain.cell(goal)
        yy, xx = np.indices(safe.shape)
        score = np.hypot(yy - row, xx - col)
        candidates = reachable & (score <= 0.8 / terrain.res)
    if not candidates.any():
        return []
    index = int(np.argmin(np.where(candidates, score, np.inf)))
    path = []
    while index != ids[cell]:
        path.append(terrain.xy(np.unravel_index(index, safe.shape)).tolist())
        index = parent[index]
        if index < 0:
            return []
    return smooth(terrain, [list(start), *reversed(path)])


def velocity(path, xy, yaw):
    if len(path) < 2:
        return 0.0, 0.0
    target = np.asarray(path[1]) - xy
    distance = np.linalg.norm(target)
    if distance < 0.07:
        return 0.0, 0.0
    angle = np.arctan2(target[1], target[0]) - yaw
    angle = np.arctan2(np.sin(angle), np.cos(angle))
    return (min(0.12, 0.5 * distance) if abs(angle) < 0.28 else 0.0), float(
        np.clip(angle, -0.32, 0.32)
    )
