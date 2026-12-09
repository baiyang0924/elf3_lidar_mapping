"""小规模关键帧子图与已配准全局点云，坐标单位为米。"""

import numpy as np
import small_gicp
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from .geometry import transform, voxel


class MapStore:
    def __init__(self, resolution=0.06, limit=800_000):
        self.resolution = resolution
        self.limit = limit
        self.points = np.empty((0, 3))
        self.pose = None
        self.correction = np.eye(4)
        self.last_error = ""
        self.inlier_ratio = 0.0

    def add(self, scan, guess):
        source = voxel(scan, self.resolution)
        if len(source) < 100 or not np.isfinite(guess).all():
            self.last_error = "点数不足或位姿无效"
            return False
        pose = guess.copy()
        if self.pose is not None:
            expected = transform(source, guess)
            lo, hi = expected.min(axis=0) - 0.6, expected.max(axis=0) + 0.6
            target = self.points[
                ((self.points >= lo) & (self.points <= hi)).all(axis=1)
            ]
            if len(target) < 100:
                self.last_error = "与已有子图无重叠"
                return False
            result = small_gicp.align(
                target,
                source,
                guess,
                registration_type="GICP",
                downsampling_resolution=self.resolution,
                max_correspondence_distance=0.45,
                num_threads=2,
                max_iterations=28,
            )
            pose = result.T_target_source
            delta = np.linalg.inv(guess) @ pose
            if not result.converged or not np.isfinite(pose).all():
                self.last_error = "配准未收敛"
                return False
            distance = cKDTree(target).query(
                transform(source, pose), distance_upper_bound=0.16
            )[0]
            self.inlier_ratio = float(np.isfinite(distance).mean())
            if (
                self.inlier_ratio < 0.55
                or np.linalg.norm(delta[:3, 3]) > 0.45
                or Rotation.from_matrix(delta[:3, :3]).magnitude() > 0.35
            ):
                self.last_error = "重叠率或相对修正超限"
                return False
        merged = voxel(
            np.vstack((self.points, transform(source, pose))), self.resolution
        )
        if len(merged) > self.limit:
            self.last_error = "达到点数预算，请保存并分段"
            return False
        self.points, self.pose = merged, pose
        self.correction = pose @ np.linalg.inv(guess)
        self.last_error = ""
        return True
