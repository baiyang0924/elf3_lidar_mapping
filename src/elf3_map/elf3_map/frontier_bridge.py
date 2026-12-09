"""把 explore_lite 的导航动作交给仅规划的 Nav2，随后逐段复验足底支撑与净空。"""

import time
import numpy as np
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from nav2_msgs.action import NavigateToPose, ComputePathToPose
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped
from scipy.ndimage import distance_transform_edt
from .ros_util import fresh


class Bridge(Node):
    def __init__(self):
        super().__init__("frontier_bridge")
        group = ReentrantCallbackGroup()
        self.planner = ActionClient(
            self, ComputePathToPose, "compute_path_to_pose", callback_group=group
        )
        self.path = self.create_publisher(Path, "candidate_path", 1)
        self.grid = self.pose = self.active = None
        self.create_subscription(
            OccupancyGrid, "grid", lambda m: setattr(self, "grid", m), 1
        )
        self.create_subscription(
            PoseStamped, "pose", lambda m: setattr(self, "pose", m), 1
        )
        self.server = ActionServer(
            self,
            NavigateToPose,
            "navigate_to_pose",
            execute_callback=self.execute,
            cancel_callback=lambda req: CancelResponse.ACCEPT,
            callback_group=group,
        )

    def execute(self, handle):
        self.active = handle
        result = NavigateToPose.Result()
        try:
            goal = handle.request.pose
            self.get_logger().info(
                f"收到边界目标 ({goal.pose.position.x:.2f}, {goal.pose.position.y:.2f})"
            )
            g = self.grid
            if (
                g is None
                or self.pose is None
                or goal.header.frame_id != "elf3_world"
                or not self.planner.server_is_ready()
            ):
                raise ValueError("地图或规划器尚未就绪")
            cells = np.asarray(g.data).reshape(g.info.height, g.info.width)
            # 边界目标可能落在未知格。退回同侧已观测的安全落脚区，再向规划器请求路径。
            safe = (
                distance_transform_edt(np.pad(cells == 0, 1))[1:-1, 1:-1]
                * g.info.resolution
                >= 0.42
            )
            ij = np.argwhere(safe)
            if not len(ij):
                raise ValueError("缺少落脚区")
            origin = np.array([g.info.origin.position.x, g.info.origin.position.y])
            coords = origin + (ij[:, ::-1] + 0.5) * g.info.resolution
            raw = np.array([goal.pose.position.x, goal.pose.position.y])
            idx = np.argmin(np.linalg.norm(coords - raw, axis=1))
            target = coords[idx]
            if np.linalg.norm(target - raw) > 0.85:
                raise ValueError("目标过远")
            req = ComputePathToPose.Goal()
            req.goal = goal
            req.goal.pose.position.x, req.goal.pose.position.y = target.tolist()
            # 使用实际观测位姿作为起点，避免规划器把“现在”外推到最近一次扫描之后。
            req.use_start = True
            req.start = self.pose
            req.goal.header.stamp = req.start.header.stamp
            req.planner_id = "GridBased"

            def wait(future):
                deadline = time.monotonic() + 4
                while (
                    not future.done()
                    and time.monotonic() < deadline
                    and not handle.is_cancel_requested
                ):
                    time.sleep(0.03)
                if not future.done():
                    raise ValueError("规划超时")
                return future.result()

            planning = wait(self.planner.send_goal_async(req))
            if not planning.accepted:
                raise ValueError("目标被拒绝")
            candidate = wait(planning.get_result_async()).result.path
            if len(candidate.poses) < 2:
                raise ValueError("没有候选路径")
            self.get_logger().info(f"Nav2 返回 {len(candidate.poses)} 个路径顶点")
            end = time.monotonic() + 45.0
            while rclpy.ok() and time.monotonic() < end and self.active is handle:
                if handle.is_cancel_requested:
                    handle.canceled()
                    return result
                if not self.pose or not fresh(self, self.pose.header.stamp, 2.0):
                    self.get_logger().warning("位姿超时，撤回规划路径")
                    break
                pos = self.pose.pose.position
                if np.linalg.norm(target - [pos.x, pos.y]) < 0.15:
                    handle.succeed()
                    return result
                self.path.publish(candidate)
                time.sleep(0.25)
        except (RuntimeError, ValueError) as exc:
            self.get_logger().warning(str(exc))
        finally:
            if self.active is handle:
                self.path.publish(Path())
        if handle.is_cancel_requested:
            handle.canceled()
        else:
            handle.abort()
        return result


def main():
    rclpy.init()
    node = Bridge()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
