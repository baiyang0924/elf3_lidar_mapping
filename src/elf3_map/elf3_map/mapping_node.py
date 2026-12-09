"""点云与位姿对时，接入关键帧、地形校验和操作端。"""

import math
import time
from collections import deque
import numpy as np
from scipy.spatial.transform import Rotation
from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import Imu, JointState, PointCloud2, BatteryState
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header, Bool, String
from std_srvs.srv import Trigger
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data as sq
from tf2_ros import Buffer, TransformListener, TransformBroadcaster, TransformException
from .geometry import matrix, transform
from .ros_util import as_matrix, fresh, run, xyz
from .registration import MapStore
from .terrain import Terrain
from .planning import route, smooth, velocity
from .storage import save
from .safety import imu_state


def fill_pose(p, m):
    p.position.x, p.position.y, p.position.z = m[:3, 3].tolist()
    q = Rotation.from_matrix(m[:3, :3]).as_quat().tolist()
    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = q


class Mapper(Node):
    def __init__(self):
        super().__init__("mapper")
        p = lambda name, value: self.declare_parameter(name, value).value
        self.mode = p("mode", "lidar")
        self.base = p("base", "torso_link")
        self.lidar_frame = p("lidar_frame", "mid360_link")
        self.imu_lidar = matrix(
            p("extrinsic_t", [-0.011, -0.02329, 0.04412]),
            np.reshape(p("extrinsic_r", np.eye(3).ravel().tolist()), (3, 3)),
        )
        self.ground = p("ground_z", 0.0)
        self.step = p("step", 0.05)
        self.foot_height = p("ankle_ground_offset", 0.08)
        self.torque = p("support_torque", 1.0)
        self.external = p("external_planner", False)
        self.folder = p("output", "runs")
        self.store = MapStore()
        self.odom = deque(maxlen=30)
        self.pending = deque(maxlen=4)
        self.grid = self.current_pose = self.last_seed = self.last_js = None
        self.last_imu = self.last_battery = None
        self.start_time = time.monotonic()
        self.start_soc = None
        self.power_latched = False
        self.power_good = False
        self.soc_limit = p("min_soc", 0.25)
        self.temp_range = (p("low_temperature", 0.0), p("high_temperature", 45.0))
        self.stationary_since = self.saved_stop = None
        self.last_key = self.last_grid = -math.inf
        self.nav_path = []
        self.nav_time = -math.inf
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.broadcaster = TransformBroadcaster(self)
        self.map_pub = self.create_publisher(PointCloud2, "map_points", 1)
        self.grid_pub = self.create_publisher(OccupancyGrid, "grid", 1)
        self.path_pub = self.create_publisher(Path, "path_checked", 1)
        self.pose_pub = self.create_publisher(PoseStamped, "pose", 5)
        self.cmd = self.create_publisher(TwistStamped, "candidate", 1)
        self.health = self.create_publisher(Bool, "support", 1)
        self.info = self.create_publisher(String, "mapping_status", 1)
        self.create_subscription(Odometry, "aft_mapped_to_init", self.odom.append, sq)
        self.create_subscription(
            PointCloud2,
            "filtered_body" if self.mode == "depth" else "cloud_registered",
            self.pending.append,
            sq,
        )
        self.create_subscription(
            JointState, p("joint_topic", "/joint_states"), self.joints, sq
        )
        for kind, topic, cb in [
            (Imu, p("body_imu", ""), self.body_imu),
            (BatteryState, p("battery", ""), self.battery),
        ]:
            if topic:
                self.create_subscription(kind, topic, cb, sq)
        self.create_subscription(Path, "candidate_path", self.external_path, 1)
        self.create_service(Trigger, "save_map", self.save_cb)
        self.create_service(Trigger, "reset_mapping_power", self.power_reset)
        self.create_timer(0.04, self.tick)

    def joints(self, msg):
        self.last_js = msg

    def body_imu(self, msg):
        if fresh(self, msg.header.stamp, 0.5):
            a, w = msg.linear_acceleration, msg.angular_velocity
            ok, still = imu_state([a.x, a.y, a.z], [w.x, w.y, w.z])
            self.last_imu = (
                time.monotonic(),
                ok,
                still,
                np.array([a.x, a.y, a.z]),
                msg.header,
            )

    def battery(self, msg):
        if fresh(self, msg.header.stamp, 3.0):
            self.power_good = (
                self.soc_limit <= msg.percentage <= 1.0
                and self.temp_range[0] <= msg.temperature <= self.temp_range[1]
            )
            if not self.power_good:
                self.power_latched = True
            self.last_battery = msg.percentage
            if self.start_soc is None:
                self.start_soc = msg.percentage

    def power_reset(self, req, res):
        if self.power_good:
            self.power_latched = False
        res.success = not self.power_latched
        res.message = "供电正常" if res.success else "电池保护仍有效"
        return res

    def external_path(self, msg):
        self.nav_path = (
            [[v.pose.position.x, v.pose.position.y] for v in msg.poses]
            if msg.header.frame_id == "elf3_world"
            else []
        )
        self.nav_time = time.monotonic()

    def save_cb(self, request, response):
        try:
            if self.grid is None:
                raise ValueError("尚无地图")
            response.message = str(
                save(
                    self.folder,
                    self.store.points,
                    self.grid,
                    {
                        "来源": self.mode,
                        "时长秒": round(time.monotonic() - self.start_time, 2),
                        "开始SOC": self.start_soc,
                        "当前SOC": self.last_battery,
                    },
                )
            )
            response.success = True
        except (ValueError, OSError) as exc:
            response.success, response.message = False, str(exc)
        return response

    def pose_seed(self, stamp):
        if self.mode == "depth":
            return np.eye(4) if self.current_pose is None else self.current_pose
        if not self.odom:
            return None
        ns = Time.from_msg(stamp).nanoseconds
        od = min(
            self.odom, key=lambda v: abs(Time.from_msg(v.header.stamp).nanoseconds - ns)
        )
        if (
            abs(Time.from_msg(od.header.stamp).nanoseconds - ns) > 60_000_000
            or od.header.frame_id != "map"
        ):
            return None
        p, q = od.pose.pose.position, od.pose.pose.orientation
        world_imu = matrix(
            [p.x, p.y, p.z], Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
        )
        # 上游 pos 属于内置 IMU。先经过静态 IMU←雷达，再接扫描时刻雷达←躯干。
        lidar_base = as_matrix(
            self.tf.lookup_transform(
                self.lidar_frame, self.base, Time.from_msg(stamp)
            ).transform
        )
        return world_imu @ self.imu_lidar @ lidar_base

    def supported(self, stamp, pose):
        js = self.last_js
        if js is None or not fresh(self, js.header.stamp, 0.5):
            return False
        imu = self.last_imu
        if not imu or time.monotonic() - imu[0] > 0.5 or not imu[1]:
            return False
        mount = as_matrix(
            self.tf.lookup_transform(
                self.base, imu[4].frame_id, Time.from_msg(imu[4].stamp)
            ).transform
        )
        gravity = pose[:3, :3] @ mount[:3, :3] @ imu[3]
        if gravity[2] < 0.95 * np.linalg.norm(gravity):
            return False
        effort = dict(zip(js.name, js.effort))
        for side in ("l", "r"):
            if not any(
                abs(effort.get(f"{side}_{k}_joint", 0.0)) >= self.torque
                for k in ("ankle_y", "knee_y")
            ):
                continue
            ankle = as_matrix(
                self.tf.lookup_transform(
                    self.base, side + "_ankle_x_link", Time.from_msg(stamp)
                ).transform
            )
            foot = (pose @ ankle)[:3, 3]
            cell = self.grid.cell(foot[:2])
            if (
                self.grid.contains(cell)
                and abs(foot[2] - self.foot_height - self.grid.floor[cell]) <= self.step
            ):
                return True
        return False

    def tick(self):
        if not self.pending:
            return
        msg = self.pending[-1]
        # LIO 按扫描时间输出，有时会缓冲多帧。合图允许对齐的历史观测，
        # 速度与支撑仍携带原测量时间，由执行端按更短的实时期限独立检查。
        if not fresh(self, msg.header.stamp, 2.0 if self.mode == "lidar" else 0.55):
            self.pending.clear()
            return
        try:
            seed = self.pose_seed(msg.header.stamp)
            if seed is None:
                return
            self.pending.clear()
            self.process(msg, seed)
        except (TransformException, ValueError, RuntimeError) as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=3.0)

    def process(self, msg, seed):
        now = time.monotonic()
        stamp = msg.header.stamp
        if self.power_latched:
            self.info.publish(String(data="电池保护，建图与探索已暂停"))
            return
        header = Header(stamp=stamp, frame_id="elf3_world")
        imu = self.last_imu
        if imu and now - imu[0] < 0.5 and not imu[1]:
            self.stationary_since = None
            return
        still = bool(
            imu
            and now - imu[0] < 0.5
            and imu[2]
            and self.last_js
            and fresh(self, self.last_js.header.stamp, 0.5)
            and len(self.last_js.velocity) > 0
            and np.max(np.abs(self.last_js.velocity)) < 0.08
        )
        if still:
            self.stationary_since = self.stationary_since or now
        else:
            self.stationary_since = self.saved_stop = None
        stopping = (
            still and now - self.stationary_since >= 2.0 and self.saved_stop is None
        )
        raw = xyz(msg)
        if self.mode == "depth":
            if msg.header.frame_id != self.base or now - self.last_key < 0.2:
                return
            scan, guess = raw, seed
        else:
            if msg.header.frame_id != "map":
                return
            scan, guess = transform(raw, np.linalg.inv(seed)), seed
        key = (
            self.last_seed is None
            or np.linalg.norm(seed[:3, 3] - self.last_seed[:3, 3]) >= 0.14
            or (
                Rotation.from_matrix(
                    seed[:3, :3].T @ self.last_seed[:3, :3]
                ).magnitude()
                >= 0.12
            )
        )
        # 限制静止时的配准频率，但不断接纳新回波，以便在路径上出现障碍时重新校验。
        if self.mode == "depth" or now - self.last_key >= (
            0.45 if key or stopping else 0.65
        ):
            if not self.store.add(scan, guess):
                self.info.publish(String(data=self.store.last_error))
                self.grid = None
                return
            self.last_seed, self.last_key = seed, now
            self.grid = Terrain(self.store.points, self.ground, step=self.step)
            self.current_pose = self.store.pose
            self.map_pub.publish(
                create_cloud_xyz32(
                    header,
                    self.store.points[
                        :: max(1, len(self.store.points) // 50000)
                    ].astype("f4"),
                )
            )
            g = OccupancyGrid(header=header)
            h, w = self.grid.occupancy.shape
            g.info.width, g.info.height, g.info.resolution = w, h, self.grid.res
            g.info.origin.position.x, g.info.origin.position.y = (
                self.grid.origin.tolist()
            )
            g.info.origin.orientation.w = 1.0
            g.data = self.grid.occupancy.ravel().tolist()
            self.grid_pub.publish(g)
            if stopping:
                res = self.save_cb(None, Trigger.Response())
                if res.success:
                    self.saved_stop = now
        elif self.grid is not None:
            self.current_pose = self.store.correction @ seed
        if self.grid is None:
            return
        pose = self.current_pose
        out = PoseStamped(header=header)
        fill_pose(out.pose, pose)
        self.pose_pub.publish(out)
        tr = TransformStamped(header=header, child_frame_id=self.base)
        (
            tr.transform.translation.x,
            tr.transform.translation.y,
            tr.transform.translation.z,
        ) = pose[:3, 3].tolist()
        tr.transform.rotation = out.pose.orientation
        self.broadcaster.sendTransform(tr)
        xy = pose[:2, 3]
        path = []
        if self.external:
            if self.nav_path and now - self.nav_time < 1.0:
                nearest = int(
                    np.argmin(np.linalg.norm(np.asarray(self.nav_path) - xy, axis=1))
                )
                path = smooth(self.grid, [xy.tolist(), *self.nav_path[nearest:]])
        else:
            path = route(self.grid, xy)
        p = Path(header=header)
        for x, y in path:
            entry = PoseStamped(header=header)
            entry.pose.position.x, entry.pose.position.y = x, y
            entry.pose.position.z = self.ground
            entry.pose.orientation.w = 1.0
            p.poses.append(entry)
        self.path_pub.publish(p)
        try:
            support = self.supported(stamp, pose)
        except TransformException:
            support = False
        self.health.publish(Bool(data=support))
        cmd = TwistStamped(header=Header(stamp=stamp, frame_id=self.base))
        if len(path) > 1:
            yaw = math.atan2(pose[1, 0], pose[0, 0])
            cmd.twist.linear.x, cmd.twist.angular.z = velocity(path, xy, yaw)
        self.cmd.publish(cmd)
        self.info.publish(
            String(data="已校验路径" if len(path) > 1 else "缺少可通行路径")
        )


def main():
    run(Mapper)
