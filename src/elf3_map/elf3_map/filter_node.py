from collections import deque
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as sensor_qos
from rclpy.time import Time
from sensor_msgs.msg import JointState, PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformListener, TransformException
from .geometry import crop, link_boxes
from .ros_util import as_matrix, fresh, run, xyz


class SelfFilter(Node):
    def __init__(self):
        super().__init__("self_filter")
        param = lambda name, value: self.declare_parameter(name, value).value
        self.boxes = link_boxes(param("model", ""))
        self.base = param("base", "torso_link")
        self.sensor = param("sensor_frame", "mid360_link")
        self.dynamic = param("dynamic_neck", False)
        self.neck = param("neck_joints", ["head_z_joint", "head_y_joint"])
        self.neck_ref = None
        self.joints = deque(maxlen=60)
        self.pending = deque(maxlen=4)
        self.depth = param("depth", False)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.create_subscription(
            JointState,
            param("joint_topic", "/joint_states"),
            self.on_joints,
            sensor_qos,
        )
        self.clean = self.create_publisher(PointCloud2, "filtered_body", sensor_qos)
        self.raw = self.create_publisher(PointCloud2, "raw_body", sensor_qos)
        if self.depth:
            self.create_subscription(
                PointCloud2,
                param("depth_topic", "/camera/depth/color/points"),
                self.pending.append,
                sensor_qos,
            )
        else:
            from livox_ros_driver2.msg import CustomMsg

            self.livox = self.create_publisher(CustomMsg, "lidar_filtered", sensor_qos)
            self.create_subscription(
                CustomMsg,
                param("lidar_topic", "/livox/lidar"),
                self.pending.append,
                sensor_qos,
            )
        self.create_timer(0.015, self.dispatch)

    def on_joints(self, msg):
        self.joints.append(msg)

    def dispatch(self):
        if self.pending and (
            self.scan(self.pending[0])
            or not fresh(self, self.pending[0].header.stamp, 0.35)
        ):
            self.pending.popleft()

    def scan(self, msg):
        if not fresh(self, msg.header.stamp, 0.6) or not self.joints:
            return
        stamp = Time.from_msg(msg.header.stamp)
        joints = min(
            self.joints,
            key=lambda j: abs((stamp - Time.from_msg(j.header.stamp)).nanoseconds),
        )
        if abs((stamp - Time.from_msg(joints.header.stamp)).nanoseconds) > 150_000_000:
            return
        values = dict(zip(joints.name, joints.position))
        if not all(n in values and np.isfinite(values[n]) for n in self.neck):
            return
        q = np.array([values[n] for n in self.neck])
        if self.neck_ref is None:
            self.neck_ref = q
        if not self.dynamic and np.max(np.abs(q - self.neck_ref)) > 0.025:
            self.get_logger().warning(
                "颈部离开锁定姿态，暂停点云", throttle_duration_sec=3
            )
            return
        # 传感器消息 frame 名可与 URDF 不同。sensor_frame 是现场核实的等价物理坐标系。
        source = self.sensor or msg.header.frame_id
        if self.depth:
            points = xyz(msg)
            groups = np.zeros(len(points), dtype=int)
        else:
            points = np.asarray([(p.x, p.y, p.z) for p in msg.points]).reshape(-1, 3)
            if not len(points):
                return
            groups = (
                np.array([p.offset_time // 5_000_000 for p in msg.points])
                if self.dynamic
                else np.zeros(len(points), dtype=int)
            )
        keep = np.zeros(len(points), dtype=bool)
        body = np.empty_like(points, dtype=float)
        try:
            for i in np.unique(groups):
                when = stamp
                if self.dynamic and not self.depth:
                    when = Time(nanoseconds=int(msg.timebase + i * 5_000_000))
                tf = lambda name: as_matrix(
                    self.tf.lookup_transform(self.base, name, when).transform
                )
                frames = {name: tf(name) for name in {b[0] for b in self.boxes}}
                ids = groups == i
                keep[ids], body[ids] = crop(points[ids], tf(source), frames, self.boxes)
        except TransformException as exc:
            self.get_logger().warning(
                f"缺少扫描时刻的变换，丢弃此帧 {exc}", throttle_duration_sec=4
            )
            return
        header = Header(stamp=msg.header.stamp, frame_id=self.base)
        self.raw.publish(
            create_cloud_xyz32(header, body[np.isfinite(body).all(axis=1)].astype("f4"))
        )
        self.clean.publish(create_cloud_xyz32(header, body[keep].astype("f4")))
        if not self.depth:
            msg.points = [p for p, good in zip(msg.points, keep) if good]
            msg.point_num = len(msg.points)
            if msg.point_num:
                self.livox.publish(msg)
        return True


def main():
    run(SelfFilter)
