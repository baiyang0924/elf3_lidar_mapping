"""按 ROS 时钟发布可录包的合成深度点云、关节、IMU 和电池。"""

from xml.etree import ElementTree as ET
import numpy as np
from rclpy.node import Node
from sensor_msgs.msg import BatteryState, Imu, JointState, PointCloud2
from std_msgs.msg import Header
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from .ros_util import run
from .scene import views


class Fixture(Node):
    def __init__(self):
        super().__init__("fixture")
        model = self.declare_parameter("model", "").value
        self.names = [
            j.get("name")
            for j in ET.parse(model).getroot().findall("joint")
            if j.get("type") != "fixed"
        ]
        self.cloud = self.create_publisher(PointCloud2, "fixture/cloud", 5)
        self.joints = self.create_publisher(JointState, "fixture/joints", 10)
        self.imu = self.create_publisher(Imu, "fixture/imu", 10)
        self.battery = self.create_publisher(BatteryState, "fixture/battery", 5)
        self.points = list(views())
        self.i = 0
        self.create_timer(0.05, self.tick)

    def tick(self):
        t = self.get_clock().now().to_msg()
        header = Header(stamp=t, frame_id="torso_link")
        js = JointState(
            header=header,
            name=self.names,
            position=[0.0] * len(self.names),
            velocity=[0.0] * len(self.names),
            effort=[2.0] * len(self.names),
        )
        self.joints.publish(js)
        imu = Imu(header=header)
        imu.orientation.w, imu.linear_acceleration.z = 1.0, 9.80665
        self.imu.publish(imu)
        self.battery.publish(
            BatteryState(
                header=header,
                percentage=0.92,
                voltage=56.6,
                current=-2.6,
                temperature=27.4,
            )
        )
        if self.i % 4 == 0 and self.i > 8:
            # 先发关节，并让下游在扫描时刻左右均有 TF 样本。
            header.stamp = self.previous
            k = min(4, max(0, (self.i - 12) // 28))
            scene = self.points[k][0]
            self.cloud.publish(
                create_cloud_xyz32(
                    header,
                    np.vstack((scene, [[0.0, 0.0, 0.0], [0.04, 0.01, 0.0]])).astype(
                        "f4"
                    ),
                )
            )
        self.previous = t
        self.i += 1


def main():
    run(Fixture)
