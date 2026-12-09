import math
import os
import time
from pathlib import Path as File
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data as sq
from sensor_msgs.msg import BatteryState, Imu, PointCloud2
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from .http_panel import Panel
from .ros_util import fresh, run, xyz
from .safety import Interlock, imu_state


class Operator(Node):
    def __init__(self):
        super().__init__("operator")
        p = lambda k, d: self.declare_parameter(k, d).value
        self.mode = p("mode", "lidar")
        self.gate = Interlock(
            p("enable_cmd_vel", False)
            and self.mode in ("lidar", "depth")
            and not self.get_parameter("use_sim_time").value,
            os.getenv("ELF3_ALLOW_MOTION"),
            p("min_soc", 0.25),
            p("low_temperature", 0.0),
            p("high_temperature", 45.0),
        )
        self.output = (
            self.create_publisher(Twist, p("motion_output", "/cmd_vel"), 1)
            if self.gate.armed
            else None
        )
        self.sent = False
        self.wanted = Twist()
        self.pose_stamp = None
        self.data = dict(
            mode=self.mode, points=[], path=[], pose=None, samples=[], battery=None
        )
        html = File(
            get_package_share_directory("elf3_map"), "web", "index.html"
        ).read_bytes()
        self.panel = Panel(html, p("port", 8765))
        self.save = self.create_client(Trigger, "save_map")
        self.power_reset = self.create_client(Trigger, "reset_mapping_power")
        self.saved = ""
        self.create_subscription(PoseStamped, "pose", self.pose, sq)
        self.create_subscription(PointCloud2, "map_points", self.cloud, sq)
        self.create_subscription(Path, "path_checked", self.path, sq)
        self.create_subscription(TwistStamped, "candidate", self.candidate, sq)
        self.create_subscription(
            Bool, "support", lambda m: self.gate.update("落脚支撑", m.data), 1
        )
        self.create_subscription(
            String, "mapping_status", lambda m: self.data.update(mapping=m.data), 1
        )
        for key, topic in [
            ("官方运行", p("started", "")),
            ("自动控制权", p("lease", "")),
        ]:
            if topic:
                self.create_subscription(
                    Bool, topic, lambda m, k=key: self.authority(k, m.data), 1
                )
        for kind, topic, cb in [
            (BatteryState, p("battery", ""), self.battery),
            (Imu, p("body_imu", ""), self.imu),
        ]:
            if topic:
                self.create_subscription(kind, topic, cb, sq)
        for action in ("estop", "manual", "reset", "resume"):

            def handle(req, res, a=action):
                self.gate.command(a)
                if a == "reset" and self.power_reset.service_is_ready():
                    self.power_reset.call_async(Trigger.Request())
                self.output_tick()
                res.success, res.message = True, self.gate.check() or "允许"
                return res

            self.create_service(Trigger, action, handle)
        self.create_timer(0.05, self.tick)
        self.last_state = 0.0

    def authority(self, key, active):
        self.gate.update(key, active)
        if not active:
            self.gate.command("manual")
            self.output_tick()

    def battery(self, m):
        if not fresh(self, m.header.stamp, 3.0):
            return
        self.gate.battery(m.percentage, m.temperature)
        clean = lambda x: float(x) if math.isfinite(x) else None
        self.data["battery"] = [
            clean(m.percentage),
            clean(m.voltage),
            clean(m.current),
            clean(m.temperature),
        ]

    def imu(self, m):
        if not fresh(self, m.header.stamp, 0.5):
            return
        a, w = m.linear_acceleration, m.angular_velocity
        self.gate.update("机身稳定", imu_state([a.x, a.y, a.z], [w.x, w.y, w.z])[0])

    def pose(self, m):
        ok = m.header.frame_id == "elf3_world" and fresh(self, m.header.stamp, 0.5)
        self.gate.update("定位", ok)
        if m.header.frame_id == "elf3_world" and fresh(self, m.header.stamp, 2.0):
            self.pose_stamp = Time.from_msg(m.header.stamp)
            p, q = m.pose.position, m.pose.orientation
            self.data["pose"] = [
                p.x,
                p.y,
                p.z,
                math.atan2(
                    2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)
                ),
            ]

    def cloud(self, m):
        pts = xyz(m)
        self.data["points"] = (
            pts[:: max(1, math.ceil(len(pts) / 4500))].round(3).tolist()
        )

    def path(self, m):
        self.data["path"] = [[p.pose.position.x, p.pose.position.y] for p in m.poses]
        self.gate.update(
            "有效路径", len(m.poses) > 1 and fresh(self, m.header.stamp, 0.55)
        )

    def candidate(self, m):
        x, z = m.twist.linear.x, m.twist.angular.z
        valid = (
            fresh(self, m.header.stamp, 0.5)
            and math.isfinite(x)
            and math.isfinite(z)
            and 0 <= x <= 0.121
            and abs(z) <= 0.321
        )
        self.gate.update("候选速度", valid)
        self.wanted = Twist()
        if valid:
            self.wanted.linear.x, self.wanted.angular.z = x, z

    def output_tick(self):
        reason = self.gate.check()
        if not self.gate.valid("候选速度", 0.35):
            reason = reason or "候选速度超时"
        if reason:
            if self.sent and self.output:
                self.output.publish(Twist())
            self.sent = False
        elif self.output:
            self.output.publish(self.wanted)
            self.sent = True
        return reason

    def tick(self):
        for action in self.panel.consume():
            if action == "save":
                if self.save.service_is_ready():
                    self.save.call_async(Trigger.Request()).add_done_callback(
                        self.save_result
                    )
                else:
                    self.saved = "地图服务未就绪"
            else:
                self.gate.command(action)
                if action == "reset" and self.power_reset.service_is_ready():
                    self.power_reset.call_async(Trigger.Request())
        reason = self.output_tick()
        now = time.monotonic()
        if now - self.last_state > 0.2:
            self.last_state = now
            self.data.update(
                armed=self.gate.armed,
                reason=reason or "联锁就绪",
                saved=self.saved,
                pose_stamp=None
                if self.pose_stamp is None
                else self.pose_stamp.nanoseconds * 1e-9,
                age=None
                if self.pose_stamp is None
                else round(
                    (self.get_clock().now() - self.pose_stamp).nanoseconds * 1e-9, 2
                ),
            )
            with self.panel.lock:
                self.panel.state = dict(self.data)

    def save_result(self, f):
        try:
            self.saved = f.result().message
        except Exception as exc:
            self.saved = str(exc)

    def destroy_node(self):
        if self.output and self.sent:
            self.output.publish(Twist())
        self.panel.close()
        return super().destroy_node()


def main():
    run(Operator)
