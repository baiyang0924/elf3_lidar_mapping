"""测量本栈订阅端实际接收率、消息时间跨度，以及同机节点的 CPU / 常驻内存。"""

import argparse
import json
from pathlib import Path
import time

import psutil
import rclpy
from nav_msgs.msg import Odometry, Path as RosPath
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2


def measure(seconds):
    node = Node("elf3_rate_observer")
    readings = {}
    topics = {
        "filtered_body": PointCloud2,
        "aft_mapped_to_init": Odometry,
        "cloud_registered": PointCloud2,
        "map_points": PointCloud2,
        "candidate_path": RosPath,
        "path_checked": RosPath,
    }

    def collect(msg, name):
        stamp = msg.header.stamp
        readings[name].append(
            (time.monotonic(), stamp.sec + stamp.nanosec * 1e-9, msg.header.frame_id)
        )

    for name, kind in topics.items():
        readings[name] = []
        node.create_subscription(
            kind,
            "/elf3_map/" + name,
            lambda m, k=name: collect(m, k),
            qos_profile_sensor_data,
        )
    processes = []
    for proc in psutil.process_iter(["cmdline"]):
        args = proc.info["cmdline"] or []
        if "__ns:=/elf3_map" in args:
            try:
                exe = next(
                    (
                        Path(a).name
                        for a in args
                        if "/lib/" in a and not a.startswith("-")
                    ),
                    proc.name(),
                )
                cpu = sum(proc.cpu_times()[:2])
                processes.append((exe, proc, time.monotonic(), cpu))
            except (psutil.NoSuchProcess, psutil.AccessDenied):
                pass
    started = time.monotonic()
    resources = {}
    next_sample = started
    try:
        while time.monotonic() - started < seconds:
            rclpy.spin_once(node, timeout_sec=0.1)
            now = time.monotonic()
            if now >= next_sample:
                next_sample = now + 1.0
                for name, proc, first, cpu in processes:
                    try:
                        if not proc.is_running() or now - first < 0.5:
                            continue
                        used = sum(proc.cpu_times()[:2]) - cpu
                        resources[name] = {
                            "CPU百分比_单核100": round(100 * used / (now - first), 1),
                            "最近RSS_MiB": round(proc.memory_info().rss / 2**20, 1),
                            "采样时长秒": round(now - first, 2),
                        }
                    except (psutil.NoSuchProcess, psutil.AccessDenied):
                        pass
    finally:
        node.destroy_node()
    result = {
        "墙钟窗口秒": round(time.monotonic() - started, 2),
        "话题": {},
        "进程": resources,
    }
    for name, data in readings.items():

        def rate(idx):
            span = data[-1][idx] - data[0][idx] if len(data) > 1 else 0
            return round((len(data) - 1) / span, 3) if span > 0 else None

        result["话题"][name] = {
            "接收数": len(data),
            "墙钟Hz": rate(0),
            "消息时间Hz": rate(1),
            "坐标系": data[-1][2] if data else None,
            "首末消息秒": [data[0][1], data[-1][1]] if data else [],
        }
    return result


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=30)
    ap.add_argument("--output", required=True, type=Path)
    args = ap.parse_args()
    if args.seconds <= 0:
        ap.error("测量时长必须大于零")
    rclpy.init()
    try:
        args.output.write_text(
            json.dumps(measure(args.seconds), ensure_ascii=False, indent=2),
            encoding="utf-8",
        )
    finally:
        rclpy.shutdown()
