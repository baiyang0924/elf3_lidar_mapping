"""在当前 ROS 图中查找候选接口，记录接收频率、类型和消息坐标系。"""

import os
import re
import subprocess
import sys
from pathlib import Path


def run(args, seconds=6):
    try:
        return subprocess.run(
            args, capture_output=True, text=True, timeout=seconds
        ).stdout
    except subprocess.TimeoutExpired as exc:
        return (
            (exc.stdout or b"").decode(errors="replace")
            if isinstance(exc.stdout, bytes)
            else exc.stdout or ""
        )


topics = run(["ros2", "topic", "list", "-t"]).splitlines()
rows = []
for line in topics:
    match = re.fullmatch(r"(\S+) \[([^]]+)\]", line)
    if not match:
        continue
    name, kind = match.groups()
    roles = [
        ("lidar|livox.*Custom|PointCloud2", "点云"),
        ("imu", "惯性测量"),
        ("joint|motor|lowstate", "连杆/脚接触"),
        ("bms|battery|soc", "续航保护"),
        ("temp", "温度"),
        ("state|status|lease", "运行状态候选"),
        ("odom", "位姿"),
        ("^/tf", "坐标变换"),
        ("log", "日志"),
    ]
    role = next((v for k, v in roles if re.search(k, name + " " + kind, re.I)), None)
    if not role:
        continue
    # 先读取表头，频率取限时订阅的输出；无样本必须显式保留。
    stamp = run(
        [
            "ros2",
            "topic",
            "echo",
            name,
            "--once",
            "--field",
            "header",
            "--qos-reliability",
            "best_effort",
        ],
        3,
    )
    frame = re.search(r"frame_id:\s*(\S+)", stamp)
    rate = run(["stdbuf", "-oL", "ros2", "topic", "hz", name, "--window", "30"], 5)
    hz = re.findall(r"average rate:\s*([\d.]+)", rate)
    rows.append(
        f"| {name} | {kind} | {hz[-1] if hz else '未测得'} | {frame[1] if frame else '未测得'} | {role} |"
    )
p = Path(sys.argv[2])
base = p.read_text(encoding="utf-8").split("<!-- 现场采样 -->")[0]
p.write_text(
    base
    + f"<!-- 现场采样 -->\n\n## 本次现场采样\n\n域号 {os.environ.get('ROS_DOMAIN_ID')}。原始网口、系统占用、TF 统计在本机私有记录。\n\n| 话题 | 类型 | Hz | 坐标系 | 用途 |\n|---|---|---:|---|---|\n"
    + "\n".join(rows)
    + "\n",
    encoding="utf-8",
)
