"""生成确定性 ROS 2 数据包，经正常 launch 与 rosbag 播放器验证地图、路径及无速度发布者。"""

import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time
from urllib.request import urlopen, Request
import psutil
import numpy as np
from xml.etree import ElementTree as ET


def make_bag(dest, model, lidar=False):
    import rosbag2_py as rb
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import JointState, BatteryState, Imu
    from std_msgs.msg import Header
    from builtin_interfaces.msg import Time
    from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
    from elf3_map.scene import views

    writer = rb.SequentialWriter()
    writer.open(
        rb.StorageOptions(uri=str(dest), storage_id="sqlite3"),
        rb.ConverterOptions("cdr", "cdr"),
    )
    topics = {
        k: "sensor_msgs/msg/" + v
        for k, v in [
            ("joints", "JointState"),
            ("imu", "Imu"),
            ("battery", "BatteryState"),
        ]
    }
    if lidar:
        from livox_ros_driver2.msg import CustomMsg, CustomPoint

        topics.update(
            lidar="livox_ros_driver2/msg/CustomMsg", lidar_imu="sensor_msgs/msg/Imu"
        )
    else:
        topics["cloud"] = "sensor_msgs/msg/PointCloud2"
    for name, kind in topics.items():
        writer.create_topic(
            rb.TopicMetadata(
                name="/elf3_test/" + name, type=kind, serialization_format="cdr"
            )
        )
    names = [
        j.get("name")
        for j in ET.parse(model).getroot().findall("joint")
        if j.get("type") != "fixed"
    ]
    scans = list(views())

    def stamp(ns):
        return Time(sec=ns // 10**9, nanosec=ns % 10**9)

    for i in range(360):
        ns = 1_700_000_000_000_000_000 + i * 50_000_000
        h = Header(stamp=stamp(ns), frame_id="torso_link")
        js = JointState(
            header=h,
            name=names,
            position=[0.0] * len(names),
            velocity=[0.0] * len(names),
            effort=[2.0] * len(names),
        )
        imu = Imu(header=h)
        imu.orientation.w, imu.linear_acceleration.z = 1.0, 9.80665
        msgs = {"joints": js, "imu": imu}
        if lidar:
            # 合成台架的雷达安装在躯干原点且轴向一致，单位遵循上游 acc_norm=1。
            for j in range(10):
                imu_ns = ns + j * 5_000_000
                sample = Imu(header=Header(stamp=stamp(imu_ns), frame_id="torso_link"))
                sample.linear_acceleration.z = 1.0
                writer.write("/elf3_test/lidar_imu", serialize_message(sample), imu_ns)
        if i % 10 == 0:
            msgs["battery"] = BatteryState(header=h, percentage=0.92, temperature=27.4)
        if lidar and i % 2 == 0 and i > 6:
            start = ns - 100_000_000
            raw = scans[0][0]
            # 打乱扫描顺序并保留每个返回点的独立纳秒偏移，仅模拟静态几何观测。
            sample = raw[
                np.random.default_rng(i).choice(
                    len(raw), min(len(raw), 6000), replace=False
                )
            ]
            pts = [
                CustomPoint(
                    offset_time=int(k * 98_000_000 / len(sample)),
                    x=float(x),
                    y=float(y),
                    z=float(z),
                    line=k % 6,
                    reflectivity=80,
                    tag=16,
                )
                for k, (x, y, z) in enumerate(sample)
            ]
            msgs["lidar"] = CustomMsg(
                header=Header(stamp=stamp(start), frame_id="torso_link"),
                timebase=start,
                point_num=len(pts),
                points=pts,
            )
        elif not lidar and i % 5 == 0 and i > 10:
            pts = scans[min(4, i // 40)][0]
            msgs["cloud"] = create_cloud_xyz32(
                Header(stamp=stamp(ns - 50_000_000), frame_id="torso_link"),
                np.vstack([pts, [[0.0, 0.0, 0.0]]]).astype("f4"),
            )
        for name, msg in msgs.items():
            writer.write("/elf3_test/" + name, serialize_message(msg), ns)
    del writer


def terminate(proc):
    if proc.poll() is not None:
        return
    if os.name == "nt":
        tree = psutil.Process(proc.pid).children(recursive=True)
        for p in reversed(tree):
            try:
                p.terminate()
            except psutil.NoSuchProcess:
                pass
        proc.terminate()
    else:
        os.killpg(proc.pid, signal.SIGINT)
    try:
        proc.wait(timeout=8)
    except subprocess.TimeoutExpired:
        if os.name != "nt":
            os.killpg(proc.pid, signal.SIGKILL)
        else:
            proc.kill()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", required=True)
    ap.add_argument("--port", type=int, default=18767)
    ap.add_argument(
        "--lidar",
        action="store_true",
        help="使用已安装的厂商 Point-LIO 和 Livox 消息回放静止雷达台架",
    )
    ap.add_argument("--rate", type=float, default=1.0)
    ap.add_argument("--bag", type=Path, help="复用同一脚本生成的对应模式的数据包")
    ap.add_argument("--planner", choices=("local", "nav2"), default="local")
    ap.add_argument(
        "--mapping-only",
        action="store_true",
        help="雷达台架建图验收：要求不同时间的位姿和地图，记录可通行路径的实际结果",
    )
    cfg = ap.parse_args()
    if cfg.mapping_only and not cfg.lidar:
        ap.error("--mapping-only 仅用于静止雷达台架")
    root = Path(__file__).absolute().parents[1]
    folder = Path(os.getenv("ELF3_TEST_OUTPUT", str(root / "runs"))) / (
        "bag-test-" + str(time.time_ns())
    )
    folder.mkdir(parents=True)
    # Windows 的 SQLite 插件可使用 ASCII 替代盘符，避免展开为含中文的真实路径。
    bag = cfg.bag.absolute() if cfg.bag else folder / "sensor-bag"
    if cfg.bag:
        if not (bag / "metadata.yaml").is_file():
            ap.error("未找到完整的 rosbag2 数据包")
    else:
        make_bag(bag, cfg.model, cfg.lidar)
    env = {
        **os.environ,
        "ELF3_ALLOW_MOTION": "0",
        "ROS_DOMAIN_ID": os.getenv("ELF3_TEST_DOMAIN", "197"),
        "ROS_LOCALHOST_ONLY": "1",
        "ELF3_JOINT_TOPIC": "/elf3_test/joints",
        "ELF3_DEPTH_TOPIC": "/elf3_test/cloud",
        "ELF3_BATTERY": "/elf3_test/battery",
        "ELF3_BODY_IMU": "/elf3_test/imu",
        "ROS_LOG_DIR": str(folder / "log"),
        "ELF3_LIDAR_TOPIC": "/elf3_test/lidar",
        "ELF3_IMU_TOPIC": "/elf3_test/lidar_imu",
    }
    args = [
        "ros2",
        "launch",
        "elf3_map",
        "mapping.launch.py",
        "mode:=" + ("lidar" if cfg.lidar else "depth"),
        "planner:=" + cfg.planner,
        "sensor_frame:=torso_link",
        "use_sim_time:=true",
        # 台架原点在雷达处，LIO 原点在其内置 IMU 处，两者相差约 44 mm 高度。
        "ground_z:=-0.75588" if cfg.lidar else "ground_z:=-0.8",
        "model:=" + str(Path(cfg.model).resolve()),
        f"port:={cfg.port}",
        "output:=" + str(folder),
    ]
    base = f"http://127.0.0.1:{cfg.port}"
    procs = []
    with (folder / "launch.log").open("w", encoding="utf-8") as log:

        def spawn(cmd):
            p = subprocess.Popen(
                cmd,
                env=env,
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=os.name != "nt",
            )
            procs.append(p)
            return p

        try:
            spawn(args)
            for _ in range(300):
                try:
                    with urlopen(base + "/state", timeout=0.5):
                        break
                except OSError:
                    time.sleep(0.3)
            else:
                raise RuntimeError("操作端未启动，见 " + str(folder))
            player = spawn(
                [
                    "ros2",
                    "bag",
                    "play",
                    str(bag),
                    "--clock",
                    "50",
                    "--rate",
                    str(cfg.rate),
                ]
            )
            end = time.monotonic() + max(45.0, 22.0 / cfg.rate)
            first_stamp = None
            while time.monotonic() < end:
                if player.poll() not in (None, 0):
                    raise RuntimeError(
                        f"rosbag2 播放失败，请查看 {folder / 'launch.log'}"
                    )
                state = json.load(urlopen(base + "/state", timeout=2))
                pose = state.get("pose")
                moved = pose and (cfg.lidar or np.linalg.norm(pose[:2]) > 0.28)
                stamp = state.get("pose_stamp")
                if (
                    state.get("points")
                    and pose
                    and stamp is not None
                    and first_stamp is None
                ):
                    first_stamp = stamp
                mapping_span = (
                    stamp - first_stamp
                    if stamp is not None and first_stamp is not None
                    else 0.0
                )
                ready = (
                    mapping_span >= 3.0 if cfg.mapping_only else bool(state.get("path"))
                )
                if state.get("points") and ready and moved:
                    break
                time.sleep(0.25)
            else:
                raise RuntimeError(
                    f"回放未达标，点数 {len(state.get('points', []))}，"
                    f"路径顶点 {len(state.get('path', []))}，位姿 {state.get('pose')}，见 {folder}"
                )
            import rclpy
            from rclpy.context import Context
            from rclpy.node import Node

            os.environ.update(
                {k: env[k] for k in ("ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY")}
            )
            ctx = Context()
            rclpy.init(context=ctx)
            observer = Node("replay_probe", context=ctx)
            try:
                deadline = time.monotonic() + 6
                while (
                    not observer.count_publishers("/elf3_map/candidate")
                    and time.monotonic() < deadline
                ):
                    time.sleep(0.1)
                assert observer.count_publishers("/elf3_map/candidate") > 0
                count = observer.count_publishers("/cmd_vel")
                assert count == 0 and not state["armed"]
            finally:
                observer.destroy_node()
                ctx.shutdown()
            checks = []
            for a, wanted in (
                ("estop", "软件急停已锁存"),
                ("resume", "软件急停已锁存"),
                ("reset", "人工接管"),
            ):
                req = Request(
                    base + "/actions/" + a,
                    data=b"",
                    headers={"Origin": base, "X-Elf3-Panel": "1"},
                )
                with urlopen(req) as reply:
                    assert reply.status == 202
                limit = time.monotonic() + max(5.0, 0.5 / cfg.rate)
                while json.load(urlopen(base + "/state"))["reason"] != wanted:
                    if time.monotonic() >= limit:
                        raise AssertionError(f"等待状态超时 {wanted}")
                    time.sleep(0.1)
                checks.append(wanted)
            report = {
                "输入": "静止 Livox rosbag2" if cfg.lidar else "移动深度相机 rosbag2",
                "规划器": cfg.planner,
                "验收": "雷达建图与联锁"
                if cfg.mapping_only
                else "地图、可通行路径与联锁",
                "显示点": len(state["points"]),
                "路径顶点": len(state["path"]),
                "位姿": state["pose"],
                "物理速度发布者": count,
                "联锁顺序": checks,
                "数据包": bag.name,
            }
            (folder / "result.json").write_text(
                json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8"
            )
            print(folder, report)
        finally:
            for p in reversed(procs):
                terminate(p)


if __name__ == "__main__":
    main()
