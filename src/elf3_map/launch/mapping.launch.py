import os
from pathlib import Path
import yaml
from xml.etree import ElementTree as ET
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from elf3_map.geometry import visual_description


def nodes(context):
    get = lambda key: LaunchConfiguration(key).perform(context)
    yes = lambda key: get(key).lower() == "true"
    mode = get("mode")
    if get("planner") not in ("auto", "nav2", "local"):
        raise ValueError("planner 取 auto、nav2 或 local")
    if mode not in ("lidar", "depth", "demo"):
        raise ValueError("mode 取 lidar、depth 或 demo")
    model = Path(get("model")).expanduser()
    if not model.is_file():
        raise ValueError("需要与机型对应的本地 URDF 路径")
    demo = mode == "demo"
    depth = mode != "lidar"
    joint = (
        "/elf3_map/fixture/joints"
        if demo
        else os.getenv("ELF3_JOINT_TOPIC", "/joint_states")
    )
    imu = "/elf3_map/fixture/imu" if demo else os.getenv("ELF3_BODY_IMU", "")
    battery = "/elf3_map/fixture/battery" if demo else os.getenv("ELF3_BATTERY", "")
    common = {"use_sim_time": yes("use_sim_time")}

    def node(package, exe, params=None, remaps=None, name=None, args=None):
        # 私有 TF 总线防止覆盖厂商的 map、odom 或躯干 TF。
        return Node(
            package=package,
            executable=exe,
            namespace="elf3_map",
            name=name,
            additional_env={
                "OPENBLAS_NUM_THREADS": "1",
                "MKL_NUM_THREADS": "1",
                "OMP_NUM_THREADS": "2",
                "OMP_WAIT_POLICY": "PASSIVE",
                "KMP_BLOCKTIME": "0",
            },
            output="screen",
            parameters=[common, *([params] if params else [])],
            remappings=[
                ("/tf", "/elf3_map/tf"),
                ("/tf_static", "/elf3_map/tf_static"),
                *(remaps or []),
            ],
            arguments=args or [],
        )

    cfg = share("elf3_map") + "/config/"
    model_text = visual_description(model)
    joint_names = {j.get("name") for j in ET.parse(model).findall("joint")}
    neck = (
        get("neck_joints").split(",")
        if get("neck_joints")
        else next(
            (
                list(pair)
                for pair in [
                    ("head_z_joint", "head_y_joint"),
                    ("neck_z_joint", "neck_y_joint"),
                ]
                if set(pair) <= joint_names
            ),
            [],
        )
    )
    if len(neck) != 2 or not set(neck) <= joint_names:
        raise ValueError("请按本机 URDF 配置两个颈部关节名称")
    external = get("planner") == "nav2" or (get("planner") == "auto" and not demo)
    sensor = "torso_link" if demo else get("sensor_frame")
    depth_topic = (
        "/elf3_map/fixture/cloud" if demo else os.getenv("ELF3_DEPTH_TOPIC", "")
    )
    if mode == "depth" and not depth_topic:
        raise ValueError("先在 .env 填写现场核实的 ELF3_DEPTH_TOPIC")
    ns = dict(
        model=str(model),
        joint_topic=joint,
        depth=depth,
        dynamic_neck=yes("dynamic_neck"),
        depth_topic=depth_topic,
        sensor_frame=sensor or ("" if depth else "mid360_link"),
        lidar_topic=os.getenv("ELF3_LIDAR_TOPIC", "/livox/lidar"),
        neck_joints=neck,
    )
    mapper = dict(
        mode="depth" if demo else mode,
        joint_topic=joint,
        body_imu=imu,
        battery=battery,
        external_planner=external,
        ground_z=-0.8 if demo else float(get("ground_z")),
        output=get("output"),
        step=float(get("max_step")),
        lidar_frame=sensor or "mid360_link",
        ankle_ground_offset=float(get("ankle_ground_offset")),
        support_torque=float(get("support_torque")),
        min_soc=float(get("min_soc")),
        low_temperature=float(get("low_temperature")),
        high_temperature=float(get("high_temperature")),
    )
    actions = [
        node(
            "robot_state_publisher",
            "robot_state_publisher",
            {"robot_description": model_text, "publish_frequency": 50.0},
            [("joint_states", joint)],
        ),
        node("elf3_map", "filter", ns),
    ]
    if not depth:
        params = yaml.safe_load(
            (Path(share("point_lio")) / "config/mid360.yaml").read_text()
        )["/**"]["ros__parameters"]
        params["common"].update(
            lid_topic="lidar_filtered",
            imu_topic=os.getenv("ELF3_IMU_TOPIC", "/livox/imu"),
        )
        if "pcd_save" in params:
            params["pcd_save"]["pcd_save_en"] = False
        # 新版厂商安装包允许配置里程计参考系，旧版源码固定为 map。
        if "world_frame" in params["publish"]:
            params["publish"]["world_frame"] = "map"
        params["publish"]["tf_send_en"] = False
        mapper.update(
            extrinsic_t=params["mapping"]["extrinsic_T"],
            extrinsic_r=params["mapping"]["extrinsic_R"],
        )
        actions.append(node("point_lio", "pointlio_mapping", params))
    if demo:
        actions.append(node("elf3_map", "fixture", {"model": str(model)}))
    actions.extend(
        [
            node("elf3_map", "mapper", mapper),
            node(
                "elf3_map",
                "operator",
                dict(
                    mode=mode,
                    enable_cmd_vel=yes("enable_cmd_vel"),
                    battery=battery,
                    body_imu=imu,
                    started=os.getenv("ELF3_STARTED", ""),
                    lease=os.getenv("ELF3_AUTO_LEASE", ""),
                    min_soc=float(get("min_soc")),
                    port=int(get("port")),
                    low_temperature=float(get("low_temperature")),
                    high_temperature=float(get("high_temperature")),
                    motion_output=get("motion_output"),
                ),
            ),
        ]
    )
    if external:
        actions.extend(
            [
                node(
                    "nav2_planner",
                    "planner_server",
                    cfg + "planner.yaml",
                    name="planner_server",
                ),
                node(
                    "nav2_lifecycle_manager",
                    "lifecycle_manager",
                    {"autostart": True, "node_names": ["planner_server"]},
                    name="planning_lifecycle",
                ),
                node("elf3_map", "frontier_bridge"),
                node(
                    "explore_lite",
                    "explore",
                    dict(
                        robot_base_frame="torso_link",
                        return_to_init=False,
                        costmap_topic="/elf3_map/grid",
                        transform_tolerance=2.0,
                        planner_frequency=0.5,
                        min_frontier_size=0.45,
                    ),
                ),
            ]
        )
    if yes("rviz"):
        actions.append(node("rviz2", "rviz2", args=["-d", cfg + "mapping.rviz"]))
    return actions


def generate_launch_description():
    defaults = dict(
        mode="lidar",
        model=os.getenv("ELF3_MODEL", ""),
        sensor_frame="",
        neck_joints="",
        dynamic_neck="false",
        enable_cmd_vel="false",
        planner="auto",
        rviz="false",
        use_sim_time="false",
        ground_z="0",
        max_step="0.05",
        output="runs",
        port="8765",
        motion_output="/cmd_vel",
        ankle_ground_offset=".08",
        support_torque="1.",
        min_soc=".25",
        low_temperature="0.",
        high_temperature="45.",
    )
    return LaunchDescription(
        [
            *(DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()),
            OpaqueFunction(function=nodes),
        ]
    )
