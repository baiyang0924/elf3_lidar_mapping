# ELF 3 三维建图与探索

**未在真机验证。** 工程在独立的 `/elf3_map` 命名空间接入 ELF 3。默认 dry-run（试运行），启动后处于人工接管状态。Ubuntu 22.04 容器和 Windows 原生 ROS 2 Humble 都通过了移动深度相机的合成 rosbag2 回放。实机雷达、导航和运控联锁仍待现场验收。

[打开五视角离线回放](evidence/replay.html) · [RViz2 模型与点云叠加实拍](evidence/rviz-demo.png) · [操作面板截图](evidence/panel-demo.png) · [自体滤波对比](evidence/filter-comparison.svg)

下载或复制[合成样例三维地图](evidence/synthetic-map/map.pcd)可在点云查看器中量高度，同目录的 [二维栅格参数](evidence/synthetic-map/map.yaml) 与 PGM 配套使用。

## 在这台 Windows 机器上查看结果

双击 `evidence/replay.html`，拖动滑块可查看五个视角依次合并的结果。可切换俯视/斜视，拖动旋转，滚轮缩放。页面中的电量留空表示这组数据没有对应电池测量。各次保存的可用地图在 `runs/<时间>-<标识>/`，包含 PCD、PGM、YAML 和任务记录。

在工程根目录用 PowerShell 重跑：

```powershell
.\.venv\Scripts\python.exe -m pytest -q
.\.venv\Scripts\python.exe scripts\benchmark.py
.\.venv\Scripts\python.exe scripts\filter_evaluation.py models\elf3_dof31_head1\elf3_dof31_head1.urdf
```

新机器先用 Python 3.10 创建 .venv，再执行 `python -m pip install -r requirements.txt`。标准模型可用 `python scripts/fetch_model.py` 下载。可选 head2 使用 `--variant elf3_dof31_head2`，现场有夹爪或其他末端时请直接提供对应 URDF 与网格。

## 部署与环境

目标为 Ubuntu 22.04、Robot Operating System 2（ROS 2，机器人操作系统第二代）Humble，按纯 CPU 运行。WSL2（Windows Subsystem for Linux 2，适用于 Linux 的 Windows 子系统）或 Docker 可用于回放。Windows 部署入口为：

```powershell
Copy-Item .env.example .env -ErrorAction SilentlyContinue
powershell -ExecutionPolicy Bypass -File scripts/deploy.ps1
```

脚本依次检查 A（已配置的密钥 SSH）、B（有 Humble 的 Ubuntu-22.04 WSL）、C（Docker 或 Windows 离线测试），写入 `evidence/private/deployment.txt`。A 使用已验证的 SSH 主机公钥，把当前 Git 提交放入新的远程目录，构建并回传只读接口核查结果。SSH 主机、用户、密钥路径用 .env 或环境变量传递。不会向截图中的地址自动连接。B 完成回放后可在 SSH 可用时重跑 A。ROS 依赖和 Python venv 需预装。

Ubuntu 安装基础环境后：

```bash
sudo apt-get update
sudo apt-get install python3-venv python3-colcon-common-extensions ros-humble-robot-state-publisher \
  ros-humble-sensor-msgs-py ros-humble-tf2-ros-py ros-humble-tf2-tools ros-humble-rviz2 ros-humble-rosbag2
cp -n .env.example .env
bash scripts/build.sh
bash scripts/start.sh demo rviz:=true
```

在运行主机访问 `http://127.0.0.1:8765`。同一局域网的开发机可用已配置的 SSH 做本地端口转发。远程协助沿用官方 App。Docker 合成版本可用下列命令构建；在 Linux 上使用 host 网络使宿主能访问容器的本机面板。

```bash
docker build --target demo -t elf3-map:humble .
docker run --rm -it --network host -v "$PWD/models:/ws/models" -v "$PWD/runs:/ws/runs" elf3-map:humble
```

## 真机核查与一键启动

1. 每次连接从 App 核实设备、局域网与 ROS_DOMAIN_ID（ROS 通信域号）。App 常用域为 22；手柄按 `(编号 + 201) % 202 + 31`，编号 112 对应 142。雷达专用以太网与 App 的无线局域网可使用不同网段。核对 `MID360s_config.json` 的 `host_net_info[].host_ip` 和 `lidar_configs[].ip`。配置只写本地 .env。
2. 在机器人上执行 `bash scripts/inventory.sh`，检查实际话题、类型、坐标、频率、TF（Transform，坐标变换）树。整理 [接口表](docs/environment.md)。官方机身 IMU（Inertial Measurement Unit，惯性测量单元）文档给出的候选为 /hardware/imu_data，实际接收后再启用。电池和关节消息若为自定义类型，需要使用现场定义适配为 BatteryState、JointState。31 轴位置、速度、扭矩需同名对应。关节温度保留作诊断。
3. 在 .env 填 `ELF3_MODEL`、实际话题和厂商工作区的 `ELF3_VENDOR_SETUP`。使用已在运行的传感器节点。主链路依赖 point_lio、livox_ros_driver2，在线探索依赖 explore_lite、Nav2 规划器及生命周期管理器。如果这些包缺失，可在隔离工作区准备依赖：

```bash
sudo apt-get install git cmake build-essential python3-dev libapr1-dev libgoogle-glog-dev ros-humble-pcl-ros \
  ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-ament-cmake-auto
bash scripts/live_deps.sh
```

4. 开始前用官方 App/手柄将头部雷达竖直向下并保持机身稳定。现场测出地图系地面高度 `ground_z`、踝轴到地面距离 `ankle_ground_offset` 和有效接触扭矩 `support_torque`。启动下列模式之一。D435i 的 `sensor_frame` 应为与输入点的 xyz 轴一致、在私有 URDF 树内的光学坐标系；使用 .env 指定实际深度点云话题。

```bash
bash scripts/start.sh lidar rviz:=true
bash scripts/start.sh depth sensor_frame:=d435i_link rviz:=true
```

首次联调可加 `planner:=local`。默认锁颈，实验动态补偿使用 `dynamic_neck:=true`。默认台阶阈值 `max_step:=0.05` 米。SOC（State of Charge，荷电状态）阈值 `min_soc:=0.25`，温度默认 0～45 °C，可用 low_temperature、high_temperature 配置。D435i 的量程、视场和几何配准精度低于主方案，尤其需要验证姿态、尺度和走廊退化。

## 接管、急停、保存与停止

面板可请求人工接管、软件急停、复位和保存。人工接管交还自动输出，使用官方 App/手柄接续控制。软件急停锁存；复位后仍须手动选择恢复探索。现场确认速度输入的看门狗、遥控优先仲裁和两路心跳后，只有 `enable_cmd_vel:=true` 与 `ELF3_ALLOW_MOTION=1` 同时成立才创建真实输出。运行状态与自动控制权必须持续有效，空缺时闭锁。回放测试显式使用模拟时钟与隔离域，demo 模式始终关闭真实输出。

```bash
source scripts/env.sh
ros2 service call /elf3_map/manual std_srvs/srv/Trigger '{}'
ros2 service call /elf3_map/estop std_srvs/srv/Trigger '{}'
ros2 service call /elf3_map/save_map std_srvs/srv/Trigger '{}'
```

结束本栈在启动终端按 Ctrl+C。机器人本体由官方 App/手柄的“停止机器人”操作。日志导出前先在 .env 指定可读的 ELF3_SYSTEM_LOG，运行 `source scripts/env.sh && python3 scripts/export_logs.py`。导出 UTC 时间和事件分类，任意正文、地址、凭据和主机名留在本机。原始 inventory 仅在 evidence/private。

## 验证与性能

```bash
bash scripts/replay_test.sh
bash scripts/replay_test.sh --lidar --mapping-only --rate 0.09  # 使用厂商消息与 Point-LIO 验证静止雷达台架
bash scripts/replay_test.sh --planner nav2  # 需要 explore_lite 和 Nav2 规划依赖
bash scripts/bag.sh record
bash scripts/bag.sh play runs/实际包目录
bash scripts/field_benchmark.sh
```

回放实际数据时先启动对应模式并加 `use_sim_time:=true`；录制/播放只包含传感器与 TF 白名单。回放测试自行生成 18 s 的 rosbag2，启动正常节点、播放时钟并检查位姿、地图、路径、物理速度发布者数量和急停锁存。本次已验证的深度回放包在 `runs/verified-replay/sensor-bag`，软件急停的 HTTP 和 ROS 服务入口共用同一联锁状态。现场没有底层启动状态或自动租约适配器时，请保留 dry-run。

| 检查 | 本次结果与记录 |
|---|---|
| 构建与回放 | Ubuntu 22.04 Docker 的 Humble 构建通过，9 项自动化测试通过。移动深度相机回放输出平面位姿约 (0.340, 0.080) m，路径有 2 个顶点，物理速度发布者为 0。[构建](evidence/colcon-linux.log) · [Ubuntu 回放](evidence/rosbag-linux.json) · [Windows 回放](evidence/rosbag-smoke.json) |
| 厂商 Point-LIO | Ubuntu 容器加载官方 v261208 amd64 二进制与 Livox 消息。静止雷达包回放中测得连续位姿、合图及 3,292 个显示点。该次观测未形成可通行路径。软件急停锁存、恢复被拦截、复位回人工接管，物理速度发布者为 0。[雷达回放](evidence/rosbag-lidar.json) |
| 雷达回放性能 | QEMU 软件模拟处理器、0.09 倍速回放，24.34 s 窗口内接收 8 帧里程计。按首末消息的墙钟间隔为 0.335 Hz，按消息时间为 3.684 Hz。Point-LIO 约占 98.5% 单核、40.3 MiB；地图按消息时间为 2.632 Hz。[原始采样](evidence/lidar-runtime.json) |
| 完整边界规划 | 移动深度相机包中，explore_lite 选取边界，Nav2 返回 26 个顶点，通行校验与平滑后输出 2 个。另一轮 0.15 倍速回放中，已校验路径按消息时间约 4 Hz；候选路径话题会重复发布同一路线。[规划日志](evidence/nav2-planner.log) · [验收](evidence/rosbag-nav2.json) · [测频](evidence/nav2-runtime.json) |
| 雷达与 Nav2 同时启动 | 同一静止包用完整栈回放，规划器激活，建图与联锁验收通过，路径为空。两轮静止回放在各自验收时刻的 X 坐标分别为 −0.030 m 和 +0.112 m，相差约 0.14 m，尚须用带地面真值的轨迹评估定位精度。本轮 Nav2 规划服务约 7.7% 单核、36.7 MiB。[回放](evidence/rosbag-lidar-nav2.json) · [各进程资源](evidence/lidar-nav2-runtime.json) |
| 三维配准 | 五个带已知姿态的合成视角，验证 0.16 m、0.32 m 高度及地图导出；耗时、误差与输入规模见 [基准](evidence/benchmark.json) |
| 人体滤除 | 官方模型三个关节姿态，每姿态 7,040 个机器人表面点，均被剔除。每姿态另有 12,500 个环境点，特意贴近脚底与手侧，误删率 1.63%～2.06%；[标注统计](evidence/self-filter.json) |
| 端到端频率 | Windows 原生 Humble、Ryzen 9 7945HX、无独显算法计算，15 s 合成深度流。滤后 5.00 Hz、地图 3.86 Hz、路径 3.84 Hz；合图节点约 12.1% 单核、111.2 MiB 常驻内存。[进程与话题记录](evidence/ros-runtime.json) |
| 浏览器 | 本机浏览器实测约 2.72 次重绘/秒，画面显示 4,020 个点。[浏览器记录](evidence/web-runtime.json) |
| 尚待实机 | i7-1370P 上 Point-LIO 输出频率、完整 Nav2 边界任务、负载下最坏时延、同步/颈部外参、实景自体误删率、续航及人工接管制动距离 |

对照 [算法与坐标系](docs/algorithm.md)、[默认决策与推翻条件](docs/decisions.md) 和 [进度记录](docs/progress.md)。目前保守地要求足底和上方净空观测，开阔无顶棚、稀疏回波或未知区域会无路可走。俯视图里的路径仅表示已观测的几何可行性。实机地图精度、走楼梯能力和机器人速度接口仍需独立验收。

本机已保留两个可直接回放的包。移动深度相机在 `runs/verified-replay/sensor-bag`。静止雷达在 `runs/verified-lidar/sensor-bag`，含 176 帧扫描与 3,600 条雷达 IMU 消息。可用 `bash scripts/replay_test.sh --lidar --mapping-only --rate 0.09 --bag runs/verified-lidar/sensor-bag` 复用已验收的雷达输入。两个数据包都可由脚本重新生成。在 Windows 原生 Humble 下，SQLite 录包插件遇到中文路径可能无法打开数据包，可用仅含 ASCII 字符的替代盘符传入 `--bag` 和 `ELF3_TEST_OUTPUT`。Ubuntu 容器直接使用挂载路径。

## 参考来源

[官方下载目录](https://download.bxirobotics.com/%E6%8E%A7%E5%88%B6APP/Android) · [BXI Control 使用指南](https://wiki.bxirobotics.com/software/app_guide_v2/) · [机体 IMU 接口](https://wiki.bxirobotics.com/elf3/developer/bxi_imu/) · [关节与域号](https://wiki.bxirobotics.com/elf3/developer/overview/) · [厂商导航](https://github.com/bxirobotics/bxi_nav) · [官方 URDF](https://github.com/bxirobotics/bxi_controller_ros2/tree/9e6b996fb7bfa16ef068b830cb3549a2e09aa437/resources) · [用户给出的参考视频](https://v.douyin.com/nfYvBmK-UFI/)
