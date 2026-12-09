# 算法、话题和坐标系

Robot Operating System 2（ROS 2，机器人操作系统第二代）用于数据通信。Unified Robot Description Format（URDF，统一机器人描述格式）描述连杆几何与关节轴。Transform Library 2（tf2，坐标变换库）按扫描时刻提供连杆位姿。以下频率见随仓库的实测记录。

## 感知链路

1. 私有 robot_state_publisher 接收命名完整、有时间戳的 JointState。关节位置驱动 URDF。位姿链从 torso_link 经过颈部到 mid360_link。官方 head1 模型使用 head_z_joint、head_y_joint；启动时也识别 neck_z_joint、neck_y_joint。驱动输出名、模型名和轴向必须现场对应。
2. 首先剔除距传感器 0.12 m 内回波。按每个连杆的 collision（缺失时使用 visual）及几何局部原点建立包围盒，默认外扩 0.018 m。以扫描时间查 TF，转换至躯干后在各连杆局部系执行 CropBox。缺少变换则短暂等待，超时丢帧。每次录包保留未裁剪输入，便于检查近墙面误删。
3. 主链路使用 Livox CustomMsg。过滤只改变 points 和 point_num，保留原来的 timebase、offset_time、tag、line、reflectivity 和雷达坐标。未锁定颈部时，实验开关 dynamic_neck:=true 以 5 ms 时间片更新各连杆位姿，仍由头部刚性传感器组进行 LiDAR-Inertial Odometry（LIO，激光惯性里程计）。把动态躯干点云配上原始雷达 IMU 会破坏刚性假设。躯干点云用于人体剔除和显示；躯干位姿在 LIO 后按同一时刻外参补偿。未补偿时间片内运动、TF 延迟偏差或弹性形变，现场扫头回环验证前保持默认锁颈。
4. Point-LIO 使用固定版本厂商 mid360.yaml 的雷达/惯导参数，启动时覆盖输入、TF 广播与自动 PCD 写盘，复用现场运行的驱动。驱动内置惯导单位沿用经现场核实的配置。机体 IMU 单位为 m/s²、rad/s，只做静止、振动和重力方向校验。当静止持续 2 s 且关节速度满足阈值，生成关键帧并保存一次。高振动暂停接纳扫描。传感器缺失时仍可诊断，只要联锁信息缺失就不会放行运动。
5. 上游 cloud_registered.header.frame_id 为 map。aft_mapped_to_init 表示世界到雷达内置 IMU 的位姿，即便上游将 child_frame_id 命名为 odom。用最近的 60 ms 内里程计、标定的 IMU←雷达以及扫描时刻的雷达←躯干求出躯干位姿。将世界点云还原为该局部子图，配准后在私有 TF 发布 elf3_world → torso_link。厂商图和本项目图不会争用同一个 TF 广播者。
6. 深度相机模式使用已标定的相机光学系和同一自体滤波，使用上一位姿作为下一帧几何配准初值。它需要充分重叠且有三维结构的场景，第一帧定义原点，需确认重力及地面高度。弱纹理平面、快速转头、太阳光、距离和视场都会限制精度与覆盖范围。此分支无激光惯性约束。

## 配准与导出

Generalized Iterative Closest Point（GICP，广义迭代最近点）使用 small_gicp 1.0.0 的 CPU 双线程实现。每帧体素边长 0.06 m，在预估位姿附近选择目标子图。检验收敛、0.16 m 内的重叠点比例（至少 55%）、相对平移（不超过 0.45 m）和旋转（不超过 0.35 rad）。拒绝的帧不修改地图。重复几何仍可能产生高重叠的错误解。默认最多 80 万点，满额提示分段。保留高度的二进制 Point Cloud Data（PCD，点云数据）和 Portable Graymap（PGM，灰度栅格）写入临时目录后整体改名，同目录 YAML 记录分辨率与原点，JSON 记录任务时长和电量。

## 探索与控制

实机默认由 explore_lite 向本项目私有 NavigateToPose 动作发送边界目标。桥接器将目标退到有支撑的已知区域，调用 Navigation2（Nav2，导航框架）的 ComputePathToPose 生成候选路径。启动文件只加载 Nav2 规划器和其生命周期管理节点。合成场景可在 planner:=local 下通过 SciPy 连通分量、距离变换与稀疏图最短路径完成回放，不依赖 Nav2。

地形分辨率为 0.12 m。0.33 m 半径的支撑范围覆盖双脚和两侧余量，形态学腐蚀要求整个范围有地面点、地面高差不超过 0.05 m，且不存在 1.55 m 净高内的障碍。净高上方须有观测证据，稀疏场景可能拒绝前进。足端当前支撑用踝/膝实测扭矩和对应足端 TF 到地面的距离交叉检查；它是接触代理量，不能替代足底力传感器。固定地面高度限制为单层平地，三维地图仍保留台阶。平滑会逐段复查安全栅格，以最远可见折点缩短路径。最终速度上限为 0.12 m/s、0.32 rad/s。

独立操作节点以 20 Hz 检查电池、启动状态、自动控制权、姿态、当前支撑、路径、定位与候选速度的有效期。初始人工接管。恢复探索需显式操作。急停锁存，复位后仍处于人工接管。失去外部控制权或官方启动态会回到人工接管。已有自动输出转为禁止时发送一次零速并交还输出。进程被强杀、通信中断的最终停车依赖现场控制器的速度租约和遥控优先仲裁，接入前需在台架上确认。面板是本栈软件停止，机器人本体的启停和硬件急停仍由官方通道负责。

## 接线合同

| 私有话题（前缀 /elf3_map） | 消息 | 方向与坐标 |
|---|---|---|
| lidar_filtered | livox_ros_driver2/CustomMsg | 自体滤波 → Point-LIO，原雷达系 |
| raw_body、filtered_body | sensor_msgs/PointCloud2 | 滤前/后，torso_link |
| aft_mapped_to_init、cloud_registered | nav_msgs/Odometry、sensor_msgs/PointCloud2 | Point-LIO → 合图，上游 map |
| map_points、grid、pose、path_checked | PointCloud2、OccupancyGrid、PoseStamped、Path | 操作端、规划器，elf3_world |
| candidate_path、candidate | nav_msgs/Path、geometry_msgs/TwistStamped | 外部候选路径、内部有时效候选速度 |
| tf、tf_static、robot_description | TFMessage、String | 本栈独立模型叠加 |
| estop、manual、reset、resume、save_map | std_srvs/srv/Trigger | 急停、接管、复位、恢复、保存 |

状态话题、QoS（Quality of Service，服务质量）、坐标系和测频入口见 [环境与接口](environment.md)。

## 时延与验证口径

官方 v261208 包支持配置 `publish.world_frame`，项目实例指定为 `map`。每条配准点云与最近里程计的时间差上限为 60 ms。雷达合图和状态显示可接收 2 s 内的历史扫描，候选速度和执行端位姿仍要求测量时间在 0.5 s 内。面板的更新时间按 ROS 测量时钟计算。导航桥用实际观测的起点和同一时间戳请求路径，随后由合图节点逐段检查地形。

合成雷达台架使用 10 Hz 的逐点带时标扫描与 200 Hz 的内置 IMU 输入。覆盖、物体材质与噪声模型均简化。静止雷达验收要求至少两个位姿的时间戳相隔 3 s，有地图、物理速度发布者为 0，并验证软件急停顺序。通行路径由独立的移动深度包与实际 Nav2 规划器验收。按包内时间计算的频率和仿真主机墙钟测得的频率见各自记录。
