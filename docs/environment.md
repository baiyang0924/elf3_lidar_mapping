# 环境与接口表

2026-12-09 选择路径 C。开发机为 Windows、AMD Ryzen 9 7945HX。当前进程未配置 SSH 主机、用户名和密钥。系统 wsl 未列出发行版，未发现 Docker 命令。截图的网关端口属于应用，不能据此推断 SSH、话题名或消息类型。此表为接线合同，真机频率、时钟和固件字段均待采样。

| 来源 / 话题 | 消息类型 | 频率 | 坐标系 | 用途 |
|---|---|---|---|---|
| /livox/lidar | livox_ros_driver2/msg/CustomMsg | 待测 | 驱动 header，须标定到 mid360_link | 保留 offset_time、line、tag 的主点云 |
| /livox/imu | sensor_msgs/msg/Imu | 待测 | 雷达内置 IMU | Point-LIO 主惯导 |
| ELF3_JOINT_TOPIC | sensor_msgs/msg/JointState 或现场适配 | 待测 | URDF 的关节名 | 位置驱动姿态，扭矩辅助确认支撑，速度辅助静止判定 |
| ELF3_BODY_IMU | sensor_msgs/msg/Imu 或现场适配 | 截图 19 Hz，话题待测 | 机身 IMU | 静止、重力、振动校验 |
| ELF3_BATTERY | sensor_msgs/msg/BatteryState 或现场适配 | 待测 | 无 | SOC 取 0～1，电压、电流、温度 |
| 关节温度、系统日志 | 厂商接口待查 | 待测 | 关节 / 系统时钟 | 诊断、脱敏导出 |
| ELF3_STARTED、ELF3_AUTO_LEASE | 适配后的 std_msgs/msg/Bool 心跳 | 待测 | 无 | 已启动、自动控制权，未知时闭锁 |
| ELF3_DEPTH_TOPIC | sensor_msgs/msg/PointCloud2 | 待测 | 相机光学系 | 无雷达时使用深度配准 |
| /tf、/tf_static | tf2_msgs/msg/TFMessage | 待测 | URDF | 时间戳对齐外参 |

现场运行 `bash scripts/inventory.sh` 会追加探测表。频率是本订阅端观察值。机体 IMU 与 Livox 的加速度单位分别核对。历史网卡配置和截图 IP 均未用于连接。

官方安装包目录在 2026-12-09 返回 `BXI_Control_v261209.apk`（160487321 字节）及同名 .sha256。功能参考官方指南和用户截图，接口依据固定提交源码与现场 ROS 图。[官方下载](https://download.bxirobotics.com/%E6%8E%A7%E5%88%B6APP/Android) · [官方指南](https://wiki.bxirobotics.com/software/app_guide_v2/)
