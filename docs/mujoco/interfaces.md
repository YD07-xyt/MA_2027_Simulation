# ma_mujoco_sim 接口

> 本文记录原固定装配与净空试验。当前默认活动哨兵的接口、参数和评估步骤见 [MA27 活动哨兵](sentry.md)。复现旧模型时指定 `robot:=fixed`。

节点名 `/ma_mujoco_sim`，入口 `simulation.launch.py`。启动示例见[快速开始](../../README.md)。

| 启动参数 | 默认值 | 范围 |
|---|---|---|
| `world` | `RMUL2027` | `RMUL2027`、`RMUC2027`、`test_terrain` 使用 MA27 固定装配；`clearance_fixture` 在 RMUL 场地加载独立的合成升降模型 |
| `map_scan` | `false` | 仅两张比赛地图支持。开启时构建静态 Embree 索引，有订阅者时执行批量射线查询 |
| `mid360` | `false` | 仅两张比赛地图支持。与平面扫描共用静态 Embree 索引，独立于 `map_scan` |
| `appearance` | `auto` | `original` 为 A 版，`cad` 为排除疑似辅助体的 B 版，`realistic` 为 B 版材质预设。`auto` 根据 `exclude_cad_ring` 选择 A 或 B。`clearance_fixture` 仅接受 `auto` 或 `original`，显示独立试验车 |
| `exclude_cad_ring` | `false` | 兼容旧命令。为 `true` 时 `auto` 选择 `cad`，与 `original` 冲突。B 版从显示、碰撞和雷达自遮挡中排除[疑似辅助体](ma27-ring-ab.jpg) |
| `headless` | `false` | `true` 跳过窗口初始化。`realistic` 在无窗口模式下直接加载 `cad`，节省显示网格和贴图开销 |

## 话题

频率均按仿真时间计算。下游节点使用 `use_sim_time:=true`。仿真节点以自身的 MuJoCo 时间为准。

| 话题 | 消息类型 | 方向、频率和语义 |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 输入，深度 1。`base_link` 系，X 前、Y 左，正 Z 逆时针。建议 20 Hz |
| `/sim/extension_target` | `std_msgs/msg/Float64` | 仅 `clearance_fixture` 输入，目标行程比例，限制在 0（收拢）至 1（展开），忽略非有限值。一次指令持续生效，直到新指令、按 `T` 或重置 |
| `/sim/extension_m` | `std_msgs/msg/Float64` | 仅 `clearance_fixture` 输出 100 Hz，实际升降行程，单位 m。受阻时可能达不到目标 |
| `/tf` | `tf2_msgs/msg/TFMessage` | 输出 200 Hz，`base_link` 到 `imu_frame` 和 `livox_frame` 的动态变换，与 IMU 同时间戳。`map` 到 `base_link` 留给定位节点 |
| `/clock` | `rosgraph_msgs/msg/Clock` | 输出 500 Hz，仿真时间 |
| `/livox/imu` | `sensor_msgs/msg/Imu` | 输出 200 Hz，SensorDataQoS（best effort），`imu_frame`，加速度计比力 m/s²、角速度 rad/s，未提供姿态 |
| `/livox/lidar` | `livox_ros_driver2/msg/CustomMsg` | `mid360:=true` 时输出 10 Hz，Reliable 深度 5，`livox_frame`，帧起点 `timebase` 和逐点 `offset_time` 单位均为 ns |
| `/livox/points` | `sensor_msgs/msg/PointCloud2` | `mid360:=true` 且有订阅者时输出同帧点云，Best Effort。每点 26 字节，`x y z intensity` 为 float32，`tag line` 为 uint8，`timestamp` 为 float64 绝对仿真纳秒 |
| `/sim/map_scan` | `sensor_msgs/msg/LaserScan` | 可选输出 10 Hz，SensorDataQoS，`imu_frame` 局部 XY 平面，−180° 起每 0.5° 一束，共 720 束，量程 40 m；未命中为 `+inf` |
| `/sim/ground_truth/odom` | `nav_msgs/msg/Odometry` | 输出 100 Hz，位姿在 `map` 系，速度在 `base_link` 系 |
| `/sim/ground_truth/path` | `nav_msgs/msg/Path` | 输出 10 Hz，`map` 系，最多保留最近 600 个采样点 |

`base_link` 原点固定在底盘上，车头初始沿 +X。RMUL 和坡道场景出生位置为 `(1.25, 6.75, 0.135)` m，RMUC 使用 `spawn` 关键帧 `(3.21, 9.6, 0.31)` m。落稳后 RMUL、RMUC 的 `base_link` 高度分别约为 0.133 和 0.298 m。IMU 输出含升降运动的理想比力，无噪声或偏置模型。平面扫描使用同一时刻的位姿，仅查询静态地图，供地图检查。

平移速度按向量长度限制到 2 m/s，偏航角速度限制到 ±4 rad/s。忽略未使用的 Twist 分量。有效分量出现非有限值，或 0.2 s 仿真时间未收到新指令，目标速度归零；实际速度由物理制动过程决定。

## Mid360 采样约定

**MA27**：原始 URDF 没有光心或 IMU 坐标系。[虚拟传感器](../../src/ma_mujoco_sim/models/robots/ma27/navigation_sites.xml)沿用最初的 `(0, 0, 0.1)` m 共址假设，与 `base_link` 同向。传感器没有额外外观或碰撞体。`/livox/imu` 保持 SI 单位。使用 LIO 前需确认接收侧 IMU 单位和外参。

**仅 `clearance_fixture`**：设实际行程为 `s`（米）。`livox_frame` 与 `imu_frame` 相对 `base_link` 的位置分别为 `(0.115, 0, 0.085+s)` 和 `(0.115, 0, 0.062+s)` m，均与底盘同向。

[采样实现](../../src/ma_mujoco_sim/src/mid360.cpp)每个 1 ms 物理步查询 200 条射线，取连续两次光心位姿做平移线性插值、四元数同半球归一化插值。每 5 µs 发一束，100 ms 发射 20,000 束。距离在 0.1–40 m 的回波按采样顺序写入，丢弃无回波；不补零点。点坐标是采样当时的传感器坐标，保留运动畸变。`header.stamp` 与 `timebase` 均指帧起点，首个有效点可能有非零偏移。暂停冻结采样，重置清空半帧并从第 0 束重新开始。

扫描表来自本地 `3rd/livox_gz_sim/scan_patterns/mid360.csv`。第一列是序号，后两列为方位角和天顶角。`python3 tools/pack_mid360.py` 可从原表重建随包分发的 80 万束角度表（4 秒循环，16 位整圈量化，最大角量化误差约 0.00275°）。来源和许可见 [patterns](../../src/ma_mujoco_sim/patterns)；[消息定义](../../src/livox_ros_driver2/msg)取自 Livox ROS Driver 2。`line` 按序号模 4，`tag=0`，反射率固定为 100。MA27 使用固定装配的原始显示网格计算自遮挡，合成试验使用托盘和舱体。先于地图命中的车身遮挡会删除该束地图回波，不输出车身点。尚未模拟表面反射、随机噪声和其他移动物体。

## 服务

均为 `std_srvs/srv/Empty`。

| 名称 | 行为 |
|---|---|
| `/sim/pause` | 清空速度目标，保留升降目标，冻结物理和周期发布；暂停期间丢弃速度和升降指令 |
| `/sim/resume` | 继续步进，保留暂停前的实际动量，等待新的速度指令 |
| `/sim/reset` | 将时间重置为 0，恢复出生位姿和收拢状态，清空指令和轨迹，立即发布初始状态；保留原先的暂停状态 |

重置会造成时间回跳；使用时间缓存的下游程序需要在回跳时清理历史状态。重置后轨迹只含出生点。

[设计原因](design.md) · [验证方法](validation.md)
