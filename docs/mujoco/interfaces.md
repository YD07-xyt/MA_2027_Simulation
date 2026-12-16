# ma_mujoco_sim 接口

节点名 `/ma_mujoco_sim`，入口 `simulation.launch.py`。启动示例见[快速开始](../../README.md)。

| 启动参数 | 默认值 | 范围 |
|---|---|---|
| `world` | `RMUL2027` | `RMUL2027`：3V3 场地；`RMUC2027`：超级对抗赛场地；`test_terrain`：长 2 m、升高 0.4 m 的测试坡和平台 |
| `map_scan` | `false` | 仅两张比赛地图支持。开启时构建静态 Embree 索引，有订阅者时执行批量射线查询 |
| `headless` | `false` | `true` 跳过窗口初始化，保留相同物理和 ROS 接口 |

## 话题

频率均按仿真时间计算。下游节点使用 `use_sim_time:=true`。仿真节点以自身的 MuJoCo 时间为准。

| 话题 | 消息类型 | 方向、频率和语义 |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 输入，深度 1。`base_link` 系，X 前、Y 左，正 Z 逆时针。建议 20 Hz |
| `/clock` | `rosgraph_msgs/msg/Clock` | 输出 500 Hz，仿真时间 |
| `/livox/imu` | `sensor_msgs/msg/Imu` | 输出 200 Hz，SensorDataQoS（best effort），`imu_frame`，加速度计比力 m/s²、角速度 rad/s，未提供姿态 |
| `/sim/map_scan` | `sensor_msgs/msg/LaserScan` | 可选输出 10 Hz，SensorDataQoS，`imu_frame` 局部 XY 平面，−180° 起每 0.5° 一束，共 720 束，量程 40 m；未命中为 `+inf` |
| `/sim/ground_truth/odom` | `nav_msgs/msg/Odometry` | 输出 100 Hz，位姿在 `map` 系，速度在 `base_link` 系 |
| `/sim/ground_truth/path` | `nav_msgs/msg/Path` | 输出 10 Hz，`map` 系，最多保留最近 600 个采样点 |

`base_link` 原点在质心，车头初始沿 +X。RMUL 和坡道场景出生位置为 `(1.25, 6.75, 0.135)` m，RMUC 使用 `spawn` 关键帧 `(3.21, 9.6, 0.31)` m。落稳后 RMUL、RMUC 质心 Z 分别约为 0.133 和 0.298 m。`imu_frame` 与车体同向，偏移 `(0, 0, 0.1)` m。当前节点不广播 TF。IMU 使用理想值，无噪声或偏置模型。平面扫描使用同一时刻的位姿，供地图检查，不模拟 Mid360 非重复扫描或逐点运动畸变。

平移速度按向量长度限制到 2 m/s，偏航角速度限制到 ±4 rad/s。忽略未使用的 Twist 分量。有效分量出现非有限值，或 0.2 s 仿真时间未收到新指令，目标速度归零；实际速度由物理制动过程决定。

## 服务

均为 `std_srvs/srv/Empty`。

| 名称 | 行为 |
|---|---|
| `/sim/pause` | 清空速度目标，冻结物理和周期发布，继续处理服务和窗口；暂停期间接收的速度指令被丢弃 |
| `/sim/resume` | 继续步进，保留暂停前的实际动量，等待新的速度指令 |
| `/sim/reset` | 将时间重置为 0，恢复出生位姿，清空指令和轨迹，立即发布初始状态；保留原先的暂停状态 |

重置会造成时间回跳；使用时间缓存的下游程序需要在回跳时清理历史状态。重置后轨迹只含出生点。

[设计原因](design.md) · [验证方法](validation.md)
