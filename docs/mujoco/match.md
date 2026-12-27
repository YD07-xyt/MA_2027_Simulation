# RMUC 2027 地面对抗与哨兵决策

训练环境采用仓库现有的 MuJoCo 3.3.7 和 ROS 2 Humble。比赛模式仅开启 RMUC2027。红蓝双方各有 7 号自动哨兵、3 号和 4 号步兵。沿用同一套 MA27 网格、全向轮和接触求解，角色属性、补给、姿态、裁判编号按兵种区分。重装未上场。

## 启动

先按 [README](../../README.md) 安装依赖。在仓库根目录使用 Zsh 执行以下命令，新消息与可执行文件需要重新构建。

```bash
source /opt/ros/humble/setup.zsh
colcon build --packages-up-to ma_mujoco_sim --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.zsh
ros2 launch ma_mujoco_sim match.launch.py nav_robot:=red1 profile:=true
```

默认沿用系统显卡。查看启动日志的 `OpenGL renderer` 确认实际选卡。启动时加 `fullscreen:=true` 可直接全屏，运行中按 **F11** 或 **Alt+Enter** 切换。若窗口黑屏或帧率低，请参考[显示路径与性能对照](sentry.md#窗口黑屏或帧率低)。

将 `nav_robot` 改为 `blue1` 可换边。原有 `headless`、`mid360`、`nvidia` 参数可用。窗口右上角显示双方比赛数据，N 切换车号、装置标记和卡区圆盘，F 跟随，H 切换按键帮助，M 接管底盘。圆盘红蓝表示阵地控制方，黄色表示争夺，绿色表示补给区。圆盘和命中示意线只在观察窗口显示，不参与物理碰撞和雷达测距。红蓝控制度和伤害均按红在前、蓝在后排列。按 M 时外部速度指令被忽略，策略的姿态与目标通道仍独立工作。

| 车名 | 裁判角色 | 默认训练任务 |
|---|---|---|
| red1、blue1 | S7 自动哨兵 | 选中车接收决策和导航，另一方按路线守卫 |
| red2、blue2 | I3 一级步兵 | 本方低地巡逻与补给 |
| red3、blue3 | I4 一级步兵 | 从高地前置点出发，向对侧前哨阵地移动 |

## 策略与导航分开接入

[示例程序](../../src/ma_mujoco_sim/scripts/match_demo.py) 在两个进程中运行。决策节点依据本车位置、阵地、血量、弹药和带时间戳的雷达目标选择前进、拦截、防守或补给，忽略超过 0.7 秒的雷达帧。导航节点按本车里程计更新速度，无须等下一次决策。示例使用本方低地的预设路网和本车真值定位，适合验证接口与抢占，未覆盖全场地形和动态绕障。两节点均不订阅敌方真值里程计。

| 需要替换的部分 | 追加启动参数 | 外部节点需要做什么 |
|---|---|---|
| 自己的决策 | `decision:=false` | 订阅裁判、雷达与本车定位。发送带仿真时间戳的 map 目标及独立的姿态、目标指令。保留示例导航时，以至少 5 Hz 刷新目标，0.5 秒无更新会制动 |
| 自己的导航 | `navigator:=false` | 接收 `/match/goal`，向 `/cmd_vel` 发送 Twist。相同目标只刷新心跳，目标变化时才更新规划。使用 Nav2 时自行连接 NavigateToPose、定位、TF 和规划器 |
| 自己的两个节点 | `demo:=false` | 两个示例进程均关闭，外部独占导航与比赛决策。哨兵默认 hold，其余车仍按场景运行 |

启用示例导航时 `/cmd_vel` 平移采用 world 系。关闭后按 [sentry.yaml](../../src/ma_mujoco_sim/config/sentry.yaml) 的 `chassis.velocity_frame` 解释，默认 big_yaw_link。导航栈发车体速度时请使用 `base_link`。外部节点设 `use_sim_time:=true`，速度建议 20 Hz，原有 0.2 秒超时制动保留。若使用自己的定位，可重映射示例中的本车里程计。示例不会向 TF 写入 map 到 base_link。

## 数据接口

消息定义在 [msg](../../src/ma_mujoco_sim/msg)。裁判与赛场雷达用 ROS 2 类型化消息模拟，未封装为官方串口帧。雷达与大 yaw 上的 Mid-360 是两路独立数据源。所有时间为仿真时间，距离为米，角速度为 rad/s。

| 话题 | 消息 | 行为 |
|---|---|---|
| /match/referee | ma_mujoco_sim/msg/Referee | 10 Hz。阶段、倒计时、剩余秒数、胜负、双方控制度和伤害，六车及四个装置状态，己方补给点和阵地卡坐标。敌方资源、姿态、目标留空或置零，不提供敌车位置 |
| /match/radar | ma_mujoco_sim/msg/Radar | 5 Hz。接收车、采样时刻、敌方存活目标的 map 平面坐标、标记进度和易伤。空数组表示无检测。Z 固定为 0 |
| /match/events | ma_mujoco_sim/msg/MatchEvent | 开局、命中、战亡、复活、临时与完全控制、装置击毁、重建、护甲展开及结算。hit 为修正后单发伤害，累计伤害按实际可扣血量封顶 |
| /match/order | ma_mujoco_sim/msg/SentryOrder | target 可选 hold、auto、敌车名或归属敌方的装置名。stance 可选 move、attack、defend。空字段保持原值，非法目标或姿态冷却中的换姿指令整条拒绝。成功的目标指令保持到更改、战亡或复位 |
| /match/goal | geometry_msgs/msg/PoseStamped | 决策发给导航的 map 目标。示例只取 XY |
| /match/decision | std_msgs/msg/String | 示例决策的当前意图 |
| /cmd_vel | geometry_msgs/msg/Twist | 只控制选定的哨兵，战亡、倒计时、暂停、结束期间不接受运动 |
| /sim/robots/车名/cmd_vel | geometry_msgs/msg/Twist | 只对其余五车开放，世界系速度，最后一条命令 0.25 秒后恢复巡逻 |
| /sim/robots/车名/odom | nav_msgs/msg/Odometry | 六车各自的真值，供评估与回放。决策算法应避免订阅对方真值 |

在第二终端加载工作区后，可分别执行下列命令。手动下发 order 前先关闭示例决策，避免下一周期被覆盖。

```bash
ros2 topic echo --once /match/referee
ros2 topic echo --once /match/radar
ros2 topic echo /match/events
ros2 topic pub --once /match/order ma_mujoco_sim/msg/SentryOrder "{target: blue3, stance: defend}"
ros2 topic pub -r 20 /sim/robots/blue2/cmd_vel geometry_msgs/msg/Twist "{linear: {x: -0.5}}"
ros2 service call /sim/pause std_srvs/srv/Empty '{}'
ros2 service call /sim/reset std_srvs/srv/Empty '{}'
ros2 service call /sim/resume std_srvs/srv/Empty '{}'
```

暂停时发送一次阶段状态，仿真时钟、复活和读条冻结。reset 同时清空计分、历史命令、标记、雷达延迟队列，恢复初始随机种子与出生位置，保持当前暂停状态。终局后不再结算或接受移动，继续发布最终状态，可 reset 重新开局。

## 规则与训练近似

依据 [RoboMaster 官方规则中心](https://bbs.robomaster.com/wiki/20204847/1969149) 的 RMUC 2027 比赛规则手册 V1.0.0 第 3、5、6 章。可对照[赛事介绍](https://www.robomaster.com/zh-CN/robo/rm)与 [Arena-1 控制点图解](https://rm-arena.github.io/Arena-1/guide/rules-2027)。参考 [Arena-1](https://github.com/RM-Arena/Arena-1) 将策略观测和场地裁判分开的思路，未引入其代码或资产。

- 训练倒计时 5 秒，正式计时 420 秒。基地 10000 HP、前哨站 1000 HP。基地被击毁提前结算，超时按控制度、累计伤害、机器人剩余血量依次比较，相同则平局。双方基地同一周期归零时用相同顺序判定。
- 每方有前哨与基地两处阵地，每处由两个卡区触发。完全控制的阵地被对手单独占据 5 秒后易手为临时控制。临时控制方离开后有反向读条。卡区保留约 2 秒，双方同时激活时暂停争夺。控制两处前哨每秒得 1 分，控制两处基地每秒得 3 分。
- 本方完全控制本方前哨阵地时基地免伤。前哨站被击毁会改变控制等级，转为完全控制时已毁前哨站按 500 HP 重建。敌方堡垒在 180 秒且控制对应前哨后开放，单车激活 10 秒展开基地护甲，中断进度保留 3 秒。装置名称表示地理位置，owner 表示装置当前所属，controlled_by 是阵地控制方。
- 自动哨兵 400 HP，一级功率优先步兵 150 HP。17 mm 每次基础伤害 20、热量增加 10，冷却按 10 Hz 结算。免费复活按比赛经过时间和后勤系数计算，在补给区或基地低于 4000 HP 时加快。复活恢复 10% 血量并进入虚弱，需到可用的基地、补给或前哨卡区解除。补给区基础回血为每秒 10%，己方完全控制的前哨卡区为其一半。
- 赛场雷达用带高斯误差和随机漏报的距离模型。0.8 m 和 1.6 m 为误差分界，连续准确或半准确时增量累积，错误或失联时衰减，进度限制在 0 到 150。敌方进度达到 100 和 120 分别提供 15% 和 20% 易伤，达到 100 后给出模拟定位坐标。传感器延迟以 100 ms 为一单位。
- 为测试决策而简化了若干机制。默认前置部署、卡区圆形边界与高度、步兵预配弹量、自动补弹、脱战时间、速率和命中概率均为训练设置。使用 MuJoCo 静态碰撞层判遮挡，按目标 ID、距离、热量和概率结算，不做装甲视觉瞄准、逐弹道或友车遮挡。闭合基地上装甲的命中概率减半。同步结算允许同周期互相击毁。姿态模拟 5 秒冷却、易伤、防御及热量倍率，未模拟强化与功率变化。未实现完整经济、等级、处罚、能量机关、所有地形增益、双倍易伤、阵营通信限制和官方通信协议。裁判消息和调试真值在同一 ROS 域，隔离依靠订阅约定。

配置见 [match.yaml](../../src/ma_mujoco_sim/config/match.yaml)，复制并用 `match_config:=/绝对路径/match.yaml` 加载。坐标为仓库 CAD 的 map 系。可改 `radar_loss: 1.0` 试验雷达失联，改 `bots_fire: false` 单独验证导航，或降低装置血量验证快速结算。重装后续扩展需要同步增加场景槽位、角色属性和装配机制。

## 目标机验收

```bash
colcon test --packages-select ma_mujoco_sim --event-handlers console_direct+
colcon test-result --verbose
python3 tools/check_match.py
python3 tools/check_match.py --nav-robot blue1
```

单元测试覆盖阵地争夺、基地保护、击毁重建、复活、雷达、堡垒和结算。短局脚本使用独立域和临时配置，关闭机器人自动火力与 Mid-360，检查 12 秒对局中的暂停复位、阵容、裁判及雷达消息、并行目标与速度、MuJoCo 实际位移和终局。完整点云和长期运行仍需使用原始场景验证。
