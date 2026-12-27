# MA27 活动哨兵

目标为 Ubuntu 22.04、ROS 2 Humble、MuJoCo 3.3.7。依赖安装见仓库 README。在仓库根目录运行以下命令。

```bash
source /opt/ros/humble/setup.bash
python3 -m pip install --target .cache/sdk --no-deps mujoco==3.3.7
colcon build --packages-up-to ma_mujoco_sim --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch ma_mujoco_sim simulation.launch.py world:=RMUC2027 robot:=sentry mid360:=true
```

默认场地是 RMUL2027。可选 RMUC2027 或 test_terrain。按 F 跟随、T 折叠或展开、C 显示碰撞体。无显示器时加 `headless:=true`。使用 `robot:=fixed` 回到旧固定模型。显式选择旧版 appearance 或 exclude_cad_ring 时，robot:=auto 也会加载固定模型。clearance_fixture 独立保留合成升降车，不能用于评估真实连杆。

## 3v3 巡逻

RMUL2027 和 RMUC2027 的活动哨兵默认启用 `teams:=true`。构建时从同一套活动装配生成两张六车场景。改动装配或车轮 XML 后需重新构建。保留单车可加 `teams:=false`。试验场地和固定模型继续使用单车。

默认由 `red1` 接收导航指令。启动时用 `nav_robot` 选择 `red1`、`red2`、`red3`、`blue1`、`blue2` 或 `blue3`。例如让蓝 2 接入导航，红 1 自动改为巡逻。

```bash
ros2 launch ma_mujoco_sim simulation.launch.py world:=RMUC2027 robot:=sentry nav_robot:=blue2
```

选中车保留原有 `/cmd_vel`、云台、键鼠、TF、关节、真值和 Livox 接口。外部导航节点向 `/cmd_vel` 发布 Twist，仿真不自动启动导航栈。若速度在底盘坐标系下给出，请在 sentry.yaml 将 `chassis.velocity_frame` 设为 `base_link`。红方初始朝 +X，蓝方朝 −X。窗口左上角标出导航车，按 N 显示或隐藏车号。F 跟随选中车。暂停和复位作用于全部车辆。

巡逻路线在 [teams.yaml](../../src/ma_mujoco_sim/config/teams.yaml) 按地图和车号设置。复制后可用 `team_config:=/绝对路径/teams.yaml` 加载。每行均为浮点数组 `[出生 x, y, z, yaw, 目标一 x, y, 目标二 x, y, ...]`，位置使用 map 系米，yaw 使用弧度。z 为底盘原点高度，坡面要加上地面高程。导航车仅使用出生位姿。巡逻车落稳后依次驶向各目标点，最后返回出生点并重复。

| 参数 | 默认值 | 用途 |
|---|---:|---|
| patrol.speed | 0.875 m/s | 巡航速度，仍受 chassis.max_speed 限制 |
| patrol.arrival | 0.12 m | 到点半径 |
| patrol.wait | 0.45 s | 每个目标点和返回出生点后的停留时间 |
| patrol.stop_distance | 0.95 m | 前方有车时的目标停车中心距 |

巡逻车沿相邻点之间的直线全向平移，遇车减速让行，前方持续被挡时会等待。没有绕障重规划，修改路线时需预留车宽并避开墙体。Mid-360 和可选的 `/sim/map_scan` 按当前物理步的碰撞包络检测其他 5 台车，取与场地交点中较近的回波。车体轮廓为近似值。

## 流畅度与性能诊断

保留六台完整 MA27 网格、原始场馆、4 倍抗锯齿请求、4096 阴影贴图及 1 ms 物理步长。默认用 Release 构建，已有工作区可在构建时显式加 `--cmake-args -DCMAKE_BUILD_TYPE=Release`。仿真和 OpenGL 分线程执行，图形线程读取场景及处理控制时短暂同步，随后独立绘制和交换缓冲区。跟车时仅剔除视野和可能的阴影投射范围都不相交的几何体。物理步进复用已计算的接触和速度信息，按 200 Hz IMU 发布时刻额外求解当前加速度。

```bash
ros2 launch ma_mujoco_sim simulation.launch.py world:=RMUC2027 robot:=sentry teams:=true mid360:=true profile:=true
```

两个入口都默认 `nvidia:=false`，沿用系统选择。先看启动日志的 `OpenGL renderer`。若已显示 NVIDIA，无需额外指定。若为 llvmpipe 或 softpipe，检查显卡驱动、远程桌面和 3D 加速。

`nvidia:=true` 优先使用 NVIDIA。启动器先用仿真程序创建一个隐藏的 GLFW 窗口探测系统渲染器。若系统已经选择 NVIDIA，日志会显示 `no PRIME override needed`，保留原有环境。若系统默认使用其他显卡，启动器再单独探测 [NVIDIA PRIME](https://download.nvidia.com/XFree86/Linux-x86_64/580.95.05/README/primerenderoffload.html)，确认能使用 NVIDIA 后才为仿真进程设置 PRIME。探测失败时保留系统选择。`headless:=true` 跳过探测。

保持场地、车辆、窗口大小和机位一致，正常运行时对比至少三次日志。先观察无人订阅的情况，再在另一终端执行 `ros2 topic hz /livox/points`，或接入实际导航。每 3 秒输出一次统计。

| 日志项 | 如何解读 |
|---|---|
| FPS、view | 窗口循环以 60 FPS 为目标。view 是每次绘制循环耗时，包含同步和交换缓冲区。持续超过 16.7 ms 会影响帧率 |
| prepare、render、swap | 依次为事件处理和场景准备、提交绘制和缓冲区复制、交换缓冲区的墙钟耗时。驱动可能在后两段等待 GPU，swap 也可能等待垂直同步 |
| GPU、mesh、skipped | GPU 是异步计时查询测得的绘制毫秒数，和前面三项有重叠。样本数为 0 时显示 -1。mesh 是裁剪后每帧网格三角面数，skipped 是 GPU 额外跳过的面数，单位为百万。两者均不含轮子等基本体，也不重复计算阴影通道 |
| RTF | 每秒墙钟时间推进的仿真秒数。接近 1 表示接近实时，暂停时会下降。低 FPS 但 RTF 接近 1 时优先检查显卡 |
| physics、publish+wait | 每物理步的平均耗时，单位为微秒。1 ms 的步长对应 1000 微秒预算，还要为 ROS 回调和线程调度留出时间 |
| lidar | 最近一帧在雷达线程内累计的计算毫秒数，与物理并行。每帧预算为 100 ms。无人订阅时显示 0 |

雷达工作线程按每毫秒的位姿快照顺序计算，不丢采样。每 100 ms 仿真时间检查一次三个点云话题的订阅状态，全部空闲时暂停射线查询。重新订阅后从下一完整扫描帧恢复，首帧在发现订阅后最多需要约 0.2 秒仿真时间。扫描相位与时间戳按仿真时间继续，IMU 独立发布。帧末若计算尚未完成，仿真会等到结果就绪。

### 窗口黑屏或帧率低

启动时加 `fullscreen:=true`，或在仿真窗口按 **F11** 或 **Alt+Enter** 切换全屏。使用窗口占比最大的显示器及其当前分辨率和刷新率。全屏像素数可能增加，对比帧率时请保持相同窗口大小。最小化或帧缓冲区为空时停止绘制，物理和比赛继续运行。`profile:=true` 会记录暂停绘制和恢复的时刻。

`presentation:=auto` 在 `__NV_PRIME_RENDER_OFFLOAD=1` 时用 `buffered`，否则用 `direct`。两种方式都请求 4 倍抗锯齿。direct 直接绘制到窗口，交换间隔为 0。buffered 用 [MuJoCo 的离屏缓冲区](https://mujoco.readthedocs.io/en/3.3.7/APIreference/APIfunctions.html#mjr-blitbuffer) 按窗口实际像素绘制场地和文字，合成后交给普通双缓冲窗口，请求交换间隔为 1。窗口缩放时同步调整离屏尺寸。

如果强制独显后窗口全黑，先退出仿真，再用以下命令只为本次启动清除 PRIME 覆盖。若日志已显示独显且画面正常，保持这个组合。需要单独排查显示路径时，保留 `nvidia:=false`，只把 `presentation` 切换成 `buffered`。

```bash
env -u __NV_PRIME_RENDER_OFFLOAD -u __GLX_VENDOR_LIBRARY_NAME \
  ros2 launch ma_mujoco_sim match.launch.py nvidia:=false presentation:=direct profile:=true
```

打开 `profile` 后，第 3 帧会读取一次窗口交换前的像素，打印 `backbuffer`，不保存图像。若 `RGB peak` 为 0，交换前就已全黑，检查 OpenGL 错误。若大部分像素已有颜色，屏幕却一直全黑，优先排查交换缓冲区、PRIME 和桌面合成。单帧采样无法判断后续帧是否正常。

比较帧率时跳过首组数据。按 **F** 在全场和跟车之间切换，分别保持至少 10 秒。若 mesh、GPU、view 一起下降，说明屏幕内几何量和阴影绘制对帧率影响较大。若 GPU 很短而 swap 很长，优先在同一显卡上比较两种显示路径。两次测试都保留六台车、比赛逻辑和雷达配置。

### 六车全场 GPU 裁剪

在能正常显示的显卡和窗口设置上加 `gpu_culling:=true`。它默认关闭，和 `nvidia` 选卡相互独立。

```bash
ros2 launch ma_mujoco_sim match.launch.py nav_robot:=red1 mid360:=true \
  nvidia:=false presentation:=direct profile:=true gpu_culling:=true
```

- 看到 `GPU culling check ... enabled` 后保持全场机位不动。跳过首组数据，记录至少三组 `perf` 和 `viewer`。按 **B** 关闭裁剪，等三组完整数据后再按 **B** 恢复。比较 FPS、GPU 毫秒数和 skipped。遇到异常可以随时按 **B** 恢复原图。
- 仅优化远处的 MA27 底盘、大 yaw 和俯仰组件。计算着色器检查原始三角形的投影包围盒能否覆盖任一相机采样点或方向光阴影采样点。两边都不可能覆盖才跳过。保留原有 4 倍抗锯齿、4096 阴影、模型文件、物理和雷达。近景或保留面超过一半时按组件使用完整网格。
- 适用于本项目的 [MuJoCo 3.3.7 渲染器](https://github.com/google-deepmind/mujoco/blob/3.3.7/src/render/render_gl3.c)、桌面 OpenGL 4.3 以上和 4 倍采样。六车额外占用约 245 MiB 显存，每帧回读一次各组件面数。计算和同步都有开销，以同机对照结果判断是否保留。
- 首次实际裁剪时，用同一份场景分别渲染优化和原始画面。任一 RGB 通道相差超过 12 的像素占比超过 0.05% 时，自动退回原始绘制。检查只覆盖这一帧。未支持的视角、显卡功能或版本会沿用原绘制路径，`skipped` 为 0。

## 键鼠操作

在活动哨兵的图形窗口按 **M** 接管。鼠标会隐藏，视角跟随大 yaw。初始为 ROS 2 模式，鼠标拖动仍控制观察相机。H 切换帮助。

| 按键 | 动作 |
|---|---|
| W / S，A / D | 沿大 yaw 朝向前后移动、左右平移。斜向按合速度限幅 |
| Shift | 按住时使用 chassis.max_speed |
| Q / E | 普通模式下底盘逆时针、顺时针旋转 |
| G / X | 切换小陀螺、底盘跟随大 yaw。再次按对应键回到普通模式 |
| 空格 | 取消自转与跟随并制动。松开运动键再重新按下才能移动 |
| 鼠标左右 / 上下 | 调整大 yaw 世界航向 / 净俯仰。停止移动鼠标后保持目标 |
| 按住右键左右移动 | 只调整小 yaw 水平角。低位折叠时小 yaw 和俯仰自动回中 |
| R / T | 将大 yaw 对齐当前底盘航向并让小 yaw、俯仰归零 / 切换折叠 |
| L / 滚轮 | 查看或退出 Mid-360 外观特写 / 缩放。特写跟随大 yaw 上的雷达圆罩 |
| F / C / V | 跟随或全场 / 碰撞体 / 场馆布景 |
| F11 或 Alt+Enter | 切换全屏与窗口模式 |
| M / Esc | 手动时释放鼠标、停止手动底盘运动并交还 ROS 2。观察时 Esc 先退出全屏，在窗口模式下关闭程序 |

手动模式在仿真进程内直接驱动控制器，不向 ROS 2 话题回发指令。接管时忽略外部运动命令，保留传感器、状态输出和服务。`/chassis/mode` 的 `stop` 可立即中断接管。失焦、最小化、暂停或重置也会退出手动模式。交还后新的 ROS 2 指令可立即生效。折叠目标在普通交接时保留。

YAML 的 `teleop.speed`、`turn_rate`、`mouse_sensitivity` 和 `pitch_sensitivity` 分别控制普通移速、底盘转速、鼠标水平与俯仰灵敏度。小陀螺使用 `chassis.spin_speed`。键鼠始终按大 yaw 方向平移，ROS 2 仍使用 `chassis.velocity_frame`。

活动装配移除了大 yaw 的 CAD 白色参考环，Mid-360 采用橙色外壳和深色圆罩。P2 管件从 500 mm 缩短至 160 mm，外露约 50 mm，碰撞代理同步缩短。尺寸和配色用于仿真显示，未改变传感器外参。固定版原装配继续用于对照。

## ROS 2 试车

另开终端并加载 ROS 和 install/setup.bash。推荐先测试原地自转和大 yaw 稳向，再测试平移。

```bash
ros2 topic pub --once /chassis/spin_speed std_msgs/msg/Float64 '{data: 7.5}'
ros2 topic pub --once /chassis/spin_enable std_msgs/msg/Bool '{data: true}'
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.35}}'
```

Ctrl+C 停止发送平移命令。超时后平移制动，小陀螺继续。下面的命令可以分别执行。

```bash
ros2 topic pub --once /chassis/mode std_msgs/msg/String '{data: stop}'
ros2 topic pub --once /chassis/mode std_msgs/msg/String '{data: normal}'
ros2 topic pub --once /gimbal/big_yaw/cmd_vel std_msgs/msg/Float64 '{data: 0.5}'
ros2 topic pub --once /gimbal/big_yaw/mode std_msgs/msg/String '{data: hold_world}'
ros2 topic pub --once /gimbal/small_yaw/cmd_pos std_msgs/msg/Float64 '{data: -0.4}'
ros2 topic pub --once /gimbal/pitch/cmd_pos std_msgs/msg/Float64 '{data: 0.12}'
ros2 topic pub --once /gimbal/fold std_msgs/msg/Bool '{data: true}'
ros2 topic pub --once /gimbal/fold_ratio std_msgs/msg/Float64 '{data: 0.5}'
ros2 topic pub --once /gimbal/fold std_msgs/msg/Bool '{data: false}'
ros2 service call /sim/reset std_srvs/srv/Empty '{}'
```

## 接口和优先级

速度用 m/s 和 rad/s，角度用 rad，长度用 m。正 yaw 逆时针。模式和关节目标保持到下次指令或重置，指令以单线程回调接收顺序为准。

| 输入 | 类型 | 说明 |
|---|---|---|
| /cmd_vel | geometry_msgs/Twist | linear.x、linear.y 按 velocity_frame 解释。normal 模式使用 angular.z。默认 0.2 s 超时 |
| /chassis/mode | std_msgs/String | normal 正常，spin 固定自转，follow 按大 yaw 相对角追随，stop 制动并忽略 Twist，直到再次切换 |
| /chassis/spin_enable | std_msgs/Bool | true 切为 spin，false 切为 normal |
| /chassis/spin_speed | std_msgs/Float64 | 有符号自转速度，单独设置不会切换模式 |
| /gimbal/big_yaw/mode | std_msgs/String | hold_world 锁住当前世界航向，follow_chassis 保持当前相对角，position 从当前相对角开始，velocity 从零速开始 |
| /gimbal/big_yaw/cmd_pos、cmd_vel | std_msgs/Float64 | 相对底盘的角度或角速度，自动切换模式，位置走最短角差 |
| /gimbal/small_yaw/cmd_pos、cmd_vel | std_msgs/Float64 | 相对大 yaw 的关节位置或速度，受限位及折叠约束 |
| /gimbal/pitch/cmd_pos | std_msgs/Float64 | 相对小 yaw 的净俯仰，正值抬头。实际净角为 pitch_joint 减 fold_joint |
| /gimbal/fold、fold_ratio | std_msgs/Bool、Float64 | true 或 1 收拢，false 或 0 展开，允许中间值。进入低位前自动回中小 yaw 和俯仰，展开后恢复上次目标 |

ROS 2 控制时暂停会拒收运动命令并清空 Twist。恢复后仍保留模式和关节目标。重置清除历史命令和雷达采样进度，按启动参数复位。切到 follow 时建议大 yaw 配合 hold_world，避免用固定非零相对角持续驱动底盘旋转。

| 输出 | 频率（仿真时间） | 数据 |
|---|---:|---|
| /joint_states、/gimbal/fold_state | 50 Hz | 11 个铰链的位置、速度、施加力矩及实际收拢比例 |
| /livox/imu、/tf | 200 Hz | IMU 比力和角速率，动态关节和传感器 TF |
| /livox/lidar | 10 Hz | livox_ros_driver2/CustomMsg，逐点时间，保留自遮挡，未去畸变 |
| /livox/points、/livox/lidar/pointcloud | 10 Hz | 同一帧 PointCloud2，仅有订阅时转换，使用 Best Effort |
| /sim/ground_truth/odom | 100 Hz | map 下的底盘真值，独立于定位系统 |
| /sim/robots/车号/odom | 10 Hz | 3v3 六台车各自的 nav_msgs/Odometry，例如 /sim/robots/blue2/odom。父系为 map，子系为 blue2/base_link，不额外广播巡逻车 TF |
| /clock | 500 Hz | 仿真时钟 |

TF 主链为 base_link → big_yaw_link → livox_frame → imu_frame。小 yaw、折叠机构挂在 big_yaw_link 的另一分支。小 yaw 独立转动不会改变雷达安装外参。点云遮挡随车身和连杆位姿变化。基座和雷达之间是动态变换，LIO 输出转换到底盘时按时间戳查 TF。保留原 imu_frame 命名，未广播 map → base_link。

## 标定与模型边界

配置文件为 [sentry.yaml](../../src/ma_mujoco_sim/config/sentry.yaml)。复制后通过 `config:=/绝对路径/sentry.yaml` 指定，重启生效。小数参数保留小数点。velocity_frame 可选 big_yaw_link、world 和 base_link。自转时默认按大 yaw 方向平移。普通模式下如果导航栈发送车体系速度，设为 base_link。大 yaw 可用速度应覆盖预期的底盘自转速度。

- 装配来自 ma27赛季哨兵底盘装配.zip。源导出关节固定，按 CAD 支点将大、小 yaw 的竖直轴对齐。小 yaw 零位保留约 −0.223 rad 的装配偏角。P1-1 与 P1-3 共轴，P1-2 等角跟随，两个从动连杆反向补偿。P2 采用估算的电机轴心。四连杆按平行机构近似，未做实车标定。
- 收拢到展开暂取 0 至 1.39 rad。先核对机械零位、行程和干涉，再调 clearance 和 duration。碰撞体近似外轮廓，支持场地接触，未实现精确自碰撞。回中逻辑用于减小折叠干涉。异常 CAD 质量和零惯量已替换为仿真估值，调整位置在 moving/assembly.xml。
- 雷达光心估算为大 yaw 下 (0.013, 0.222, 0.113)，按 17° 倾斜垫块估算绕 X 轴负转。IMU 相对雷达外参也为估值。安装方向、位置及 IMU 偏移都可由 YAML 覆盖。光学遮挡跳过光心附近 5 cm 的雷达外壳，移动部件以 1 ms 姿态近似，未计入轮子滚子遮挡。
- 四个车轮 STL 为空。使用半径 60 mm、24 滚子的参数化外观和独立转动铰链。牵引沿用四个着地点的全向力控制，轮速由实测车身运动映射，未逐颗模拟滚子摩擦。修改 tools/robot_converter/sentry_wheels.py 的尺寸后运行它即可重建 wheels.xml。重新导入同一版 CAD 可运行 `python3 tools/robot_converter/sentry_meshes.py /path/to/ma27赛季哨兵底盘装配.zip`。更换几何版本时需同步复核关节与惯量。

## 在目标机评估

使用默认配置，关闭同一 ROS 域的其他仿真。脚本自动启停无窗口场景，默认使用本机 ROS 域 87，可通过 --domain 更换。

```bash
colcon test --packages-select ma_mujoco_sim --event-handlers console_direct+
colcon test-result --verbose
python3 tools/check_sentry.py --world RMUL2027 --patrol-loop
python3 tools/check_sentry.py --world RMUC2027 --nav-robot blue2 --patrol-loop
```

test_sentry 覆盖参数边界、传感器父节点、自转平移、稳向、制动、双 yaw、俯仰、折叠、复位。test_teams 检查已安装的六车场景、碰撞掩码、移动回波与复位。ROS 脚本检查两种点云消息、IMU、TF、关节反馈、导航车选择及五台巡逻车的移动。加 `--patrol-loop` 后还会依次检查默认路线的各个目标点和返回出生点，仿真时间上限为 35 秒。旧版 tools/check_sim.py 显式指定 fixed，继续检查原模型。上述项目为待执行的验收项。
