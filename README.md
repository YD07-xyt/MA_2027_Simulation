# MA_2027_Simulation

RoboMaster 2027 哨兵导航仿真。在 **RMUL 2027 3V3**、**RMUC 2027** 和独立坡道场景中用 ROS 2 驱动全向底盘，查看 MuJoCo 接触、IMU 和真值轨迹。两张比赛地图支持平面扫描和 Mid-360 点云，包含巡逻车的动态遮挡。自主导航闭环尚未验收。

![RMUL 2027 的 STEP 视觉模型，MA27 底盘位于左上方红方出生区](docs/mujoco/rmul2027-cad.png)

## RMUC 2027 哨兵决策训练

构建后运行 `ros2 launch ma_mujoco_sim match.launch.py nav_robot:=red1`。红蓝每方一台自动哨兵、两台步兵，使用同一套 MA27 物理模型。比赛面板显示计时、控制度、装置血量和哨兵状态。示例决策节点消费裁判和雷达消息，独立的导航节点持续控制底盘。保留原有 `simulation.launch.py` 作为无比赛规则的试车入口。

见[比赛规则子集、接入自己的决策与导航、短局验收](docs/mujoco/match.md)。

## MA27 活动哨兵

本分支默认加载可动装配，并启用 Mid-360。支持四轮全向运动、小陀螺、大小 yaw 独立控制、世界航向保持、俯仰和折叠。雷达与内置 IMU 固定在大 yaw 上。仿真参数与机械估算值见 [sentry.yaml](src/ma_mujoco_sim/config/sentry.yaml)。

**[启动、键鼠操作、ROS 2 控制示例、标定与验收](docs/mujoco/sentry.md)**。点击仿真窗口后按 M 接管，WASD 移动，鼠标控制大 yaw 和俯仰，按住右键横移控制小 yaw。G 切换小陀螺，空格制动，T 折叠，L 查看雷达，H 查看按键。再次按 M 交还 ROS 2。按下方首次运行步骤构建后，可用以下命令进入 RMUC2027。

```bash
ros2 launch ma_mujoco_sim simulation.launch.py world:=RMUC2027 robot:=sentry teams:=true nav_robot:=red1
```

两张比赛地图默认红蓝各 3 台 MA27。带 **NAV** 的车独占 `/cmd_vel`、键鼠、云台和传感器接口，其余 5 台按 [teams.yaml](src/ma_mujoco_sim/config/teams.yaml) 循环巡逻。启动时可选 `red1` 到 `red3` 或 `blue1` 到 `blue3`。按 N 切换车号显示。单车模式加 `teams:=false`。[巡逻参数与整圈验收](docs/mujoco/sentry.md#3v3-巡逻)

六车场景卡顿时用 `profile:=true` 查看显卡、FPS、仿真实时率和分项耗时。详见[流畅度与性能诊断](docs/mujoco/sentry.md#流畅度与性能诊断)。

## 首次运行

以下命令在仓库根目录执行，目标环境为 Ubuntu 22.04、ROS 2 Humble、Python 3.10。示例使用 Bash；Zsh 用户将 `setup.bash` 换成 `setup.zsh`。

```bash
source /opt/ros/humble/setup.bash
sudo apt install build-essential cmake python3-pip python3-colcon-common-extensions libglfw3-dev libgl-dev libembree-dev ros-humble-ament-cmake-gtest ros-humble-rosidl-default-generators ros-humble-tf2-ros
python3 -m pip install --target .cache/sdk --no-deps mujoco==3.3.7
colcon build --packages-up-to ma_mujoco_sim --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch ma_mujoco_sim simulation.launch.py
```

窗口左上角显示仿真时间和导航车坐标。红方初始朝 +X，蓝方朝 −X。按 `F` 切换底盘跟随和全场视角，`C` 切换碰撞代理，`V` 切换 RMUC 外围围挡和场馆布景。鼠标左键拖动旋转，右键平移，滚轮缩放。按 `F11` 或 `Alt+Enter` 切换全屏，也可用 `fullscreen:=true` 启动。Esc 依次释放手动控制、退出全屏、关闭窗口。无显示器时追加 `headless:=true`。

本仓库的 `livox_ros_driver2` 仅生成官方消息接口。已有同名完整驱动的工作区应只保留一份同名包；使用外部安装时先加载对应环境，构建加 `--packages-ignore livox_ros_driver2`。

另开终端，加载相同的 ROS 环境后，沿场地负 Y 方向横移：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist '{linear: {y: -0.5}}'
```

按 Ctrl+C 停止发指令。底盘在 0.2 秒仿真时间内进入制动。以下命令可分别执行：

```bash
ros2 topic echo --once /sim/ground_truth/odom
ros2 service call /sim/pause std_srvs/srv/Empty '{}'
ros2 service call /sim/reset std_srvs/srv/Empty '{}'
ros2 service call /sim/resume std_srvs/srv/Empty '{}'
```

## MA27 原始装配

![MuJoCo 中的 MA27 固定姿态，四轮原始网格为空](docs/mujoco/ma27-fixed.jpg)

两张比赛地图和 `test_terrain` 可用 `robot:=fixed` 加载原始 URDF 的固定装配姿态。9 个非空 STL 共 967,059 个三角面，未减面。四个轮组 STL 均为空，所以看不到轮子；按 `C` 可查看轮心处的接触支点和整车分区凸包。质量与惯量来自 URDF 合算，支点半径与虚拟传感器外参仍为测试值。[原始文件校验与重建](docs/mujoco/validation.md)。

### 白色外环 A/B 对照

[同机位对照图](docs/mujoco/ma27-ring-ab.jpg)左侧为固定原装配 A，右侧为排除疑似辅助体的 B。在启动命令末尾加 `exclude_cad_ring:=true` 选择 B，重启时改用 `robot:=fixed` 恢复 A。Viewer 左上角标注当前版本，`F` 跟随、`C` 查看碰撞体。该开关同时影响车身自遮挡，外环的 CAD 用途仍待机械组确认。

### 查看 B 版材质效果

```bash
ros2 launch ma_mujoco_sim simulation.launch.py world:=RMUC2027 appearance:=realistic mid360:=true
```

![MA27 B 版材质预设，RMUC 出生区斜视图](docs/mujoco/ma27-finish.jpg)

按 `F` 查看近景。将 `appearance` 改为 `cad`，即可对照同一 B 版的原始配色；`original` 选择含外环的 A 版。面板上的“27”、红色条纹和材质是暂定设计，待实车照片校正。[五视角对照图](docs/mujoco/ma27-finish-comparison.jpg) · [材质配置与重建](docs/mujoco/appearance.md#ma27-材质预设)

## 独立净空试验场景

以下是保留的旧版独立试验。仅在 `ros2 launch ma_mujoco_sim simulation.launch.py world:=clearance_fixture` 中保留以下合成升降试验，不能用其尺寸判断 MA27 实车通行性。

![同一机位下的导航测试车：左侧收拢，右侧展开](docs/mujoco/ma27-forms.jpg)

按 `F` 跟随，`T` 切换收拢和展开，`C` 叠加场地和车体碰撞体。左上角显示实际行程和目标比例。上装采用通用升降包络，图中两种高度（240、320 mm）是导航测试参数，尚未按实车标定。外观、碰撞体、Mid360 和 IMU 一起移动。顶板可以挡住展开过程，离开顶板后会继续向目标运动。

无窗口时可指定中间形态。下面先请求半程，再查看实际行程（米）：

```bash
ros2 topic pub --once /sim/extension_target std_msgs/msg/Float64 '{data: 0.5}'
ros2 topic echo /sim/extension_m
```

`0` 收拢，`1` 展开。重置后恢复收拢。详见[传感器坐标和话题](docs/mujoco/interfaces.md)与[隧道验收](docs/mujoco/validation.md)。

## 切换到 RMUC 并查看地图扫描

关闭原来的仿真窗口后执行：

```bash
ros2 launch ma_mujoco_sim simulation.launch.py world:=RMUC2027 mid360:=true map_scan:=true
```

![RMUC 2027 MuJoCo 原生渲染，标线参考规则手册图 4-1](docs/mujoco/rmuc-venue.jpg)

在已加载工作区环境的另一终端执行 `ros2 topic hz /livox/lidar`。RViz2 的 Fixed Frame 设为 `livox_frame`，添加 PointCloud2，选择 `/livox/points` 和 Best Effort。两张比赛地图均可独立开启 `map_scan` 或 `mid360`。场地资源随包提供，首次启动无需解析 STEP。RMUC 场地较大，本机启动约 11 秒。

## 进一步使用

- [下一位开发者 / AI 交接记录](docs/mujoco/handoff.md)：当前问题、已验证的修复、复现命令及下一步任务。
- [设计与取舍](docs/mujoco/design.md)：场地分解、接触驱动、时间同步、实车参数替换点。
- [ROS 2 接口](docs/mujoco/interfaces.md)：启动参数、坐标系、话题、服务及重置语义。
- [验证与问题记录](docs/mujoco/validation.md)：复现地图转换、运行测试、定位常见问题。
- [双地图资源管理](docs/mujoco/maps.md)：从 STEP 生成资源、离线检查、核对雷达与碰撞层。
- [RMUC 全场验收](docs/mujoco/geometry-audit.md)：高度热力图、隧道净空、异常坐标与回归阈值。
- [机械重导交付清单](docs/mujoco/mechanical-handoff.md)：可转发给机械负责人。
- [赛场外观与同机位对照](docs/mujoco/appearance.md)：官方依据、Arena-1 参考、MuJoCo 原生渲染复现。
