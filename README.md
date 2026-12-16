# MA_2027_Simulation

RoboMaster 2027 哨兵导航仿真。在 **RMUL 2027 3V3**、**RMUC 2027** 和独立坡道场景中用 ROS 2 驱动全向底盘，查看 MuJoCo 接触、IMU 和真值轨迹。两张比赛地图支持 Embree 平面扫描和 Mid360 静态场景点云。自主导航闭环尚未验收。

![RMUL 2027 的 STEP 视觉模型，MA27 底盘位于左上方红方出生区](docs/mujoco/rmul2027-cad.png)

## 首次运行

以下命令在仓库根目录执行，目标环境为 Ubuntu 22.04、ROS 2 Humble、Python 3.10。示例使用 Bash；Zsh 用户将 `setup.bash` 换成 `setup.zsh`。

```bash
source /opt/ros/humble/setup.bash
sudo apt install build-essential cmake python3-pip python3-colcon-common-extensions libglfw3-dev libembree-dev ros-humble-ament-cmake-gtest ros-humble-rosidl-default-generators
python3 -m pip install --target .cache/sdk --no-deps mujoco==3.3.7
colcon build --packages-up-to ma_mujoco_sim --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch ma_mujoco_sim simulation.launch.py
```

窗口左上角显示仿真时间和底盘坐标。橙红色横条标记车头。按 `F` 切换底盘跟随和全场视角，`C` 切换碰撞代理，`V` 切换 RMUC 外围围挡和场馆布景。鼠标左键拖动旋转，右键平移，滚轮缩放，Esc 退出。无显示器时追加 `headless:=true`。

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

## 切换到 RMUC 并查看地图扫描

关闭原来的仿真窗口后执行：

```bash
ros2 launch ma_mujoco_sim simulation.launch.py world:=RMUC2027 mid360:=true map_scan:=true
```

![RMUC 2027 MuJoCo 原生渲染，标线参考规则手册图 4-1](docs/mujoco/rmuc-venue.jpg)

在已加载工作区环境的另一终端执行 `ros2 topic hz /livox/lidar`。RViz2 的 Fixed Frame 设为 `livox_frame`，添加 PointCloud2，选择 `/livox/points` 和 Best Effort。两张比赛地图均可独立开启 `map_scan` 或 `mid360`。场地资源随包提供，首次启动无需解析 STEP。RMUC 场地较大，本机启动约 11 秒。

## 进一步使用

- [设计与取舍](docs/mujoco/design.md)：场地分解、接触驱动、时间同步、实车参数替换点。
- [ROS 2 接口](docs/mujoco/interfaces.md)：启动参数、坐标系、话题、服务及重置语义。
- [验证与问题记录](docs/mujoco/validation.md)：复现地图转换、运行测试、定位常见问题。
- [双地图资源管理](docs/mujoco/maps.md)：从 STEP 生成资源、离线检查、核对雷达与碰撞层。
- [RMUC 全场验收](docs/mujoco/geometry-audit.md)：高度热力图、隧道净空、异常坐标与回归阈值。
- [机械重导交付清单](docs/mujoco/mechanical-handoff.md)：可转发给机械负责人。
- [赛场外观与同机位对照](docs/mujoco/appearance.md)：官方依据、Arena-1 参考、MuJoCo 原生渲染复现。
