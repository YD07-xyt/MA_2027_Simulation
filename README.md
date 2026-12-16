# MA_2027_Simulation

RoboMaster 2027 哨兵导航仿真。在 **RMUL 2027 3V3**、**RMUC 2027** 和独立坡道场景中用 ROS 2 驱动全向底盘，查看 MuJoCo 接触、IMU 和真值轨迹。两张比赛地图支持基于 Embree 的静态场景扫描。Mid360 点云和自主导航闭环尚未接入。

![RMUL 2027 的 STEP 视觉模型，MA27 底盘位于左上方红方出生区](docs/mujoco/rmul2027-cad.png)

## 首次运行

以下命令在仓库根目录执行，目标环境为 Ubuntu 22.04、ROS 2 Humble、Python 3.10。示例使用 Bash；Zsh 用户将 `setup.bash` 换成 `setup.zsh`。

```bash
source /opt/ros/humble/setup.bash
sudo apt install build-essential cmake python3-pip python3-colcon-common-extensions libglfw3-dev libembree-dev ros-humble-ament-cmake-gtest
python3 -m pip install --target .cache/sdk --no-deps mujoco==3.3.7
colcon build --packages-select ma_mujoco_sim --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch ma_mujoco_sim simulation.launch.py
```

窗口左上角显示仿真时间和底盘坐标。绿色横条标记车头。鼠标左键拖动旋转，右键平移，滚轮缩放，Esc 退出。无显示器时追加 `headless:=true`。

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
ros2 launch ma_mujoco_sim simulation.launch.py world:=RMUC2027 map_scan:=true
```

![RMUC 2027 在 MuJoCo 中的实测画面](docs/mujoco/rmuc2027.png)

在已加载工作区环境的另一终端执行 `ros2 topic hz /sim/map_scan`。两张比赛地图均可开启 `map_scan`，以 10 Hz 发布 720 束平面扫描。场地资源随包提供，首次启动无需解析 STEP。RMUC 场地较大，本机启动约 11 秒。

## 进一步使用

- [设计与取舍](docs/mujoco/design.md)：场地分解、接触驱动、时间同步、实车参数替换点。
- [ROS 2 接口](docs/mujoco/interfaces.md)：启动参数、坐标系、话题、服务及重置语义。
- [验证与问题记录](docs/mujoco/validation.md)：复现地图转换、运行测试、定位常见问题。
- [双地图资源管理](docs/mujoco/maps.md)：从 STEP 生成资源、离线检查、核对雷达与碰撞层。
