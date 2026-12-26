# MA 2027 导航仿真交接记录 · 2026-12-16

> 本文记录原固定装配与净空试验。当前默认活动哨兵的接口、参数和评估步骤见 [MA27 活动哨兵](sentry.md)。复现旧模型时指定 `robot:=fixed`。

**B 版材质预设**：用 `appearance:=realistic` 查看[材质效果](ma27-finish.jpg)，`appearance:=cad` 查看 B 版原始配色，`appearance:=original` 回到 A 版。默认仍为 A。B 版排除疑似 CAD 辅助体，装配用途待确认。两种 B 版的 966,051 个显示三角面逐面核对顶点顺序一致，碰撞均使用 108 个凸包。材质、面板“27”和红色条纹为示意。换机需带上 `no_ring/` 和 `appearance/` 两个目录。[五视角对照及生成方法](appearance.md#ma27-材质预设)。

**本轮验证**：23 项测试通过，RMUL 原生 Viewer 通过 ROS 联调。RMUC 两种 B 版 `fidelity_probe` 固定扫描 40 帧均为 3,330.925 点/帧，范围 3,228–3,447；南侧停车 Y=0.98476 m，最大侧向穿入 0.60283 mm，六处隧道中心接触数均为 0、0、7、7、7、17。下述 3,092.4 点/帧为 A 版基线。

**最新交付：MA27 原始固定装配。** 用户要求严格遵循 `3rd/ma27赛季哨兵底盘装配`。两张比赛地图和坡道场景默认使用原始 12 个固定关节给出的装配姿态。9 个非空 STL、967,059 个三角面，按原始 RGBA 分组。独立按 URDF 变换与 MuJoCo 编译后逐三角面顶点比对，最大偏差约 3.70×10⁻⁸ m。质量 62.43337 kg 为导出值，未称重确认。[模型图](ma27-fixed.jpg) · [校验清单](../../src/ma_mujoco_sim/models/robots/ma27/assembly.json) · [重建](validation.md)。换机需携带 `models/robots/ma27/` 全目录和 `clearance_fixture.xml`，安装 `ros-humble-tf2-ros`。

**缺失数据**：四轮网格为空，仅放置半径暂定 60 mm 的接触支点。URDF 未定义光心和 IMU 坐标系，虚拟外参单独保存在 `navigation_sites.xml`。未提供其他形态，不能从现有数据验证变形。此前的升降模型仅供 `world:=clearance_fixture` 独立测试。两个比赛场景和合成试验车 ROS 无窗口联调通过。`colcon test-result --verbose` 为 22 tests，0 errors，0 failures，0 skipped。

**RMUC 六处隧道**：`fidelity_probe` 在每处中心按 +X 朝向放置固定装配，0.5 s 后按[几何验收](rmuc-audit.json)的坐标顺序统计车体凸包接触数为 0、0、7、7、7、17。排除了球形支点，未区分顶板和侧壁。这不是全程通行验收。

**新基线**：RMUC 出生点 40 帧 Mid360 平均 3,092.4 点/帧，范围 2,961–3,218。车身网格单独用于预计算自遮挡。南侧挡板、碰撞、Embree 距离均为 1.24843 m，侧向最大穿入约 0.603 mm，停止后 `base_link` 的 Y 为 0.98476 m。底盘驱动已按合算质心偏移分配支点载荷并补偿向心加速度，组合运动稳态为 `(1.00016, −0.00003, 2.00000)`。下文第 2、3 节保留此前简化底盘的历史数据。

本轮起点：分支 `feature/20261214-mujoco`，基线 `22b291c`（RMUC 光照优化）。本轮修改以工作区文件为准，接手先看 `git status --short` 和 `git diff --stat`。若转交到另一台机器，除已有文件的差异外，还须带上本记录、[探针源码](../../src/ma_mujoco_sim/test/fidelity_probe.cpp)和 [venue_background.msh](../../src/ma_mujoco_sim/models/maps/rmuc2027/venue_background.msh)。单独复制 `git diff` 会漏掉未跟踪文件。

## 1. 先复现基线

工作目录为本仓库根目录。环境：Ubuntu 22.04，ROS 2 Humble，C++17，MuJoCo 3.3.7，Embree 3。首次安装见 [README](../../README.md)。下面使用 Bash，Zsh 用户将 `setup.bash` 换成 `setup.zsh`。用 `--packages-up-to` 一并构建仓库内的 `livox_ros_driver2` 消息包。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to ma_mujoco_sim --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/setup.bash
python3 tools/map_converter/convert.py all --verify
colcon test --packages-select ma_mujoco_sim --return-code-on-test-failure
colcon test-result --verbose
build/ma_mujoco_sim/fidelity_probe
python3 tools/check_sim.py --world RMUC2027 --domain 98
```

`fidelity_probe` 是构建目录中的独立程序。它按仿真步驱动，不经 ROS 调度，直接打印测量值；验收断言在 GTest 中。`check_sim.py` 自行启动并关闭仿真，使用本机空闲 ROS 域，检查 ROS 消息、暂停和重置。手动查看时运行：

```bash
ros2 launch ma_mujoco_sim simulation.launch.py world:=RMUC2027 mid360:=true map_scan:=true
```

`F` 切换跟随，`C` 切换碰撞体显示，`V` 切换围挡显示。`T` 仅在 `clearance_fixture` 中有效。隐藏围挡不会关闭接触或回波。接口、坐标和 QoS 见 [interfaces.md](interfaces.md)。

## 2. 本轮发现、修复和测量结果

以下为同机、同一底盘、同一脚本下的仿真对照。未提供实车 rosbag，不能用这些数值判定实车精度。

### RMUC 围挡与碰撞

**问题**：STEP 底板宽约 16.003 m，比赛内场宽 15 m。原碰撞边界按底板外缘生成，围挡按内场生成且挡板还有额外偏移。Embree 只收录第 2 组 CAD 网格，遗漏第 1 组中的全部围挡。

**操作**：[venue.py](../../tools/map_converter/venue.py) 提供围挡和碰撞边界共用的内场尺寸，[rmuc2027.py](../../tools/map_converter/rmuc2027.py) 调用 `contact_limits()`。挡板内面与碰撞内面共用 `Y = 8.00156558 ± 7.5 m`，左右界为 `X = 0, 28 m`。重建了 `collision.xml`、`venue.xml`、网格和清单。底板坐标及出生点未平移。

**取舍**：车辆接触使用第 3 组连续盒体 `limit_0…3`，不逐根求解钢网接触；[lidar_scene.cpp](../../src/ma_mujoco_sim/src/lidar_scene.cpp) 收录静态第 2 组及第 1 组 `fence_*` 的真实三角面，允许射线穿过网孔。场外背景、地坪和车辆碰撞盒不进入光学查询。短边碰撞盒的上沿按中轴最大高度保守取值，网丝直径和间距仍是估计值。

| 南侧工况 | 修复前 | 修复后 |
|---|---:|---:|
| 从 `(1.4, 1.75, 0.16)` 沿 −Y 到可见下挡板 | 1.30143 m | 1.24843 m |
| 同一射线到碰撞面 | 1.75000 m | 1.24843 m |
| Embree 首次命中 | 无回波 | 1.24843 m |
| 持续以 `vy=-0.5 m/s` 指令行驶 4 s 后的车体中心 Y | 0.29214 m | 0.79371 m |

修复后最大侧向接触穿入量约 0.97 mm。探针打印 `group=2 ... miss` 属正常结果，单查第 2 组不含围挡。回归还覆盖北侧镜像挡板、钢丝与相邻网孔、撞墙停车和反向脱离。

### Mid360 回波

RMUC 出生点落稳 500 ms 后冻结传感器位姿，跑满 4 秒扫描表，共 40 帧，每帧 20,000 束。平均有效点由 **4,485.425 增至 5,867.1 点/帧**，命中率由 22.43% 增至 29.34%。修复后每帧 5,748–6,027 点。增加来自围挡几何，不能以点数越多作为真实性标准。

[mid360.cpp](../../src/ma_mujoco_sim/src/mid360.cpp) 已实现相邻 1 ms 位姿插值、5 µs 逐点偏移、帧起始时间、无回波过滤和运动畸变。尚未验证：光心和 IMU 共址假设、实车安装朝向、外参、盲区、点云时延、反射强度与噪声。当前 `reflectivity=100`、`tag=0`，IMU 输出 m/s²，静态 BVH 不含车辆自身、其他移动物体及场馆顶部。

### 组合运动：控制问题与模型问题分开验证

**问题**：在 `test_terrain` 平地区域，20 Hz 连续下发车体系 `(vx, vy, wz)=(1, 0, 2)`。原控制器只根据速度误差产生切向力。随车体旋转，保持车体系速度也需要向心加速度。即使误差为零，原控制器也不会提供这部分力。

**操作**：[contact_drive.cpp](../../src/ma_mujoco_sim/src/contact_drive.cpp) 使用当前角速度和限幅后的目标速度，加入 `(-ω·vy_ref, +ω·vx_ref)` 前馈。保留原切平面投影、5 m/s² 限幅与 0.2 s 超时。先在[纯控制单测](../../src/ma_mujoco_sim/test/contact_drive.cpp)验证力的方向和大小，再在[物理场景测试](../../src/ma_mujoco_sim/test/physics.cpp)验证轨迹。未通过修改质量、轮径或碰撞包络来调结果。

| 1.5 s 后的车体系速度 | 修复前 | 修复后 |
|---|---:|---:|
| `vx` | 0.97313 m/s | 1.00016 m/s |
| `vy` | −0.16221 m/s | −0.00003 m/s |
| `wz` | 2.00000 rad/s | 2.00000 rad/s |

纯前进和纯横移的 1 m/s 阶跃，速度到达 90% 均为 235 ms；发送零速度后 1 秒内净位移均为 0.11665 m。这里测的是主动停车，不是 0.2 s 断流超时停车。相同响应源自等效驱动假设，实车是否对称尚待测量。

## 3. 已通过的检查和剩余风险

- `colcon test-result --verbose`：19 tests，0 errors，0 failures，0 skipped。包括 3 项纯控制、12 项场景物理、1 项 Mid360 GTest 和 3 个 CTest 容器。
- RMUC 无窗口 ROS 联调通过：一次实测 `x=3.21 → 3.469 → 3.21 m`，抽样帧 5,757 个回波。两张图资源 `all --check` 通过。
- [几何回归](geometry-audit.md)通过，`build/rmuc_fidelity/summary.json` 与 [基线](rmuc-audit.json)逐字节一致。`limit_*` 是规则补充边界，原 STEP 没有对应面，已从 CAD 高度差统计中排除，独立进行围挡测试。
- 基线仍有 4 个未三角化 CAD 面、4 个参考无命中位置、2,121 个低位高度偏差超过 50 mm 的位置、1,580 条疑似穿透射线。两组“4”之间无已知对应关系。优先从 `build/rmuc_fidelity/height_outliers.csv` 和 `suspect_rays.csv` 筛选路线附近异常，判断是实际开口、掠射、减面、碰撞简化还是漏面。
- 原始 `map/`、`3rd/`、`.cache/`、`build/` 均为本地资源。换机运行只需包内资源和 SDK；重新做全场验收或转换需要本地官方 STEP、[转换依赖](maps.md)和审计依赖。不要直接手改生成的 XML 或 MSH。

```bash
PYTHONPATH=.cache/converter python3 tools/map_converter/convert.py all --check
PYTHONPATH=.cache/sdk:.cache/converter python3 tools/map_converter/audit_rmuc.py --out build/rmuc_fidelity
```

## 4. 下一位 AI 从哪里继续

1. **先补可观测性。** 在 [simulation.cpp](../../src/ma_mujoco_sim/src/simulation.cpp) 记录每个支点的接触对象、法向、法向力、切向驱动力、限幅状态和接触深度；和原始指令、限幅后目标、实测车体系速度共用仿真时间戳。建议以可选 CSV 输出，默认关闭。验收：能解释一次斜撞、卡边或坡道停滞发生时哪个支点失去接触、哪个力饱和。
2. **固定模型做碰撞矩阵。** 在同一场景改速度和撞击角度，覆盖正撞、斜撞、贴墙横移、坡道拼缝、起伏路和六个隧道。记录首次碰撞位置、最大穿入、反弹、脱离耗时、是否出现悬空驱动力。现有南侧低速正撞结果不能代表所有路线。仅变更地图或接触参数时，保留上版对照。
3. **收集实车同步数据再调参。** 需要原始 `/cmd_vel`、实际执行速度或底盘反馈、独立位姿参考、`/livox/lidar`、`/livox/imu`，另附时间基准、坐标定义及安装外参。做静止、前进、横移、原地转、组合转弯、主动刹车与断流停车。按段对比延迟、上升时间、稳态误差、刹停距离与横向残差。当前支点 `condim=1`，切向力由控制器按质心投影分配；单改地面摩擦系数无法模拟轮胎滑移。
4. **固定轨迹验证感知。** 相同位姿历史下比较分距离、分俯仰角的有效回波率、平面残差、遮挡、时间差及 IMU 零偏。用真实数据拟合噪声和丢点，保留可重复的理想模式。再接动态障碍物和 MA_Nav/LIO，比较真值轨迹、定位漂移和重定位情况。当前尚未完成实车对齐与自主导航闭环验收。

排障顺序：纯控制输入已错 → 查 `ContactDrive`；纯控制通过但平地运动异常 → 查力坐标、施力点和接触选择；只在特定地图位置异常 → 查 CAD 与碰撞截面；静态真值位姿下点云异常 → 查射线场景及外参；仅运动后点云失真 → 先查时间同步与去畸变。每次只改一类变量，并把修复前后测量写回本页。
