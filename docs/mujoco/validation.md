# 复现双地图验收与定位问题

> 本文记录原固定装配与净空试验。当前默认活动哨兵的接口、参数和评估步骤见 [MA27 活动哨兵](sentry.md)。复现旧模型时指定 `robot:=fixed`。

本轮环境：Ubuntu 22.04、ROS 2 Humble、MuJoCo 3.3.7。先按[首次运行](../../README.md)构建，再从仓库根目录执行以下命令。

## 核对地图来源

两张图统一使用[地图资源工具](maps.md)。不带原始 STEP 时运行 `python3 tools/map_converter/convert.py all --verify`。以下是 RMUL 的单层诊断入口。原始文件位于 `map/RMUL2027_3V3_V1.0.0.stp`。碰撞层校验只使用 Python 标准库：

```bash
python3 tools/map_converter/rmul2027.py --check
```

成功时打印 `RMUL 2027: 26 geoms`。脚本检查源文件指纹，并与 `maps/rmul2027/collision.xml` 比较。若更换 STEP，先核对[实体编号和坐标变换](design.md)，仅替换哈希会掩盖映射错误。

视觉层校验另需 NumPy 和 Mapbox Earcut。下面的命令将转换依赖安装到项目缓存：

```bash
python3 -m pip install --target .cache/converter 'numpy<2' mapbox-earcut==1.0.3
PYTHONPATH=.cache/converter python3 tools/map_converter/rmul_visual.py --check
```

成功时打印 `RMUL 2027: 8 visual meshes`。去掉 `--check` 会重建 `models/maps/rmul2027/` 下的 `visual.xml` 和 8 个 `.msh`。重新构建后启动默认场景，对照[场地全景](rmul2027-cad.png)和[红方隧道](rmul2027-tunnel.png)检查朝向和标识。

## 校验和重新生成 MA27 固定装配

模型资源随包安装。仅在更新 CAD 时，准备 `3rd/ma27赛季哨兵底盘装配/` 下的 `urdf/` 和 `meshes/`，在仓库根目录运行：

```bash
python3 -m pip install numpy scipy
python3 tools/robot_converter/ma27.py --check
```

当前装配输出 `MA27: 967059 triangles, 9 nonempty meshes, 62.43337 kg (URDF)`。去掉 `--check` 会更新 `models/robots/ma27/` 下的 `assembly.xml`、`assembly.json` 和 `ma27_surface_*.msh`。`--check` 会重新转换并按字节比较。若源文件变化，检查清单中的 SHA-256、外形边界和质量属性，再重新构建。`chassis.stl`、`wheels.xml`、`navigation_pod.xml` 仅供独立合成试验场景使用。

## 验证物理与 ROS 2

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon test --packages-select ma_mujoco_sim --return-code-on-test-failure
colcon test-result --verbose
python3 tools/check_sim.py
python3 tools/check_sim.py --world RMUC2027 --viewer --domain 98
```

最后两条命令会自行启动并关闭仿真。默认使用本机 ROS 域 97，`--domain` 可指定其他空闲域。`--viewer` 需要桌面显示环境。脚本结束时 launch 收到 SIGINT 是正常清理流程。测试不应与同域的其他 `/cmd_vel` 接收者共用。

### 2026-12-16 实测结果

[控制测试](../../src/ma_mujoco_sim/test/contact_drive.cpp) 独立验证速度限幅、超时和无效指令制动、纯偏航及向心力。[场景与物理测试](../../src/ma_mujoco_sim/test/physics.cpp) 覆盖下表 13 项。验收阈值不代表实车精度。

| 测试 | 通过条件 |
|---|---|
| 地图表面 | 两侧隧道上下射线之和均为 0.2495 m，中央区高 0.010 m，普通地面高 0 m |
| CAD 视觉层 | 核对默认可见性与碰撞掩码；射线命中 11 mm 高的中央标识、2 mm 高的红方凹刻标识、高地、两侧顶板和围挡 |
| RMUL 静态雷达 | Embree 命中 11 mm 标识和隧道上下表面，跳过出生点机器人，未命中返回正无穷 |
| RMUC 三层对齐 | 两侧地面与六处隧道下表面，Embree 和视觉射线相差小于 0.01 mm；碰撞与视觉相差小于 5 mm；核对南北挡板、网丝与网孔、南侧停车与脱离 |
| 边走边转 | 平地 1 m/s 前进同时 2 rad/s 偏航，1.5 s 后车体系横向速度绝对值小于 0.01 m/s |
| 双侧隧道水平扫描 | 从红方 `(2.85, 7.46)` 沿 +X、蓝方 `(9.15, 0.54)` 沿 −X 发射水平射线。Z=279.62 mm 时首个交点为 9.15 m 外的围挡；Z=255 mm 时首个交点为 0.475 m 外的顶板。使用 `mj_ray` 验证几何，未模拟 Mid360 扫描模式 |
| 静止与 IMU | 5 s 后 X、Y 各偏移小于 0.1 mm，竖直比力与 9.81 m/s² 之差小于 0.01 m/s² |
| 横移、超时和重置 | 负 Y 跟踪 −0.5 m/s，断流后制动，重置后无残留运动指令 |
| 转向后的坐标系 | 顺时针旋转约 90° 后，车体前进对应世界系负 Y |
| 西墙碰撞 | 持续向西驱动，`base_link` 距离西墙 0.2915 ± 0.005 m，前向速度绝对值小于 0.01 m/s |
| 仅合成试验车：两种形态通行 | 展开后以 0.3 m/s 接近红方隧道，托盘撞顶板，在 x=3.145 ± 0.005 m 停下；收拢后继续前进越过 x=4.0 m |
| 仅合成试验车：隧道内展开 | 从通道中心请求完全展开，舱体和雷达外罩接触顶板，稳定行程 9.5 ± 1 mm，峰值小于 11 mm；检查两个传感器的实际高度、收回脱离、出隧道后半程及重置 |
| 独立坡道 | 在约 11.31° 坡上停稳后 3 s 沿 X 漂移小于 5 mm，再起步到达 0.4 m 高平台 |

[ROS 联调](../../tools/check_sim.py)启用 Mid360 后无窗口实测：RMUL `x=1.25 → 1.508 → 1.25 m`，RMUC `x=3.21 → 3.484 → 3.21 m`。脚本检查 720 束扫描、IMU、传感器 TF、两种点云消息、时钟冻结、重置后前三帧时间基准和暂停期间的指令处理。`--world clearance_fixture` 额外检查合成试验车的升降行程。中间位置随消息送达时间略有变化。

[Mid360 测试](../../src/ma_mujoco_sim/test/mid360.cpp)在平移、偏航同时发生时按点时间恢复西墙平面，核验时间单位、PointCloud2 布局、半帧重置和首帧重复性。另见[全场几何验收](geometry-audit.md)。

## 问题、处理方式与原因

| 现象或风险 | 处理与选择依据 |
|---|---|
| RMUC 带孔平面三角化时面积不一致 | 在一个约 0.35 m² 的复杂轮廓上，Earcut 未通过面积校验。RMUC 改用 Shapely 2.1 的约束 Delaunay 分解并保留面积检查，RMUL 沿用已验证的平面算法。 |
| 按朝上法向筛选会漏掉 RMUC 隧道底面 | 对六块 350 × 800 mm 顶板保留独立向下的面；逐处从通道内部向上发射射线验证。 |
| 编译后的 MuJoCo 网格顶点与世界坐标不一致 | 使用场地 `geom` 的世界位姿还原顶点后再构建 Embree 索引；位置偏移会使两张图的射线对照测试失败。 |
| 本机没有 MuJoCo 开发头文件和共享库 | 从官方 `mujoco==3.3.7` wheel 取 C SDK，固定项目本地路径，不要求系统安装 MuJoCo 或导入 Python 绑定。当前运行时通过 RPATH 加载该库，清空 `.cache/sdk` 后需重新安装。迁移工作区需重新构建。 |
| 手工链接 GTest 时出现 `undefined reference to MakeAndRegisterTestInfo` | 本机 `/usr/local` 和 `/usr` 各有一套 GTest，直接 `-lgtest` 时头文件与库版本混用。包内通过 `ament_add_gtest` 使用 ROS 的 `gtest_vendor`，避免绑定本机的绝对库路径。 |
| 隧道入口能看见但机器人过不去 | RMUL 通道地面高 0.5 mm，顶板底面高 250 mm，净空 249.5 mm。按 `C` 查看整车碰撞体。合成升降试验的通行结果不适用于固定 CAD。 |
| 将隧道两端建成同一凸网格会封住通道 | 转换器把两端支座和中段顶板分成三块；通过双侧净空测试区分地图错误与车体超高。 |
| 仿真暂停时远端仍在发送速度 | 暂停时清空目标并丢弃期间收到的指令；重置同时清空轨迹和仿真时间。恢复后若发布者仍在持续发新指令，底盘会重新运动。 |

无图形环境发生 `GLFW unavailable` 时使用 `ros2 launch ma_mujoco_sim simulation.launch.py headless:=true`。观察坡道时使用 `ros2 launch ma_mujoco_sim simulation.launch.py world:=test_terrain`，从出生点发送正 X 速度即可接近坡道。

[设计与局限](design.md) · [ROS 2 接口](interfaces.md)
