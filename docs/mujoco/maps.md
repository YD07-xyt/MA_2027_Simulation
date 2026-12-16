# 生成与检查 RMUL、RMUC 地图

运行仿真只需[构建 ROS 包](../../README.md)。以下命令在仓库根目录执行。替换车型前，先核对两张地图的[坐标约定和碰撞简化](design.md)。

## 换机器后核对已有资源

只需 Python 3 和 NumPy，无需 STEP、OpenCASCADE 或 ROS：

```bash
python3 tools/map_converter/convert.py all --verify
```

命令按 `models/maps/<地图名小写>/manifest.json` 检查文件哈希、场地范围、三角形索引、法向量、退化面、碰撞凸体体积、层分组和网格引用。成功时两张图各打印一行。这里的 `contacts` 指生成的碰撞几何体数量，不是当前接触点数。

| 资源清单 | 可见网格 | 三角形 | 碰撞几何体 | 未三角化的 CAD 面 |
|---|---:|---:|---:|---:|
| [RMUL2027](../../src/ma_mujoco_sim/models/maps/rmul2027/manifest.json) | 8 | 3,687 | 26 | 0 |
| [RMUC2027](../../src/ma_mujoco_sim/models/maps/rmuc2027/manifest.json) | 6 | 631,115 | 8,319 | 4 |

## 从 STEP 重建

将 `RMUL2027_3V3_V1.0.0.stp` 和 `RMUC2027_V1.0.0.stp` 放在本地 `map/` 下。只转换一张时，只需要相应文件。脚本按源文件 SHA-256 识别已核验的版本。更换版本后需重新核对场地坐标、几何分类及测试采样点。

```bash
sudo apt install fonts-liberation
python3 -m pip install --target .cache/converter -r tools/map_converter/requirements.txt
PYTHONPATH=.cache/converter python3 tools/map_converter/convert.py all --check
```

`--check` 重新生成并逐字节对比包内资源，不改写模型。RMUC 首次处理需要展开约 624 MiB 的 STEP，后续复用带面颜色的 `.cache/rmuc-a5ad3ede-xde.npz`。旧版几何缓存缺少颜色，首次升级会重新解析。修改 `step_mesh.py` 的三角化参数或升级 OCP 后，加 `--refresh` 强制重新解析。要更新模型，去掉 `--check`，例如：

```bash
PYTHONPATH=.cache/converter python3 tools/map_converter/convert.py RMUC2027 --refresh
PYTHONPATH=.cache/converter python3 tools/map_converter/convert.py RMUL2027
```

各自目录有 `collision.xml`、`visual.xml`、`.msh` 及 `manifest.json`。更新后重新构建，并按[验收步骤](validation.md)检查运行时场景。原来的 `rmul2027.py` 和 `rmul_visual.py` 可分别检查单层；更新整个资源包请用统一入口，以同步清单。

## 检查可见表面和通行净空

```bash
ros2 launch ma_mujoco_sim simulation.launch.py world:=RMUC2027 map_scan:=true
```

另开已加载工作区的终端，执行 `ros2 topic echo --once --qos-reliability best_effort /sim/map_scan`。这条扫描只反映静态可见表面。检查净空时还要对照第 3 组碰撞体与整车包络。[自动化测试](../../src/ma_mujoco_sim/test/physics.cpp)覆盖两侧主地面、RMUC 六处隧道顶板下表面和 RMUL 标识及隧道。

![RMUC 场地、中央高地与两侧起伏路](rmuc-finish.png)

`surface.png` 和网格中的 UV 来自[场地外观生成器](../../tools/map_converter/field_finish.py)，标线仅作视图参照。重新生成 RMUC 贴图需 `LiberationSans-BoldItalic.ttf` 和 Open3D。转换时自动[烘焙静态光照](../../tools/map_converter/static_light.py)，运行时由 MuJoCo 直接加载贴图。`venue.xml` 引用 6 个第 1 组网格，其中 4 个 `fence_*` 几何体加入 Embree。清单中的场地包围盒和三角形计数仅统计第 2 组。详见[同机位对照](appearance.md)与[几何验收](geometry-audit.md)。

### RMUC 几何简化的适用范围

- OpenCASCADE 以 1 mm 线性偏差和 0.35 rad 角度参数展开装配，214,790 个面有三角形，另有 4 个面未生成三角形。清单保留该计数；当前未证明整个网格封闭或无漏光。
- 可见层和雷达层共用 6 mm 网格合并顶点后的表面。原始 5,591,169 个三角形减至 631,115 个。本次最大顶点位移约 10.03 mm；这个值不等于全场表面误差上限。
- 碰撞层主要保留面积至少 0.025 m² 的低位平面及独立处理的地形。轮廓简化容差 12 mm，忽略小孔、部分细件和高处结构。四边 `limit_*` 以 28 × 15 m 内场为界，和可见下挡板内表面对齐。激光按三角形求交，可穿过钢网孔隙。验证新路线时需对照原始 CAD，特别关注窄缝、斜坡接缝及悬空件。
