# RMUC 2027 赛场外观与同机位对照

![MuJoCo 中央结构同机位对照，左为原版，右为面配色与静态光照烘焙后](rmuc-light-compare.jpg)

## 中央结构材质与静态光照

上一版把所有高处设备的 UV 指向同一个深色地胶像素，立面也共用一档灰色。靠近中央高地时，支柱、底座和标识的轮廓难以分辨。现在 [STEP 解析器](../../tools/map_converter/step_mesh.py)通过 OpenCASCADE XDE 读取装配实例的直接面颜色。214,790 个有效 CAD 面中，117,840 个带有直接表面色。其余面按高度使用灰色护面或深色框架的估计值。颜色取自设计文件，表面反射率仍是估算值。

![中央结构正面，红色轮廓、灰色支架和底座字样来自 CAD 面配色](rmuc-platform.jpg)

[烘焙器](../../tools/map_converter/static_light.py)在减面后的静态网格上用 Open3D 追踪半球射线。地面和上层 PVC 各有一张 896 × 512 的采样网格，每个有效位置取 48 条射线，遮蔽半径 1.15 m。设备和立面按顶点法线取 16 条射线，半径 0.26 m。命中表面的朝向和估计反射率用于近似一次漫反射补光。这样可以表现墙脚、接缝和支架内侧的明暗变化。主光和机器人投影由 MuJoCo 实时计算。

4096 × 4096 贴图的左侧保留两层地胶，右侧 512 像素存放设备色阶。每个面按材质选择一行，顶点按烘焙亮度在行内取色。材质边界拆分 UV 顶点，避免相邻三角形之间串色。六个网格按索引展开后的三角形坐标与上版逐字节相同，原有[几何验收统计](rmuc-audit.json)一致。

## 场地尺寸、材质和视觉参考

本地《RoboMaster 2027 机甲大师超级对抗赛比赛规则手册》V1.0.0 第 4.1 节规定战场长 28 m、宽 15 m，木质结构表面铺 2 mm PVC 地胶或夹线地胶，黑色钢制围挡上沿距场地地面 2.4 m。俯视图 4-1 用于对齐标线，图 4-2、4-3 用于核对高地、坡面和低地的颜色关系，图 4-5 用于核对尺寸。规则手册注明渲染仅供示意。[官方赛历](https://www.robomaster.com/zh-CN/robo/rm)列出的 2027 区域赛在 2027 年 5–6 月。当前没有该届实搭场地的校色样本；[深圳大学往届现场照片](https://cmce.szu.edu.cn/info/1018/5053.htm)仅用作室内明暗参照。

原 STEP 的底板宽约 16.003 m。把整幅底板铺满比赛标线会让长边标记偏移。现在以 Y=8.00156558 m 为中轴，向两边各取 7.5 m 作为内场，余下各约 0.502 m 为边带。纹理同时保存深色地胶和浅灰高地两张图层，消除地面与上层同 XY 位置的串色。中央台面和隧道盖板也按高程选用灰色地胶，避免随设备一起变黑。

[外围生成器](../../tools/map_converter/venue.py)沿倾斜地面布置钢制围挡，按用途合批为 6 个网格。网格间距、立柱截面、场外暗色背景和灯光是估计值。按 `V` 只切换第 1 组显示。围挡底板、钢架、网丝和底脚参与静态雷达查询，场外布景与地坪不参与。车辆碰撞采用独立的连续边界。

![近场视角：地胶、坡面和黑色钢网围挡](rmuc-trackside.jpg)

## 复现六个固定机位

准备好 [SDK](../../README.md) 后，在支持 EGL 的 Linux 环境从仓库根目录执行：

```bash
python3 -m pip install --target .cache/render --no-deps PyOpenGL==3.1.7 glfw==2.8.0 Pillow==12.2.0
PYTHONPATH=.cache/sdk:.cache/render python3 tools/render_field.py
```

输出位于 `build/field_views/`：`overview.jpg`、`oblique.jpg`、`overhead.jpg`、`trackside.jpg`、`center.jpg`、`platform.jpg`。可用 `--out` 指定另一个目录。使用相同机位检查文字方向、对称标线和近景接缝。此前的[场馆围挡改造对照](rmuc-compare.jpg)保留供参考。

## 开源参考与应用

对照本地 `3rd/Arena-1` 的 RMUC 2027 版本，画面差距主要来自表面材质、地面标线、模型分件和照明。单独提高三角形数无法恢复 STL 中缺失的颜色和材质。

![RMUC 原生场地斜视](rmuc-venue.jpg)

| Arena-1 中的参考位置 | 本项目的选择及原因 |
|---|---|
| `frontend/src/fieldSurfaces.ts` | 参考对不同地表区分材质的做法。[独立生成器](../../tools/map_converter/field_finish.py)在米制坐标中绘制地胶、浅色高地、标线和细粒纹理，投影到已有 CAD 面，避免额外几何造成双面重叠或异常雷达回波。标线是示意，不作为导航区域边界。 |
| `assets/blender/season2027.py`、`assets/README.md` | 参考离线资产分组。MA27 轮组 STL 为空，只有独立净空试验车绘制示意轮组。 |
| `frontend/src/RobotPreview.tsx`、`CameraControls.tsx` | 采用顶部主光和两侧补光，4096 阴影贴图，GLFW 请求 4 倍多重采样。`F` 近景跟随，`C` 叠加第 3 组场地和第 4 组车辆碰撞体。 |
| `frontend/src/terrain.ts` | 参考按地形类别描述坡道与起伏路的方法。多层净空仍以 STEP 和双向射线为准；仅用 XY 位置取最高面会丢掉隧道下层。 |
| `frontend/src/venue.tsx` | 参考独立布景的思路，使用 MuJoCo 几何组控制显示。 |

![MA27 原始固定装配，使用 URDF 配色](ma27-fixed.jpg)

## MA27 材质预设

[RMUC 同机位对照](ma27-finish-comparison.jpg)左列是 `appearance:=cad`，右列是 `appearance:=realistic`。从上到下依次为俯视、正视、侧视、斜视和跟随。两列都采用 B 版，面板图案和配色是第一版设计稿。

要调整材质，编辑 [finish.json](../../tools/robot_converter/finish.json) 的 `palette`（颜色、高光、光泽度和环境补亮）或 `surfaces`（每个 B 版网格的连通区域编号）。更换 CAD 后需重新核对分组；脚本会检查装配和源网格的 SHA-256。面板图案由 [appearance.py](../../tools/robot_converter/appearance.py) 的 `panel_texture()` 生成。其余表面按顶点烘焙环境遮蔽，每个法线方向采样 32 条半球射线，半径 45 mm，运行时通过灰度纹理插值。

资源已随包提供。仅在调整材质时，从仓库根目录重新生成。离线工具需要 NumPy、SciPy、Open3D 0.19、Pillow 和 DejaVu 字体。多视角渲染还需要 MuJoCo 3.3.7 Python 绑定和 EGL。

```bash
python3 tools/robot_converter/appearance.py
python3 tools/robot_converter/appearance.py --check
PYTHONPATH=.cache/sdk:.cache/render python3 tools/robot_converter/render_finish.py
```

输出目录为 `src/ma_mujoco_sim/models/robots/ma27/appearance/`。`--check` 根据清单核对材质配置、源文件和生成文件。[渲染脚本](../../tools/robot_converter/render_finish.py)将 10 张单图及拼图 `comparison.jpg` 写入 `build/ma27/finish/`。

验证导航一致性时，在已构建并加载环境的终端分别运行 `build/ma_mujoco_sim/fidelity_probe --exclude-cad-ring` 和 `build/ma_mujoco_sim/fidelity_probe --realistic`。后者加载完整材质模型，包括隐藏的第 5 组感知网格。对照两次输出中的运动、点云、围挡和隧道结果。

## 更接近实车需要什么

机械组先按[交付清单](mechanical-handoff.md)重导有实体和材质分组的底盘。视觉资产宜在 Blender 中保留 `chassis` 和四个轮组节点，按实车照片校正材质、贴纸和外壳，输出带 UV、基础色、粗糙度、金属度和法线贴图的 GLB。相同相机角度、焦距和光源下对照实拍，比单纯增加多边形更容易发现轮距、安装角度和表面质感问题。

当前 MuJoCo 原生窗口使用烘焙后的颜色纹理和实时高光。后续可根据现场同机位照片标定颜色、反射率和环境补光强度。

参考仓库 [RM-Arena/Arena-1](https://github.com/RM-Arena/Arena-1) 采用非商业学习许可。此处记录设计思路，项目贴图由自己的生成器产生，未引入其 GLB、代码或贴图。
