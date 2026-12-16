# RMUC 2027 赛场外观与同机位对照

![MuJoCo 同机位对照，左为原版，右为规则图配色与围挡](rmuc-compare.jpg)

## 场地尺寸、材质和视觉参考

本地《RoboMaster 2027 机甲大师超级对抗赛比赛规则手册》V1.0.0 第 4.1 节规定战场长 28 m、宽 15 m，木质结构表面铺 2 mm PVC 地胶或夹线地胶，黑色钢制围挡上沿距场地地面 2.4 m。俯视图 4-1 用于对齐标线，图 4-2、4-3 用于核对高地、坡面和低地的颜色关系，图 4-5 用于核对尺寸。规则手册注明渲染仅供示意。[官方赛历](https://www.robomaster.com/zh-CN/robo/rm)列出的 2027 区域赛在 2027 年 5–6 月。当前没有该届实搭场地的校色样本；[深圳大学往届现场照片](https://cmce.szu.edu.cn/info/1018/5053.htm)仅用作室内明暗参照。

原 STEP 的底板宽约 16.003 m。把整幅底板铺满比赛标线会让长边标记偏移。现在以 Y=8.00156558 m 为中轴，向两边各取 7.5 m 作为内场，余下各约 0.502 m 为边带。纹理同时保存深色地胶和浅灰高地两张图层，消除地面与上层同 XY 位置的串色。中央台面和隧道盖板也按高程选用灰色地胶，避免随设备一起变黑。

[外围生成器](../../tools/map_converter/venue.py)沿倾斜地面布置钢制围挡，按材质合批为 5 个网格。网格间距、立柱截面、场外暗色背景和灯光是视觉估计。按 `V` 隐藏第 1 组可核对原始 CAD。围挡未计入碰撞和雷达，因此点云可能穿过画面中的围挡。原生窗口与离屏截图使用同一套 MJCF 和材质。

![近场视角：地胶、坡面和黑色钢网围挡](rmuc-trackside.jpg)

## 复现四个固定机位

准备好 [SDK](../../README.md) 后，在支持 EGL 的 Linux 环境从仓库根目录执行：

```bash
python3 -m pip install --target .cache/render --no-deps PyOpenGL==3.1.7 glfw==2.8.0 Pillow==12.2.0
PYTHONPATH=.cache/sdk:.cache/render python3 tools/render_field.py
```

输出位于 `build/field_views/`：`overview.jpg`、`oblique.jpg`、`overhead.jpg`、`trackside.jpg`。可用 `--out` 指定另一个目录。使用相同机位检查文字方向、对称标线和近景接缝。此次比较的原始六个 CAD 网格顶点、法向和三角形索引逐字节一致，全场[验收统计](rmuc-audit.json)一致。

## 开源参考与应用

对照本地 `3rd/Arena-1` 的 RMUC 2027 版本，画面差距主要来自表面材质、地面标线、模型分件和照明。单独提高三角形数无法恢复 STL 中缺失的颜色和材质。

![RMUC 原生场地斜视](rmuc-venue.jpg)

| Arena-1 中的参考位置 | 本项目的选择及原因 |
|---|---|
| `frontend/src/fieldSurfaces.ts` | 参考对不同地表区分材质的做法。[独立生成器](../../tools/map_converter/field_finish.py)在米制坐标中绘制地胶、浅色高地、标线和细粒纹理，投影到已有 CAD 面，避免额外几何造成双面重叠或异常雷达回波。标线是示意，不作为导航区域边界。 |
| `assets/blender/season2027.py`、`assets/README.md` | 参考离线资产分组与活动节点保留。现有 CAD 拆成静态场地、底盘主体和四轮局部坐标。浅色金属、橡胶、光学罩分材质；轮组按轮心程序生成，未模拟轮子转动。 |
| `frontend/src/RobotPreview.tsx`、`CameraControls.tsx` | 采用顶部主光和两侧补光，4096 阴影贴图，GLFW 请求 4 倍多重采样。`F` 近景跟随方便核对装配，`C` 叠加第 3 组非透明碰撞体。 |
| `frontend/src/terrain.ts` | 参考按地形类别描述坡道与起伏路的方法。多层净空仍以 STEP 和双向射线为准；仅用 XY 位置取最高面会丢掉隧道下层。 |
| `frontend/src/venue.tsx` | 参考独立布景的思路，使用 MuJoCo 几何组控制显示。 |

![当前 MA27 示意滚子与传感器外观](ma27-detail.png)

## 更接近实车需要什么

机械组先按[交付清单](mechanical-handoff.md)重导有实体和材质分组的底盘。视觉资产宜在 Blender 中保留 `chassis` 和四个轮组节点，按实车照片校正材质、贴纸和外壳，输出带 UV、基础色、粗糙度、金属度和法线贴图的 GLB。相同相机角度、焦距和光源下对照实拍，比单纯增加多边形更容易发现轮距、安装角度和表面质感问题。

当前 MuJoCo 原生窗口使用颜色纹理和基础高光。可在 Blender 离线烘焙静态遮蔽和材料细节，再把纹理和 UV 网格交给 MuJoCo 加载。

参考仓库 [RM-Arena/Arena-1](https://github.com/RM-Arena/Arena-1) 采用非商业学习许可。此处记录设计思路，项目贴图由自己的生成器产生，未引入其 GLB、代码或贴图。
