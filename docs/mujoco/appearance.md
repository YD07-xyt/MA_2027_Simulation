# 从 Arena-1 借鉴哪些渲染方法

对照本地 `3rd/Arena-1` 的 RMUC 2027 版本，画面差距主要来自表面材质、地面标线、模型分件和照明。单独提高三角形数无法恢复 STL 中缺失的颜色和材质。

![RMUC 新版 MuJoCo 窗口](rmuc-finish.png)

| Arena-1 中的参考位置 | 本项目的选择及原因 |
|---|---|
| `frontend/src/fieldSurfaces.ts` | 参考对不同地表区分材质的做法。[独立生成器](../../tools/map_converter/field_finish.py)在米制坐标中绘制地胶、浅色高地、标线和细粒纹理，投影到已有 CAD 面，避免额外几何造成双面重叠或异常雷达回波。标线是示意，不作为导航区域边界。 |
| `assets/blender/season2027.py`、`assets/README.md` | 参考离线资产分组与活动节点保留。现有 CAD 拆成静态场地、底盘主体和四轮局部坐标。浅色金属、橡胶、光学罩分材质；轮组按轮心程序生成，未模拟轮子转动。 |
| `frontend/src/RobotPreview.tsx`、`CameraControls.tsx` | 采用暖主光、冷补光，4096 阴影贴图，GLFW 请求 4 倍多重采样。`F` 近景跟随方便核对装配，`C` 叠加第 3 组非透明碰撞体。 |
| `frontend/src/terrain.ts` | 参考按地形类别描述坡道与起伏路的方法。多层净空仍以 STEP 和双向射线为准；仅用 XY 位置取最高面会丢掉隧道下层。 |
| `frontend/src/world.ts`、`venue.tsx` | 独立观景端可按时间戳插值底盘位姿，单独显示灯架、场馆及回放轨迹。`map` 坐标为 Z 向上；采用 Three.js 时可用 `(x−14,z,8.00156558−y)` 保持右手系。观景插值不参与传感器取样。 |

![当前 MA27 示意滚子与传感器外观](ma27-detail.png)

## 更接近实车需要什么

机械组先按[交付清单](mechanical-handoff.md)重导有实体和材质分组的底盘。视觉资产宜在 Blender 中保留 `chassis` 和四个轮组节点，按实车照片校正材质、贴纸和外壳，输出带 UV、基础色、粗糙度、金属度和法线贴图的 GLB。相同相机角度、焦距和光源下对照实拍，比单纯增加多边形更容易发现轮距、安装角度和表面质感问题。

当前 MuJoCo 原生窗口使用颜色纹理和基础高光。若需要环境反射、软阴影和完整 PBR 材质，建议用 Blender Cycles 先出参考图，再以 Three.js 加载自有 GLB，订阅底盘真值位姿做实时显示。两种渲染方式均应从同一套坐标和装配层级出发，避免观景端与物理、雷达错位。

参考仓库 [RM-Arena/Arena-1](https://github.com/RM-Arena/Arena-1) 采用非商业学习许可。此处记录设计思路，项目贴图由自己的生成器产生，未引入其 GLB、代码或贴图。
