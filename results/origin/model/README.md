# RX-78-02 静态外形参考

直接打开[三维检视页](index.html)即可离线切换两套本地模型、转动视角和下载 GLB。缺少 WebGL 2 时，页面会显示同目录的渲染图。点击“对照 Sketchfab”才会载入作者的在线预览。

| 本地版本 | 展示配置 | 三角面 | 模型与场景 |
| --- | --- | ---: | --- |
| [前期型](overview.png) | 左肩炮、右后剑柄、非对称胸口、左臂盾与右手外载 | 88,228 | [GLB](RX-78-02.glb) · [Blender](RX-78-02.blend) |
| [中期型](middle-overview.png) | 对称胸口、双剑柄，省去手持外载以露出肘和腰部 | 78,052 | [GLB](RX-78-02-middle.glb) · [Blender](RX-78-02-middle.blend) |

两份静态网格均由本项目[独立构建](../../../scripts/gto_static.mjs)，参考[万代前期与中期配置](https://bandaihobbysite.cn/index/index/detail/id/2401)、[魂商店 THE ORIGIN 版](https://tamashiiweb.com/item/10893/)和[40 周年版](https://tamashiiweb.com/item/12871/)的外形。模型未经官方认证，未包含第三方网格、骨骼或动画。GLB 按米计，+Y 向上、+Z 向前、+X 为机体左侧。18 米指[标称头顶高](https://manual.bandai-hobby.net/pdf/89.pdf#page=1)，计入顶部挂载后，两份网格总高约 19.39 米和 19.00 米。[机动仿真](../index.html)独立设置质量、惯量、关节行程和碰撞包络。

## 公开模型

- [みそ太郎 · THE ORIGIN · Sketchfab](https://sketchfab.com/3d-models/the-origingundamthe-origin-ver-b1fbcc97214a431bbc024f7bc929c41a) 标注 CC BY，5,146 个三角面。作者在线预览可打开，点击下载要求登录。
- [Triple-Zeta · THE ORIGIN v1.0 · BowlRoll](https://bowlroll.net/file/243027) 提供 PMX 模型包。本次下载请求被站点拦截，未取得包内 ReadMe，使用和转载条件仍待核对。

在项目根目录运行 `python scripts/check_static.py` 可复查网格、离线访问、移动端排版和下载文件。浏览器检查使用 Playwright 和本机 Chrome。
