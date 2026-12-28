# MSN-02 吉翁号的机设与公开模型

本页只讨论一年战争末期的无腿型吉翁号（ジオング、Zeong、Ziong）。**已从 [Thingiverse 4744535 的公开存档](https://archive.org/details/thingiverse-4744535)取得并核对普通型 `zeong.stl`，确认裙下有两个大喷口和五个小喷口。** 原型布局可与[万代手册的裙底仰视图](https://manual.bandai-hobby.net/pdf/517.pdf#page=10)对照。2026 年 12 月 27 日复核，文件只作本地外形与位置参考，未用于训练。

## 实际文件与几何核对

[Melvyn ROLLAND（melmaking）的作品](https://www.thingiverse.com/thing:4744535)标题是 Perfect Zeong，所附 [ZIP](https://archive.org/download/thingiverse-4744535/Perfect_Zeong_gundam_4744535.zip)内有两个版本。选用无腿版 `files/zeong.stl`，排除带腿版 `files/perfect_zeong.stl`。ZIP 的 SHA-1 与[公开存档记录](https://archive.org/metadata/thingiverse-4744535)相符。无腿版 329,284 字节，6,584 个三角面，按相同坐标合并后 2,858 个顶点。STL 没有骨架和材质，按连通性只能分出三部分，两条臂仍需进一步拆分。

本地文件位于 `assets/public-models/zeong/zeong.stl`。同目录 `inspection.json` 给出原始面顺序的六组外观分件建议、坐标变换和七个喷口中心。将网格水平校正并按外观总高 17.3 m 缩放，前两只大喷口左右各距中心约 2.91 m，后排两对小喷口各距中心约 4.19 m 和 2.43 m，最后一只居中。这些数字只描述这份网格，力学模型有独立的安装点。

存档标明 [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)。作者另列普通型来自 **กฤษณ์ แย้มสระโส** 的 [3D Warehouse · Zeong](https://3dwarehouse.sketchup.com/model/3706deca-23d7-4f41-849a-a01549b0e70c/Zeong)。尚未确认上游是否另行允许[独立模型再分发](https://help.sketchup.com/en/3d-warehouse/3d-warehouse-terms-use-faq)，项目压缩包不附这份 STL。需要轻量替代品时，可以登录 [Sketchfab 查看 Cyrone™ 的版本](https://sketchfab.com/3d-models/msn-02-zeong-9b1163e297bd45bf81dd3bdf4085f473)。

## 万代机设与仿真基准

**普通无腿型按全高 17.3 m、全备质量 231.9 t 对齐。** [万代 2001 年 HGUC 说明书](https://manual.bandai-hobby.net/menus/detail/222)的机设栏直接列出这两项。[RG 说明书印刷第 17 页](https://manual.bandai-hobby.net/pdf/682.pdf#page=9)则明确把腰部、可偏转的推进器和分片裙甲列为配合推力控制姿态的机构。下面分别记录原文数据与仿真假设。链接中的 `#page` 是 PDF 页序，MG、RG 扫描件每页容纳两张印刷页。

| 项目 | 建议基准 | 证据与边界 |
| --- | --- | --- |
| 全高 | 17.3 m | [HGUC 第 1 页封面](https://manual.bandai-hobby.net/pdf/222.pdf#page=1)写作 “TOTAL HEIGHT”，[第 2 页左下 SPEC](https://manual.bandai-hobby.net/pdf/222.pdf#page=2)写作「全高：17.3m」。[万代南梦宫《GUNDAM VERSUS》机体页](https://g-versus.ggame.jp/sp/ms_stage/ms/detail.php?ms=gt4uuc2b)则记作「頭長高 17.3m」。两处均未标注量取端点。此处按 HGUC 全高将含角整机包围盒缩到 17.3 m，不另加天线。这是对齐约定，角尖是否计入原设数值仍未证实。 |
| 本体质量与全备质量 | 151,200 kg 与 231,900 kg | [HGUC 第 2 页左下 SPEC](https://manual.bandai-hobby.net/pdf/222.pdf#page=2)列「本体重量：151.2t」「全備重量：231.9t」。按全备质量评估初始机动性，差额 80,700 kg 中的推进剂份额未知。同栏 9,400 kW 是发电机输出，未给出关节功率预算。 |
| 总推力，二手资料 | 约 1.834 MN | [《MS 大全集》英文整理版 MSN-02 条](https://www.gundamunofficial.com/mscatalog.html)与[历版规格对照](https://www.gundamunofficial.com/archive/specscomparison.html)列 187,000 kg。未在上述万代说明书中查到绝对推力数值。将其理解为 187,000 kgf，乘以 9.80665 得 1,833,844 N。全备状态下全部推力同向且不留姿控余量时，加速度上限约为 7.91 m/s²，约 0.81 g。 |

### 由正侧视图估计外形

[MG 印刷第 3 页](https://manual.bandai-hobby.net/pdf/517.pdf#page=2)给出无腿版正视、后视和去臂侧视线图。没有标注宽度和前后长度。按 200 dpi 读取扫描件，以两幅图各自的最高天线到最低裙缘为 17.3 m，按同图像素比换算。正视图中头部中央顶脊仅比最高天线低约 5 像素，差值不到图高的 1%，无法据此判定高度定义。

| 读图部位 | 同图长度与高度之比 | 按全高折算 |
| --- | --- | --- |
| 正视，双臂斜垂时两手最外缘 | 725 / 722 | 约 17.4 m |
| 正视，两肩甲尖之间 | 588 / 722 | 约 14.1 m |
| 正视，裙甲最宽处 | 523 / 722 | 约 12.5 m |
| 侧视，裙甲前缘至后尖 | 449 / 580 | 约 13.4 m |

以上尺寸用于核对静姿外观，受扫描、线宽、机设版本与手臂角度影响。公开 STL 在相同全高下左右约 19.51 m、前后约 14.14 m。前者包含手臂，比较时应先匹配肩肘姿势。不能把图上差异直接当作模型的整体缩放误差。

[旧版规格](https://www.gundamunofficial.com/archive/specscomparison.html)还列过 19.8 m 与 23 m。两者属于不同年代的设定，不能与现代高度混用。带腿的 [Perfect Zeong](https://www.mahq.net/msn-02-perfect/) 也使用 MSN-02 编号，筛选时应看裙底轮廓。另需排除[带背部副臂的 Type MA](https://gundam.wiki.cre.jp/wiki/ジオング_タイプMA)和[新吉翁号](https://gundam.wiki.cre.jp/wiki/ネオ・ジオング)。

## 喷口与姿态控制

[RG 印刷第 17 页「スラスター」栏](https://manual.bandai-hobby.net/pdf/682.pdf#page=9)写有「AMBAC肢を持たないため」，并明确写到「スラスター自体の偏向機構」。按这一版设定，应先测试腰部活动、喷口偏转与裙甲让位配合的推力姿控。机体仍有双臂，主动摆臂换取角动量属于可另行验证的控制策略。可在同一台无腿机体上分别锁定和放开肩、肘，保持喷口、初始构型、全备质量和腰部控制规则相同。用相同目标姿态和末端角速度容差，比较完成时间、推进剂与关节做功。

- [MG 印刷第 9 页 SKIRT VERNIER](https://manual.bandai-hobby.net/pdf/517.pdf#page=5)解释两台大型推进器占据预定腿部位置，裙后另有五台。[RG 印刷第 17 页](https://manual.bandai-hobby.net/pdf/682.pdf#page=9)也明确前二大、后五小。[MG 第 18 页仰视照片](https://manual.bandai-hobby.net/pdf/517.pdf#page=10)可见后五台呈弧形。每台大推进器内的六个小孔合并为一条等效推力线。**七台仅统计裙下推进器。**
- 设机体纵轴正向从裙底指向头部。初始近似可令排气沿纵轴负向、推力沿正向。若七股推力都平行于纵轴，差动点火只能直接产生垂直于该轴的力矩，无法独立控制绕该轴的转动。可比较固定喷口、主喷口偏转、偏转配合双臂与腰部 AMBAC 三种工况。固定面向时的瞬时加速度与允许先转身再加速的机动能力应分开评估。
- [MG 印刷第 3 页图例](https://manual.bandai-hobby.net/pdf/517.pdf#page=2)中 ③ 为头部环形喷口，⑥ 为主推进器，⑦ 为辅助推进器。图中胸部下缘、前臂也有 ⑦ 标注。腰前两孔和手指端是粒子炮。只保留裙下七台的简化模型会省略部分辅助喷口。头部和有线前臂分离后的推进能力应另建工况。
- 单喷口推力、坐标、初始倾角、偏转上限、关节力矩及各段惯量仍需假设。对照[另一版裙底示意图](https://manual.bandai-hobby.net/pdf/682.pdf#page=10)只取相对布局。玩具零件的转动范围、打印件尺寸和网格体积均不用于推定机体机械极限或质量分布。

## 外观文件候选

| 来源与作者 | 格式与下载状态 | 许可与适配 |
| --- | --- | --- |
| [Sketchfab · MSN-02 Zeong](https://sketchfab.com/3d-models/msn-02-zeong-9b1163e297bd45bf81dd3bdf4085f473) · [Cyrone™](https://sketchfab.com/Cyrone) | [公开元数据](https://api.sketchfab.com/v3/models/9b1163e297bd45bf81dd3bdf4085f473)标记可下载，3,036 面、1,753 顶点、0 段动画。页面提供免费下载，实测需登录。[平台支持导出 glTF](https://sketchfab.com/features/gltf)，原始上传格式未核。 | 预览可确认无腿轮廓，适合轻量外观参考。上传者标为 [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)，使用时署名、保留来源及许可链接并说明改动。尚未核实骨架、关节拆分和裙底细节。 |
| [3D Warehouse · Zeong](https://3dwarehouse.sketchup.com/model/3706deca-23d7-4f41-849a-a01549b0e70c/Zeong) · กฤษณ์ แย้มสระโส | 实测下载按钮要求登录。页面标注 2,829 个多边形、15 种材质、382 KB。[平台格式说明](https://help.sketchup.com/en/3d-warehouse/downloading-model-file-formats)列有 SketchUp 和 COLLADA，具体可选版本待登录后核实。 | 下列 Cults 普通型所引的上游来源。页面包围盒单位为英寸，须另行校准比例。[平台许可](https://3dwarehouse.sketchup.com/tos/)限制未经授权的独立模型再分发。 |
| [Cults · Perfect Zeong (gundam)](https://cults3d.com/en/3d-model/game/perfect-zeong-gundam) · melmaking | 公开索引列为免费下载，含普通型 `zeong.stl` 和带腿型 `perfect_zeong.stl`。直接访问时遇到站点验证，未完成下载。 | 只选 `zeong.stl`。作者将普通型来源指向上游 3D Warehouse 模型。页面同时标有 CC BY 与 [No AI](https://cults3d.com/en/pages/no-ai)。只作静态外观线索，排除在训练数据之外。STL 不保留骨架。 |
| [BowlRoll · ジオング](https://bowlroll.net/file/3401) · [まお](https://bowlroll.net/user/206) | 页面列出 `ziong.zip`，331.02 KB，内含 MMD 的 PMD 文件，版本 1.0。下载需作者设置的下载键。[VPVP 索引](https://w.atwiki.jp/vpvpwiki/pages/439.html)列有[作者配布视频](https://www.nicovideo.jp/watch/sm14805068)。 | 未核实下载键、骨骼配置与改造许可。保留为检索线索，使用前需核对作者说明和包内条款。 |

平台可下载标记只说明作品的获取方式。上述署名与许可记录限于上传者公开声明的范围，未核实原作角色的额外授权。力学求解与策略训练可独立使用参数化刚体、关节和推力约束。

## 当前标定与早期对照

[五机组](../profiles/zeong/rig.json)在 17.3 m 高度下约束裙甲宽 12.5 m、前后 13.4 m、肩甲外宽 14.1 m。准备姿势下手臂外包约 17.54 m。公开 STL 按含顶角对齐，仅保留原有斜垂臂姿。模型量得的 19.51 m 手间宽不用于修改图稿中的肩宽。外观拆分出头部、躯干、左右上臂和前臂，头相对躯干保持固定。

[早期六轴喷口对照](../mobility/morphologies/mounts/summary.json)测试原喷口和仅替换平面位置两组。把外观七个口沿直接套到旧刚体的高度会造成喷流遮挡。五机组重新建立整个质量与喷口模型。主动摆臂实验用于判断附加关节驱动的收益，原设推力姿控另设锁臂组。
