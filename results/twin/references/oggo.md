# MP-02A 食人魔机动舱的公开模型与机动参数

**万代 EX MODEL 35 [原版盒面](https://bandai-a.akamaihd.net/bc/img/model/b/1000091948_10.jpg)印有 MP-02A 全长 11.6 m、全宽 14.7 m、全高 7.8 m。** 盒面没有注明量取姿态。按说明书投影图估算，这组三围更接近收臂时的机体，完全展臂后钳尖会伸出很远。两侧鼓架可带动主推改变指向，适合比较机械臂反作用、推力转向和两者配合。两鼓的独立驱动能力和转速上限仍需作工程假设。

已从[公开存档](https://archive.org/details/ma-05-ad-big-rang-and-oggo-MMD)取得食人魔的独立 PMD，并制作了 25 个节点的静态 GLB。外观可对照[高达官方的收臂和展臂图](https://gundam-official.com/mecha/gg3mdnmaezgdxn59nlga2oaj)。

## 公开模型

2026 年 12 月 27 日按 MP-02A、[Oggo](https://en.gundam-official.com/mecha/gg3mdnmaezgdxn59nlga2oaj)、オッゴ、食人魔、[歐格](https://tw.gundam-official.com/mecha/gg3mdnmaezgdxn59nlga2oaj)和[옥고](https://kr.gundam-official.com/mecha/gg3mdnmaezgdxn59nlga2oaj)等名称检索。仅将 PMD 用于本地静态外观对照，未将第三方网格用于训练。

| 作品与作者 | 格式与下载状态 | 许可与适配 |
| --- | --- | --- |
| [ビグ・ラングとオッゴ](https://bowlroll.net/file/7609) · ハイドボンブ（ミ・クベP） | 原发布页列出 `ビグラング＋オッゴ.zip`，3.00 MB。作者和 MMD 用途可核对[原发布视频](https://www.nicovideo.jp/watch/sm13577969)与 [VPVP 索引](https://w.atwiki.jp/vpvpwiki/pages/439.html)。[站规第 8 条](https://bowlroll.net/about/rules)限制未经许可的自动采集和转载，未从该站自动下载 | 实际使用的是 [Internet Archive 存档](https://archive.org/details/ma-05-ad-big-rang-and-oggo-MMD)中的标准版 `オッゴ.pmd`。[包内作者说明](https://archive.org/download/ma-05-ad-big-rang-and-oggo-MMD/MA-05Ad%20Big%20Rang%20and%20Oggo.zip/%E3%81%AF%E3%81%98%E3%82%81%E3%81%AB%E3%81%8A%E8%AA%AD%E3%81%BF%E3%81%8F%E3%81%A0%E3%81%95%E3%81%84.txt)允许修改、复用及分享修改版，禁止原样二次分发。存档上传者身份与原作权利未另行核实 |
| [MP-02A Oggo](https://www.cgmodel.com/model/24419.html) · duongzi | 2011 年上传的 3ds Max 低模，`.max` 压缩包约 0.1 MB。页面标注免费下载、无材质，访问时遇到站点验证 | 作者原计划用于拆纸模。未核实关节分件或绑定。页面限制未经书面授权的复制与再分发，明确禁止用于生成或分发 AI 训练数据集 |
| [MP-02A Oggo](https://steamcommunity.com/sharedfiles/filedetails/?id=1205849742) · Ulrich610TEVD | [Steam 创意工坊合集](https://steamcommunity.com/sharedfiles/filedetails/?id=2654757209)列有 Avorion 的 7,760 块拼装蓝图。可从合集查看订阅入口，单项可用性未实测 | 未找到通用网格下载或外部再利用许可。蓝图的 78 t 及游戏加速度不参与机设取值 |
| [MP-02A Oggo ZEON](https://www.simpleplanes.com/a/7O8G31/MP-02A-Oggo-ZEON) · Flukk180 | 337 个组件的 SimplePlanes 蓝图，仅查看作品页 | 未取得通用模型或再利用许可 |

[Sketchfab 的 Oggo 查询](https://api.sketchfab.com/v3/search?type=models&q=oggo)只返回同名室内场景，[MP-02A 查询](https://api.sketchfab.com/v3/search?type=models&q=MP-02A)无结果。另查了 3D Warehouse、BOOTH、Blender 作品页和多个 3D 打印平台，尚未核实到同时具备清晰开放许可和可直接导入的 GLB、FBX、OBJ、STL 或 Blender 工程的版本。

## 本地静态外观的核对

[压缩包目录](https://archive.org/download/ma-05-ad-big-rang-and-oggo-MMD/MA-05Ad%20Big%20Rang%20and%20Oggo.zip/)列有两种机体各三个 PMD 和一份日文说明。已对照[存档元数据](https://archive.org/metadata/ma-05-ad-big-rang-and-oggo-MMD)核验 ZIP 大小、SHA-1 和七项文件的 CRC。标准版食人魔可独立加载，包含 41 根骨、45 个材质，无外部贴图。

工作区 `assets/public-models/oggo/` 中的 `oggo-static.glb` 使用中立收臂姿势，保留右侧挂件。按各面骨骼归属分件并修正面朝向，滤去折叠隐藏的配件和退化面后，有 10,170 个三角面、33 个可见材质。Khronos glTF Validator 检查通过。`inspection.png` 可核对右前、左后视图，`oggo-static.json` 记录锚点，`README.md` 列出文件摘要与重建流程。原始 PMD 只在本地保留。

作者注明模型尺寸为估计值。按 14.7 m 全宽等比缩放后，收臂外观长 11.490 m、高 7.222 m。GLB 坐标按左、上、前排列，转为仿真坐标时依次取 Z、X、Y。以本体骨为原点，鼓架轴心约在 (−0.450, ±5.468, 0) m，两个主喷口后缘中心约在 (−4.016, ±5.903, 0.025) m。喷口位置由网格边缘估计，不能据此确定实际推力线、质心或关节转速。

## 万代盒面和原作机设

[日升 2006 年公告](https://www.sunrise-inc.co.jp/work/topics.php?id=1375)和[高达官方剧情简介](https://gundam-official.com/news/i/news/info/news_video-music_20081001_1892p)均将这台机体标为 MP-02A 驱逐机动舱「オッゴ」。高达官网同一机体页提供[收臂正面](https://gundam-official.com/media/0079_1_a7c7329cd9/0079_1_a7c7329cd9.png)、[收臂背面](https://gundam-official.com/media/0079_1_cc5b2341cc/0079_1_cc5b2341cc.png)和[展臂状态](https://gundam-official.com/media/0079_2_3a21452e7b/0079_2_3a21452e7b.png)。左右臂平时向内折在前下方，展开后向下放出，前臂和钳部向前伸。两种状态属于同一型号。

| 核验内容 | 可直接查看的依据 |
| --- | --- |
| 版本与三围 | [BANDAI SPIRITS 产品页](https://www.bandaispirits.co.jp/products/search/detail.php?grp_id=5325&prd_id=4543112492517000)列出 2007 年 4 月的 EX MODEL 35、1/144。[第 10 张图的红标盒面](https://bandai-a.akamaihd.net/bc/img/model/b/1000091948_10.jpg)左上、型号正下方印有 `Length : 11.6m`、`Width : 14.7m`、`Height : 7.8m`。[蓝标再版盒面实拍](https://gundamsblog.net/wp-content/uploads/2023/02/001-23.jpg)字样相同，侧面可读货号 5065277。数值为机体尺度，盒面未指明计入哪些外挂或采用哪种臂姿 |
| 收臂与展臂 | 官方商品[图 9](https://bandai-a.akamaihd.net/bc/img/model/b/1000091948_9.jpg)展示收臂正面与分开放置的展臂组件，[图 6](https://bandai-a.akamaihd.net/bc/img/model/b/1000091948_6.jpg)展示向下展开并向前伸出的双臂。产品说明写明套件靠替换零件切换臂姿。替换方式不能用来推断原作的运动链和关节限位 |
| 鼓架与喷口 | 官方商品[图 3](https://bandai-a.akamaihd.net/bc/img/model/b/1000091948_3.jpg)可见收臂时两个朝后的大喷口。[图 2](https://bandai-a.akamaihd.net/bc/img/model/b/1000091948_2.jpg)中央机身正面仍朝向观察者，两臂位于上方，两个喷口也朝向观察者。这支持主喷口和臂根随端部转动的几何布置。产品文字只说明展臂后武器转台可转 180° 指向后方，未给发动机的独立摆角或转动速度 |

### 说明书量图

[万代在线说明书库](https://manual.bandai-hobby.net/?freeword=オッゴ)未搜到本套件。这里按 [Dalong 收录的 2007 年万代说明书](https://www.dalong.net/reviews/etc/ex35/ex35_i_e.htm)八张扫描件，从封面起计页。[第 1 页](https://www.dalong.net/reviews/etc/ex35/p/ex35_mb0001.JPG)标明 EX 35、MP-02A、1/144 和 BANDAI 2007。[第 4 页](https://www.dalong.net/reviews/etc/ex35/p/ex35_mb0004.JPG)步骤 3、4 显示左右端部组件、喷管 D17 和展臂结构。[第 5 页](https://www.dalong.net/reviews/etc/ex35/p/ex35_mb0005.JPG)步骤 5〈3〉显示两种臂组件择一装配。[第 7 页](https://www.dalong.net/reviews/etc/ex35/p/ex35_mb0007.JPG)中部是收臂展示例。[第 8 页](https://www.dalong.net/reviews/etc/ex35/p/ex35_mb0008.JPG)提供贴标用多视图。八页均未列出机体质量、推力或带尺寸线的三视图。

为估计完整展臂后的外形，取第 8 页原图 897 × 1328 像素，左上为原点，横向向右、纵向向下。上视图双喷管外缘横坐标约 458 和 807，试将这段 **349 像素**作为参考宽度 W，对应 14.7 m，即约 0.0421 m/像素。此对应关系及各视图同倍率均为量图假设。图上横向侧盖约占 364 像素，连一侧外挂约 389 像素。若改用侧盖作为定宽基准，下面的位置和长度应整体乘 349/364，约小 4%。图中贴标引线和支架均不计入外形。

| 读数 | 原图估读 | 以 W = 14.7 m 换算 |
| --- | --- | --- |
| 紧凑主体 | 上视图后端至前缘纵坐标约 327 至 590，至前部臂座约 598。正视图上缘至机体底面约 609 至 793，侧视计入臂座时约 918 至 1111 | 约长 11.1 至 11.4 m、高 7.8 至 8.1 m。第 8 页没有独立的收臂正投影，故这里只能估计主体和臂座，收折钳部和外挂可能再增加尺寸 |
| 展臂示例 | 侧视图钳尖至机体后端横坐标约 251 至 746。正视图由传感器顶部到钳下缘纵坐标约 609 至 946 | 长约 20.8 至 20.9 m、高约 14.2 m。此为图示姿态，双臂还有其他可能的开度和伸长量 |
| 一侧加装外挂 | 上视图横坐标约 450 至 839 | 宽约 16.4 m。与二手资料中所述的 16 m 在同一量级，不能据此断言台词按此种载荷测量 |

进一步用两端鼓架的**轴线中点**作原点，沿仿真的前、左、上三个方向估计锚点。侧视鼓心约为 (606, 1026)，喷口后缘中点约为 (721, 1026)。上视图机身中线约在横坐标 632，两喷管中心约在 482 和 783。侧视图臂根、肘部转轴分别约在 (535, 1091) 和 (544, 1150)，正视图双臂中线到机身中线各约 149 像素。左右鼓架以侧面转动部的中面为代表，横向位置与喷管中心接近。正号代表左侧。

| 位置 | 相对 W 的大致坐标 | 换算值，米 |
| --- | --- | --- |
| 鼓架中面与轴线交点 | (0, ±0.43, 0) | (0, ±6.3, 0) |
| 主喷口后缘中心 | (−0.33, ±0.43, 0) | (−4.8, ±6.4, 0)，外径约 2.0 |
| 臂根铰点 | (+0.20, ±0.43, −0.19) | (+3.0, ±6.3, −2.7) |
| 展臂时肘部铰点 | (+0.18, ±0.43, −0.36) | (+2.6, ±6.3, −5.2) |

**标定建议**是将盒面三围用于紧凑参考形态，再为每个展臂姿势另算包络。第 8 页的贴标图和官方展臂图都表明，完整展臂时钳尖超过主体。套件图估读的锚点与上文 PMD 使用的本体骨原点不同，坐标比较前须先对齐两鼓轴线。两者都不能直接测得系统质心。

## 机体质量和动力的证据范围

本次核到的万代包装、商品说明、说明书和官方机体页均未提供本体重量、全备重量、发电机输出或推力。以下质量和动力参数来自二手机设汇编。

| 项目 | 建议取值与依据 |
| --- | --- |
| 尺寸对照 | [Gundam Unofficial 的 MP-02A 条目](https://www.gundamunofficial.com/mslibrary/universalcentury.html#uc0079e)与[日文高达 Wiki](https://gundam.wiki.cre.jp/wiki/オッゴ)所列三围与万代盒面一致。[日文资料](https://ja.wikipedia.org/wiki/ジオン公国の機動兵器#オッゴ)另记有台词中的宽 16 m、高 8 m。未逐帧核实原台词，保留为差异记录 |
| 质量 | 英文汇编列本体 **31.2 t**、全备 **57.8 t**。上引日文百科将本体重量列为不明，日文高达 Wiki 和[意大利资料](https://www.gundamitalianclub.net/mechanics/mp-02a/)也列全备 57.8 t。[中文 BWIKI](https://wiki.biligame.com/gundam/MP-02A食人魔)和上述 CG 模型页写 **59 t**，可作敏感性对照。未找到 1.2 t 差异的装载说明。全备与本体的质量差还可能包含装备，无法据此确定燃料质量 |
| 动力与推力 | 日文高达 Wiki 列热核聚变动力。其与英文汇编均列发电机 **976 kW**、全机总推力 **48,400 kg**。按 kgf 换算为 **474.64 kN**。全部推力同向、无姿控损失时，57.8 t 与 59 t 分别对应 **8.21 m/s²** 和 **8.04 m/s²**。发电机额定功率不能直接用作关节机械功率 |

## 鼓架、喷口与机械臂

- [日文说明](https://gundam.wiki.cre.jp/wiki/オッゴ)提到挂架可转 360°，[中文资料](https://wiki.biligame.com/gundam/MP-02A食人魔)描述两端鼓架可正逆向回转 360°。这些二手记载无法确定两侧主推能否独立连续转动多圈。喷管能否相对鼓架另作万向偏转也待核实。
- [日文资料的机体说明与注 47、48](https://ja.wikipedia.org/wiki/ジオン公国の機動兵器#オッゴ)分别指向[竹书房设定集](https://www.takeshobo.co.jp/book/b10072107.html)《MS IGLOO Mission Complete》第 60、61 页。出版方确认日期为 2009 年 12 月 22 日、ISBN 为 9784812440933，未公开上述两页供本次核读。注 47 标在英文名后，注 48 引自开发和推进剂说明，不能由这两条注释推定整张规格表已获原书确认。关于左右筒内分装大推力用推进剂和巡航、怠速用氢，静止时也需怠速冷却的描述，仍按二手转述处理。统一比冲和关喷口试验所得推进剂消耗不含持续冷却开销。

## 简化模型的对照方法

在 `ambac/twin/morphology.py` 中，X 向前、Y 向左、Z 向上，左右鼓架可分别绕横轴转动。每侧的主推和臂根随本侧鼓架一起转。±180° 行程、两侧均分主推、姿控预留份额、辅助喷口位置及各段质量分配均为试验假设。

以预留 10% 总推力给姿控为例，两台主推各约 213.59 kN。按全备 57.8 t 算，单靠两台主推同向点火的加速度上限约 7.39 m/s²。若采用 60°/s 的鼓架限速，仅将喷口相对机身从朝后转到朝下就至少需要 1.5 s，启停所需的加减速还会延长这个时间。

两侧等推力且朝向相差 Δ 时，合力大小为单侧推力的 `2 × |cos(Δ/2)|` 倍。相差 90° 时只剩同向总推力的约 71%。相差 180° 时净力为零，若两条推力线分开则形成力偶。仅靠绕横轴俯仰的主推，合力始终位于机身前后与上下构成的平面内。保持机身朝向时，纯侧移需要其他喷口提供横向力。

比较时可先锁臂记录鼓架转向，再允许机械臂参与角动量交换，最后关喷口单测 AMBAC。旋转鼓架本身也会引起机身反转。要单独量出机械臂的贡献，锁臂组与主动摆臂组应采用相同的鼓架角度历程，并比较末端姿态误差、残余角速度和关节剩余行程。

## 已落地的两套几何

[收臂刚体](../profiles/oggo/rig.json)采用 11.6 × 14.7 × 7.8 m，[展臂刚体](../profiles/variants/oggo_deployed/rig.json)约 20.9 × 14.7 × 14.2 m。两者保持相同质量预算，分别计算各自惯量。它们是两种独立装配。切换时间、收放机构的动力学和铰接净空没有并入转向时间。较早的[六轴基准](../mobility/morphologies/oggo/rig.json)保留在原数据组。

本地六轴静态外观保留了原作收臂造型。等比件和三向调整件分别记录，后者以长向约 1.0096 倍和高向约 1.080 倍匹配包装三围。没有从收臂 PMD 直接推断完整伸出后的臂长。两个主喷口的位置与[几何复核](geometry-check.json)独立记录。
