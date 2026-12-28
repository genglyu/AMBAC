# RB-79 铁球的公开模型与机动参数

**本地已取得两个公开发布的单机 STL。** 如果需要带骨骼的 Blender 候选，优先看 [Ryanwill679/TrashCG 的 RB-79 Ball](https://sketchfab.com/3d-models/rb-79-ball-be978496bea24382931db75f6016a8b5)。作者说明已在 Blender 绑定，预览能看到单管炮、两条带副臂的机械臂和后部喷口。若要对照初代动画中的简单双臂，优先看 [RFNobleUC 的版本](https://sketchfab.com/3d-models/rb-79-ball-from-gundam-universe-abedc85a3b644b6bb7f3f3922d49946a)。

## 已核对的 STL 文件

| Fab Delalune（usagi3）作品 | 取件来源与许可 | 原始形态 | 三角面 | 独立顶点位置 |
| --- | --- | --- | ---: | ---: |
| [Gundam Ball 01 separated](https://www.thingiverse.com/thing:5290823) | [公开 ZIP](https://archive.org/download/thingiverse-5290823/Gundam_Ball_01_separated_5290823.zip) · [CC BY 4.0 记录](https://archive.org/metadata/thingiverse-5290823) | 单管炮、双机械臂，首选标准型外观参考 | 22,040 | 10,957 |
| [Gundam Ball separated 02](https://www.thingiverse.com/thing:5290832) | [公开 ZIP](https://archive.org/download/thingiverse-5290832/Gundam_Ball_separated_02_5290832.zip) · [CC BY 4.0 记录](https://archive.org/metadata/thingiverse-5290832) | 双联炮、双机械臂。不能单凭炮管认定为 K 型 | 22,774 | 11,365 |

两个 2022 年 3 月 11 日发布的原包、原样 STL 和校验值保存在工作区 `assets/public-models/ball/{01,02}/`。已比对压缩包字节数、存档 SHA-1 与包内 CRC，再逐文件检查面数及顶点连通性。作者标注的 separated 指从[原先两机并排的作品](https://archive.org/metadata/thingiverse-5268720)中分离出整机。两份文件各含一个连通网格，无材质和骨架。原始数据的机头约朝 −Y，顶部炮塔朝 +Z，STL 未定义长度单位。

作者说明双机版改自他人的 SketchUp 模型，未标明上游作者。两件作品均按存档标明的 CC BY 4.0 记录，原作与上游模型的权利仍待核实。外观文件独立于六轴力学模型，不能由其打印分件或轮廓推导惯量、限位与关节出力。

**本地静态查看。** `assets/public-models/ball/measure.py` 为每台机体选取球舱七圈共 130 个三维顶点，拟合球心并写出各自的 `inspection.json`。以球心为原点，+X 向前、+Y 向左、+Z 向上。单炮型的 22,040 个三角面按肩部圆环与肘端接缝分为主体、左右上臂和左右前臂五组，双联炮保留整机。按两件各自姿势的总高匹配 12.8 米时，拟合球舱外半径分别为 4.13 米和 3.77 米。这一差异来自炮座和机械臂姿势对标尺的影响，两件在原文件中的球舱半径几乎相同。

## 日文 MMD 候选

[VPVP 索引](https://w.atwiki.jp/vpvpwiki/pages/439.html)列有两种早期版本。[BowlRoll 的 RB-79 ボール](https://bowlroll.net/file/17769)公开说明为含 PMX 的 355.72 KB 压缩包。页面列出下载按钮，本次普通下载被文件服务拒绝，未核实包内许可与骨架。另一份[旧套件风格版](https://www1.axfc.net/u/3198697.zip)需要作者下载密钥。两者都没有收录网格。

## Sketchfab 候选

按 [Sketchfab 公开检索结果](https://api.sketchfab.com/v3/search?type=models&q=RB-79&count=48) 的 `isDownloadable` 和 `archives` 核对，以下四件均有原始包、glTF、GLB、USDZ 记录。表中 GLB 大小按十进制 MB 计，三角面数取自各作品详情，格式转换后面数略有变化。

| 作者与作品页 | 许可 | GLB | 三角面 | 机械臂与绑定证据 |
| --- | --- | --- | --- | --- |
| [Ryanwill679/TrashCG · RB-79 Ball](https://sketchfab.com/3d-models/rb-79-ball-be978496bea24382931db75f6016a8b5) | CC BY 4.0 | 68.47 MB | 40,844 | 双臂带副臂，外观接近 Ver.Ka。[有 1 段动画，作者确认已绑定](https://api.sketchfab.com/v3/models/be978496bea24382931db75f6016a8b5) |
| [RFNobleUC · RB- 79 Ball from Gundam Universe](https://sketchfab.com/3d-models/rb-79-ball-from-gundam-universe-abedc85a3b644b6bb7f3f3922d49946a) | CC BY 4.0 | 0.95 MB | 18,722 | 预览有多台机体，前景机体为双臂单夹爪。需确认能否独立拆出一台。[无动画，绑定未知](https://api.sketchfab.com/v3/models/abedc85a3b644b6bb7f3f3922d49946a) |
| [Raditya Rafi · RB-79 Ball](https://sketchfab.com/3d-models/rb-79-ball-f0d51c0e69304fea91dfb8001d98c471) | CC BY 4.0 | 1.87 MB | 32,052 | 单色双臂外形，适合检查轮廓。[无贴图、无动画，绑定未知](https://api.sketchfab.com/v3/models/f0d51c0e69304fea91dfb8001d98c471) |
| [xiaogeletian · RB-79 IronBall](https://sketchfab.com/3d-models/rb-79-ironball-94b4c80f5b94420e8b3e7b88345e207d) | CC BY-NC 4.0 | 62.81 MB | 178,008 | [作者说明为实体模型扫描，无动画](https://api.sketchfab.com/v3/models/94b4c80f5b94420e8b3e7b88345e207d)。可看夹爪和外观，关节分件与绑定未知 |

对以上四件 Sketchfab 作品，仅查阅公开元数据、缩略图和作者说明。[Sketchfab 下载接口要求登录](https://sketchfab.com/developers/download-api/downloading-models)。未取得这四件作品的网格，原始文件扩展名、蒙皮、骨骼层级、各臂能否独立控制尚未核实。作者使用 Blender 不保证提供 `.blend` 工程。

[CC BY 4.0](https://creativecommons.org/licenses/by/4.0/) 允许在许可范围内复制、修改及商用，分享时需署名、附许可链接并标明改动。[CC BY-NC 4.0](https://creativecommons.org/licenses/by-nc/4.0/) 另限非商业用途。模型作者标注的许可不能替代对原作机设等第三方权利的核实。

## 一年战争标准型的力学基准

[万代 RB-79 手册第 1 页](https://manual.bandai-hobby.net/pdf/424.pdf#page=1) 的设定栏给出标称高度 **12.8 m**、本体 **17.2 t**、全备 **25.0 t**、发电机 **400 kW**、总推力 **24,000 kg**。把推力单位按 kgf 理解，折合 **235.36 kN**。若这部分推力全部同向，全备质量下的理想加速度为 **9.41 m/s²**。各方向实际可用加速度还受喷口朝向、推力分配和抵消力矩的需求限制。

- 手册封面将 12.8 m 标为全高，[第 2 页](https://manual.bandai-hobby.net/pdf/424.pdf#page=2) 写作「頭頂高」，没有明确炮管仰角与机械臂姿势。球舱直径、臂长和喷口力臂需另估，不能直接用 12.8 m 作球径。发电功率也不能直接当作关节机械功率。
- [历代设定对照的 BALL 条目](https://www.gundamunofficial.com/archive/specscomparison.html) 将 49 t 归入早期设定。早期资料还给出另一套主推力和 180° 转向 2.2 s。[MAHQ](https://www.mahq.net/rb-79/) 也收录 2.2 s，但未给出起止角速度和喷口策略，不宜用作现代参数下纯机械臂转向的验收值。

## 喷口与机械臂的版本差异

[高达官方机设](https://gundam-official.com/mecha/v3irf494f41cft7b9jn9d4gg) 说明改装来源不同会影响外形与出力。下列示意各自对应具体版本，不能把各图喷口相加。

| 资料 | 能确认的布置 |
| --- | --- |
| [标准 RB-79 手册第 1、2 页](https://manual.bandai-hobby.net/pdf/424.pdf#page=1) | 顶部炮座，球舱下部两侧伸出机械臂。后视与底部特写可见背后两根大管出口朝下，底部四个小喷口呈菱形。壳体两侧各有三个竖排开口。文字说明姿控使用分布式颗粒燃料火箭 |
| [RB-79 鲨鱼嘴过渡型设定图第 2 页](https://manual.bandai-hobby.net/pdf/541.pdf#page=2) | 9 号为底部主喷口，18 号为朝斜后下方的背部主喷口，13 号为顶部和两侧的副喷口。11、12、15 号分别为主臂、副臂和伸缩臂。图下注明是所罗门战役前后投入的过渡规格 |
| [Ver.Ka 手册第 2 页](https://manual.bandai-hobby.net/pdf/531.pdf#page=2) | 双臂增加类似 RB-79C 的副臂，背部双喷口斜朝后下。可对照首选模型，副臂是否作为独立活动质量需另行假设 |
| [RB-79K 手册](https://manual.bandai-hobby.net/pdf/534.pdf#page=1) 与 [万代产品页](https://www.bandaispirits.co.jp/products/search/detail.php?grp_id=5325&prd_id=4543112340962000) | 《第 08 MS 小队》橙色 K 型有双联装炮、绞盘和锚。标准型手册也展示过双联装炮，仅凭炮管数不能认定是 K 型 |

**AMBAC 对照试验应单列改装假设。** [鲨鱼嘴版手册第 2 页](https://manual.bandai-hobby.net/pdf/541.pdf#page=2) 明写该机不能执行 AMBAC 机动，并说明脉冲副喷口可独立机动而耗料较大。这项设定没有否定摆臂引起的机体反转。可以让同一简化模型分别采用锁臂喷口控制、关喷口主动摆臂、摆臂配合喷口三种方案，后两项代表假设加入主动控制。比较时保持初始质量、惯量和目标一致，要求末端机身及关节角速度接近零，并记录关节剩余行程。

公开资料没有给出各喷口独立推力、摆角、脉冲冲量、各臂质量或关节扭矩。外观只用来定位部件和估计相对尺度。关节限位、转动惯量和推进器约束应在简化力学模型中单独设定。

## 当前标定与保留的对照

[五机组](../profiles/ball/rig.json)按总高 12.8 m 对齐炮管上缘与钳底。将 [MG Ver.Ka 第 17 页](https://manual.bandai-hobby.net/pdf/531.pdf#page=9)所在 PDF 图页长边按 1950 像素输出，从 (976,320) 裁切，炮口上缘 y≈104、球心 y≈323、钳底 y≈531。按图高约 427 像素估算，球径约 198 像素，对应 5.94 m。肩根约 (341,421)，肘约 (216,442)。基准用标准型背二腹四，另建[背喷前倾变体](../profiles/variants/ball_slanted/rig.json)。姿态动作及推力额度为研究假设。

公开 STL 原装配的一对下钳向后折回。只按全高缩放会把球舱放大至约 8.26 m。[早期喷口试验](../mobility/morphologies/mounts/summary.csv)保留这个原姿势坐标。另做的[展钳静态件](ball-aligned.json)保留球面 130 个取样点，采用约 5.94 m 的球舱、12.80 m 的总高，炮管上抬约 10.61°。新装配的标定与打印件的等比测量分开保存。[展钳减面复核](ball-aligned-check.json)只比较新装配自身，不能由此确认炮管实际角度或臂长。
