# 换装五机后的 AMBAC 复验

**第四轮**　[甩盾、回转与取刀 · 21 页 PDF](armed/report.pdf) · [离线阅读版](armed/report.html) · [试验与复算](armed/README.md) · [解锁碰撞](index.html#craft=rx78&view=armed&case=rifle&action=early&camera=latch&brake=1&t=7.58) · [斜后甩盾冲刺](index.html#craft=rx78&view=rush&case=oblique&turn=1.6&camera=hull&t=4.8) · [从背包抽刀](index.html#craft=rx78&view=rush&case=powered&camera=rack&t=4.72)

新增独立盾牌和左肩取刀试验。通过同一距离时比较姿态、偏移、速度、耗剂、关节正功和刀臂就绪状态。可分别选择 19 条左手预握刀柄的轨迹和三条从背包取刀的轨迹。[30 米前完成配平](index.html#craft=rx78&view=rush&case=quick&camera=hull&gate=30&ready=1&t=7.236)会打开就绪筛选。[六组基准](armed/rush/crossings.csv)与[变时长结果](armed/rush/retimed/catalog.json)保留独立记录。

**第三轮**　[机动中的双手回收与载荷配平 · 21 页 PDF](turn/report.pdf) · [离线阅读版](turn/report.html) · [复算说明](turn/README.md) · [吉翁号变向](index.html#craft=zeong&view=turn&case=turn&t=22.2) · [右手捕获](index.html#craft=zeong&view=turn&case=turn&camera=r&t=56.36) · [高达持械](index.html#craft=rx78&view=gear&case=rifle&t=3) · [扎古持械](index.html#craft=zaku&view=gear&case=launcher&t=3)

[收缆改向](index.html#craft=zeong&view=turn&case=inbound&metric=drive&t=26.8) · [左放右收](index.html#craft=zeong&view=turn&case=reserve&metric=drive&t=39.52) · [双手再展开](index.html#craft=zeong&view=turn&case=via&metric=bend&t=38.8) · [U15 的 20 秒变向](index.html#craft=zeong&view=turn&case=margin&metric=drive&t=38.8) · [变向与收缆联合改期](turn/reserve/summary.csv) · [直接收回](turn/via/direct/summary.csv) · [二次展开的三组方向复核](turn/via/margin/summary.csv) · [危险路径预检](turn/via/guard/summary.csv)

第三轮沿用第二轮的五台机体，增加两个用户提供的装备集合。吉翁号母机在双手放出后变向并持续转姿。可查阅[移动回收与反例](turn/summary.csv)、[缆线复核](turn/flex/summary.csv)、[放出后的航向更改](turn/retune/summary.csv)、[独立方向验证](turn/heading/summary.csv)、[允许轻微擦流时的变化](turn/edge/summary.csv)和[持械惯量对照](gear/summary.csv)。后文未计手持装备的试验保留当时的质量和工况。

**第二轮**　[肩甲联动、短时擦流与有线回收 · 22 页 PDF](tether/report.pdf) · [离线阅读版](tether/report.html) · [复算说明](tether/README.md) · [举盾](index.html#craft=rx78&view=guard&case=ambac&t=4) · [有线手](index.html#craft=zeong&view=tether&case=dual&t=17.2) · [外缘擦流](index.html#craft=zaku&view=trim&case=brief&t=0.56)

下文的 19 个构型、旧阀表和分离试验均为首轮基准。第二轮另有 11 个带 `revision.json` 的构型，详见[五机制动](trim/summary.csv)、[全向加速度](trim/authority/summary.csv)、[有线回收](tether/summary.csv)和[策略比较](tether/trade/summary.csv)。新记录包含矢量喷口实际位置、方向与肩甲联动。两轮共用同一回放页。首轮的自由分离记录不含线缆。

## 首轮测绘与迁移对照

[16 页中文报告 PDF](report.pdf) · [离线阅读版](report.html) · [可交互回放](index.html#craft=zeong&view=hand&assembly=mounted) · [求解器与输入说明](../recovery/README.md) · [全部阀门](valves.csv) · [实测安装点](sites.csv) · [复验汇总](outcomes.csv) · [同一任务成对比较](paired.csv)

![修正后连接到两侧肘部的手臂模块](figures/zeong.png)

图 1　按用户提供的 MSN-02 网格修复装配。左、右两手和各自的四个黄色矩形口均跟随肘部。手部原始网格、重装与自由分离可在“手部装配”内切换。

**三个需要区分的问题。** 换掉喷口，纯 AMBAC 的关节曲线仍可用。再换关节轴心和质量分布，沿用曲线的 135 个目标全部未通过。按新惯量、碰撞和余量重新求解后，135 个目标全部通过。对于带初始自旋和漂移的恢复，旧分配方法配合新构型并开放全部可用阀时通过 139/142，修正后为 142/142。若保留旧任务规定的供给方式，仍只有 130/147，17 次失败全在铁球的纯姿控组。

所有数字来自下方所列实验，单个任务的步长加密复算不另计样本。以上是特定方向、初值及执行器假设下的有限检验，不能证明任意目标和故障下全局可控。

## 1　打开回放或直接读数

- 在当前研究工作区可打开[预载五机的本地版](../../../../.local-study/registered/index.html#craft=zeong&view=ready)、[分解接口](../../../../.local-study/registered/index.html#craft=zeong&view=hand&assembly=apart)或[双手分离、点火与减旋](../../../../.local-study/registered/index.html#craft=zeong&view=hand&assembly=free_lr_power)。[已安装的独立 GLB](../../../../.local-study/registered/MSN-02-mounted.glb)按准备姿势保存。以上四个链接只在本地生成后可用，不进入数值资料包。
- [不含网格的离线页](index.html)可直接查看力学模型。导入解压目录 `test-MS-models` 或对应 ZIP 可核对整套装备。也可单独导入机体 GLB。文件在浏览器内解析，校验匹配后可随时切换外观、力学、叠加。原始装配缺陷仅在主动切换到“原文件”时复现。页面使用计算轨迹，外观按主骨骼驱动，未使用素材中的动画。
- 在“手部装配”中可点选矩形口，查看推力、排气和遮挡。“全向加速度”显示预备姿势的零合矩平移能力，可在多个布局间比较。单台原始网格能显示的外观仅限对应机体。
- [构型目录](plants/)的每个目录均有 `rig.json`、URDF、用于规划的同名 XML 和可直接打开的 `physical.xml`。**做自碰撞时用 physical.xml**，它以准备角复位，显式启用接触对。规划 XML 的零角仅用于定义坐标。首轮喷口的位置、反力轴和限额见 [valves.csv](valves.csv)，供给与调节由求解器执行。纯 XML 没有外部控制策略。
- [左右手的独立 URDF/MJCF](module/plants/)坐标原点在释放单元质心。MJCF 有四台独立的单向 site motor，控制量为 N。调用 `mj_resetDataKeyframe(m,d,m.key("released").id)` 载入双手同时弹出的初态。此文件只模拟单手自由飞行，分离后的原网格防碰核对由程序另外执行。

## 2　从五份网格得到力学参数

几何来自 `test-MS-models.zip`，SHA-256 为 `af8b173d52d38111f952b125e829c9f8a37413aa980f774059702b3d56326d51`。标尺沿用[项目机设资料与出处](../catalog.json)。源文件名按实际提供的版本记录。RX-78-2、MS-06 的文件名不足以确认它们就是 THE ORIGIN 或 MS-06S。质量、总推力和关节能力是此前标定组沿用的预算。机体几何不提供材料、关节出力或发动机额定值。

| 网格 | 统一缩放 | 基准高 m | 全备质量 t | 总推力预算 kN | 几何测量及解释 |
| --- | ---: | ---: | ---: | ---: | --- |
| [RX-78-2](plants/rx78_ms/rig.json) | 1.010910 | 18.0 | 60.0 | 544.27 | 背包两口，足底每侧两口。零位反力均朝 +Z |
| [MS-06](plants/zaku_ms/rig.json) | 1.003533 | 17.5 | 74.5 | 506.02 | 背包两口，足底每侧一口。头顶高不含突出物 |
| [RB-79](plants/ball_ms/rig.json) | 1.000000 | 12.8 | 25.0 | 235.36 | 两斜口与腹下一口。另选八个凹口作姿控候选。含炮的纵向外接尺寸约 21.93 m |
| [MSN-02](plants/zeong_ms/rig.json) | 1.000001 | 17.3 | 231.9 | 1,833.84 | 裙底前二后五。手部另有每侧四个矩形口 |
| [MP-02A](plants/oggo_ms/rig.json) | 1.000000 | 7.8 | 57.8 | 474.64 | 后方两口随主壳。当前外观含武器约 11.30 × 10.95 × 7.80 m |

旧资料的食人魔标注 11.6 × 14.7 × 7.8 m，未唯一指定姿势与外设。这里按高等比例缩放，保留原文件横向差异，未将展臂件横向拉宽。对食人魔另测试了喷管随转鼓转动的假设。该假设不能由蒙皮权重推出为真实机构。两台人形的高度采用足底至盔顶，其他三机用总高。绑定姿势外接范围与准备姿势、全行程包络、惯性代理盒各有不同。

[测量程序](../../../../ambac/twin/ms_scan.py)读取节点、蒙皮与绑定矩阵，转为 X 前、Y 左、Z 上。对人工圈定的候选出口拟合口沿平面、圆心、半径或四角。反力轴与排气方向相反，开口朝向需结合局部形态确定。原始顶点索引、轴心、残差、尺寸和变换在 [ms_points.json](../../../../ambac/twin/ms_points.json)。五台主构型共 38 个记录点，含 22 个主口或足底口、8 个铁球候选和 8 个手部矩形口。所有衍生构型合计 125 个安装校验。**未把未识别的姿控阀伪称为网格测得**，旧姿控组与新增假设在阀表中区分。

| 机体 | 零位实测主口中心 (X, Y, Z) m | 单位反力轴 | 运动限制 |
| --- | --- | --- | --- |
| RX-78-2 | (−1.714, ±0.667, 2.400) | (0, 0, 1) | 准备姿势会喷到腿。背包预摆 14°，足底随踝动 |
| MS-06 | (−1.958, ±0.577, 2.656) | (0, 0, 1) | 同样有遮挡。背包预摆 12°，足底随踝动 |
| RB-79 | (−4.421, ±1.749, −3.064) | (0.5, 0, 0.866) | 腹下第三口位于 (0, 0, −5.439)，反力朝上 |
| MSN-02 | (3.402, ±2.990, −7.590) | (0, 0, 1) | 前两大口，各约 528 kN。后五小口各约 119 kN |
| MP-02A | (−2.813, ±3.421, 0) | (1, 0, 0) | 主算例取刚性主壳安装，对照 `oggo_ms_turn` |

[基准构造](../../../../ambac/twin/ms_model.py)从各构型的简化箱体按解析法合并惯量。标记 `_ms_ports` 的对照只改变主要出口线和安装父体。`_ms` 同时更新转轴、近似质量分布、碰撞与小口位置。总预算留 10% 给共享姿控组，单阀上限不可直接相加。RX 与扎古足底力作用点分别沿出口线再向下移约 187 和 158 mm 以离开代理盒。未摆动时这不改变力矩，摆动时是近似。人形背包预摆绕安装枢轴计算，预摆配置不再叠加一份 15° 权限。

[初态审计](preflight.csv)发现首次调整后 RX 小腿盒和脚踝有 5 组超过 20 mm，最大 40.65 mm。把小腿盒下边界从距踝约 0.324 m 校准到约 0.523 m，保留连杆质量及接触检查，147 个原初态均可载入。每个身体状态输入都保留原关节角、角速和速度方向。

## 3　吉翁号的双手为何曾经错位

[接口变换](../../../../ambac/twin/ms_mount.py)将 15、25 号骨骼上的插销与 16、26 号骨骼上的圆孔相配。原文件中孔心到销尖相距约 3.246 m。每侧前臂、手指和四块黄色开口同属一个释放单元。以销轴定朝向，保留绕轴的原扭转，假定插入 0.25 m，所有四角连同单元一起刚性变换。销半径 0.291 m，孔半径 0.375 m。此配准不能证明实际锁扣机构或供能方式。

![母机与已分离的两手](figures/powered.png)

图 2　自由飞行试验。矩形口位置由模型读出，作为可独立控制的喷口是研究假设。母机装配状态下不向这些阀供给推进剂。

- [重写与回读](mount.json)保留 21 张纹理，22,971 个顶点重新求世界坐标，最大误差 0.00167 mm。准备姿势每侧为肩俯仰 6°、外展 19°、肘 36°，手对裙部间距左 0.492 m、右 0.506 m。[全零角会穿裙甲](hand_clearance.csv)，不应当作正常复位姿势。
- [第一次沿运动核查](hand_motion_initial.json)有 8 行手与外壳相交。补上拇指及裙甲外扩段的碰撞形状后，重新求解。[标准轨迹](hand_motion.csv)和[分离准备轨迹](staged_motion.csv)合计 327,348 个口位采样。相对 MuJoCo 测点最大差 1.10 × 10⁻¹³ m，未见手和外壳、对臂相交，最小手壳间隙 47.6 mm。这个数字验证两份坐标变换的一致性，不能用来声称实物加工精度。
- [独立查看器校验](view_checks.json)可复核装配网格、原装网格和分离状态，手部核对的是全部 32 个角点。切换单元时，喷口应随对应手走，母机肘销应留下。
- [原生 GLB 骨架核对](native_glb_checks.json)用标准 GLTFLoader 直接加载修复后的文件，不加载项目查看器。每次只让一侧肘骨绕自身 X 轴转 0.8 rad。该侧口沿最远移动 1.446 m，另一侧保持不动。初态与 physical.xml 最大偏差小于 0.001 mm。

## 4　转姿曲线与求解器能否迁移

纯 AMBAC 组从零线动量、零角动量出发。每机 26 个正负主轴与斜轴的 1° 目标，另有 1 个绕 (−1, 1, 1)/√3 的 30° 复合目标。试验跟踪关节角、速率和加速度参考，力矩按当前系统重算。全程无推力，放手后用浮动根实际姿态测误差。拒绝前向仿真的动作也留在分母内。

| 机体 | 旧构型 30° 用时 s | 原动作移植到新几何 | 重解 1° 中位 s | 重解 30° 用时 s | 回环数 | 30° 正机械功 kJ |
| --- | ---: | --- | ---: | ---: | ---: | ---: |
| RX-78-2 | 1.24 | 偏 2.528° | 0.16 | 1.28 | 0 | 219.2 |
| MS-06 | 1.28 | 偏 2.620° | 0.16 | 1.28 | 0 | 253.6 |
| RB-79 | 24.24 | 未通过几何检查 | 0.72 | 17.16 | 3 | 200.1 |
| MSN-02 | 31.68 | 未通过几何检查 | 1.60 | 88.00 | 20 | 23,512.9 |
| MP-02A | 32.40 | 未通过几何检查 | 0.28 | 48.00 | 10 | 338.5 |

[逐机结果](shape.csv) · [普通方案](ambac/summary.csv) · [接触约束方案](ambac/guarded_summary.csv) · [完整 30° 轨迹](ambac/guarded/)

加入碰撞约束后，旧构型 135/135，仅换主口重放 135/135。全量换装直接重放 0/135，其中 65 条前向检验拒绝，70 条未达终点判据。普通重解为 114/135，进一步用近接触点的雅可比约束关节路径，再以几何检测和双步长正向积分验收，达到 135/135。88 s 是找到的可行解，不是最快时间下界。低耗剂不等于低能耗，吉翁号的 20 次回环尤其昂贵。

### 带初始自旋、漂移和故障的闭环恢复

固定初态、目标、阀故障时刻与 45 s 截止。原归档有五组同一漂移初态的两种供给方式，合并后得到 142 个独立任务。保留旧供给对照时保留 147 个任务。控制器 25 Hz，MuJoCo 步长 0.01/0.005 s，近接触区额外细分，关机后留两秒无动力验证。终态误差阈值、动量和代价函数见[求解器手册](../recovery/README.md)。

| 实验组 | 通过数 | 解释 |
| --- | ---: | --- |
| 历史原任务 | 147/147 | 旧几何、旧阀供给 |
| matched 和 corrected_matched | 各 130/147 | 保留旧供给方式，铁球纯姿控组失败 17 条，延长至 90 s 仍未通过 |
| legacy → ports → full | 141 → 141 → 139 / 142 | 全阀供给，旧分配方法。仅换主口和全量换装分开测 |
| corrected_old → corrected_ports → corrected | 141 → 141 → 142 / 142 | 同样的 142 条，使用有界分配。新构型的 139 个原本成功任务仍都成功 |
| steered 与 slewing | 各 58/58 | 人形固定预摆与从中位转到工作角。准备期间切断背包阀 0.48/0.40 s |
| drums | 28/28 | 食人魔转鼓安装假设。相对主壳固定，配对耗剂中位差 −0.312 kg，正功 +0.308 kJ |
| [新样本 20…39](holdout/summary.csv) | 98/100 | 各阀独立只剩 70%…100% 额定推力，含突发阀故障 |
| [独立样本 40…59](validation/summary.csv) | 100/100 | 继续使用同一控制器和截止时刻 |

`ball_intact` 和 `ball_intact_moving` 暴露了旧容量 LP 在极小可用方向上缩放失稳的问题。改为直接求有界最大可用力。另一次 `ball_probe_003` 的约束冲突涉及非硬性行程储备，局部重试仅撤去该储备，保留阀、供给、力矩、限位和末端检查。[同一控制器旧构型与新构型](paired.csv)共同成功的 141 条中，逐任务新减旧的中位数分别为关机 +0.12 s、耗剂 +3.83 kg、正功 +0.33 kJ。

新样本的两次失败均保留。扎古 `035` 在 45 秒时仍有微小关节残速，[放宽时限](followup/summary.csv)后 47.48 s 达标。吉翁号 `032` 初态手部与裙部确有交叠，拒绝加载，未改抽样。[本机单步计时](timing.json)共 12,962 次，控制更新中位 1.77 ms，P95 为 3.25 ms，最大 8.52 ms。计时不含建模、整条轨迹规划、外观碰撞复核和报告。

## 5　全向推力与连续变向

下表每行都在准备姿势固定关节。大口最多 15°、30°/s，足底最多 10°、45°/s。比较允许 0.50 s 指向准备后的能力。预摆型以前置固定角作为初态，背包不再占第二份摆角。力矩关于当时总质心配平，保留单向阀、共享组和关节承载约束。以二阶锥规划求射线可达值，球面 2,562 方向按面积加权。第一列是可行力集合内接球半径换算的保守全向值，峰值另有上界。单位均为 m/s²。

| 主构型 | 全向保证 | 球面均值 | 峰值 | 人形背包预摆后均值 / 峰值 |
| --- | ---: | ---: | ---: | ---: |
| RX-78-2 | 0.439 | 0.633 | 1.448 | 0.756 / 8.274 |
| MS-06 | 0.321 | 0.464 | 1.054 | 0.553 / 6.096 |
| RB-79 | 0.390 | 0.825 | 4.999 | — |
| MSN-02 | 0.457 | 0.792 | 7.666 | — |
| MP-02A | 0.369 | 0.747 | 7.974 | — |

[包络、质量、惯量与轴向数值](envelope/summary.csv) · [正负方向平移及力矩](envelope/signed.csv) · [逐方向控制解](envelope/solutions/) · [原网格静态检查](skin.csv)

两个背包中位均向腿排气，控制器会封锁。用 5° 扩散半角、0.25° 步长试摆，准备姿势首次排气畅通为 12.25° 和 10°。预先让出排气线能显著提升强方向，最弱方向几乎不变。五台主构型加上假设的分布姿控阀后，26 个平移方向和 26 个转动方向均可配出。仅从辨认出的口沿，不能推导这一结论。吉翁号双手脱离后若母机仍保有原推力预算，其全向值与峰值变为 0.505 / 8.472。释放时付出的冲量与补偿代价须另算。

### 先后退 60 m，再沿三维航向加速

第 11.2 s 质心到 (−60, 0, 0) m，速度 (−24, 0, 0) m/s。随后花 12 s 做三轴变向，末段配平推进 2 s，25.2 s 关机，再滑行 2 s。末速度方向相对原后退方向偏 33.226°，沿 (−0.8365, −0.4830, 0.2588)。正负 180° 指机体滚转，不是速度掉头。回转半径按变向段瞬时曲率计算，不能用峰值速度和另一时刻的加速度相除。

| 机体 | 关机速度 m/s | 最小曲率半径 m | 该时速度 m/s | 该时法向加速度 m/s² | 变向段峰值 m/s² | 等效耗剂 kg | 关节正功 kJ |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| RX-78-2 | 112.29 | 521.17 | 49.98 | 4.79 | 5.78 | 3,747 | 5.06 |
| MS-06 | 73.05 | 339.74 | 37.05 | 4.04 | 4.10 | 3,139 | 7.54 |
| RB-79 | 79.12 | 549.17 | 36.48 | 2.42 | 3.70 | 1,239 | 8.85 |
| MSN-02 | 109.60 | 607.00 | 53.18 | 4.66 | 5.30 | 13,498 | 0 |
| MP-02A | 113.22 | 617.89 | 53.93 | 4.71 | 5.54 | 3,502 | 0 |

每 40 ms 用区间平均速度和速度差求曲率。以 RX 为例，最小半径在 15.42 s，法向加速度在 17.46 s 才达到峰值。表中的该时值对应 `lateral_at_radius_m_s2`，峰值对应 `lateral_m_s2`。

[机动与失败对照](departures/summary.csv) · [不可行性证据](departures/certificates/) · [喷流复核](departures/exhaust.csv)

五条主路径均通过两档步长。人形使用准备好的背包和足底，允许腿部调向。固定关节时，RX 和扎古末速分别变成 109.71 和 70.77 m/s，耗剂也较低。铁球展臂 70°，用变化的喷管指向，和扎古同取另一侧滚转。铁球将转段延至 16 s 的对照也通过。直臂、去掉预定调向的铁球和反向滚转的扎古三条离散计划不可行，分离超平面证据仅排除对应的离散任务。吉翁号、食人魔该次固定肢体的方案正功为零，未计喷管伺服、锁止、发电与储压。

对 43,590 个喷口活动样本，用移动原网格检查主口、足底和已映射候选。直接从作用点作垂直于喷轴的截面时有 21,570 个样本切到安装件自身，未切到其他骨骼。以真实口沿下游 32 mm 为起始裁切面后，有效工作区未检出干涉。两种定义都保留。未建模喷管内流、边界层或受热，未把额外假设的全部姿控口都当作外观已验证。

## 6　铁球的姿控盲区和主动抬臂

保留姿控组、关闭主推进。铁球现有可用力螺旋矩阵秩为 6，但非负推力只能覆盖 14/26 个纯平移和 13/26 个纯转动试探方向。秩不能代替单向约束。原来的 28、29 号阀靠近转轴座，代理检查与实物网格有差异。把这两个已有阀移到固定边沿下方约 70 mm，中心 (2.602, ±2.919, −5.111) m，引入 `ball_ms_bracket`。这是待验证的改装假设，未增加推力预算。

| 方案 | 原 108 条中通过动力学及两口排气检查 | 168 条扩展对比 | 其中新留出的 60 条 |
| --- | ---: | ---: | ---: |
| 现有布局 | 29，动力学通过 36 条 | — | — |
| 只移动安装座 | 83 | — | — |
| 另选一侧肩角 | 101 | — | — |
| 为能让开的阀保留间隙 | 106 | 164 | 58 |
| 丢阀后重新评估 | 107 | 166 | 59 |
| 对称双臂也参与选择 | 108 | 168 | 60 |

[安装位置实验](placement/outcomes.csv) · [姿势策略](guidance/outcomes.csv) · [成对比较](guidance/paired.csv) · [阀失效实例](guidance/balanced/ball_fresh_093/feedback.json)

108 条来自旧归档的 28 条和流号 20…99 的 80 条。扩展组增加 100…159 的 60 条，前 108 条重叠，不重复相加。对姿势候选先检查活动阀列秩及严格正的零空间组合，再检查角度扰动和插值路径，最后让控制器实际移动肢体。双臂策略中 82 条选了成对肩姿，触发 82 次复核，其中 3 次重选，两个移动阀共核对 464,152 个排气样本，未检出相交。

`ball_fresh_093` 的左臂锁死。右臂原姿势遮挡 7 号，1.6 s 时再失去 9 号，等到 90 s 也未恢复。重新选姿后外展从 6° 调到 20°，7 号恢复，22.16 s 达标。`071` 原策略到 46.12 s 才达标，双臂方案为 30.08 s。共同成功样本中时间和耗剂的配对中位差接近零，改善集中在难例。

## 7　自碰撞和受损恢复

- [自碰撞强度及传导](contacts/summary.csv)测试五机左臂或鼓与身体接触、两台人形双脚互撞，入射关节速度 12 或 28°/s。每条先让系统被动接触，再从同初态主动恢复。14/14 通过。吉翁号 28°/s 组被动法向冲量约 54.48 kN·s，躯干角速度相对无接触对照变化约 2.56°/s。主动控制下法向冲量约 47.37 kN·s。连杆子树动量账用于复核关节传导。[调成零总角动量的对照](contacts/ambac/summary.csv)也有 14/14 在无喷流下停稳。内部碰撞会传冲量和耗散能量，不能清掉原本非零的系统总动量。
- [运动中冲量与故障](events/summary.csv)从各机重算的复合动作中选最靠近 45% 且关节速率达到峰值 30% 以上的采样。分别锁死左侧、失去左侧、施加偏心冲量、脱落再受冲击，人形另做失腿。22/22 恢复。4 条涉及人形的冲击任务会瞬时超额定关节速度，峰值约 1.36 倍。双脚对撞也有扎古约 1.07 倍的超速。恢复成功未保证结构完好。
- [电机失效而铰链仍可摆动](passive/summary.csv)较难处理。八个关节在 48 s 内两档步长都通过的数量依次为无阻尼 2、带假设阻尼 7、放行至限位 4、动量控制 6。吉翁号肘部用动量控制时两档步长判定不同，食人魔转鼓四种策略均失败。被动关节没有驱动力矩。不能用整支锁止的成功率替代失驱结果。

## 8　可分离的手部单元

### 脱开接口和离开母机是两个判据

本组假定每个可释放单元占前臂质量的 90%，约 11,019.888 kg。单手和双手脱离后母机分别约 220,880.112 与 209,860.224 kg。肘关节和销留下。给予接口等大反向瞬时冲量，脱离单元继承释放前质心速度和自转，并单独积分。未模拟线缆、再捕获或连接件强度。三角网格用于检查接口、母机、另一只手和喷流。分离后若重新撞击，到首次交叠为止，判该方案失败，没有用未建模的碰撞反作用继续预测。

[理想分离](release/summary.csv)有 2 条不拆对照和 12 条拆手。后者在摆臂中与自旋中各测试左、右、双手，无弹出冲量或每侧 8,000 N·s。只看母机时 14 条都能恢复。独立积分脱离单元并检查网格，12 条直接分离都在 0.05 至 0.57 s 内撞回自身销轴。零弹出力也会因带走动量而改变母机状态。

| 方案 | 两档步长都能脱开且避碰、避开排气 | 记录 |
| --- | ---: | --- |
| 运动中直接拆 | 0/12 | [直接拆](separation/recorded.csv) |
| 静止时锁臂，每侧弹出 8,000 N·s，滑行 1 s 后解锁恢复 | 3/3 | [静止对照](separation/braced.csv) |
| 同样两种运动中，原地锁臂后滑行 1 s | 2/6 | [短等待](separation/paired.csv) |
| 相同操作滑行 4 s | 4/6 | [长等待](separation/delayed.csv) |
| 先稳躯干和速度，不要求恢复开臂角度 | 5/6 | [只稳机身](separation/settled.csv) |
| 先恢复已验证的发射姿势，再锁臂弹出 | 6/6 | [恢复开臂角](separation/restored.csv) |

后三组和 1 s 的运动中锁臂组均为两种初态 × 三种拆手选择。碰到母机姿控排气时允许离线关掉冲突阀再试，每次尝试在对应目录 attempts.json 中。最后一组均一次通过，未关阀。静止弹出的双手约 0.31 s 脱销，分离功约 6.51 kJ，母机含等待于 7.16 s 关机，耗剂约 10.95 kg。这里的复位要求只为确保接口离开时的开口。普通 AMBAC 留姿仍然开放。

### 分离后点火

单元上的四个矩形约为 0.297 × 0.731 m。以其口沿平行法向作喷流，四列力螺旋共秩 3，力方向秩 1，力矩方向秩 2。对角口不必等开，质心略偏时要按力臂配比。用限定为非负的阀门份额求无力矩直推。装配时四口全关，分离后每口单独假定 20 kN 上限。用四角外扩的矩形喷流核对脱离单元自身、母机和另一手，排气长度 34 m，起点在下游 32 mm。分离仿真每 10 ms 核对，另以 5 ms 复查。外环发令仍为 40 ms。

[16 组试验](module/summary.csv) · [标称双手解](module/coordinated_lr/result.json) · [一体化轨迹](module/coordinated_lr/combined.npz) · [分段控制](../../../../ambac/twin/ms_pod_control.py)

- 只滑行会留下约 0.434°/s。第 1 秒只有各手第 4 口排气畅通，四口联动的直推解会喷到母机。单开第 4 口 0.40 s，给 1,000 N·s 会增旋，2,000 和 4,000 N·s 会穿过母机喷流，8,000 N·s 在 2.08 s 撞壳。
- 标称 `coordinated_lr` 在母机预先关闭 16、20 号姿控阀。每手第 2 秒开 4 号口 0.40 s，12.5 kN，冲量 5,000 N·s。母机 7.16 s 关机，四口到 7.52 s 才都能用。第 8 秒起三段各 1.2 s，取本体系角动量 h，积分 dh/dt = h × (I⁻¹ h) + Bτu，在终点 h = 0 的约束下尽量少用推进剂，独立 MuJoCo 复算。单次投影制动仍有 0.056°/s。
- 11.60 s 停喷并验至 13.60 s。双手各转约 80.28°，峰值角速 9.62°/s，末角速小于 3 × 10⁻⁹ °/s。两手合计等效耗剂 13.31 kg，另计母机 10.95 kg。排气半角 3°、5°、7° 都通过。**双手仍各以约 1.63 m/s 漂移**，未指定最终指向或返回位置。这一组有 12/16 满足几何，8/16 同时达到两秒无动力减旋要求，含故意失败的对照。

### 改变手部惯量后再次测试

[已知参数](module/transfer.csv) · [25 Hz 观测估计](module/observed/summary.csv) · [估计器](../../../../ambac/twin/ms_pod_observer.py)

保持质量、质心、外形和弹出冲量不变，惯量张量整体乘 0.8、0.9、1.1、1.2，另测左 0.8 右 1.2。按新惯量调整初始角速度，确保给予的角冲量保持一致。复用标称推力序列，没有一组同时通过排气和减旋检查。保持 8 s 开始但重解可过 3/5。另两组角速慢，喷流还对着母机。按最大惯量倍数推迟制动到最多 9.20 s 后重解，5/5 通过。

进一步隐藏每侧的实际倍率。只取 2.0 到 2.4 秒的 11 次测量，用 k Δ(R I₀ ω) = ∫R τ dt 最小二乘估计每侧 k。母机停喷后等两手全部开口连续 6 个采样点畅通，随即读取当前角速，重解三段阀指令。标称构型从 7.72 s 制动，双侧 1.2 倍时从 8.48 s 制动。含原有 5 条、标称和另抽的 12 条共 18/18 通过。新样本左右倍率分别在 0.8…1.2 间取样，每手冲量 4,500…5,500 N·s，散角 3°…7°。全部用两档步长独立决定触发点，无需读制动时刻以后的观测。假设已知推力和作用点、姿态和角速无噪声、已知惯量轴比。未证明对未知质心、一般非对角惯量误差、测量噪声或延迟仍然有效。

## 9　复算顺序

当前数值、截图、报告和曲线已保存。下列命令供重做整轮实验，生成步骤会覆盖对应的实验子目录，建议在项目副本内执行。只想试一个任务可直接使用[三个小型输入](examples/)与[求解器操作说明](../recovery/README.md)，无需重新运行批处理。

```sh
# 在项目根目录，使用已激活的虚拟环境
python -m pip install -r requirements-dev.txt -r requirements-twin.txt
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
zipfile="${AMBAC_MS_ARCHIVE:-$PWD/assets/test-MS-models}"
ms=results/twin/profiles/ms

# 校对绑定姿势，生成私有装配件、接触模型和安装表
python -m ambac.twin.ms_scan "$zipfile" --check
python -m ambac.twin.ms_mount "$zipfile"
python -m ambac.twin.ms_audit --archive "$zipfile"

# 基于 recovery/feedback 中已归档的输入进行比较
python -m ambac.twin.ms_trials --workers 8
python -m ambac.twin.ms_holdout --workers 8
python -m ambac.twin.ms_holdout --validation --workers 8
python -m ambac.twin.ms_followup
python -m ambac.twin.ms_ambac --workers 8
python -m ambac.twin.ms_ambac --guarded --workers 8
python -m ambac.twin.ms_envelope --level 4 --workers 8
python -m ambac.twin.ms_depart
python -m ambac.twin.ms_exhaust "$zipfile"
python -m ambac.twin.ms_contacts
python -m ambac.twin.ms_events
python -m ambac.twin.passive_study --cohort ms

# 铁球安装与姿势对照
python -m ambac.twin.ms_placement
python -m ambac.twin.ms_followup --placement
python -m ambac.twin.ms_placement --guidance

# 吉翁号分离、点火和惯量敏感性
python -m ambac.twin.ms_release
python -m ambac.twin.ms_separation "$zipfile"
python -m ambac.twin.ms_module "$zipfile"
python -m ambac.twin.ms_module "$zipfile" --transfer
python -m ambac.twin.ms_pod_observer "$zipfile"

# 原三角网格独立核对，汇总及计时
python -m ambac.twin.ms_mesh_trace "$zipfile"
python -m ambac.twin.ms_mesh_trace "$zipfile" --extensions
python -m ambac.twin.ms_mesh_trace "$zipfile" --guidance
python -m ambac.twin.ms_summary

# 本机验证使用 Node、Chrome、Noto Sans CJK SC 和 Playwright
npm ci
python scripts/ms_glb_check.py
python -m ambac.twin.ms_view --local "$zipfile"
python scripts/ms_view_check.py --archive "$zipfile" --mounted .local-study/registered/MSN-02-mounted.glb
python scripts/ms_view_check.py --private --capture "$ms/figures"
python scripts/ms_report.py
AMBAC_MS_ARCHIVE="$zipfile" python -m pytest -q tests/test_twin_ms*.py tests/test_twin_state*.py
```

不加载原网格时可直接 `npm run build:ms` 重建不含网格的离线页。依靠随附记录，`python scripts/ms_report.py` 可单独生成报告。上轮失败的 [hand_motion_initial.json](hand_motion_initial.json) 是更改碰撞盒前的历史快照。当前重算会保留它而更新修正后的记录。换新压缩包不能盲用旧测点，先用 `ms_scan --output` 另存并重新确认骨骼、开口、标尺和反力方向。

只从输入状态计算一次分离跃变可运行

```sh
python -m ambac.twin.ms_release --input "$ms/examples/brace.json" --sides lr --impulse 8000 --output results/twin/custom/release.json
```

此命令输出守恒账、两手刚体状态和母机状态。独立的离销和喷流判定见 `ms_separation` 和 `ms_module`。所有可行性结论限于已验证的刚体、阀限制和轨迹。工程应用还要验证管线、线缆、结构载荷、热流、真实惯量和燃料消耗引起的质量变化。
