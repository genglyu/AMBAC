# 五机独立标定与转向试验

本页记录原标定。使用 `test-MS-models.zip` 重新测量后的数据见[五机换装复验](ms/README.md)、[研究报告](ms/report.pdf)、[交互检查](ms/index.html)与[恢复求解器](recovery/README.md)。带 `_ms` 后缀的构型使用新的关节和喷口，旧编号保持原有含义。

[五机参数工作簿](AMBAC-five.xlsx)　·　[五页报告及交互回放](../profiles.html)　·　[PDF](../AMBAC-profiles.pdf)　·　[球面与方向查询](../mobility.html#rx78_design_nominal_500)　·　[总报告第 34–38 页](../AMBAC-twin.pdf#page=34)

工作簿的 11 张表可按构型、名称和姿势筛选。前 3 张分列原始资料、借用预算和读图方法。中间 5 张给出包络、关节、喷口、惯量与几何。后 3 张汇总标定的平移、转向与连续变向结果。重算后如需刷新工作簿，另装 openpyxl 3.1.5 并运行 `python scripts/twin_tables.py`。

## 哪些量有原始依据

| 研究对象 | 万代给出的尺寸 | 用于标定的基准 | 数值文件 |
| --- | --- | --- | --- |
| [RX-78-02 THE ORIGIN](../references/rx78.md) | [头顶高 18.0 m](https://manual.bandai-hobby.net/pdf/89.pdf#page=1) | 足底到盔顶。质量、功率和推力借用 [RX-78-2](https://manual.bandai-hobby.net/pdf/221.pdf#page=2) | [URDF](rx78/rx78.urdf) · [MJCF](rx78/rx78.xml) · [参数](rx78/rig.json) |
| [MS-06S 红扎古](../references/zaku.md) | [头顶高 17.5 m](https://manual.bandai-hobby.net/pdf/815.pdf#page=2) | 经典夏亚专用型，不计天线、举枪。小腿保留辅助喷口 | [URDF](zaku/zaku.urdf) · [MJCF](zaku/zaku.xml) · [参数](zaku/rig.json) |
| [RB-79 铁球](../references/ball.md) | [全高 12.8 m](https://manual.bandai-hobby.net/pdf/424.pdf#page=1) | 按单炮上缘到夹爪下缘。借用 [Ver.Ka 侧视图](https://manual.bandai-hobby.net/pdf/531.pdf#page=9)的比例 | [URDF](ball/ball.urdf) · [MJCF](ball/ball.xml) · [参数](ball/rig.json) |
| [MSN-02 吉翁号](../references/zeong.md) | [全高 17.3 m](https://manual.bandai-hobby.net/pdf/222.pdf#page=2) | 无腿型，按含顶角解释。裙甲下有前两大、后五小喷管 | [URDF](zeong/zeong.urdf) · [MJCF](zeong/zeong.xml) · [参数](zeong/rig.json) |
| [MP-02A 食人魔](../references/oggo.md) | [长宽高 11.6 × 14.7 × 7.8 m](https://bandai-a.akamaihd.net/bc/img/model/b/1000091948_10.jpg) | 盒面未标姿势。这里解释为双鼓中立、收臂的包络 | [URDF](oggo/oggo.urdf) · [MJCF](oggo/oggo.xml) · [参数](oggo/rig.json) |
| 食人魔展臂对照 | [投影图](https://www.dalong.net/reviews/etc/ex35/p/ex35_mb0008.JPG)估为 20.9 × 14.7 × 14.2 m | 以横宽为标尺。独立起始装配，未模拟收展过程 | [URDF](variants/oggo_deployed/oggo.urdf) · [MJCF](variants/oggo_deployed/oggo.xml) · [参数](variants/oggo_deployed/rig.json) |

- [尺寸表](dimensions.csv)逐构型列出刊载值、零位与准备姿势的包围盒。原始机设未注明的长或宽留空。模型包围盒不包括喷口标记、小天线或手持物。屈膝和踝转时脚尖可能低于直立足底，故准备姿势的高度可能高于头顶高。
- [坐标表](coordinates.csv)给出 490 行固定基座坐标，覆盖各构型的零位和准备姿势。机体原点由各自的主刚体定义，+X 向前、+Y 向左、+Z 向上。坐标以米计。关节轴和喷口反力轴均为单位向量。排气方向与反力相反。表内单阀上限不保证各阀可同时开满。
- [机设目录](catalog.json)和[参数源文件](../../../ambac/twin/design_data.py)记录逐项网址、图稿像素和版本。标为 bandai 的数值来自万代刊物，proxy 是借用其他版本的预算，compilation 是[规格汇编](https://www.gundamunofficial.com/mslibrary/universalcentury.html)的选值。后者包括扎古与吉翁号总推力、食人魔质量与总推力。全备减本体没有直接用作可用燃料。
- [刚体构造](../../../ambac/twin/design.py)按图稿比例设置关节位置。例如 RX 肩、肘、髋、膝、踝距足底约 14.99、12.67、10.85、6.88、1.69 m，扎古约 14.92、12.41、10.50、7.11、2.15 m。数字的小数位方便复算，线稿读数不具备厘米精度。套件活动范围、网格体积、纹理和装饰不参与力学求解。
- 每个 rig.json 里的 links 包含近似刚体、质量、质心和惯量，joints 与 ports 使用各自父连杆的局部坐标，reference_pose_deg 为起始关节角。人形各 20 个活动轴，三台特殊机各 6 轴。质量拆分、部件箱体、关节能力、喷口开度分配、响应与摆角是研究假设。承载、散热、供电上限没有从设定发电机功率推断。
- [RX 外观](rx78/appearance.json)与[红扎古外观](zaku/appearance.json)按头顶高重标骨架和网格。另三份外观仅供工作区对照。原姿势的[喷口测量](../references/landmarks.json)服务于独立的[安装点敏感性实验](../mobility/morphologies/mounts/summary.csv)。五机标定组不把这些坐标直接当成绝对安装位置。

## 先看怎样转，再看怎样飞

[全向平移](fields.csv)每组 10,242 个方向，保持关节姿势、质心合力矩为零，大喷口可预转 0.5 s。姿控总供给在额定预算内占 10%，另做 5% 和 15% 的对照。额外三个构型是扎古 48,500 kgf、铁球背喷倾斜约 46.3°、食人魔展臂。共 18 组，选 144 个方向做实际点火复核。各目录 envelope.json 记录配平、最弱方向与点火，envelope.npz 保存逐方向分配，[sphere.npz](sphere.npz)含方向、面积权重和加速度。最弱值取可行集的内接球界，球面均值按面积加权。

| 构型 | 最弱 / 均值 / 最强 m/s² | 复合 30° 复位 / 留姿 s | 同角锁臂喷口 s | 连续机动末速 m/s | 转向段最小半径 m |
| --- | --- | ---: | ---: | ---: | ---: |
| RX-78-02 | 0.461 / 0.994 / 8.176 | 8.64 / 1.04 | 4.92 | 117.40 | 589.56 |
| MS-06S | 0.408 / 0.776 / 4.671 | 8.64 / 1.16 | 5.72 | 70.16 | 312.35 |
| 铁球 | 0.454 / 0.957 / 6.344 | 24.24 / 24.16 | 4.12 | 94.21 | 559.53 |
| 吉翁号 | 0.302 / 0.892 / 7.663 | 24.72 / 22.08 | 5.32 | 107.68 | 583.56 |
| 食人魔收臂 | 0.474 / 0.907 / 7.959 | 37.76 / 37.64 | 4.88 | 114.00 | 605.75 |
| 食人魔展臂 | 0.474 / 0.900 / 7.955 | 19.68 / 9.00 | 5.28 | 113.09 | 602.63 |

1. [1° 逐轴](turns/rows.csv)从静止绕 (−1, 0, 1) 三分量组合的 26 条非零归一化轴转动。每台分别只动关节，或保持关节角、只用姿控喷口。6 个构型共 312 次，复核每组的第 9 个方向，共 12 次半步长。回放可看[收臂与展臂](../profiles.html#play/oggo/ambac/blocks/oggo_ambac_08_100_100_6)。姿势切换成本不在试验计时内。
2. [大角度](attitude/rows.csv)在同一轴 (−1,1,1)/√3 上测 30°。纯关节复位组连续重复同一闭环。自由终姿组允许最后一段保留行程。重型机臂的加速负担和机构净空可抵消留姿的收益。[RX 试验](../profiles.html#play/rx78/slew/blocks/rx78_slew_combined_open)的自由终姿正功约 216 kJ，闭环复位约 2,608 kJ。原设[吉翁号采用推进姿控](https://manual.bandai-hobby.net/pdf/682.pdf#page=9)，这里的主动摆臂是附加假设。
3. 喷口组还测偏航 90°、[三轴半圈](../profiles.html#play/zeong/slew/blocks/zeong_slew_half_rcs)、俯仰 90°、跨 ±180° 与异向起止等。使用四元数最短相对转动，外环 25 Hz。一般以 600 Hz 积分，吉翁号纯关节以 1,200 Hz 积分。60 条主试验均以双倍频率复算。先关掉喷口和全部关节力矩，再检查整段 2 s 内的位置、速度、姿态、角速度和关节漂移，阈值依次为 0.1 mm、0.01 mm/s、0.001°、0.001°/s 和 0.001°。120 次均通过，最大目标偏差 0.000047°。改变质量或混入测量延迟后须重新验证。
4. [后退再变向](departures/summary.csv)用同一 11.2 s 门槛，退至 60 m，速度为向后 24 m/s。再用 12 s 滚转和转向，最后 2 s 维持力矩配平的持续推力。25.2 s 关机，另滑行 2 s。躯干滚转 180°，速度方向只转 33.23°。半径来自实际速度与法向加速度，随速率变化，不能按半径直接排名。试验统一用 51° 的附加转向脉冲，另做 200 Hz 复核。铁球改用[斜置双背喷](../profiles.html#play/ball/depart/blocks/ball_slanted)可把末速从 94.21 提高到 124.34 m/s，相应等效耗剂从 1,297 增至 1,686 kg。单喷口方向和支点有较高不确定性。
5. 每次试验质量固定。等效耗剂按各阀标量冲量之和除以 220 s × 9.80665 m/s² 换算。正功累加各轴正的力矩乘角速度积分，不计静载损耗和能量回收。关节和喷管仅在模型限额内优化。时间只比较给定候选，未证明全局最优。[双机持盾](../equipment.html#guard)、[变质量](../operations.html#pack_replay)和[月面跳跃](../operations.html#left)另用共用刚体。

## 任意朝向的连续控制上界

[计算代码](../../../ambac/twin/profile_attitude.py)及[带正负号的出力表](attitude/certificates.json)给出固定起姿、零外扰、零质心加速度、初末角速度为零、连续可调阀门下的一种构造。仅使用净空允许的姿控喷口。允许关节电机维持姿势。控制点火阶段用直接的牛顿值分配。主喷口、足底与小腿喷口均关闭。

1. 保持形状时，所需六维合力和力矩及内部保持力矩可按角加速度的三项、角速度的三个平方项和三个交叉项展开。以两条单位轴相加时的需求减去各单轴的需求提取交叉项。对九项的正负分别求一次最小峰值的线性规划，同时约束单向阀门、总管和关节力矩。表中每项选相应符号的出力乘系数绝对值再相加，所以没有负推力。
2. 每项取正负解中的较大负载。线性三项的欧氏范数记为 L，平方项放在对角线上，交叉项的一半放在两个对称位置，所得矩阵的谱范数记为 K。由三角不等式和柯西不等式，合计峰值负载不超过 L‖α‖ + K‖ω‖²。表中给出的数组允许独立检查每个喷口的占用、合力矩和关节保持力矩。
3. 最短旋转的转角 θ ≤ π。把无量纲时间 u 从 0 走到 1，沿单一合成轴运行 s(u) = 10u³ − 15u⁴ + 6u⁵。速度峰值系数为 1.875，加速度峰值系数为 10/√3，端点速度和加速度均为零。只要时长 T 满足 T² ≥ [(10π/√3)L + (1.875π)²K]/0.80，连续模型中的这些负载均不超过 80%。
4. 这一充分条件覆盖理想模型的所有起止朝向。没有考虑最小冲量、阀门延时、供电、热限、燃料耗尽或无模型扰动。25 Hz 离散反馈另按实际需求择时并仿真。有限组纯 AMBAC 和离散喷口试验只支持已验证的目标。

## 复现

从项目根目录安装 requirements-twin.txt 后运行。自定义目标为内禀 ZYX 偏航、俯仰、滚转，单位度。支持 rx78、zaku、ball、zeong、oggo、oggo_deployed。第一条单独试飞不改标准数据。后续批量命令覆盖相应试验。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -m ambac.twin.profile_attitude --vehicle ball --start 20 10 -45 --goal 137 -52 71 --output results/try
python -m ambac.twin.profile_study --workers 8
python -m ambac.twin.profile_exit --workers 8
python -m ambac.twin.profile_attitude --workers 8
python -m ambac.twin.mount_study --workers 8
```

全量实验包还提供 [pytest 验证](../../../tests/test_twin_profiles.py)与 [浏览器回放复核](../../../scripts/twin_forms_check.py)。时间序列的 qpos 为基座 xyz、四元数 wxyz 和弧度关节角。qvel 前六项是世界系基座线速度与机体系角速度。com 和 velocity 为质心位置与速度。u 是喷口推力，tau 是关节力矩。小角度主记录存 100 Hz，大角度记录存 25 Hz，最大误差始终取自稠密积分。控制保持段使用前一个点火指令。拟真示意外壳和力学几何共用同一轨迹。
