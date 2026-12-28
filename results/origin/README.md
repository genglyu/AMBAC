# AMBAC 自由基座机动实验室

[打开实验室](index.html)　·　[全向机动](AMBAC-omni.mp4)　·　[掉头制动](AMBAC-reversal.mp4)　·　[综合回放](AMBAC-flight.mp4)　·　[23 页技术报告](AMBAC-flight.pdf)　·　[报告 HTML](report.html)　·　[项目说明](../../README.md)

这里研究自由漂浮多刚体靠关节运动转向的能力。控制器只向关节电机和喷口发送指令，根部始终保留六个自由度。MuJoCo 执行正向积分。机体插图表达各连杆的位置和姿态，质量和碰撞由独立的惯量与包络模型决定。

## 怎么看

用支持 WebGL 2 的浏览器打开 `index.html`，无需联网。切换主题后可以选动作、拖动视角和时间轴，在曲线上点选时刻。切换“外观”“包络”“骨架”可检查内部几何。导出的回放 CSV 经过降采样，定量比较优先使用试验目录内的统计、原始状态和控制参数。

| 主题 | 推荐操作 | 数据 |
| --- | --- | --- |
| [全向机动](index.html#omni/omni_sweep) | 拖动球面方向图，检查肩喷遮挡、加速和制动力。切换单肩失效，比较待机姿势。试选同步力矩和推力 | [控制详解](omni/README.md) · [姿势](omni/stances.csv) · [推力与力矩](omni/coupled.csv) |
| [滑行中掉头](index.html#omni/omni_reverse) | 点击第一个和最后一个点火段，检查左肩与世界合力。切换喷口同步跟踪和先停再转 | [54 组飞行](omni/flights.csv) · [140 组转向与平移](omni/rotations.csv) |
| [连续换向](index.html#omni/omni_curve) | 点击质心航迹的两个投影定位时刻。第 10 节对比同一时间表下开关肩喷的耗剂和已知单肩失效的用时 | [77 组对照](omni/curves.csv) · [航迹图](omni/curve.png) |
| [三维航线](index.html#course/tank_adapt) | 选择“质量”曲线，对比储箱减重后的原指令、只调喷口和重新规划 | [恒质量](course/summary.csv) · [变质量](course/tank/convergence.csv) |
| [同向推进](index.html#boost/full90) | 改变目标增速，切换是否已经摆好姿势。观察背包安装角 30° 和 90° 的差异 | [46 个工况](boost/summary.csv) |
| [一次性抛盾](index.html#drop/brake) | 调整解锁时刻和质量误差。比较直接解锁、挥动分离、反冲修正和重新配平 | [分离](release/summary.csv) · [接续](release/handover/summary.csv) · [加速](combined/summary.csv) |
| [三轴转向](index.html#turn/early) | 在相同三维目标下切换屈膝屈肘、完全复位、纯喷口和协同。调整三项权重 | [基准](flights.csv) · [大角度](extended/summary.csv) · [质量扰动](sensitivity/mass.csv) |
| [单肢回环](index.html#turn/solo_right_arm_mixed) | 同一个复合目标，依次选择只动左臂、右臂、左腿或右腿，检查每圈末端停转和复位 | [可达性推导](mobility/proof.md) · [区间证书](mobility/access.json) · [68 组复核](limb/summary.csv) |
| [连续机动](index.html#chain/reserve20_xyz+) | 点击表格中色块播放第一段和第二段，或连续向同一方向转过一圈 | [64 条分支](branches.csv) · [16 次停车](orbit/stops.csv) |
| [中途改向](index.html#switch/edit_x_12_90) | 点击“定位指令时刻”，看原动作进行到 90% 后追加 12° 的修正。切换时间、正功和行程余量表 | [120 组改向](retarget/verified.csv) · [先停再转](retarget/wait.csv) |
| [载荷反馈](index.html#feedback/track_heavy_80_800_diag3) | 点表中角差，比较未知载荷下按原指令执行和边转边修正。对数图显示实际角差，橙线是 0.001° | [载荷](tracking/fixed.csv) · [延迟](tracking/timing.csv) · [噪声](tracking/noise.csv) · [步长复核](tracking/refined.csv) |

## 在本机运行新指令

从项目根目录执行。当前工作区已有虚拟环境。在其他机器上，先按[项目说明](../../README.md)安装 `requirements.txt`。计算无需 PyTorch。预训练权重只用于动作初值，实际执行前由动力学和约束检查筛选。

```sh
./start.sh --lab
```

服务只监听本机。默认打开 [本机网页](http://127.0.0.1:8765/results/origin/index.html)，`Ctrl+C` 关闭。在“全向机动”方向图下展开“自定位移与三轴朝向”。其他入口有右上角“自定姿态”、“中途改向”中的自定义按钮和“载荷反馈”中的“自定载荷与延迟”。网页新结果只在当前页面保存，可导出 CSV。直接打开文件时，表单会显示可复制的命令。

以下命令均从项目根目录运行。每次使用不同的 `--out` 可保留多次结果。

```sh
source .venv/bin/activate
export OPENBLAS_NUM_THREADS=1

# 在联合待机姿势下连续穿过四个航点，关闭控制后复核停车
python -m ambac.omni_curve --pose mixed --html

# 保留预置姿势，右移 20 cm 并偏航 180°，滑行时关闭所有喷口
python -m ambac.omni --pose rapid --warm --offset 0 -.2 0 --goal 180 0 0 --html
# 从原姿势出发，先展开，再同步跟踪三维位置与朝向
python -m ambac.omni --pose mixed --offset -.09 -.2 -.06 --goal 1.7 -2.1 3.3 --servo --html --out results/custom/servo

# 两个绝对姿态，按顺序执行并沿用上一段的完整状态
python -m ambac origin --goal 17 -21 33 --goal 38 -24 29 --out results/custom/route16

# 允许协同，平衡耗剂、关节正功和时间
python -m ambac origin --goal 17 -21 33 --mode auto --reserve 0.15 \
  --weights 1 1 1 --cap 100 --rate 90 --power-kw 1380 --out results/custom/mixed

# 只动右肩俯仰、右肩外展、右肘，固定做 15 个回环。其他 13 轴保持角度
python -m ambac.limb --limb right_arm --goal 17 -21 33 --cycles 15 --html --out results/custom/limb_demo

# 机体还在转动时更换目标
python -m ambac.retarget --axis 1 0 0 --switch .90 --angle 12 --mode ambac --out results/custom/late
python -m ambac.retarget --axis -1 4 1 --switch .47 --angle 5.5 --mode auto \
  --weights 1 1 1 --out results/custom/cross

# 控制器只知道标称 3 吨的盾，实际为 4.5 吨。随后再试带噪声的观测
python -m ambac.tracking --shield 4500 --offset-deg 3 --axis diag --delay-ms 80 \
  --extra-ms 800 --html --out results/custom/tracking_clean
python -m ambac.tracking --shield 3850 --offset-deg 2 --axis y --delay-ms 120 \
  --extra-ms 640 --noise-deg .002 --seed 2314 --average --html --out results/custom/tracking_noisy
```

- `origin` 接受内禀 Z–Y–X 角或 `w x y z` 四元数，`--goal` 可重复。`--cap` 使用 kN·m，`--rate` 使用 °/s。`--reserve` 限制每个关节终点到最近限位相对总行程的比例。`--reset` 要求该段终点关节姿势与起点相同。`--lock-bends` 锁定双肘双膝。
- `limb` 从准备姿势开始，使用 `--limb left_arm|right_arm|left_leg|right_leg` 选一条肢体。每圈经过同样的角度并复位，保持轴同样受 100 kN·m 限制。省略 `--cycles` 时自动尝试多种圈数。
- `retarget` 从准备姿势开始，默认将 [reserve20](plans/reserve20.json) 放慢至 3.20 秒。`--switch` 是原计划的时间比例，取最近的 1/2000 网格点。`--axis` 在原目标机体系中表示，`--angle` 是追加角度。`--mode jets` 保留原本的关节空间路径，新增的转角由喷口负责，允许重排时间。自定义求解依次考虑改变剩余时间、叠加平滑修正和增加中间路径控制点。网页搜索量较小，求解失败只说明在本次搜索中未找到合格候选。
- `tracking` 使用 25 Hz 姿态外环，在 1.12 秒可追加小角度目标。`--delay-ms` 和 `--extra-ms` 取 40 毫秒的整数倍。`--blind` 关闭姿态外环并保留关节控制，只用于原目标。`--average` 合并末段五次预测。`--shield` 在 60 吨总重下改变盾与储备分配，也可改用 `--load` 选择内置载荷。输出记录明确区分 `valid` 和 `arrived`，前者要求驱动、停转、间隙等约束通过，后者再要求角差通过。带噪声示例恰好未达到 0.001°，它可用于检查失败判定。

## 任务、模型与数字的含义

**坐标和转向。** +X 向前，+Y 向左，+Z 向上，三轴目标包含滚转。误差是相对四元数的最短转角。O-16 使用双肩和双髋各三轴、双肘双膝各一轴。O-20 增加双踝各两轴。主实验名义高度 18 m，轻载 43.4 t，满载 60 t，左盾 3 t，右臂外载 1.5 t。关节行程与出力独立设定。采用每个驱动 25 kg·m² 的平衡转子等效惯量，使相邻轴重合时的质量矩阵仍可求解。几何奇异位置仍可能降低控制能力。

**动力学。** 以整机质心为参考，机体系角动量 `H = I(q)ω + B(q)q̇`。当初始角动量为零且没有外力矩时，可由 `ω = −I(q)⁻¹ B(q)q̇` 求出姿态变化。三维旋转的先后顺序影响结果。沿不同路径回到同一关节构型，可以保留净转角。反作用轮也能交换内部动量，但肢体受行程、包络和扭矩限制。已有自旋时，如果全部部件都须停转，固定质量系统需要外角冲量。分离外载可以带走角动量，同时改变余机线动量。

**单肢能否全向转动。** 对标称 O-16 从准备姿势静止出发，在零总角动量、无外力矩且不限制总用时的条件下，[三轴回环的计算与推导](mobility/proof.md)给出了任意朝向的可达性结论。数值实验中指定单肢 15 个相同回环完成 44.736° 复合目标，四组用时为 100.88 到 113.37 秒。全身协同并复位为 6.93 秒，自由停姿为 2.37 秒。这些动作的控制自由度和路径限制不同，均未证明时间最优。

**成本。** `J = w_m m/10 kg + w_E W⁺/250 kJ + w_T T/10 s`。`W⁺ = ∫Σ max(τᵢ q̇ᵢ, 0) dt`，负功不抵扣。未计电机效率、散热和静止承力时的电耗。耗剂按各喷口推力大小分别积分，以假定比冲 220 s 折算。三项权重按耗剂、正功、时间的次序输入，时间项需为正。若另加复位偏好，求解器还会考虑末姿距离。图表的权重比较重排已有动作，求解器可以重新搜索。

**验收。** 常规上限为单轴 100 kN·m、90°/s，另测 1 MN·m 和 360°/s 的高出力条件，可选限制总机械正功率。按任务分别检查扭矩、速率、关节行程、运动包络、动量与能量核算。常规停稳检查切断控制后继续自由积分 2 秒，姿态误差最大 0.001°、残余角速率最大 0.001°/s。部分故意失配的对照和抛盾实验保留失败或漂移结果。闭环试验允许关节瞬态跟踪误差 0.25°，不放宽终点停姿要求。用于显示的外形件不参与碰撞检查。连续间隙下界只适用于另做界限计算的指令路径，闭环反馈使用逐步包络检查。

**时间。** 除特别说明，耗时是从开始动作到控制切断的仿真时间，不计离线优化和验收时长。反馈试验原动作 3.20 秒，标准修正窗口 0.80 秒，再给关节内环 0.32 秒收敛。外环每 40 ms 读一次已延迟的机身姿态和关节位置，先用标称模型预测余下转动，再以平滑关节增量修正，最早从下一周期执行。内环仍假定实时编码器和理想力矩响应。测量噪声是每轴独立的高斯扰动。持续偏置、执行器延迟和结构柔性没有建模。[单进程计时](tracking/benchmark.json)只记录本机外环更新开销，不能保证硬实时执行。

**抽样。** [78 条全向测试](mobility/summary.csv)包含 42 个小角度、32 个均匀随机旋转和 4 个斜轴半转。[局部秩](mobility/rank.json)只描述参考路径附近的方向能力。120 个改向指令来自六根有向轴、四个角度和五个切换时刻。86 组无噪声闭环检验来自九种装载各两种任务、24 种随机装载各三种任务，其中四条重复条件只计一次。[343 条闭环及对照记录](tracking/summary.csv)还包括不同延迟、不同修正时间、配对噪声试验和加密积分。各组是不同工况，不能合并成任意目标的成功概率。

## 喷口、推进与抛盾

[肩部侧喷实验](omni/README.md)使用独立的六路 26 阀布置。背部与小腿各两路，每路六个方向，左右肩各一路向外排气。各路上限 1 kN，共用 4 kN，总质量保持 60 t。检验 11 种姿势和 5 种安装及可用状态，主推、足底大喷口均关闭。定姿平移比较推进距离和反推能力，滑行中允许肢体转向，25 Hz 反馈试验则同时跟踪平移和姿态。一般停车任务额外要求全关机 2 秒内位置误差 ≤ 0.1 mm、速率 ≤ 0.01 mm/s。

早期三轴转向试验使用四组各 1 kN 的理想喷口。矢量方案在每个作用点选择最接近的局部轴后偏转。固定阀方案将推力分解到三对局部轴，按分量绝对值之和计耗剂和总供给。背包和足底同时推进采用另一套四组单向喷口，背包各 235.36 kN，足底各 36.77 kN。关闭小腿和其他姿控喷口，避免重复计算辅助推力。安装角 β 指背包推力从 +Z 向 +X 的安装角。配平要求合力矩接近零。当喷口方向一致时还要让合力线穿过质心。喷流遮挡只在选定姿势下采样半角 5° 内的射线。

三维航线的速度依次为零、(5, 0, 0)、(0, 4, 3)、零，单位 m/s。第二次推力必须沿速度增量 (−5, 4, 3) 指向，故两次相邻推力之间的夹角都是 135°。七段共用连续状态，终点只约束姿态与速度，位置自由。变质量版在点火中分片扣除随背包运动的质量，同时计入带出的线动量和角动量。分片逼近未描述液体晃动。

抛盾试验在同一时刻把相连机体的状态映射给两组独立刚体，核算分离前后总线动量、总角动量和动能。无额外释放冲量。在已有三轴自旋 `(1, −1, −1)°/s` 时，针对性挥动再解锁可使余机停转，代价包括失去设备、残余漂移和避碰要求。若改从静止执行同一挥臂动作，余机会反向自旋。详见[释放步长对照](release/convergence.csv)。

## 如何复查与重新搜索

肩部喷口、姿势重搜、全向覆盖、掉头和离散脉冲的命令见[全向机动复现步骤](omni/README.md#自己下指令)。以下为其他主题。

以下脚本均从项目根目录执行。`--replay` 使用已保存的指令，部分脚本会重写同名派生记录。重新搜索可能因为数值库、候选顺序或机器差异得到其他可行路径。原始报告中的文字对照采用本次归档结果，若改变试验条件，更新数值后也应同步核对报告说明。

```sh
source .venv/bin/activate
export OPENBLAS_NUM_THREADS=1

# 原机体轨迹、第二段动作和姿态覆盖，共 171 条
python -m ambac.origin_replay --workers 8
python -m ambac.origin_verify --workers 8
python -m ambac.access
python -m ambac.limb --replay --workers 8
python -m ambac.retarget_audit --replay --workers 8
python -m ambac.boost --replay --workers 8
python -m ambac.course --replay --verify --workers 8
python -m ambac.tank --workers 7
python -m ambac.tracking_study --workers 6

# 用已搜索的航线路径重选权重和时间分配。course 的扭矩单位为 N·m
python -m ambac.course --source results/origin/course/search --weights 1 1 1 \
  --cap 100000 --rate 90 --power-kw 1380 --out results/custom/route_weights --verify --workers 8
```

完整搜索的主要命令按依赖顺序如下。项目内已包含这些阶段的结果。原始动作和控制文件可在 [plans](plans/)、[retarget/verified](retarget/verified/)、[course](course/) 和 [tracking](tracking/) 中查看。

```sh
python -m ambac.origin_controls --workers 8
python -m ambac.origin_study --workers 8
python -m ambac.extended --workers 8 --new-seeds
python -m ambac.branches --workers 8
python -m ambac.orbit
python -m ambac.mobility --workers 8
python -m ambac.access
python -m ambac.limb --study --workers 8
python -m ambac.origin_sensitivity
python -m ambac.origin_replay --refresh --workers 8
python -m ambac.origin_verify --workers 8

python -m ambac.retarget --study --workers 8
python -m ambac.overlap --workers 8
python -m ambac.wait_turn --workers 8
python -m ambac.curved --workers 8
python -m ambac.retarget_audit --workers 8
python -m ambac.tracking_study --workers 6

python -m ambac.propulsion_study
python -m ambac.release_study
python -m ambac.recovery
python -m ambac.boost --workers 8
python -m ambac.combined
python -m ambac.course_search --workers 8
python -m ambac.course --verify --workers 8
python -m ambac.course_search --fixed-roll --workers 8 --out results/origin/course/fixed
python -m ambac.course --verify --workers 8 --source results/origin/course/fixed --out results/origin/course/fixed
python -m ambac.tank --workers 7
```

重建页面、检查和打包还需要 `requirements-dev.txt`、Node.js、Chrome、FFmpeg 和简体中文字体。本机使用 Noto Sans CJK SC。

```sh
python -m pip install -r requirements-dev.txt
npm ci
node scripts/visuals.mjs --motion
python scripts/origin_report.py
python scripts/origin_pdf.py
python scripts/flight_film.py --workers 3
python scripts/flight_film.py --omni --workers 3
python scripts/flight_film.py --reversal
python scripts/check_origin.py --pictures
python -m pytest -q
python scripts/package.py
```

## 参数来源

- 参考[机体尺寸与装备布置](https://manual.bandai-hobby.net/pdf/89.pdf#page=1)、[配置差异说明](https://bandaihobbysite.cn/index/index/detail/id/2401)和[三视图](https://manual.bandai-hobby.net/pdf/623.pdf#page=11)估算尺度。没有依据拼装模型的关节可动范围设定行程。
- 质量、推力与功率的参考量级见[初代机资料](https://manual.bandai-hobby.net/pdf/221.pdf#page=2)和[推力分组的历史整理](https://gundamunofficial.com/archive/specscomparison.html)。O-16 和 O-20 是独立试验模型。足底布置、外载质量、推力轴、材料强度和功率边界均不代表原作的确定参数。
- [DLR 的 ETS-VII 自由漂浮机械臂研究](https://www.robotic.dlr.de/fileadmin/robotic/lampo/ets7-tokyo.pdf#page=7)可供对照关节运动与基座姿态的耦合。项目的动力学结果均为本机仿真。
