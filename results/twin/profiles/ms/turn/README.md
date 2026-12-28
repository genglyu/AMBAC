# 第三轮换装实验　双手异向放出、机动回收与持械配平

[21 页报告](report.pdf) · [离线阅读版](report.html) · [五机实验室](../index.html#craft=zeong&view=turn&case=turn&t=22.2) · [上轮静止母机与喷口标定](../tether/README.md) · [状态求解与自接触](../../recovery/README.md)

吉翁号在双手离体时可以继续变向和转姿。决定回收能否成功的是关阀后两只手到达移动接口时的相对位置、姿态和速度，以及缆线和尾流在整个过程中的净距。本实验展示的是一组可行条件。肩臂在这段机动中制动，母机靠实际喷口跟踪轨迹，并补偿线缆和捕获装置的反力。这里没有把喷口机动归为无推进剂转姿。

## 先看回放

用桌面浏览器打开下列链接。离线页包含力学几何和轨迹。选择本地 `test-MS-models.zip` 后可切换外观、力学和叠加模式。页面只在本机解析压缩包。若载入较早的仅含机体版本，可查看机体，新装备仍需新版压缩包。拖动时间后可切换视角或暂停检查。曲线和时序来自保存的数值结果。网页显示抽样帧，任意输入的时间会吸附到最近帧。指令、关阀、捕获等关键时刻单独保留。

| 推荐入口 | 观察要点 |
| --- | --- |
| [全程航迹，右手刚开始收缆](../index.html#craft=zeong&view=turn&case=turn&t=22.2) | 白色为母机，青色和黄色为左右手。红色为当下缆线。投影中不同时间的航迹相交不能判定缠绕。 |
| [跟随母机，两手驻留](../index.html#craft=zeong&view=turn&case=turn&camera=follow&t=20.2) · [高低分离](../index.html#craft=zeong&view=turn&case=split&camera=follow&t=20.2) | 观察旋转母机坐标中的相对运动和左右分区。 |
| [左手捕获](../index.html#craft=zeong&view=turn&case=turn&camera=l&t=53.28) · [右手捕获](../index.html#craft=zeong&view=turn&case=turn&camera=r&t=56.36) | 手部关机后靠惯性与低张力接近。先进入导向套的一侧还要支持母机的加速和转动。 |
| [放出后临时改向](../index.html#craft=zeong&view=turn&case=redirect&t=32) | 回看 20.24、20.80 和 32.00 秒。此处回放 [v3_w1](redirect/v3_w1/result.json)，母机速度改向约 151.9°。 |
| [收缆改向](../index.html#craft=zeong&view=turn&case=inbound&metric=drive&t=26.8) | 26.80 秒，在两缆缩短时切入中等变向指令，先按惯性系规划，再跟踪各自接口。 |
| [反向放缆](../index.html#craft=zeong&view=turn&case=reserve&metric=drive&t=39.52) | 左侧短时反转，右侧继续回收。收缆速度图以零为中线，放出为负。 |
| [双手再展开](../index.html#craft=zeong&view=turn&case=via&metric=bend&t=38.8) | 改向上方，38.80 秒通过两侧中途点。偏角曲线给出同侧导缆口和缆眼中较大的一个值，限值为 20°。 |
| [20 秒变向，U15](../index.html#craft=zeong&view=turn&case=margin&metric=drive&t=38.8) · [变向完成](../index.html#craft=zeong&view=turn&case=margin&metric=bend&t=50.8) | 取自未参与调参的方向组，第一段与目标速度夹角 92.14°。38.80 秒为两侧中途点，50.80 秒母机完成改向，82.88 秒锁合。 |
| [交换任务](../index.html#craft=zeong&view=turn&case=swap&t=20.2) · [三阀失效](../index.html#craft=zeong&view=turn&case=failure&t=32) | 交换两个无标签驻留点的负责方，或关闭胸前两口及 10 号辅助阀。 |
| [高达持步枪](../index.html#craft=rx78&view=gear&case=rifle&t=3) · [扎古持火箭筒](../index.html#craft=zaku&view=gear&case=launcher&strategy=reuse&t=3) | 同一时刻切换「按载荷配平」和「沿用空手动作」。[链锤](../index.html#craft=rx78&view=gear&case=chain)只显示初始几何。 |

## 基准动作的读法

从[输入](turn/input.json)、[10 ms 结果](turn/result.json)、[5 ms 复算](turn/refined.json)和[轨迹](turn/flight.npz)可以核对下表。零重力，自由基座，使用同一 40 ms 控制周期。惯性系与初始机体轴平行，X 向前、Y 向左、Z 向上。两手飞出方向的 46.38° 夹角由各自在母机坐标中的实测伸出向量计算。

| 时刻 / s | 左手 | 右手 | 母机 |
| --- | --- | --- | --- |
| 0 | 弹出 | 弹出 | 开始整体静止，承受每侧 16 kN·s 的反冲 |
| 6.20 至 19.20 | 矢量推进 | 18.20 到位 | 7.80 秒起平移、三轴转姿。19.20 秒达到第一速度（1.25，0.58，0.20）m/s |
| 20.20 至 22.60 | 20.20 到位，22.60 回收 | 22.20 回收 | 第一段变向过程中两手先后返航 |
| 32.00 | 返航推进 | 返航推进 | 达到第二速度（0.54，−1.37，0.41）m/s，随后保持小幅加速和持续转姿 |
| 36.60 至 38.20 | 36.60 关阀 | 38.20 关阀 | 继续加速、旋转和收缆，双手关阀后仍有低张力 |
| 53.28 至 56.36 | 53.28 捕获，横向误差 7.20 mm | 56.36 捕获，横向误差 10.68 mm | 单边和双边接合时均施加反力 |
| 62.68 | 双侧锁合 | 双侧锁合 | 锁合前速率 1.301 m/s，角速率 0.841°/s，前一个控制周期平均加速度约 0.013 m/s² |

- 速度方向由 19.20 和 32.00 秒的两个三维速度向量测得，变化 91.01°。机身从弹出到锁合的最短三维转角为 45.18°。母机质心航迹 67.66 m，首尾直距 55.77 m。回收阶段自右手开始收缆起算，最低速率 1.026 m/s，最低角速率 0.838°/s。上述速度取不含两手的母机质心。合并后重新计算整个系统的质心速度。
- 按 220 s 比冲和标量冲量折算，母机用剂 850.54 kg，双手 380.75 kg，合计 1,231.28 kg。弹出、初始放缆、卷扬正功与捕获正功合计 350.38 kJ。每个阶段保持质量和惯量固定，未计余剂变化或回收制动能量。
- 母机仍保有动量。锁合按总线动量与总角动量合并三个刚体，单列几何投影功和非弹性损失。随后[滑行 2 秒](turn/coast.npz)，[解除 6 处关节制动](turn/after_unlock.json)，[接续转姿](turn/resume.json)要求保持滑行质心速度、消除自旋并旋转（2，−4，3）°。[接续结果](turn/next/feedback.json)用时 8.28 秒，另耗约 54.98 kg。失效阀和已用擦流预算随状态保留。

## 控制和验收

1. **给两手分配驻留点。** 驻留目标固定在随母机旋转的坐标中。预测线段相交时，先检查是否允许互换两个目标的执行方。不可行的指定配对在弹出前停止。[交叉指派](cross/result.json)两线中心相交，[换手](swap/result.json)保留两点坐标并改变指派。弯曲导缆或让双手在空中穿越对方的缆线均未试验。
2. **同步调整母机和手部。** 用五次分段多项式描述速度和旋转向量，计入角加速度、向心和科里奥利项。母机在前馈中抵消缆线与接合载荷，再按轨迹偏差反馈。手部用四个独立矩形口和卷扬器分配力与力矩，关阀轨迹从将来接口的位置与速度反向积分。主仿真在 MuJoCo 中正向积分，释放后不重置各组件位姿。
3. **限制缆线和机构。** 每根缆线半径 15 mm，原长由卷扬器决定。主模型采用只传递拉力的弹簧阻尼器，刚度 200 kN/m，阻尼 6.5 kN·s/m。张力上限 24 kN，等效卷筒质量 260 kg，驱动上限 26 kN，收放速度上限 4 m/s，最大长度 36 m。每侧手部喷口上限 4 × 20 kN，偏角 32°，摆速 45°/s。母机裙底前二口、后五口的矢量范围分别按 3.9° 和 8°，胸前两口单轴 15°，背后方口收拢停用。机体上还保留了假设的辅助喷口。关节制动力矩用解除制动的模型独立复核。
4. **检查缠绕和刮碰。** 每个控制周期检查两缆分区、松弛和两端弯折。左右各留至少 0.5 m 的中面余量，缆线表面净距至少 1 m，导缆口与缆眼偏角均不得超过 20°。复算时另检查连续展开的相对绕转角和单缆扭转标记，限值各 90°。基准两缆净距下界 12.06479 m，最大相对绕转 3.862°，单缆最大扭转约 0.145°。在 5 ms 轨迹的 12,536 个区间上，使用端点位移、松弛包络和 1 mm 附加余量扩大扫掠胶囊。仅对同侧销体跳过封口内的首段 32 mm。此保证限于各障碍物坐标内的分段线性插值。保护触发后中止，未验证自动解缠。
5. **先捕获，后锁合。** 进入导向套要求轴向余距 0.25 至 0.34 m，横向偏差不超过 45 mm，接近速度 0 至 0.75 m/s，横向速度不超过 60 mm/s，相对转角不超过 2°，相对角速率不超过 1.2°/s，张力不超过 1.5 kN。套内作用力与力矩上限为 45 kN 和 65 kN·m。锁合还要求各侧相对位姿和速度收敛、张力低于 1 N。
6. **检查整个任务。** 每手驻留误差不超过 0.10 m。母机相对运动参考的最大位置与姿态误差不超过 0.05 m 与 0.25°，终点位置、姿态、速度和角速率误差上限依次为 0.001 m、0.001°、0.001 m/s、0.001°/s。还需通过机构极限、接触、缆线、网格及锁合检查。一次运动的机械锁合与下一次机动分开计分。

末段距离参数只用于估算滑行时间。轴向关机位置见 `schedule_s.*.cutoff_in_socket_axes_m`，随回收目标和角速度变化。追逐当前接口的[对照组](late/result.json)在 52.40 秒导缆口偏角超限。只靠被动导向套时，[两边都进套](passive/result.json)仍未在 70 秒内锁合。

### 试验分组

| 数据 | 设计和结果 |
| --- | --- |
| [18 个标称条件](summary.csv) | 含故意失败的反例，严格通过 8 组。保留快速原案、低耗方案、高低分离、换手和故障组。 |
| [42 组扰动](stress/summary.csv) | 七种动作，各用六种软硬缆组合与弹出偏心。刚度 ±20%、阻尼 ±10%、偏心 1 或 3 mm。保持控制参数，严格通过 33 组。 |
| [短暂擦流复核](edge/summary.csv) | 用同一批条件重评。允许外缘时，标称 9/18，扰动 42/42。新增 10 组全部重新做锁合验证，最大累计 20 ms，最大开度约 0.146%。 |
| [分布质量复核](flex/summary.csv) | 对基准、快速修订和高低分离的两端记录，采用 0.25、1、4 kg/m 线密度，12 段 / 5 ms、24 段 / 2.5 ms，基准另算 48 段 / 1.25 ms，共 19 次，最大横向偏离约 6.63 mm。 |
| [临时改向](redirect/summary.csv) | 在 20.24 秒发出改向指令，20.80 秒平滑接入。六个速度向量乘三种末段角速度，固定预偏时 15/18。另有[保持旧手部路径](redirect/stale/result.json)和[迟发推迟](redirect/defer/result.json)两组反例。 |
| [临时预偏](retune/summary.csv) · [再扰动](retune/stress/summary.csv) | 急转时预偏从 27° 增至 28°，31 至 33 秒恢复。原网格通过 18/18，锁合时刻不变，多用 0.66 至 0.89 kg。原来遮挡的三个目标再做六种扰动，18/18 通过。目标参与过调参。 |
| [独立速度方向](heading/summary.csv) | 斐波那契球面取 32 个新方向，目标速率 1.10 m/s，末段角速度（0.12，−0.38，0.62）°/s，保持控制器不变。固定预偏 31/32，临时预偏 32/32。只在 [06 号](heading/h06/fixed/result.json)固定预偏时有 0.42 秒遮挡。第 18 组回收时速率降到约 0.086 m/s。 |

主仿真包含双向张力。分布质量复核采用沿缆材料坐标重采样和隐式积分，使用已记录的边界运动，新增反力未回送给刚体。扩大碰撞包络后复核外壳与两缆净距。这项检查不能排除自由打结、松弛缠结、弯扭刚度、摩擦、热损伤及断缆效应。样本通过数也不能外推成任意指令的成功概率。

## 收缆中途接到新指令

[三种速度、姿态与转速组合](reserve/summary.csv)在 22.40、24.80、26.80、28.80 和 30.80 秒分别生效，每次提前 0.56 秒发令。22.40 秒时只有右手开始返航，其余时刻两侧均在收缆。所有方案都回放同一个弹出和前半程，指令接入及之前的轨迹逐帧一致。下表仅统计两手都更新的 15 组，另有 6 次未更新手部的对照。

| 策略 | 母机与双手的时序 | 全程通过 |
| --- | --- | --- |
| [原时限](inbound/summary.csv) | 母机仍于 32 秒完成变向，手部在随母机转动的坐标中直接重算。 | 4 / 15 |
| [只延母机](extended/summary.csv) | 变向延至 36 秒，手部仍在 36.6 和 38.2 秒关机。 | 3 / 15 |
| [分段返航](bridge/summary.csv) | 保留 32 秒的时限。用惯性系五次曲线过渡，关机前 2.8 秒重新跟踪移动接口。 | 9 / 15 |
| [联合改期](reserve/summary.csv) | 分段返航，接入后母机至少留 6 秒完成变向，左手至少留 15.6 秒到关机，右手晚 1.6 秒。 | 15 / 15 |

[中等改向](bridge/medium_268/result.json)于 26.80 秒切入，母机在 32 秒完成变向，两手在 62.64 秒锁合。在[大幅改向](reserve/large_308/result.json)中，30.80 至 36.80 秒的实测速度方向改变 62.30°。以 19.20 秒的第一段速度为起点，首尾夹角为 151.93°。36.80 到 42.63 秒，左卷扬再放 1.31 m，同期右卷扬仍在回收。两边的张力均超过 12 kN。左右于 63.20、66.24 秒捕获，横向偏差 11.14、9.14 mm。72.52 秒锁合，母机仍以 0.743 m/s、0.679°/s 运动。全程等效推进剂 1,627.15 kg，两缆净距下界 12.06 m，最大相对绕转 7.32°。

[18 次扰动](reserve/stress/summary.csv)包括上述两条轨迹及 30.80 秒的中等指令，两步长均通过。另对 26.80 秒中等与 30.80 秒大幅两组进行 [13 次分布质量复核](reserve/flex/summary.csv)，最大横向偏离 4.22 mm。与基准一样，新增柔性运动不反向改变机体状态。

### 在手部路径上增加中途点

向上改向的 [H01 输入](via/h01/via/input.json)要求 38.80 秒两手分别到达各自局部坐标（17，0.50，0.50）m 和（16.5，0.35，−0.50）m。中途点随母机转动，相对速度与相对加速度的目标均为零。两手实际偏差约 49.32 和 0.55 mm。直接收回的[同时间表对照](via/h01/timed/result.json)在 58.40 秒缆眼偏角超限。加中途点后两手在 69.48 和 72.56 秒捕获，78.88 秒锁合。

- **切换前的防缠绕检查。** 对机体系的质心与转角参考曲线做贝塞尔分段包络。计入缆眼绕质心转动造成的位置变化，以半空间检查两侧分区，以长度和轴向、侧向分量检查放缆量与两端偏角。无法确认时二等分，最多 8 层。分区检查计入缆线半径和 12 mm 松弛余量。保守界可以拒绝本来可行的路径。关阀后飞行、动态超调、真实缆形和喷流仍需另外复核。
- **反例与回退。** [两缆相交、途中超角、缆长超限](via/guard/summary.csv)均在切换前拒绝，原任务在两个步长下均于 62.68 秒锁合。中途超角一例的目标偏角只有 15.65°，参考路径在 44.41 秒达到 22.75°。10 ms 下的 78 组轨迹数组与原任务完全一致。原任务通过不记作新指令通过。
- **预检与实际飞行分开。** [160 份预检](via/guard/bounds.csv)按与三个方向试验相同的输入重建参考轨迹。表中只列合格参考的保守范围和含预检的规划时间。该项单独计时，批量飞行的历史 `plan_ms` 未含后来添加的路径预检。通过参考检查仍可能因跟踪误差未完成任务。单独复核时，含预检的参考生成耗时中位数约 43.8 ms，最高 108.05 ms。这个数值受现场负载影响，超过了一个 40 ms 周期。试验预留了 560 ms 发令提前量，没有测量实机上的实时调度。

### 空间方向与时间对照

保持第二段目标速率 1.10 m/s、末段角速度（0.12，−0.38，0.62）°/s、附加转姿（−2，2，−4）°。H 为共同驻留试验中的 32 个方向，R、U 分别将速度分量（x，y，z）换为（y，z，x）与（z，x，y）。每行 32 组。除首行外，均在 30.80 秒接入。只在指定中途点时才检验 0.10 m 的中途跟踪精度。

| 方案 | 变向完成 / s | 左右关阀 / s | 两手都捕获 | 全部通过 |
| --- | --- | --- | --- | --- |
| [H 共同驻留时接入](heading/summary.csv)，临时预偏 | 32.0 | 36.6 / 38.2 | 32 | 32 |
| [H 联合改期](reserve/heading/summary.csv) | 36.8 | 46.4 / 48.0 | 1 | 1 |
| [H 直接收回](via/summary.csv) | 43.6 | 52.8 / 54.4 | 10 | 2 |
| [H 二次展开](via/summary.csv) | 43.6 | 52.8 / 54.4 | 32 | 16 |
| [R 二次展开](via/check/summary.csv) | 43.6 | 52.8 / 54.4 | 32 | 17 |
| [H 直接收回](via/direct/summary.csv) | 50.8 | 56.8 / 58.4 | 32 | 0 |
| [H 二次展开](via/margin/summary.csv) | 50.8 | 56.8 / 58.4 | 32 | 32 |
| [R 二次展开](via/margin/summary.csv) | 50.8 | 56.8 / 58.4 | 32 | 32 |
| [U 二次展开](via/margin/summary.csv) | 50.8 | 56.8 / 58.4 | 32 | 32 |

两手都捕获要求两个步长下均记录两侧 `capture_s`。全部通过还需要完整的轨迹、喷流、缆线、锁合和指令检查。H 的 12.8 秒变向直接收回时，10 次双侧捕获中有 8 次手部排气遮挡。相同时序下二次展开，H、R 共 64 组全部双侧捕获，31 组中途误差超标，最大约 0.779 m。20 秒变向组仍在 38.80 秒通过同样的中途点。H、R 已用于选定时间，只有 U 组在确定时间后首次运行。不同方向集按同一采样规则轮换，不能视为独立随机抽样。

收缆途中变向时，给母机 20 秒，给左右手分别留 26 和 27.6 秒的动力飞行时间。在相同 H 方向和时间表下，直接收回有 32 组出现遮挡。先把各喷口的遮挡时间相加，再取两档步长中较大的值。所得累计受喷时间为 2.830 至 18.710 阀秒，满推力等效为 0.666 至 5.152 秒。短时擦流规则没有增加合格数。[H01](via/direct/h01/direct/result.json) 例中，左手 3 号喷口从 38.22 至 42.21 秒扫到母机，峰值开度 25.88%，累计 3.99 秒。增加中途点后，H01 同一时序下的[模拟遮挡](via/margin/h01/via/result.json)为零。两种策略在 H 组有相同的母机参考和比较时长，均积分到 82.88 秒。10 ms 下逐方向相减，再次展开的推进剂差值范围为 -21.88 至 +26.34 kg，平均 +3.64 kg。机构正功差值为 +0.43 至 +5.32 kJ，平均 +3.10 kJ。11 个方向少用推进剂，21 个方向多用。

20 秒变向并二次展开的 96 组全部通过。[U15 输入](via/margin/u15/via/input.json)、[10 ms 轨迹](via/margin/u15/via/flight.npz)、[5 ms 结果](via/margin/u15/via/refined.json)与网页中的「20 秒变向」对应。最大中途误差 0.79 mm，最大进销偏差 5.72 mm，最大导缆口或缆眼偏角 3.49°，两缆最小净距下界 12.06 m。两档下全部在 82.88 秒锁合。10 ms 下平均等效推进剂 1,895.4 kg。两档最大耗剂差为 0.0158 g。以第一段速度为基准，实测变向角为 11.37° 至 165.54°。个别轨迹在回收期间一度减速至 0.069 m/s，最低转速约为 0.009°/s。

取 [H01 较短变向](via/h01/via/result.json)与 [U01 较长变向](via/margin/u01/via/result.json)两条轨迹，再做 [13 次分布质量复核](via/flex/summary.csv)。从切换到中途点的最大横向偏离为 2.145 mm。切换到锁合的最大值为 2.269 mm。将柔性缆线端段相对弦线的最大斜角加到刚体记录的两端偏角上，采样时刻的保守上界为 3.94°。全部扩大包络检查通过。每米 1 kg、24 段组另存了逐节点记录，可对照 [H01](via/flex/via_h01_via_24_1000.npz) 和 [U01](via/flex/via_margin_u01_via_24_1000.npz)。

各个方向表的 `captured_both` 和 `ready_both` 分别表示双步长都发生两侧捕获、都到达锁合门槛。只有 `achieved` 计入新指令通过。`max_jet_s`、`max_full_s` 与 `max_fraction` 为两个步长中的累计阀秒、满推力等效秒、峰值开度的较大值。`brief_eligible_both` 只表示通过了宽松策略的锁合前筛查。若它使不合格组获得资格，还必须重新积分并验证实际锁合。

## 自定义机动

把下列文件复制到自己的目录后编辑。距离、时间、质量、力、力矩和速度默认采用国际单位制，输入角度和角速率分别用度和度每秒。完整示例见[基准](turn/input.json)、[换手](swap/input.json)、[临时改向](retune/v4_w1/input.json)、[左右不同刚度与 3 mm 偏心](edge/fast/off3/input.json)。

| 字段 | 含义 |
| --- | --- |
| `mission.left`、`mission.right` | 各手相对自身装配时质心的坐标为 `distance`、`outboard`、`lift`，依次为导轨轴、向外、局部向上。采用各自正交基。左手默认（24，1，1）m，右手（20，0.7，−1）m。 |
| 每侧的 `outward`、`dwell`、`inward` | 点火至驻留、驻留、返程推进的持续时间。另有弹出至点火和关阀至捕获的滑行时间。 |
| 每侧的 `arrival`、`end_range` | 反推无动力进销轨迹用的速度尺度和距离尺度，不直接指定捕获时刻。|
| `mission.stations` | 可选的两个三维质心位置，以**已分离母机的质心**为原点，在旋转机身系中表示。给出时覆盖两个目标的局部位置。默认 `null`。 |
| `mission.reassign` | 允许交换两个无标签目标的分工。左右卷扬器与各自时序保持原样。若某侧任务不可替换，设为 `false`。 |
| `first_v`、`second_v`、`knots` | 均在 `mission` 下。两段速度用惯性系分量，三个时刻依次为母机启动、到达第一速度并开始改向、到达第二速度。 |
| `slew_deg`、`final_rate`、`final_a` | 三维转姿分量、末段机身角速率向量及惯性系加速度。转姿与持续旋转按旋转矩阵相乘。`final_a` 默认按两手进销条件折中计算，也能显式指定。 |
| `pull`、`taper`、`guide`、`assist` | 张力偏置 N、关阀前回落时间 s、`intercept` 预测交会或 `chase` 对照、捕获后的主动载荷补偿。 |
| `hardware` | 只填需要修改的装置参数，如 `spread` 喷口预偏角、`gimbal` 摆角上限、`slew` 摆速上限、`centering` 弹出作用点居中比例和 `disabled` 失效喷口名。每侧行程与节拍使用 `mission` 字段。 |
| `line_scale` | 可选，`{"l":[1.2,1.1],"r":[0.8,0.9]}` 表示左硬右软，各数组为实物刚度和阻尼倍率。控制器与交会规划仍按标称参数计算。 |
| `change` | 可选。分别用 `request_s` 和 `activate_s` 指定发令和生效时刻，需在 40 ms 时钟上。新目标为 `second_v`、`final_rate` 与附加转姿 `trim_deg`。`update_hands` 控制是否重解两手，`turn_spread` 可给出临时预偏角。在两手都到达驻留点后、仍能点火返航时可更新一次。基准须在 20.20 秒及以后发令，早于原改向结束 32 秒和两手中较早的原关阀时刻接入。 |
| `change.finish_s`、`delay_s` | 变向完成的绝对时刻和两手统一推迟关阀的秒数，均用 40 ms 时钟。完成时刻不能晚于新的最早关阀时刻。改变完成时刻后，目标朝向仍为原结束朝向右乘 `trim_deg` 的旋转。 |
| `change.settle_s` | 指定时先在惯性系衔接位姿、速度和加速度，离关阀剩余该时长时转为跟踪移动接口。省略时在机身系规划。 |
| `change.via_s`、`via` | 设定两手第二次展开的时刻与两个局部三维点，先左后右。时刻须落在两侧返航开始与最早关阀之间、接入之后。不可与 `settle_s` 同用。推迟关阀、分段返航或指定中途点都要求 `update_hands=true`。 |
| `change.turn_spread` | 给出手部喷口的临时预偏目标。接入后 1.2 秒内渐增，原变向终点前后各 1 秒内逐渐恢复。真实角度依然受摆速与摆角限制。 |
| `plume` | 缺省 `strict`。可设 `brief`，只允许 5° 外缘轻微扫到机体，3° 核心及缆线不可触及。按受影响喷口累计 ≤0.12 s、满推力等效 ≤0.020 s、瞬时开度 ≤25%。该判据是几何与阀力筛查，不能预言损伤。 |

### 结果字段

- `result.json` 与 `refined.json` 分别记录 10 ms 和 5 ms 工况。`status=ready` 表示动力学进程到达锁合门槛。还需检查 `station_ok`、`tracks`、`cables.ok`、`swept.clear`、`skin.hits`、`lock` 与 `strict_pass`。主动选择轻微擦流时另有 `brief_pass`，严格结果保留。无原始网格时不能做外观核查，相关通过标记为 `null`，明确在放出前否决的工况仍为 `false`。
- `change_applied` 只表示指令已切换。`new_order_pass` 还要求新任务通过对应判据。第 39 秒的迟发指令没有被执行，原任务仍然锁合成功。不能把原任务锁合计入新任务成功数。`change.blocked_reference` 记录中途点预检未通过的区间与原因，`change.via_error_m` 列出切换后左右手在中途时刻的偏差。`plan_ms` 是当前机器上生成参考轨迹的耗时，未计后续飞行与网格验收。
- `flight.npz` 以 `t` 为时间轴，`qpos/qvel` 为母机自由基座与关节状态，`com/velocity` 为母机质心，`pod_l/pod_r` 和 `vel_l/vel_r` 为手部位姿、速度。浮点轨迹中的四元数顺序 w,x,y,z，角速度及关节角用弧度制。`goal_p/goal_q/goal_v/goal_w` 为参考值。`tracking_m/tracking_deg` 为母机跟踪误差。
- 左右字段以 `_l`、`_r` 区分。`tip_*`、`end_*` 为惯性系导缆口与缆眼，`range_*` 为两端距离，`line_*` 为放出原长，`speed_*` 为收放速度，`tension_*` 为张力。`axes_*`、`forces_*` 是手部局部反力方向和阀力。`local_*` 表示手部质心相对装配位置在各自局部基下的位移。`guide_deg_*`、`eye_deg_*` 是导缆口和缆眼偏角。`pair_deg` 为手对连线相对绕转，`twist_*` 是轴向相对转角，`cable_clearance` 为区间净距下界。
- 为节省体积，扰动及球面方向组主要保存输入、两档验收结果和汇总。重放单个输入可产生完整轨迹。每次自定义运行写入指定输出目录下的 `custom/`，复用同一路径会替换该目录下本试验的已知输出。

## 高达、扎古的右手装备

新版用户压缩包的 SHA-256 为 `2c62da4b0b72544d051f7ff69c6cda5ae35e1bd089d9368283e8766fd96c2a97`。五个机体文件校验一致，新增两个装备集合。机体骨骼用于获得装备尺寸、握姿与净距。求解器仍使用简化质量块、几何接触和测绘喷口。独立实验包不附原始外观文件。

| 求解构型 | 右肘、腕、掌心骨编号 | `state.right_hand.item` 可选值 |
| --- | --- | --- |
| [高达](../gear/rx78/registration.json) `rx78_ms_grille` | 27、28、30 | `rifle` 光束步枪，`launcher` 火箭筒，`hilt` 军刀柄 |
| [扎古](../gear/zaku/registration.json) `zaku_ms_outer` | 34、35、37 | `rifle` 机枪，`launcher` 火箭筒，`axe` 热能斧 |

```json
{
  "state": {
    "vehicle": "rx78_ms_grille",
    "right_hand": {"item": "rifle", "mass_kg": 1500},
    "joints": {"elbow_r": {"angle_deg": 55, "rate_deg_s": 4}},
    "omega_body_deg_s": [1, -2, 1.5],
    "velocity_m_s": [0.3, -0.2, 0.1]
  },
  "options": {"supply": "native", "self_contact": "allow", "vectoring": "main"}
}
```

不带装备时省略 `right_hand`。携带时需指定正的 `mass_kg`。所给质量按六段包围盒体积分配，加入右前臂空间惯量，参与自接触和尾流避让。右肘锁住后仍计入载荷，右臂脱落时装备随前臂带走质量、能量与动量，后续只追踪幸存机体。[装备 URDF 示例](../gear/rx78/rifle/rx78.urdf)和[MuJoCo 文件](../gear/rx78/rifle/rx78.xml)按相同目录结构为每件刚性装备提供。握把和手掌的细微穿插不列为碰撞。手腕在每次试验中取固定握姿。没有为这些装载试验叠加上轮简化盾牌。实物质量、内部质量分布和材料强度未知。最大跨度约 64.37 m 的链锤不作为刚杆导入动力学。

- [六件装备](../gear/summary.csv)各按 1.5 t 对比。相同右臂抬升动作中，沿用空手配平留下 2.10° 至 4.47° 机身偏转。按载荷重算后六件都能在不用喷口的情况下保持初始朝向。[1.2 与 1.8 t 对照](../gear/mass/summary.csv)有十二组质量错配，偏差约 0.406° 至 0.901°，重算后十二组都通过。微度级残差只反映数值控制精度。
- [冲击试验](../gear/recovery/summary.csv)从上述抬臂动作 1.50 s 的实测关节状态出发。完好、右肘锁止和右臂脱离三种条件下，在机身局部（0.4，−0.9，0.5）m 处施加惯性系冲量。强冲量等于事前总质量乘（0.8，−1.0，0.6）m/s，小冲量为 20%。顺序为无额外弹出冲量的分离、外冲击、非弹性锁止。小冲击严格 17/18，允许轻微擦流 18/18。
- 强冲击全部触发原有的力矩超限否决。在 `options.emergency=true` 且允许物理自接触时，可设 `options.saturate_torque=true`。[限幅试验](../gear/saturation/summary.csv)在每个 RK4 阶段限制实际关节力矩，积分得到受限后的加速度，下一控制周期重新观测。不重置关节速度。超速检查在已完成的物理子步之间进行，防止把同一中点的两次试算误判为继续加速。两步长下需求峰值为额定力矩的 1.03 至 1.41 倍，实际值最高为 1 倍，按积分权重统计限幅 5.16 至 27.29 ms。18/18 达到姿态与速度门槛，12/18 全程无遮挡。
- [失臂复测](../gear/mitigation/summary.csv)使用上述六次遮挡确定封阀策略，高达关闭 `rcs_pelvis`，扎古关闭 `main_r`。两种积分步长均通过，耗时约 21.24 至 21.64 秒和 40.76 至 43.24 秒，之后另验 2 秒无动力保持。该策略使用了这批故障的信息。状态求解器自身不预知需要关闭的喷口。
- 将 `options.control_ms` 从 40 改为 20 仅适用于物理应急反馈。保持积分步长仍为 10 和 5 ms。[原阀表](../gear/clock20/summary.csv)与[同样封阀](../gear/mitigation20/summary.csv)均为 4/6。扎古机枪组的左后辅助口扫到右脚，火箭筒组在 45 s 到期时仍有一处关节未完全停住。控制器按每次更新规定相对减速幅度，不能只用更新频率比较优劣。

冲击试验按 `gear/<试验>/<机体>/<装备>/<free|lock|loss>/<low|high>/` 归档。`event.json` 对应瞬时冲量和锁止映射，`input.json` 可直接送入反馈求解器，`coarse.json` 与 `refined.json` 包含两档判定。单独的 `feedback.json` 仅描述简化模型，需要另外查看网格验收和尾流记录。

## 复算命令

从项目或数值包根目录执行。已验证 Python 3.14、MuJoCo 4.2.0，依赖版本见根目录的三个 requirements 文件。完整重建网页还需要 Node.js、npm 和可供 Playwright 使用的 Chromium 或 Google Chrome。以下示例的 `zipfile` 指向用户另备的新版模型文件。安装完成后，仿真、浏览器校验及打印均可在离线环境进行。

```sh
python -m pip install -r requirements-dev.txt -r requirements-twin.txt
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
ms=results/twin/profiles/ms
zipfile="$PWD/test-MS-models.zip"
python -m pytest -q
```

### 不依赖外观的单次求解

```sh
python -m ambac.twin.ms_turn --input "$ms/turn/reserve/large_308/input.json" --output results/twin/custom/change --follow
python -m ambac.twin.ms_turn --input "$ms/turn/via/h01/via/input.json" --output results/twin/custom/extend
python -m ambac.twin.ms_turn --input "$ms/turn/via/margin/u15/via/input.json" --output results/twin/custom/u15
python -m ambac.twin.ms_turn --input "$ms/turn/cross/input.json" --output results/twin/custom/cross
python -m ambac.twin.feedback_flight "$ms/gear/recovery/rx78/rifle/lock/low/input.json" --output results/twin/custom/rifle
python -m ambac.twin.feedback_flight "$ms/gear/mitigation/zaku/launcher/loss/high/input.json" --output results/twin/custom/after_loss
```

第一次运行也可以先用 `--only turn --output results/twin/custom/baseline` 代替 `--input`。自定义输入用独立 `--output`，加 `--follow` 可核对锁合后的第二次动作。需要原网格独立检查时再加 `--archive "$zipfile"`。例如以下命令可复现三毫米偏心的左硬右软工况。

```sh
python -m ambac.twin.ms_turn --archive "$zipfile" --input "$ms/turn/edge/fast/off3/input.json" --output results/twin/custom/off3
```

### 按顺序重建全部第三轮记录

以下命令会更新项目内的相应试验结果，建议在单独解压的副本中运行。进程数可按可用核心修改。双手反推、分配器、主仿真、缆线几何和锁合分别在 `ambac/twin/ms_rendezvous.py`、`ms_reel.py`、`ms_turn.py`、`ms_lines.py`、`ms_latch.py`。改向、三维方向与擦流判据可查 `ms_redirect.py`、`ms_heading.py` 和 `plume.py`。

```sh
export AMBAC_MS_ARCHIVE="$zipfile"
python -m ambac.twin.ms_turn --archive "$zipfile" --workers 12
python -m ambac.twin.ms_turn_stress --archive "$zipfile" --workers 12
python -m ambac.twin.ms_turn_edge --archive "$zipfile" --workers 8
python -m ambac.twin.ms_flex --archive "$zipfile" --workers 8
python -m ambac.twin.ms_redirect_study --archive "$zipfile" --workers 12
python -m ambac.twin.ms_redirect_study --retune --archive "$zipfile" --workers 12
python -m ambac.twin.ms_turn_stress --retune --archive "$zipfile" --workers 12
python -m ambac.twin.ms_heading --archive "$zipfile" --workers 12
python -m ambac.twin.ms_inbound --archive "$zipfile" --workers 12
for flag in --extend --bridge --reserve
do
    python -m ambac.twin.ms_inbound "$flag" --archive "$zipfile" --workers 12
done
python -m ambac.twin.ms_turn_stress --returning --archive "$zipfile" --workers 12
python -m ambac.twin.ms_flex --returning --archive "$zipfile" --workers 8
for flag in --late --paired --check --margin --direct
do
    python -m ambac.twin.ms_heading "$flag" --archive "$zipfile" --workers 12
done
python -m ambac.twin.ms_turn_guard --archive "$zipfile"
python -m ambac.twin.ms_flex --via --archive "$zipfile" --workers 6
python -m ambac.twin.ms_cargo "$zipfile"
python -m ambac.twin.ms_cargo_mass "$zipfile" --workers 6
python -m ambac.twin.ms_cargo_recovery "$zipfile" --workers 6
python -m ambac.twin.ms_cargo_recovery "$zipfile" --saturate --workers 6
python -m ambac.twin.ms_cargo_recovery "$zipfile" --mitigate --workers 6
python -m ambac.twin.ms_cargo_recovery "$zipfile" --clock20 --workers 6
python -m ambac.twin.ms_cargo_recovery "$zipfile" --clock20 --mitigate --workers 6
```

扰动组的弹出偏心换算、分布质量复核以及临时改向的历史比对均读取标准目录中的基准记录。擦流复核还需标准目录中的 42 组扰动。输入经过改动后，应把有关联的试验一起重跑。单独比较装备惯量可用 `python -m ambac.twin.ms_cargo "$zipfile" --mass 1200 --output results/twin/custom/gear1200`。通用状态求解器读取正式装备目录中的几何，再按每条请求的质量缩放。

### 网页与报告

```sh
npm ci --no-audit --no-fund
python -m ambac.twin.ms_view --local "$zipfile"
python scripts/ms_turn_check.py --archive "$zipfile" --capture
python scripts/ms_turn_check.py --private
python scripts/ms_turn_report.py
python -m pytest -q tests/test_twin_ms_turn.py tests/test_twin_ms_right_hand.py
```

仅有数值包时，执行 `python -m ambac.twin.ms_view` 和 `python scripts/ms_turn_check.py` 即可重建和检查力学回放。直接执行 `python scripts/ms_turn_report.py` 可利用随包的平面图和数据重新生成报告。预载外观页仅保存在本机，不参与打包。浏览器的外观重放检查包含手部、掌心挂点及装备样本与独立坐标解算的偏差。图像中的机体比例与喷口位置来自用户模型。碰撞、质量和推力的物理含义以简化模型与各试验的显式假定为准。
