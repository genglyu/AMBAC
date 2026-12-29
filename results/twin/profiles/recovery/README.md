# 从任意肢体状态恢复姿态

[五机换装复验](../ms/README.md) · [实测布局的结果与失败例](../ms/outcomes.csv) · [离线回放](../ms/index.html#craft=zeong&view=impact) · [事件输入样例](../ms/events/zeong_ms_hit/initial.json)

本目录保存原先的五机基准。带 `_ms` 的新模型复验在 [ms](../ms/) 目录，使用相同的状态接口。反馈控制、轨迹规划和一般的试验复算只需简化几何。原始网格仅用于复测、外观和独立排气或接触核对。

## 先跑一个有故障的例子

从项目根目录运行。使用安装了 `requirements-twin.txt` 的 Python 环境，按[织翎控制说明](../../../../docs/weftlark.md)构建同级接收器或配置 `WEFTLARK_REPLAY`。以下示例可离线运行。只做数值推演可给 `ambac.twin.controller` 加 `--plan-only`。

```sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
ms=results/twin/profiles/ms
out=results/twin/custom
python -m ambac.twin.feedback_flight "$ms/examples/recover.json" --output "$out/recover"
python -m ambac.twin.controller "$ms/examples/slew.json" --output "$out/slew"
```

[第一个请求](../ms/examples/recover.json)令吉翁号右臂锁死，左肘起始为 37°，仍以 4°/s 转动。左肘力矩上限为原来的 80%，左前主口为 75%。给定三轴角速度及质心速度，目标是回正、消旋、消漂。实测 14.32 s 后关机，等效耗剂 591.15 kg，随后放手两秒。若允许继续平移，可把 `goal.velocity_m_s` 设为当前速度。程序只要求速度匹配，不会把质心拉回原点。

[第二个请求](../ms/examples/slew.json)从静止做零耗剂复合转向，用的是 RX 新构型。目标旋转向量的模为 30°。本次规划用时指标为 1.28 s 的机动时长，随后撤去全部驱动。计算这个方案的墙钟时间另计。

### 请求字段与坐标

| 输入 | 含义 |
| --- | --- |
| `state.vehicle` | 新主构型为 `rx78_ms`、`zaku_ms`、`ball_ms`、`zeong_ms`、`oggo_ms`。旧构型不带后缀。[其他构型](../ms/plants/)按目录名选择 |
| `state.com_m`、`velocity_m_s` | 世界轴下的全系统质心位置、速度。程序根据当前关节状态和质量分布反求浮动根的位姿、速度 |
| `attitude_wxyz` 或 `attitude_zyx_deg` | 从机体系到世界系的单位四元数，或内禀 ZYX 角。机体系 X 前、Y 左、Z 上。默认单位姿态 |
| `omega_body_deg_s` | 躯干角速度在机体系中的 XYZ 分量。它和关节角速度一起决定总角动量 |
| `limbs` | 分支名到状态的映射，如 `{"left_arm":"locked"}`。人形还可选左右腿，食人魔另有 `left_pod`、`right_pod`，包含对应鼓下的整条分支 |
| `joints` | 各关节可给 `angle_deg`、`rate_deg_s`、`state`、`effort_scale`、`speed_scale`。默认是准备角、零速、主动、原额定值。关节名见各构型 rig.json |
| `ports` | 阀名到可用比例的映射，范围 0…1。0 表示禁用。供给模式、遮挡、组总限额仍然有效。[完整阀表](../ms/valves.csv) |
| `goal` | 绝对姿态同上，或以初始机体系为基准的 `relative_rotvec_deg`，用旋转向量右乘。目标速度是世界系 `velocity_m_s`。省略时回正、静止 |
| `options` | 下面各项均可选。未知字段、重复给姿态、冲突的分支状态会报错。原始 NPZ 中的铰链角和角速度为弧度与弧度每秒 |

`active` 使用驱动。已有的 `locked` 铰链固定在指定角，角速应为零，质量、惯量和装在该连杆上的喷口保留。`missing` 整支移除，连同质量和喷口一起删除。缺失关节不能附带测量值。`passive` 保留自由度但电机出力恒零，可单独设轴承阻尼 `damping_Nm_s`。运动中突然锁死或脱落必须先算冲量跃变。直接改状态会丢失事件前的动量分配。

### 复现撞击、截肢、锁死和突然失阀

```sh
p="$ms/events/zeong_ms_hit"
python -m ambac.twin.impact "$p/initial.json" "$p/change.json" --output "$out/hit"
python -m ambac.twin.feedback_flight "$p/input.json" --output "$out/after-hit"
p="$ms/guidance/balanced/ball_fresh_093"
python -m ambac.twin.feedback_flight "$p/input.json" --disable "$p/disable.json" --output "$out/ball"
```

[事件文件](../ms/events/zeong_ms_hit/change.json)的冲量 `linear_Ns`、`angular_Nms` 按世界坐标给出，`point_local_m` 在 `link` 局部坐标下，默认连杆为 hull。同一事件先处理 `missing`，再对剩余机体施加冲量，最后处理完全非弹性锁止 `locked`。另可传 `passive` 名单和 `ports` 降额。逐个连杆计算分离部分的平动、绕质心自转和轨道角动量。冲量按作用点雅可比投影，锁止用全质量矩阵求约束冲量。动能损失单独入账。

`impact` 生成 `event.json`、`state.json` 和保留原目标及选项的 `request.json`。自定义任务可以把后者直接交给反馈器。上面为复算已归档的 9.72 s 试验，使用了事件后的同一状态和带 `supply=native`、`emergency=true` 的 [input.json](../ms/events/zeong_ms_hit/input.json)。只给裸状态运行 impact 时不会自动选择全阀供给。

铁球的 [disable.json](../ms/guidance/balanced/ball_fresh_093/disable.json) 在第 1.60 秒让 9 号辅助阀失效。控制器从当次采样开始才知道故障。外环每 0.04 s 更新，事件时间应落在更新点上。复算关机时刻为 22.16 s。失阀延续到后续任务的状态中。

## 选择求解方式

- `controller` 搜索有限组候选并做正向仿真。默认尽量避开接触，也可设 `self_contact=allow`。从零总角动量、已满足目标巡航速度的状态请求 `mode=ambac`，可搜索单次摆动及回环。大角度用旋转向量或四元数。闭环计数取决于搜索范围，未找到方案不能推导目标不可达。
- `feedback_flight` 每 40 ms 根据当前浮动根、铰链和可用阀状态联合分配铰链加速度与单向推力。机座六个方程被消元，机座没有额外执行器。积分中重算力臂与驱动力矩。适于已有自旋、漂移、接触或执行器故障的恢复。基准 RK4 的外部记录步长 0.01 s，可用 `--resolution 2` 复查。默认 45 s 截止，可用 `--timeout 90` 作为单独的延长期试验。
- 两个入口的 `mode=auto` 可同时用肢体和实际阀，`ambac` 禁用推力，`rcs` 关闭主动借肢体摆动转向。阀供给另外由 `supply` 指定，默认 `rcs` 仅供姿控，`native` 放行构型中可用的全部喷口。规划器另有 `assist` 单程辅助选项。滑行中残存非零系统角动量时，仅靠内部碰撞和肢体制动无法让全部部件同时静止。
- `closed=false` 允许留姿。反馈器一般在关节两端预留约 10% 行程，`closed=true` 要求最终回到输入关节角。留出行程不保证所有方向的下一步都可达。[旧构型直接续接](next/summary.csv)中，纯肢体动作有 267/442 条通过，加姿控后 [442/442](next/rcs/summary.csv)。
- `allocation=bounded` 为当前默认。求解器在力矩、供给和阀上限内估计可用控制量。仅当二次规划原问题不可行，才尝试放宽额外的行程保护，仍检查硬件边界、接触和终点约束。`legacy` 用于旧算法对照。
- `posture=free` 默认不额外选开臂姿势。铁球的 `ball_ms_bracket` 配合 `posture=balanced`、`self_contact=allow`、开放姿态、`mode=auto` 可复现双臂让出排气线的试验。它检查非负力可达性，按遮挡和故障重新评估，见[记录](../ms/guidance/outcomes.csv)。改装座是研究假设。
- 被动铰链默认 `passive_policy=reserve`。另可选 `coast` 放行自由摆到限位，或 `momentum` 用机身和其他可动件来压低失驱关节的相对动量。后两者未保证所有故障可恢复。

### 碰撞和判据

`self_contact=allow` 为在线反馈入口的默认值。显式几何体对包括可碰撞的相邻连杆，忽略固定的机械接口重叠和同一焊接刚体内部。MuJoCo 求解法向与切向接触力，关节和机座通过同一个动力学系统受力。每个 RK4 子阶段累计冲量、接触功和限位功。接近碰撞和限位时按速度细分至 12、48、192 级，远处保持普通步长。默认 `contact_law` 的摩擦系数为 0.35、时间常数 0.012 s、阻尼比 1。软接触允许有限压入，不能直接用来预测材料破坏。

`contact_response=separate` 让已接触的连杆主动分开，`brief` 保持短时记忆，`natural` 只保留物理接触。普通导入初值的最大压入为 20 mm。`emergency=true` 用于受撞后的瞬时超速或接触中的重启，可接收最多 120 mm 的初始压入。记录超速峰值及持续时间，不放大电机力矩，不裁掉实际速度。超速恢复仅表示数学上可控制，不代表机械上安全。

关机后连续两秒不施加电机转矩或喷流。反馈验收检查整个区间的姿态误差、机体角速率和关节漂移分别不超过 0.001°、0.001°/s、0.001°，相对巡航速度误差不超过 10⁻⁵ m/s，质心相对漂移不超过 10⁻⁴ m。全段线冲量、角冲量残差分别不超过 0.002 N·s 和 0.002 N·m·s。批量复查在相同的关机时刻把步长减半。单独执行两次 CLI 时，反馈停止判定可以各自选时。

### 代价与输出

默认比较分数为

```text
J = t / 10 + m_prop / (0.001 M) + 0.25 W_pos / 1000 + 0.25 D / 50
```

时间 t 以秒计，质量 M 和等效耗剂以 kg 计。W_pos 为逐电机积分的正机械功，单位 kJ，不计回收、效率、保压和热损耗。反馈器的 D 为相对于目标巡航系的最大质心偏移，单位 m。等效耗剂由总冲量按比冲 220 s 折算，动力学采用恒质量。`weights` 依次为 `time`、`fuel`、`work`、`travel`。规划器用其比较已验证候选，反馈器给实际运行评分。该分数不代表在线控制在全时域取得最优。`bounds` 可约束 `time_s`、`fuel_kg`、`work_kJ`、`distance_m` 和 `min_margin`。

输出含 `request.json`、`flight.npz`、`next_state.json` 以及规划的 `solution.json` 或在线的 `feedback.json`。时间序列的 `qpos` 前七列是根位姿，`qvel` 前六列为根的世界线速和局部角速，后续为铰链。`com`、`velocity` 才是系统质心量。`u` 是各喷口推力 N，`tau` 是关节力矩 N·m。具体字段以 NPZ 和反馈记录的关节、阀顺序为准。将 `next_state.json` 放回下一请求的 `state`，即可保留关节状态和残余速度。

## 原构型基准

| 范围 | 已保存的结果 |
| --- | --- |
| [标准组](feedback/standard.csv)与[随机组](feedback/probe.csv) | 47 + 100 条，147 条通过。[计时](feedback/timing.json) 12,486 个外环采样，中位 1.40 ms，P95 为 2.41 ms |
| [接触控制](feedback/response.csv) | 相同 147 条，brief 到 separate 的累计接触事件从 604 次降到 98 次，法向冲量总和降至四分之一以下 |
| [接触](contacts/summary.csv)与[零角动量接触](contacts/ambac/summary.csv) | 各 14 条，另存 [7 条重启](contacts/restart/)和 [63 条接触参数试验](contacts/sensitivity.csv) |
| [事件](events/)与[锁止](latch/) | 22 条运动中突变和 5 组锁止对照 |
| [失驱](passive/) | 八种铰链在两档步长均通过的数量为自由 2、带阻尼 8、放行至限位 4、动量控制 7 |
| [旧构型恢复](summary.json)、[恢复后能力](envelope/summary.csv) | 17 种完好与受损构型，两种阀供给共 34 条。球面 2,562 个方向和 26 个旋转轴 |
| [原先的留姿续接](../follow_on/rows.csv)、[单程辅助](../assisted/rows.csv) | 312/312、81/108。初态和任务与上面的 442 条续接不同 |

这些基准用于独立比较，重新运行原基准会改写归档数据。换装复验直接读取已有输入和故障时间表即可。新构型的[机动、碰撞和分离结果](../ms/README.md)单独报告。
