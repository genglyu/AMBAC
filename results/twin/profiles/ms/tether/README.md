# 第二轮换装实验　肩甲联动、短时擦流与有线回收

[22 页中文报告](report.pdf) · [单文件阅读版](report.html) · [交互回放](../index.html) · [首轮研究](../README.md) · [状态与自接触求解器](../../recovery/README.md) · [机设标尺](../../catalog.json)

## 从三个动作开始

解压后直接用桌面浏览器打开链接。离线版内置简化几何、时序和推力记录。载入本次测绘的 `test-MS-models.zip` 后可切换外观、力学与叠加。所有文件都在本机解析。页面只回放已积分的记录，调权重也只会从通过验收的候选中选取方案。

| 回放 | 建议查看 | 对照数据 |
| --- | --- | --- |
| [高达 4 秒举盾](../index.html#craft=rx78&view=guard&case=ambac&t=4) | 选左肩前口，拖动到 0、1.17、2、4 秒。切换到[只跟随俯仰和外展](../index.html#craft=rx78&view=guard&case=branch&t=4)，查看上臂自转对排气的影响 | [肩部节点](../trim/branches.json) · [三轴](../trim/guard/results.json) · [两轴](../trim/guard/branch/results.json) |
| [扎古反向制动](../index.html#craft=zaku&view=trim&case=brief&t=0.56) | 左背包排气外缘掠过左脚。切回严格避让，对照相同初值 | [实际网格暴露](../trim/zaku_reverse_brief/mesh.json) · [截面](../trim/edge/coverage.json) · [二次受力](../trim/edge/response.json) |
| [吉翁号双手放缆](../index.html#craft=zeong&view=tether&case=dual&t=17.2) | 看 6.20 秒手部点火、17.20 秒驻留、30.80 秒关手部阀、49.96 秒捕获和 56.40 秒锁合。打开[策略比较](../index.html#craft=zeong&view=tether&case=cruise_far_1700)调整权重和余量 | [双手输入](dual/input.json) · [基准结果](dual/result.json) · [改动与故障](faults/summary.csv) · [策略](trade/summary.csv) |

## 机体、方向和限制

机身坐标为 X 向前、Y 向左、Z 向上。表中位置单位 m，推力单位 N。安装坐标相对各自挂载连杆。`axis`、`nozzle_axes` 为机体受力方向，页面喷焰与之相反。每个物理口只结算一次。方向变化时按当前关节和实际喷管角更新口面中心、轴和相对全机质心的力臂。

本轮在[首轮 19 个构型](../plants/)外加入 11 个构型。下列各目录内，`rig.json` 记录测点、限额与假设，`revision.json` 记录替换关系、遮挡封锁和安装点。可在 MuJoCo 打开 `physical.xml` 复位到准备角、测试自接触。URDF 和单独 XML 不实现闭环分配、动态矢量或卷扬控制。关节驱动、碰撞与冲量传递由简化刚体计算，外部三角网格仅用于标定、显示和独立干涉复查。

| 构型 | 变更和保守假设 |
| --- | --- |
| [rx78_ms_grille](../plants/rx78_ms_grille/rig.json) · [预摆](../plants/rx78_ms_grille_cant/rig.json) | 两肩各两个百叶窗口。左侧 12 为上臂 13 和肩甲 23 的共同父骨，右侧为 25、26、35。主模型把共同运动和上臂扭转合并成三轴。两轴对照把肩甲和两口放在扭转轴之前。肘部单独运动不会挪动肩口。背包双口最大偏转 15°，最大速率 30°/s，预摆 14°。足底每侧两口。 |
| [zaku_ms_outer](../plants/zaku_ms_outer/rig.json) · [预摆](../plants/zaku_ms_outer_cant/rig.json) | 双背包角度和速率同高达，预摆 12°。足底每侧一口。两类辅助口外移 0.22 m 是试验性布置。 |
| [ball_ms_crown](../plants/ball_ms_crown/revision.json) | 加农炮座附近按四向小口记录。后向口受阻，保留测点并封阀。 |
| [oggo_ms_rcs](../plants/oggo_ms_rcs/revision.json) · [导流管](../plants/oggo_ms_duct/revision.json) | 两端各三口约隔 120°，桶身中部两口。左端两口受负载遮挡，中部两口喷流与桶壁重合。另试中部口面外延 0.20 m。 |
| [zeong_ms_wire](../plants/zeong_ms_wire/revision.json) · [失左](../plants/zeong_ms_wire_free_l/rig.json) · [失右](../plants/zeong_ms_wire_free_r/rig.json) · [双手离销](../plants/zeong_ms_wire_free_lr/rig.json) | 裙底前二口最大偏转 3.9°，后五口 8°。胸前和背后各两个斜下方口，仅前后微调。胸口 ±15°，后口 ±12°。后口在收拢位置被挡，另试转舱 48°。腰部圆形件按武器处理。每手四口与前臂共同分离。 |

手部黄色方口的 20 kN、摆角 32°、摆速 45°/s 是回收试验的独立假设。其余新增姿控口替换原辅助口，共享原供给预算。单阀上限相加不能代表整机可同时输出的推力。质量分配、比冲 220 s、几何角域与矢量机构都是建模参数。耗剂按累计冲量换算，飞行中未扣除消耗的质量。

### 高达举盾与五机全向能力

[举盾轨迹](../trim/guard/ambac.npz)使用 60 吨机体和左前臂固定的 3 吨矩形盾。左臂先外展，再屈肘转前臂。按瞬时角动量矩阵求右臂与双腿的补偿速度，自由基座独立积分。四秒内不用推进剂，正功约 343 kJ。母机初始总角动量为零时可以这样配平。整机已有角动量或质心漂移时，内部动作无法将其消除。

对同一三轴举盾终态，只封左肩两口时球面平均加速度为 0.264 m/s²，开放时为 0.436 m/s²。对应的 65.4% 是这一姿势下可用方向和力矩配平的改善，不能外推到全部构型。肩甲两轴对照的左前口位置与主方案相差 0.651 m，方向相差约 38°。

[全向记录](../trim/authority/summary.csv)有 22 个构型。每个在 2,562 个球面方向上求保持角加速度和关节加速度为零的可执行指令，再用正向动力学回代。按球面面积加权。`instant` 不预摆，`swing` 允许 0.5 秒预摆，`visible` 只留网格能定位的候选口。表内未举盾，制动列是后文五个初值的严格组均值。

| 机体 | 预摆最小 m/s² | 预摆均值 m/s² | 预摆最大 m/s² | ≥0.5 的面积 | 仅测绘口非零方向数 | 制动 s | 耗剂 kg |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 高达 | 0.306 | 0.612 | 7.558 | 42.6% | 6 | 8.68 | 83.94 |
| 扎古 | 0.068 | 0.244 | 5.221 | 8.0% | 0 | 17.47 | 130.27 |
| 铁球 | 0.251 | 0.502 | 2.320 | 41.4% | 49 | 11.46 | 64.19 |
| 食人魔 | 0.255 | 0.555 | 2.630 | 56.5% | 0 | 11.67 | 82.30 |
| 吉翁号 | 0.457 | 0.789 | 7.396 | 82.9% | 13 | 8.38 | 293.56 |

单个方向上的解只是可行下界。非零方向数很低意味着当前约束下，固定姿势可实现的纯平移依赖未逐一证实的辅助喷口。该检验未允许先转身或大幅改变肢体构型。不能据此推断某台机体完全不能转向或移动。

### 五机成对制动和短时擦流

[175 条制动记录](../trim/summary.csv)与[原网格复核](../trim/mesh.json)通过 `id` 对应。每组初值以初始朝向为目标，允许不同终点位置与关节角。控制周期 40 ms，基础步长 10 ms，加密步长 5 ms。表中时间截至关机，另做 2 秒无动力验收。

| 初值 | 世界系速度 m/s | 机体系角速度 °/s |
| --- | --- | --- |
| mixed 复合 | −0.46, 0.18, −2.5 | 2, −1, 1 |
| axial 轴向 | 0, 0, −3.5 | 0, 0, 0 |
| reverse 反向 | 0.86, −0.35, −1.9 | −3.5, 2.2, 3 |
| lateral 侧漂 | −1.6, 0.45, −1.3 | 1.3, 3.5, −4.2 |
| spin 自旋 | 0.1, −0.1, 0 | 5, −6, −3 |

主比较采用 25 条 `screen`、25 条 `brief`、各 10 条 `ready` 和 `frozen`、5 条 `vented`。这 75 条在两种步长下均通过各自验收。另 100 条参数对照保留若干原布局冲突，基础步长只有 15 条无网格喷流相交。不要把 `passed` 动力学结果直接当作网格通过。

- 新任务默认 `options.plume="strict"`。`"brief"` 只放开 5° 外包络和 3° 核心之间的短时接触。核心、线缆和刚体穿透不享受此额度。阀门开度上限 25%，所有相交阀累计 0.120 阀秒、0.020 满推等效秒。同阀同时扫到两处只计一次，双阀同时扫到各计一次。
- [扎古示例输入](../trim/zaku_reverse_brief/input.json)中的 `state.ports` 置零项是试验前封阀。可设置 `options.vectoring` 为 `off`、`main` 或吉翁号的 `deploy`。上次飞行结束后，把 [next_state.json](../trim/zaku_reverse_brief/next_state.json) 整体放入下次请求的 `state`，保留关节角与角速率、故障、`nozzle_axes`、`rear_deploy` 和 `plume_used` 等已存在的量。若带入 `plume_used` 而省略策略，仍按短时额度处理。可显式切回严格避让。
- 预算按在线简化体提前占用，原网格复核按两端任一相交就计整个步长。示例中在线用完 120 ms，网格只见 45 至 50 ms，峰值开度 9.25%，无核心相交。在线控制不会在下一个控制周期自动退还差额。
- 只有[左足专项试验](../trim/edge/response.json)将截获的轴向动量作为二次力回传。均匀和中心集中两种分布都按理想全吸收处理。5 ms 复算取到约 0.467 和 0.010 N·s，远小于整阀冲量。没有模拟反射、温度、烧蚀和累积热损伤。上述数值是有限任务中的候选策略，未给出材料允许值。

## 吉翁号有线手

[34 个工况](summary.csv)中 17 个完成全链路，另 17 个保留失败原因。两个步长判定一致。六个[常用阀故障工况](faults/summary.csv)单独列出，36 个[策略对照](trade/summary.csv)含重复条件，不能把几张表相加作为独立样本数。

1. 母机六个关节在收放期间锁定，按当前姿势合成等效自由刚体，另有两只自由手和两台独立卷扬。初始销座作用线约偏离手部质心 44.57 mm。基准试验把弹出冲量移到经过质心的平行线上，母机承受相反冲量与相应力矩。每侧 16 kN·s，原销座偏心保留为失败对照。
2. 线缆只承受拉力。松弛时张力为零，伸长时按弹簧和阻尼求非负张力。在两端实际导缆点施加大小相等、方向相反的力。卷扬有独立惯量与收放速率、力和绳长上限。线缆几何用胶囊及松弛余长包络检查，未求分布质量、波动和缠绕。
3. 手部靠弹出、四个可偏转的单向喷口和缆绳张力控制。母机按估计的张力和作用点前馈抵消合力与合矩，再用位置、速度、姿态和角速度反馈修正。靠近时手部先对轴关阀，导向套只在进入捕获区且通过门限时接手。
4. 锁合前要求完成驻留、位置和姿态稳定、机械限额、间隙与网格验收。入套横向误差上限 45 mm，锁合前相对位移还要小于 5 μm。锁合时按总线动量和角动量重组成一个刚体，再滑行两秒，然后恢复六个关节。双手等七组以及六组常用阀故障还继续转姿，使用相对旋转向量 (2, −4, 3)°，不用欧拉角逐轴拼接。

[基准记录](dual/result.json)中，两手各到轴向 24 m、横向 1 m，驻留 1.6 秒。单线峰值 9.095 kN，母机峰值偏角 0.169°，最大位移 18.7 mm，入套偏差 8.47 mm。全程 56.40 秒，母机与双手合计 243.81 kg，机构正功 175.24 kJ。单手的主动段用前馈时峰值偏角约 0.00053°，仅靠反馈约 0.066°。该比较不含初始弹出，不能替代全程峰值。

### 怎样选择时间、耗剂和功耗

先筛掉任一步长下未完成回收或未通过净空、稳定、载荷、锁合验收的方案。36 组等任务中保留 22 组，其中 8 组在时间、耗剂、正功三项上互不支配。按时间升序编号 P1 至 P8。总分越小越优。

```text
J = (wm × m/240 + wt × t/56 + we × E/175) / (wm + wt + we)
```

权重非负且不能全部为零。m 是母机和双手总耗剂 kg，t 为弹出至锁合秒数，E 是弹出、初始放缆动能、卷扬及导向套正功 kJ。负功不回收。未计发动机化学能、导流机构耗电、锁合后的滑行与下一任务。

| 条件 | 方案 | 用时 s | 耗剂 kg | 正功 kJ | 最小入套余量 mm |
| --- | --- | ---: | ---: | ---: | ---: |
| 时间权重 6，其余 1 | [P1](trade/sprint_near_3000/result.json) | 46.28 | 240.70 | 196.80 | 39.40 |
| 三项等权 | [P6](trade/brisk_mid_1700/result.json) | 54.80 | 180.96 | 130.58 | 2.30 |
| 等权，余量至少 10 mm | [P8](trade/cruise_far_1700/result.json) | 62.20 | 172.73 | 115.56 | 29.05 |
| 等权，余量至少 30 mm | [P7](trade/cruise_mid_1700/result.json) | 60.16 | 177.63 | 121.81 | 30.14 |

[48 组扰动](trade/sensitivity/summary.csv)对每个入选方案改变缆绳刚度 ±20%、阻尼 ±10%，或把弹出作用线沿实测偏心方向移回 1 或 3 mm，并组合较大偏移和两档缆绳参数。试验不重调控制。余量是 45 mm 减去两手、两种步长和各扰动的最大入套偏差。10 mm 和 30 mm 都是可选筛选值。结果只反映这组离散扰动，无法推算失效概率。

### 文件与字段

| 相对本说明的位置 | 内容 |
| --- | --- |
| [dual/input.json](dual/input.json) · [release.json](dual/release.json) | 单位采用 SI，角度字段按度。调整 `distance`、`offset`、`dwell`、`pull`、`outward`、`inward` 和 `disabled` 可改任务和故障。释放记录给出质量、冲量和施力点。 |
| [dual/flight.xml](dual/flight.xml) · [flight.npz](dual/flight.npz) | 耦合动力学模型和完整采样。用 NumPy 的 `np.load` 读取 `t`、`axial_l`、`line_l`、`tension_l`、`forces_l`、`caught_l` 等，右手改用后缀 `_r`。 |
| [dual/result.json](dual/result.json) · [refined.json](dual/refined.json) | 10 和 5 ms 结果。`route_ok`、`stable`、`skin`、`strict_pass`、`brief_pass` 和 `lock` 分开记录。检查失败工况应同时看首次相交时刻与原因。运行到 `ready` 不能单独证明可用。 |
| [dual/coast.npz](dual/coast.npz) · [after_unlock.json](dual/after_unlock.json) · [next](dual/next/) | 锁合后滑行、恢复关节后的请求与下一任务。后续故障阀不复原。 |
| [trade/selection.json](trade/selection.json) · [sensitivity](trade/sensitivity/) | 归一化尺度、三种权重及两个步长的选择。只给八个非支配方案存完整回放。 |

## 从项目或独立数值包根目录复算

使用 Python 3.14。先在新解压目录运行 `sha256sum -c SHA256SUMS` 可以核对原始内容。重新生成后，计时和二进制打包会改变摘要。下列两个示例只读随包测点，不需要外观文件。

```sh
python -m pip install -r requirements-dev.txt -r requirements-twin.txt
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
ms=results/twin/profiles/ms
python -m ambac.twin.feedback_flight "$ms/trim/zaku_reverse_brief/input.json" --output results/twin/custom/brief
python -m ambac.twin.ms_wire_study --only dual --refine --output results/twin/custom/wire
python -m pytest -q
```

无原网格时，第二条求解命令会将 `strict_pass` 和 `brief_pass` 记为 `null`，只验证刚体、代理几何和控制。已有的原网格验收记录仍可查阅。自定义回收可复制 [input.json](dual/input.json)，将副本传给 `--input` 并指定独立 `--output`。自定义算例写入子目录 `custom`，不会自动安排后续转姿。单独试验时给 `--only` 配独立的 `--output`，避免覆盖归档。

### 原网格复核与全量重建

使用同一份 `test-MS-models.zip`。第一个存档的摘要是沿用的标定编号。第二个存档增加武器合集，五个机体 GLB 与第一个逐字节相同。本轮未加载武器合集。配套动作只用于核查骨架层级。更换其他几何时先用 `ms_scan --output` 另存测点并复核。

```text
af8b173d52d38111f952b125e829c9f8a37413aa980f774059702b3d56326d51
2c62da4b0b72544d051f7ff69c6cda5ae35e1bd089d9368283e8766fd96c2a97
```

下列批处理会更新对应归档目录。建议在工作副本中运行。仅重建不带网格的网页和 PDF 时可跳过这段。

```sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export AMBAC_MS_ARCHIVE="$PWD/test-MS-models.zip"
python -m ambac.twin.ms_scan "$AMBAC_MS_ARCHIVE" --check
python -m ambac.twin.ms_bones "$AMBAC_MS_ARCHIVE"
python -m ambac.twin.ms_trim --archive "$AMBAC_MS_ARCHIVE" --workers 8
python -m ambac.twin.ms_guard "$AMBAC_MS_ARCHIVE"
python -m ambac.twin.ms_guard "$AMBAC_MS_ARCHIVE" --shared-only
python -m ambac.twin.ms_edge "$AMBAC_MS_ARCHIVE"
python -m ambac.twin.ms_authority "$AMBAC_MS_ARCHIVE" --workers 8
python -m ambac.twin.ms_wire_study --workers 8 --archive "$AMBAC_MS_ARCHIVE" --refine
python -m ambac.twin.ms_wire_study --workers 6 --archive "$AMBAC_MS_ARCHIVE" --faults
python -m ambac.twin.ms_trade --workers 8 --archive "$AMBAC_MS_ARCHIVE"
python -m ambac.twin.ms_margin --workers 8 --archive "$AMBAC_MS_ARCHIVE"
python -m pytest -q
```

网页构建使用 Node.js，打印使用 Playwright、本机 Chrome 或 Chromium 和 Noto Sans CJK SC。预制网页与 PDF 不需要这些工具。

```sh
npm ci
python -m ambac.twin.ms_view
python scripts/ms_lab_check.py
python scripts/ms_wire_report.py
```

如要核对显示与实测安装点，在上述流程中将 `ms_view` 命令换成 `python -m ambac.twin.ms_view --local "$AMBAC_MS_ARCHIVE"`，再依次运行 `python scripts/ms_lab_check.py --archive "$AMBAC_MS_ARCHIVE" --capture`、`python scripts/ms_lab_check.py --private` 和 `python scripts/ms_wire_report.py`。私有预载页不会放进数值包。
