> **历史资料 · 2026-12-30 及以前**　[本页当时的版本](https://github.com/genglyu/AMBAC/blob/552e694d10b977f52e02cb07b27caf9c7e28af7a/docs/adaptive-learning.md)使用旧研究记录。下文的结果、路径和复现命令仅适用于当时的构型。当前研究限于[试飞场五机](installation.md)，参阅[试飞说明](orbit.md)和[织翎接入](weftlark.md)。

# 从自己的仿真练习学习 AMBAC

[估计方法与验收](adaptive.md) · [单臂反馈](optical.md) · [策略库](../ambac/twin/control/learning/bank.py) · [练习](../scripts/conference/learning/exercise.py) · [短动作模型](../results/conference/data/learning/bank-local.json.gz) · [单臂路径库](../results/conference/data/learning/bank-large.json.gz)

## 把一次成功变成下一次的建议

机体根据试探时的加速度变化、空间观测及已知控制输入，拟合损失、刚性附着物或与活动物体的推拉关系。每个新请求均重做辨识。推拉任务在执行中继续复核。抽取经验时，控制端只读取可获得的信号和自己的候选推演。外层评估器用仿真真值检查物理效果。通过检查只允许形成下一份候选。

```sh
ex=examples/weftlark
out=$(mktemp -d)
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -m scripts.conference.learning.exercise "$ex/force.json" \
  --scene "$ex/tow.scene.json" --retained local --output "$out/learned" \
  --seed 2040 --noise "$ex/sensors.json"
bank=$out/learned/candidate.json.gz
python -m ambac.twin.control adapt "$ex/force.json" --scene "$ex/push.scene.json" \
  --retained "$bank" --noise "$ex/sensors.json" --seed 913 --output "$out/fresh"
python -m ambac.twin.control reconstruct "$out/fresh" --retained "$bank"
python -m ambac.twin.control replay "$out/fresh"
python -m ambac.twin.control adapt "$ex/optical_single.json" \
  --scene "$ex/optical_single.scene.json" --retained large \
  --noise "$ex/sensors.json" --seed 913 --output "$out/arm"
python -m ambac.twin.control reconstruct "$out/arm" --retained large
python -m ambac.twin.control replay "$out/arm"
```

从仓库根运行。按[织翎接入](weftlark.md)准备 Python 依赖和 `WEFTLARK_REPLAY`。本研究使用织翎框架 `5f66cee398b5b8b7b9a05a714c5408220330f1e9`、协议 `a01d96643d1e5f15ef060b728fa8af8ffcf0fc3c`、MuJoCo 4.2.0、NumPy 2.5.5 和 SciPy 1.18.1。织翎以同步的仿真时钟执行，主机计算花费单列。未验证实时性和实体设备。

- `--empty local` 或 `--empty large` 从空记录开始。`--retained` 读取已发布的练习库或上次的候选路径。练习和评估分开，采用新候选需要显式引用。旧版本仍可用于回退，不能沿用原来的写入许可。
- 新练习会从相同初态与种子分开积分，步长 5 和 2.5 毫秒，分别获得织翎运行记录。每条完整执行均从传感器重建决策与逐拍指令，并用 Rust 接收器重放。两个步长都通过才考虑写入。失败、观测不足和无可执行建议保留结果。缺少推拉接触的短动作不更新接触模型。每份候选容量为 512 条经验、1,024 条履历，超限会拒绝追加。
- `local` 用于简化高达的小转角反馈，`large` 用于铁球、吉翁号和食人魔机动舱的单臂转姿。练习样本必须符合对应范围。机体名称和标定由任务及公用资料给出。`--scene` 只供仿真环境和外层评分。文件摘要用于一致性检查，不能证明实际设备授权。
- 上述拖拽练习在两个步长通过，短动作候选由 96 条增加到 97 条。新候选在推物任务选择 `motion.16.12`，1.40 秒结束。单臂样例复用左臂缺失时的第 8 方向路径，88.48 秒停稳，超过 18 秒。这两次后续调用是接口检查，各执行了默认的 5 毫秒步长。新经验没有写入论文的冻结库。

## 可学习的两种量

**短动作的代价差**　先在测得的构型处冻结雅可比，用三种关节分配和两种节奏估计六个代价 $c_j$。再对估计模型作六次独立推演，得到 $y_j$。每个动作的代价为动作时长加正功除以 20,000 J、峰值力矩比例和 0.1 倍绝对关节行程。统一减去六个动作的均值，拟合推演和近似之差。只有六条都可比较、选中动作通过两步长物理验收的接触练习才更新。

[代价模型](../ambac/twin/control/learning/short.py)把行程、功、力矩、速度、余量、节奏和分配方法与观测的接触种类、目标力、初始力和速度组合。每场设计矩阵 $X_i$ 有六行、160 列。记 $P=I-\mathbf1\mathbf1^T/6$，矩阵已按列中心化。权重为

$$
 w=(20 I + \sum_i X_i^T X_i)^{-1}\sum_i X_i^T P(y_i-c_i).
$$

实现使用线性方程求解。每场先用此前经验记录首选，再决定能否加样。练习序列上，六路最低代价的命中从 209/240 到 214/240，其中推拉从 72/96 到 77/96。无接触时沿用物理近似。选择是否分组、正则系数等都参考了练习结果，不能用这些数字代替留出复测。

**单臂路径**　[候选生成器](../ambac/twin/control/learning/long.py)按机型、缺侧、方向、关节次序、周期展开矩阵和时钟标定存储经验。用最小二乘从修正后的周期路径还原独立控制点，若无法精确重建则拒收。只在目标轴夹角不超过 34° 的范围内优先试用相近路径，同一模板保留夹角最小者。查询时用当前辨识的缺侧和估计质量排序。新目标的三维旋转向量始终不变。每个控制点仍要按新的身体模型修正，重新安排节奏并检验终端姿态、关节和间隙。知识库只提供起点，不保存可直接下发的力矩。

单臂练习有 156 项，逐机逐侧围绕原有 26 个方向偏转 2° 至 9°。转角为 30°。铁球、吉翁号和食人魔机动舱分别保留 52、37、43 条双步长成功路径。另 24 项在两步长均无合格建议，写为未知。

## 短动作的 400 项新任务

每项均从静止独立执行，两种步长都通过计一次成功。有一项失败即计失败，其他未通过情况记未知。每个场景 80 项，命令轴均匀抽自球面，转角 1° 至 7.42°。场景允许未知的整臂脱落、躯干或小腿局部失重、刚性载荷或推拉。推拉目标为 1,050 至 2,450 N。噪声和真实物体按[生成器](../scripts/conference/learning/tasks.py)逐任务固定。分支执行次序按任务随机化。

| 分配与选择 | 双步长通过 | 失败 | 未知 | 细步完整执行中的推演次数 |
| --- | ---: | ---: | ---: | ---: |
| 仍用标称机体分配 | 149 | 249 | 2 | 2,388 |
| 辨识后推演六路 | 400 | 0 | 0 | 2,406 |
| 辨识后按冻结雅可比提议 | 400 | 0 | 0 | 406 |
| 辨识后用学习修正提议 | 400 | 0 | 0 | 406 |

标称分配组照样试探并选策略，执行时沿用未受损模型，忽略推拉目标且不触发执行中的载荷改判。它同时去掉了多种反馈，不能用该组差值孤立估计某一种传感器或学习模块的收益。两项未知在读取状态时超出范围。其余 398 项的四组试探、响应和首轮估计摘要分别相同。两种单路首选在一项拖拽中均需再推演六条。压缩分支本身已减少计算，学习改变的是选哪条。

| 160 项推拉 | 与六路首选一致 | 相对最佳推演代价差之和 | 实际正功合计 kJ | 总行程 rad | 任务时长合计 s |
| --- | ---: | ---: | ---: | ---: | ---: |
| 六路 | 160 | 0 | 1,085.03 | 178.85 | 242.00 |
| 雅可比 | 122 | 1.1948 | 1,071.41 | 204.23 | 242.64 |
| 加学习修正 | 131 | 0.5448 | 1,103.22 | 174.18 | 241.68 |

上表行程、正功和推演差取细步组。时长取两个成功步长中较晚的关断。把试探和重规划也计入实际综合代价后，学习修正相对雅可比每项平均变化 −0.00395。按推、拉分层整对重采样 20,000 次，95% 百分位区间约为 [−0.00810, −0.00004]。改善 31 项，变差 19 项。相较雅可比提议，实际正功增加 2.97%。成功率未提高。编号 233 的推物任务正功由 10.34 降至 9.44 kJ。编号 89 的拖拽任务两者均发生再规划，学习后正功从 13.13 升至 14.53 kJ。不能将命中率当作省能率。

推拉物体的质量相对误差中位数从试探结束的 0.297% 降至复核后的 0.034%，P95 从 5.35% 降至 0.67%。400 项在试探结束时的系统质心误差中位数为 0.238 mm，P95 为 13.55 mm，最大值达 92.74 mm。运动模型及观测噪声按仿真设定，推拉只覆盖受约束的单向弹簧和阻尼，包含持续接触假设，不能外推到任意断裂、滑移或遮挡。

## 推拉方式与缺臂状态的独立组合

初始推拉组按编号分配一些条件，可能让阻尼、接触类型和缺臂同时改变。[独立复测](../scripts/conference/learning/crossed.py)保留练习所得的 96 条记录。另取 240 个新任务。推物或牵引、完好或缺左臂、无阻尼或有阻尼、三档测量噪声构成 24 格，每格 10 个任务。三种方法分别按 5 与 2.5 毫秒执行，共 1,440 次。设计种子 20310406，方法排序种子 20310407。主指标为双步长共同通过项的执行代价配对均差，正值表示学习后的开销较高。分层重采样种子 20310408，20,000 次。

| 方法 | 通过 | 首选与六路相同 | 完整分支 | 执行代价均值 | 正功合计 kJ | 行程合计 rad |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 六路推演 | 240 | 240 | 1,440 | 1.98695 | 1,499.99 | 251.53 |
| 冻结雅可比 | 240 | 170 | 240 | 1.99642 | 1,455.19 | 294.55 |
| 学习修正 | 240 | 193 | 240 | 1.99061 | 1,493.08 | 246.27 |

相对冻结雅可比，学习后有 53 项代价较低、31 项较高、156 项无变化。配对均差 −0.00581，95% 百分位区间 [−0.00930, −0.00275]。减少行程和时间的两项合计贡献 −0.02678，额外正功和峰值力矩比例抵消约八成。学习后合计行程缩短 16.39%，正功增加 2.60%，平均峰值力矩比例从 7.05% 升到 8.36%。相对六路推演，学习修正的平均代价仍高 0.00367。结果只针对给定代价权重和接触模型。

## 用练习路径做未练过的转角

[冻结后的四组比较](../results/conference/data/learning.json)都用最多五个方向。三款机体分别缺左臂、缺右臂或缺臂带刚性负载。邻域组从对应练习轴再偏转 6° 至 16°，球面组均匀抽方向。转角在 22° 至 28° 或 32° 至 38°。每列写通过数和其中的 18 秒内完成数。其余均为未知。各步长均未获得合格建议，或试探后观测维度不足，不计为零秒执行。

| 选择方式 | 邻域 120 项 | 球面 120 项 | 合计 240 项 | 成功时长中位数 s |
| --- | ---: | ---: | ---: | ---: |
| 最近方向 | 103，24 | 96，27 | 199，51 | 52.20 |
| 目录原时钟短者优先 | 103，20 | 96，25 | 199，45 | 47.88 |
| 只按经验换序 | 103，24 | 96，25 | 199，49 | 52.04 |
| 按经验换序并替换路径 | 105，22 | 98，24 | 203，46 | 56.12 |

最后一组的 203 个通过项中，细步执行有 189 项从相应练习的关节形状出发。相对最近方向，5 项从未知变为通过、1 项反向变化。新增的解需要 66.24 到 90.00 秒。198 个共同通过项中，有 59 项变快、61 项变慢、78 项不变。配对时长差均值 +0.81 秒，中位数为零。原有的按时解中有 5 项变为超时，无反向变化。以状态变化的任务为单位，双侧精确二项检验的通过与按时两项分别为 p = 0.219 和 p = 0.0625，未校正多次比较。单纯按曾经的耗时或成功重用，不能保证新机动更快。

短动作和单臂任务合计 396 项练习、640 项新任务，共 5,912 条独立步长记录。每项只投一次票。短动作 3,680 条中完整重建 3,676 条，单臂 2,232 条中有 1,864 条。其余均保留未执行原因。每条记录的实体结果仍为未知。控制器运行次数不计作同等数量的独立新目标。

## 用本次估算的节奏筛选练习路径

`--retained large --screen` 将练习路径与同一方向的公开路径分别修正，再用当前辨识模型检查速度、力矩和允许的拍数。它保留原有的五方向次序。每个方向在检索时最多两次完整动力学推演。第一条通过即停止。两条修正都符合要求时，练习路径只有在估计拍数更少时才排在前面。若先试练习再被拒绝，第二个名额留给该方向的原路径。若先试原路径，另一名额可留给该路径的慢时钟。登记建议后还要独立推演，执行时再取观测。修正几何也花时间，不能仅按完整推演数判断计算的快慢。

例子取自已看过的检索组。铁球缺失右臂后做 37.56° 新转姿，方向 16 的原路径和练习路径在同一个原时钟下估计峰值力矩占比分别为 1.33 和 7.17。需要调整到 284 和 659 拍。直接替换需 28.92 秒，本次筛选保留 13.92 秒的原解。相反，缺左臂的第 30 项采用练习起点，从 14.28 降到 13.84 秒。第 85 项保留了一条能通过但需要 80.84 秒的练习路径。以上三个选择在两种步长下一致。用这些例子提出改法，另行设计独立检验。

```sh
ex=examples/weftlark
out=$(mktemp -d)
python -m ambac.twin.control adapt "$ex/optical_single.json" \
  --scene "$ex/optical_single.scene.json" --seed 913 --noise "$ex/sensors.json" \
  --retained large --screen --output "$out/paired"
python -m ambac.twin.control reconstruct "$out/paired" --retained large --screen
python -m ambac.twin.control replay "$out/paired"
python -m scripts.conference.learning.screen "$out/evaluation" --register
python -m scripts.conference.learning.screen "$out/evaluation"
```

[预先固定的比较](../scripts/conference/learning/screen.py)使用新任务和新的观测种子。两组分别围绕练习轴、从球面均匀抽取，各 180 项。三机、三类缺损或带载、两个转角区间完全交叉，每格 10 项。三种方法使用完全相同的最近方向顺序。比较原路径、直接替换、估计节奏后筛选。主要比较为筛选相对原路径的双步长 18 秒按时率差。另报告成功率、共同通过任务的关断时长和实际正功，以及计算开销。并发时每个进程指定不同的 `--part i n`，先单独运行一次 `--register`，登记后禁止改变解算代码和任务。

[360 项筛选表](../results/conference/screen.csv)和[逐组摘要](../results/conference/data/screen.json)已按登记设计核对。原目录、直接替换、先筛选三组在两种步长都通过的有 284、283、288 项，其余各 76、77、72 项为未知。18 秒内完成 49、47、51 项。筛选比原目录增加两项，无反向变化。主要比较的双侧精确检验 $p=0.50$，未证实按时率提高。

283 个共同通过项中筛选使 48 项更快，4 项更慢，231 项相同。平均每项少 0.504 秒，正功合计增加 1.12%。筛选完成的细步任务中有 53 次借用练习路径。两次检索用尽五个方向后，第一方向的备用时钟通过了单独的规划推演。这里将检索状态与推演结果分列，不能把后者算作首次检索成功。共 2,160 条仿真记录、2,259,885 拍写入，实体执行结果均为未知。

## 复核数据和生成过程

[学习主表](../results/conference/learning.csv) · [交叉复测表](../results/conference/crossed.csv) · [复测摘要](../results/conference/data/crossed.json) · [逐项证据](../results/conference/data/learning/)

每行包含相同任务、同种控制器的两次积分。`step_5000` 和 `step_2500` 是两个结果。任一失败记失败，余下缺证据记未知。只有两次均通过才写 `cutoff_s`，取两次关断时间的较大值。`within_18` 是是否通过且不超过 18 秒的标志。细步量另标 `at_2500`，主机时间与物理用时单位不同。系统辨识结果和环境参数分别记录。场景仅用于仿真和事后审查。压缩记录含任务、动作首选、推演结果、物理分数、运行标识和日志摘要。传感器原流、全步轨迹和接收器逐事件记录保留在本机。

以下命令不启动新仿真。

```sh
python -m scripts.conference.learning.summary --check
python -m scripts.conference.learning.replication crossed
python -m scripts.conference.learning.replication screen
python -m pytest -q tests/test_retained.py tests/test_screened.py tests/test_conference_learning.py
```

重新练习和试验需要准备相同接收器、模型及标定，写到新目录。以下生成命令会更新同名结果文件。首次运行选择空目录。可按 `--part i n` 将练习或每组评估分批，先完成一个阶段的所有分批再提取记录。

```sh
work=$(mktemp -d)
python -m scripts.conference.learning.runner "$work"
for scope in local large
do
  python -m scripts.conference.learning.retain "$work" "$scope"
  python -m scripts.conference.learning.evaluate "$work" "$scope"
  python -m scripts.conference.learning.summary --root "$work" --export "$scope"
done
python -m scripts.conference.learning.summary
python -m scripts.conference.learning.footage "$work"
python -m scripts.conference.learning.crossed "$work" --register
python -m scripts.conference.learning.crossed "$work"
python -m scripts.conference.learning.replication crossed --root "$work"
```
