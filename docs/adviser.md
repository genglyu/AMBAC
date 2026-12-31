> **历史资料 · 2026-12-30 及以前**　[本页当时的版本](https://github.com/genglyu/AMBAC/blob/552e694d10b977f52e02cb07b27caf9c7e28af7a/docs/adviser.md)使用旧研究记录。下文的结果、路径和复现命令仅适用于当时的构型。当前研究限于[试飞场五机](installation.md)，参阅[试飞说明](orbit.md)和[织翎接入](weftlark.md)。

# 用小模型提议 AMBAC 策略

[辨识与执行](adaptive.md) · [输入特征](../ambac/twin/control/adaptive/features.py) · [模型推断](../ambac/twin/control/adaptive/adviser.py) · [局部反馈](../ambac/twin/control/adaptive/policy.py) · [训练摘要](../models/ambac-adviser/training.json) · [分组复验](../models/ambac-adviser/evaluation.json)

机体在零重力、初始静止的条件下先试探，使用加速度、姿态、关节和可见物体的光学读数建立当前模型。这里比较两种习得能力。第一种从现有六个候选里选一个，第二种生成动作时间和关节分配比例。两者都必须在估计模型上推演，通过物理检查，重新取得执行前的观测。模型无权直接发送关节指令。

## 使用冻结模型

在仓库根目录激活虚拟环境，按[运行说明](weftlark.md)设置织翎接收器。训练才需要 PyTorch，推断只在现有仿真环境中增加 NumPy 运算。已有模型来自三次独立拟合，参数及接口有内容校验。不要混用不同版本的练习记忆。

```sh
ex=examples/weftlark
out=$(mktemp -d)
net=models/ambac-adviser/generate.npz
python -m ambac.twin.control adapt "$ex/force.json" --scene "$ex/rest.scene.json" \
  --adviser "$net" --output "$out/run"
python -m ambac.twin.control replay "$out/run"
python -m ambac.twin.control reconstruct "$out/run" --adviser "$net" --output "$out/derived.npz"
```

`--adviser` 接受 `linear.npz`、`rank.npz` 或 `generate.npz` 的路径，也可指定对照规则 `fixed` 或 `local`。不传这个参数就保留既有的模型推演和记忆机制。任务与接触场景仍分别保存，传给提议器的只有估计结果、当前观测和目标。仿真真值只在外部装置中产生读数并评分。

## 从读数到选择

1. 复用原试探和补充观测。用估计状态在另一个仿真体上无驱动演进一拍，近似首次获得执行权时的状态。以这一构型的质量矩阵消去浮动基座的六个未知加速度，取得关节运动到任务加速度的线性关系 `A` 和关节等效惯量 `H`。任务的前三行是姿态，有推拉力目标时另加一行相对距离。
2. 根据最小关节运动、最小惯性二次型和偏好大行程余量的三种分配，分别估计走过的角度、关节正功、峰值力矩占比、最高转速占比、剩余行程及两档持续时间的代价。采用静止到静止的五次步进函数，单位时长的峰值一阶、二阶导数绝对值分别为 15/8 与 10/√3。这里冻结初始构型，忽略路径弯曲和外载变化。这些估计加上目标、当前惯性、受力与距离等共 50 个输入。`local` 就选其中估计代价最低的一个。
3. 排序器输出六个候选分数。生成器输出归一化时长、能量分配比例和余量模式的分数。把时长取整到控制拍，自由体转姿为 24 至 36 拍，接触任务为 16 至 24 拍，每拍 40 ms。正功倾向比例取整至百分数，≤5% 和 ≥95% 吸附至端点。余量模式得分不小于 0.5 时改用余量分配。自由体另保留 45 拍稳定段及 2 s 无驱动滑行，接触任务另保留 12 拍维持段。
4. 每拍对当前状态重新计算两个满足相同约束的校正量。若 `A u₀ = A u₁ = r`，则 `u = (1−λ)u₀ + λu₁` 也满足该约束。两者之差落在 `A` 的零空间，比例只在冗余方向上重新分配关节运动。关节限值、接触和长期稳定性仍需前向检验。
5. 首选被拒时继续推演未试过的六项目录候选，最多合计七项。没有合格解就停止。中途估计显著改变时重新求助，比较全部六项。`--memory` 与模型同时启用时，记忆只帮助载荷辨识。模型试验不能写回目录的成功样本。

**适用范围**　只对 `rx78` 完整或缺左臂、目标转角 0.75° 至 7.5°、力目标缺省或在 1,000 至 2,500 N 内的首次决策开放。有效范围按机型、可见缺损和任务检查，无法保证所有惯性或受力都落在训练分布内。特征求解不可靠则退回完整推演。质量辨识本身证据不足时不能再靠模型补足。模型没有承担 30° 五机比较、地面跑跳或任意形状物体的控制。

## 教师数据与训练

[生成教师记录](../scripts/study/adaptive_teacher.py)时先实际运行带授权的六选一控制器。用读数重建首次推演状态，核对模型、广义位置、广义速度和目标。对该状态再试 12 个额外方案。18 项标签共用三个持续时间，每个时长尝试 0%、25%、50%、75%、100% 五档混合与独立的余量分配。同一场景内的 18 项不是独立样本。

| 数据用途 | 种子 | 场景数 | 纳入拟合或选模 | 未纳入原因 |
| --- | ---: | ---: | ---: | --- |
| 训练 | 20271002 | 2,500 | 2,497 | 2 场证据不足，1 场验收失败 |
| 验证 | 20271003 | 500 | 500 | 无 |

每个集合等量抽取五类条件。机身损失 4% 至 14% 或左胫损失 21% 至 58%，是相应连杆的质量和惯量同比例变化。缺臂按索引交替设置。刚性携带、推触及拖拽的物体重 3.9 至 9 t。推拉采用单边弹性作用，刚度 2,400 至 3,900 N/m，含零阻尼与 350 至 1,850 N·s/m。活动物体沿径向有 0.35 m/s 或 0.36 至 0.54 m/s 的初速。场景未指定 `speed_m_s` 时按作用方向取 ±0.35 m/s。测量误差按无噪声、标准和十倍噪声抽取。目标含原有小角分布和空间随机方向 0.8° 至 7.5°。这些组合含固定配比，不能代表任意自然分布。

每个合格预测的代价为 `J = 时间/s + 正功/(20 kJ) + 峰值关节负荷率 + 0.1 × 累计行程/rad`。教师以转姿及稳定段时长计分，实际验证另包含试探和等待新证据的时间。各项系数是研究中的偏好。将合格候选按 `exp[−(J−Jmin)/(0.004 Jmin+0.003)]` 归一化，拒绝的候选权重为零。排序器只看原六项。生成器用 18 项的时长加权均值、非余量项的能量比例条件均值和余量项总权重训练。

[训练程序](../scripts/study/adaptive_fit.py)只用训练集求标准化均值和标准差，归一化后截在 ±8。采用双精度、批量 192、AdamW、初始学习率 0.012、权重衰减 0.0005，余弦退火至 0.00025。按验证损失从 200 轮中选取一次。隐藏层用双曲正切，排序器用交叉熵，生成器用分量二元交叉熵，能量项按非余量权重调整，余量分类项权重 0.5。导出的 NumPy 实现在 500 例验证输入上与训练框架的原始输出最大差小于 8×10⁻¹⁵。

| 模型 | 可训练参数 | 最佳轮 | 验证集选中六项中最低预测代价 |
| --- | ---: | ---: | ---: |
| 固定短时能量分配 | 0 | — | 241/500 |
| 冻结构型近似 | 0 | — | 422/500 |
| 线性 50→6 | 306 | 174 | 454/500 |
| 排序 50→32→32→6 | 2,886 | 38 | 442/500 |
| 生成 50→32→32→3 | 2,787 | 195 | 480/500 次给出目录之外的组合，另做物理验证 |

选中最低预测代价的次数只评价排序。更大的网络在这组任务中没有提高精确命中率。

## 与六选一的配对比较

冻结权重后先用 500 个新工况做八组对照，再换种子抽取 1,000 个新工况复验其中四组。每个工况的策略顺序随机，传感器噪声对各组共用。校验任务、物理场景、目标及测量种子没有跨集合重复，半步长复验除外。每场独立授权、前向仿真和验收。详细数据见[首批](../models/ambac-adviser/new.csv)、[复验](../models/ambac-adviser/replication.csv)及[汇总](../models/ambac-adviser/evaluation.json)。

| 方法 | 首批通过 | 完整记录中的总推演数 | 实际代价变化 | 再验通过 | 再验总推演数 | 再验实际代价变化 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 六选一 | 499/500 | 3,000 | 基准 | 998/1,000 | 5,994 | 基准 |
| 练习记忆 | 499/500 | 1,455 | +0.505% | — | — | — |
| 固定短时能量分配 | 499/500 | 505 | +0.822% | — | — | — |
| 冻结构型近似 | 499/500 | 505 | +0.103% | 998/1,000 | 999 | +0.160% |
| 线性分类 | 499/500 | 505 | +0.049% | 998/1,000 | 999 | +0.059% |
| 双隐藏层排序 | 499/500 | 505 | +0.054% | — | — | — |
| 生成时间和分配 | 499/500 | 505 | −0.362% | 999/1,000 | 999 | −0.370% |
| 记忆辅助辨识，再生成 | 499/500 | 505 | −0.362% | — | — | — |

推演数包含执行中重选，证据不足而中断的场次仍计入通过率分母，没有完整推演记录。首批每组有一次重新求助。完整记录中，生成器两轮分别有 473/499 和 952/999 次首次采用六项以外的方案，没有一次因首选预测失败而展开其余方案。固定规则也可以同样减少推演，区别在执行代价。不能把减少六分之五推演量都归功于神经网络。

对双方均通过的任务，将逐场实测指标求和后计算相对于六选一的变化。以工况为配对单位在五个类别内独立有放回抽样 10,000 次，取 2.5% 至 97.5% 分位，种子 20271011。区间只衡量固定训练结果在这个任务分布上的抽样波动，不包含重新训练或模型误差。

| 生成器相对六选一 | 首批 499 对 | 再验 998 对 | 再验 95% 区间 |
| --- | ---: | ---: | ---: |
| 实际代价 | −0.362% | −0.370% | [−0.413%, −0.329%] |
| 关节正功 | −1.626% | −2.733% | [−3.844%, −1.605%] |
| 峰值关节力矩占额定值的比例 | +5.069% | +3.899% | [+2.007%, +5.830%] |
| 关节累计行程 | −9.578% | −8.398% | [−10.022%, −6.700%] |
| 结束驱动时刻 | −0.050% | +0.012% | [−0.093%, +0.115%] |

再验的平均正功从 3,716 J 降至 3,614 J，平均峰值力矩占额定值的比例从 5.149% 升到 5.350%。998 对中，677 对代价降低，274 对增加，47 对差值在 ±10⁻⁹ 内。拖拽平均代价下降约 1.05%，刚性载荷变化不足 0.01%，后者的正功增加 4.45%，峰值负荷率相对增加 18.70%。因此节省行程与减少关节负担是两种不同的设计目标。若更重视峰值载荷，需要重新设定代价和做独立试验。

## 边界与时钟

首批 500 个工况用 2.5 ms 步长重复六选一、线性、排序和生成四组。各组的验收分类、首选和最终执行方案与 5 ms 结果逐场相符。扩大到 8° 至 11° 的 50 个工况和移到扎古的另外 50 个工况，生成器均自动跳过，回到完整六选一。两组与对照分别通过 50/50，结果只能验证范围检查与退回路径。

[单工作进程计时](../models/ambac-adviser/time.csv)复用早先的 80 个保留工况，八组各通过 80 场。时间从试探末帧光学读数可用起算，包括对应的 IMU 读数、辨识、提议、推演和形成建议，不含先前试探与后续重新观测。推演和估计仍在同一台主机上进行。

| 方法 | 形成建议中位数 / ms | P95 / ms | 超过 40 ms | 其中提议中位数 / ms |
| --- | ---: | ---: | ---: | ---: |
| 六选一 | 124.94 | 146.20 | 80/80 | — |
| 练习记忆 | 32.09 | 48.04 | 23/80 | — |
| 固定规则 | 31.71 | 43.98 | 17/80 | 0.02 |
| 冻结构型近似 | 32.06 | 44.09 | 17/80 | 1.14 |
| 线性分类 | 31.84 | 44.38 | 16/80 | 1.15 |
| 双隐藏层排序 | 31.51 | 44.79 | 18/80 | 1.14 |
| 生成时间和分配 | 33.54 | 45.07 | 16/80 | 1.15 |
| 记忆辅助辨识，再生成 | 29.00 | 40.32 | 7/80 | 1.11 |

提议耗时包括状态预推一步和构造输入。并发压力会明显改变总时间。首批五个进程同时跑不同任务时，单独生成有 271/499 次超过 40 ms。仿真时钟在计算中暂停，这些数值不能证明实时可用。

## 哪几场失效

[补充复现](../models/ambac-adviser/sensitivity.json)固定各自的机体、物体、任务和噪声强度，另取 64 个读数种子。原种子也保留。两种积分步长对每一种方法、每一场的验收分类均一致。三组都是发现异常之后选出的诊断样本，不能与前表合并估计成功率。

| 工况索引从零起 | 原种子 | 更换读数后的 64 对 |
| --- | --- | --- |
| 首批 339，拖拽 | 两组试探六拍后受力拟合超出支持范围，中止 | 双方均通过 64 对 |
| 再验 134，缺左臂拖拽 | 读数越过机体边界，分别在 26 与 25 次写入后撤销 | 双方均通过 6 对，均中止 51 对，均未达到力目标 1 对，另有 6 对为六选一未达到力目标、生成策略中止 |
| 再验 596，左胫局部损失 | 六选一滑行时关节漂移 0.001331°，生成策略 0.000996°，限值 0.001° | 双方均通过 59 对，均失败 1 对，另有 4 对仅生成策略通过 |

其中最不稳定的是带阻尼的缺臂拖拽，物体初速为 0.35 m/s。生成器保留了一次额外的通过，不能由此声称整体更可靠。中止意味着没有足够证据验收，不能作为成功，也不能作为已知终态。原样本的具体读数和场景在本机保留。

## 复现实验

使用 Python 3.14.4、MuJoCo 4.2、NumPy 2.5.5、SciPy 1.18.1，训练另装 CPU PyTorch 2.16.0，关闭 BLAS 和 OpenMP 的多线程。织翎框架版本 `5f66cee`、协议 `a01d966`。按[接收器文档](weftlark.md)构建 Rust 工作区和 C++ 对照，另用独立的 Python 接收器。控制中的实际接收器是 Rust。所有完整执行均由原读数重建，另对三种实现回放协议事件。中止场只复核已有事件与拒绝。仿真时间、实际测得的 CPU 时间和回放程序耗时分开。

下面的命令会生成大量轨迹。`root` 指向有足够空间的空目录，`wf` 指向已编译的织翎框架。若只需试用，直接使用本文开头的命令和冻结参数即可。

```sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 CUDA_VISIBLE_DEVICES=""
export PYTHONPATH="$PWD"
wf="$PWD/../weftlark"
export WEFTLARK_REPLAY="$wf/target/release/weftlark-replay"
root=$(mktemp -d)
study_with_receivers() {
    study="$1"
    shift
    python "scripts/study/$study.py" "$@" \
        --peer "$WEFTLARK_REPLAY" --peer "$wf/build/comparison/weftlark-replay" \
        --peer "$wf/examples/python_peer.py"
}
study_with_receivers adaptive_control "$root/practice" --practices 6 --held 16 \
    --seed 20261230 --refine
python scripts/study/adaptive_teacher.py "$root/train" --seed 20271002 --count 500 --workers 4
python scripts/study/adaptive_teacher.py "$root/dev" --seed 20271003 --count 100 --workers 4
python scripts/study/adaptive_fit.py "$root/net" --train "$root/train" \
    --valid "$root/dev" --workers 4 --epochs 200 --seed 20271004
paired_study() {
    label="$1"
    shift
    study_with_receivers adaptive_advisers "$root/$label" --frozen "$root/practice" \
        --train "$root/train" --valid "$root/dev" --models "$root/net" "$@"
}
paired_study new --workers 5
paired_study half --workers 3 --step-us 2500 --methods full generate rank linear
paired_study wide --workers 2 --count 10 --population wide --seed 20271007 --methods full generate
paired_study transfer --workers 2 --count 10 --population transfer --seed 20271008 --methods full generate
paired_study time --workers 1 --population legacy --seed 20261230
paired_study replication --workers 7 --count 200 --seed 20271012 --order 20271013 \
    --methods full projection linear generate
python scripts/study/adaptive_summary.py "$root/summary" --new "$root/new" --half "$root/half" \
    --time "$root/time" --transfer "$root/transfer" --wide "$root/wide" --replication "$root/replication"
study_with_receivers adaptive_border "$root/border" --models "$root/net" --workers 6
```

试验输入、权重、部分程序和逐场汇总有内容摘要。重新运行时会生成新的运行身份、实测耗时和证据，文件摘要应随之改变。验收时对照输入、权重、动作、物理量和分母。

## 弹性和阻尼难以分开时

[缺臂拖拽任务](../examples/weftlark/radial.json)要求转姿和施加约 1,272 N 拉力。[隐藏场景](../examples/weftlark/radial.scene.json)设置左臂缺失、躯干减重和一个已经在运动的物体。未写速度时绳索场景的默认初始径向速度为 +0.35 m/s。该例来自前一节复验集的第 134 号任务，按零起算。用其开发试探方法，另抽新工况检验。

在局部承载段，令 $x$ 为距离、$v$ 为径向速度。弹性项随 $x$ 改变，阻尼项随 $v$ 改变。若两列近似共线，拟合一条随距离变化的直线也可能留下很小的残差。此时表观斜率包含未被分离的阻尼贡献。绳索的实际速度项有平滑限幅，[方差筛查](../ambac/twin/control/adaptive/identify.py)只用局部线性近似提示歧义，执行前仍按[接触模型](../ambac/twin/control/adaptive/compliance.py)重算。

- `standard` 保持原先的自适应试探。前两拍距离极差达到 12 mm 且加速度噪声标准差低于 $10^{-4}$ m/s² 时，原方法通常不追加速度变化。
- `observe` 对这组已有径向运动、噪声非零且读数有效的情况，在 240 ms 检查是否值得再观察。若初步解未分离出阻尼，则把刚度相对标准差除以 $\sqrt{\max(10^{-8},1-r^2)}$，其中 $r$ 是前五拍距离与估计速度的样本相关系数。超过 20% 时再观察两拍。已分离出阻尼时检查刚度与阻尼中较差的一项。原有低精度分支可以追加四拍。末拍留出复核，矛盾读数直接中止。
- `vary` 在符合相同运动和噪声条件时还允许改变四拍试探波形。只用前两拍的 IMU 和空间读数，经标称雅可比沿接触轴分配增量，目标加速度不超过 2 m/s²。按标称额定力矩的 2.5% 和速度的 6% 缩放这部分增量，限制卸载趋势。各通道指令增量的时间积分为零。[波形选择](../ambac/twin/control/adaptive/excitation.py)后仍按当前读数决定是否延长试探。更高噪声或位移很小的工况沿用原专用分支。
- `generate` 这一列表示 `vary` 加冻结生成器。`original`、`passive` 分别表示 `standard`、`observe` 加同一生成器。三个试探选项都可不用学习模型。

### 可复现的诊断

```sh
out=.local-study/radial-diagnosis
net=models/ambac-adviser/generate.npz
python -m ambac.twin.control adapt examples/weftlark/radial.json \
  --scene examples/weftlark/radial.scene.json --noise examples/weftlark/sensors.json \
  --seed 2025366217 --probe-profile vary --adviser "$net" --output "$out/episode"
python -m ambac.twin.control reconstruct "$out/episode" --probe-profile vary \
  --adviser "$net" --output "$out/derived.npz"
```

本例选择 `blend56.16.12`，一次推演后通过。末次估计物体质量 8,301.8 kg、刚度 2,609.1 N/m、阻尼 477.0 N·s/m。独立评分所用场景值依次为 8,303.4、2,607.0、469.6。未把这些值给决策端。`reconstruct` 用同一套公开设置和传感器记录重建指令，避免把执行日志中的拟合结果当输入。

### 成对结果

[逐次结果](../models/ambac-adviser/moving.csv) · [验收数、失败原因、参数误差和代价区间](../models/ambac-adviser/moving.json)

| 工况 | 分母 | 原试探 | 只加精度检查 | 变速试探 | 变速试探加生成器 |
|---|---:|---:|---:|---:|---:|
| 同一缺臂案例的不同传感器噪声 | 65 | 6 | 39 | 65 | 65 |
| 新抽径向速度 0.28 至 0.55 m/s | 480 | 477 | 478 | 480 | 480 |
| 新抽弱阻尼 300 至 600 N·s/m | 240 | 232 | 235 | 240 | 240 |
| 新抽静止与横向运动 | 240 | 239 | 未运行 | 239 | 238 |

第一行复用一个工况，包含原读数和 64 组新噪声。原试探另有 7 次力未达标、52 次证据不足。改变积分步长从 5 ms 到 2.5 ms，每种策略逐次验收类别一致。其余三行共 960 个新工况，推和拉各半，在初始质量、接触、目标和测量种子上按任务检查与训练、验证和之前两批考试的重叠。末行含静止和横向运动各 120 场，各有两档噪声。第 2 号推触缺少可辨识的距离或力变化。第 155 号绳索任务在生成器方案中读数超出预测界限，保留未知。

- 径向组原试探与变速试探共同通过的 477 对中，平均试探正功从 28.16 增至 50.82 J。全程正功包含试探，从 6,187.8 变为 6,180.6 J，相对变化 −0.12%，区间 [−0.47%, +0.18%]。
- 同组两种变速方法全部通过的 480 对中，生成器使平均推演数从 6 降至 1，平均总正功从 6,184.5 降至 5,904.1 J，相对变化 −4.53% [−6.08%, −2.97%]。单次峰值力矩占比的均值从 7.66% 升至 8.01%，相对变化 +4.50% [+2.00%, +7.00%]。这些读数来自不同的配对分母。
- 区间按共同通过工况整体成对有放回抽样 4,000 次，取均值之比变化量的 2.5% 和 97.5% 分位，种子 20271023。覆盖仿真任务间变异，未计入建模偏差。决策耗时受并行负载干扰。
- 合计 5,100 次仿真，含不同方法、同一场景的噪声重复与步长复验。4,743 次有完整传感器记录，独立重建 171,535 拍指令逐项一致。其中包括 16 次执行完整但验收失败的记录。另 357 次未取得完整证据。三种接收器逐次复核通过。仿真授权不能作为硬件回执。

### 运行补充实验

延续上一节的 `root` 与 `study_with_receivers`。只需重跑诊断时可单独执行前两项。其余组运行前使用已有的训练、验证和考试计划排除重叠。

```sh
study_with_receivers moving_probe "$root/diagnostic" --population exception --count 64 \
  --seed 20271014 --methods standard observe vary original passive generate --workers 4
study_with_receivers moving_probe "$root/refinement" --population exception --count 64 \
  --seed 20271014 --methods standard observe vary original passive generate --workers 4 --step-us 2500
fresh_probes() {
    study_with_receivers moving_probe "$@" --workers 4 --exclude "$root/train" \
      --exclude "$root/dev" --exclude "$root/new" --exclude "$root/replication"
}
fresh_probes "$root/radial" --population radial --count 240 --seed 20271016 \
  --methods standard observe vary generate original
fresh_probes "$root/other" --population other --count 120 --seed 20271018 \
  --methods standard vary generate --exclude "$root/radial"
fresh_probes "$root/weak" --population weak --count 120 --seed 20271020 \
  --methods standard observe vary generate original --exclude "$root/radial" --exclude "$root/other"
python -m scripts.study.probe_report "$root/summary" --diagnostic "$root/diagnostic" \
  --refinement "$root/refinement" --radial "$root/radial" --weak "$root/weak" --other "$root/other" \
  --exclude "$root/train" --exclude "$root/dev" --exclude "$root/new" --exclude "$root/replication"
```
