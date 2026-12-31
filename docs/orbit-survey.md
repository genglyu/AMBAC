> **历史资料 · 2026-12-30 及以前**　[本页当时的版本](https://github.com/genglyu/AMBAC/blob/552e694d10b977f52e02cb07b27caf9c7e28af7a/docs/orbit-survey.md)使用旧研究记录。下文的结果、路径和复现命令仅适用于当时的构型。当前研究限于[试飞场五机](installation.md)，参阅[试飞说明](orbit.md)和[织翎接入](weftlark.md)。

# 用小幅摆臂辨识未知质量

[进入试飞场](../results/conference/orbit.html) · [复用铁球第 08 轴的请求](../results/conference/orbit.html#probe=ball-08) · [测绘与供给](installation.md) · [飞行评估](orbit.md) · [汇总记录](../results/twin/installed/flight.json)

在主画面选择「感知试飞」。可拖动视野观察缺损和载荷，点击结果行切换追踪。星号表示执行前选中的策略。返回时恢复先前的驾驶。这里使用没有手持装备的五台共用机体。四次摆臂试探期间所有喷口关闭。整个试飞没有动量轮。关节正功率受发电机全身 80%、单轴 50% 的限制。

**可复核例**　选铁球、缺左臂并减重、$(-1,1,1)$、30°、限时 10 秒、种子 471。隐藏总质量 22,088.93 kg，估计 22,089.86 kg。校正后协同组在 7.683 秒停稳，正功 683.3 kJ。沿用标称质量的可动组在 7.675 秒停稳，正功 675.1 kJ。两组实际喷口冲量均为零。锁定关节的方案没有通过推演筛选，实飞读数留空。估计模型先给出校正方案，再复算沿用原参数的动作。后者通过时限与漂移检查，综合损失较小，获选执行。两者耗时只差一拍。辨识出质量变化，不意味着每次都应更换策略。切换到双侧载荷可检查它在假设不成立时是否停止派发。

## 观测、拟合和留出检验

[模拟观测](../viewer/orbit/limb_sensor.js)和[闭环试飞](../viewer/orbit/probe.js)分别维护受扰机体、标称标定和估计模型。辨识函数只收到标称标定和四包观测。界面显示的外观和模拟器中的质量设定不进入拟合。试探从静止、零角动量开始。每一包先后改变左臂、右臂、双臂或做交错摆动，缺失的支链无法响应。每个关节幅度至多 0.003 rad。加速度符号为 $+,-,-,+$，每段 $\delta=0.3$ s，36 拍，四包共 576 拍、4.8 s。每包都核对回程后的姿势、角速度和功率。试探另计时。

传感器位于躯干原点。前向模型逐拍做逆动力学，记录原点加速度，以及每包开始、中点和结束的光学姿态。从起点向中点及从终点向中点做相对旋转，取两者对数的均值。加速度按试探符号加权平均，以抵消主要的速度平方项。拟合端独立使用小幅运动的中点近似。记 $c$ 为以躯干原点为参考的质心坐标，$\Delta q$ 为一次去程的关节变化量，$A$ 为关节角动量矩阵。则

$$
\widehat{\phi}=-I^{-1}A\,\Delta q,\qquad
\widehat a=-\frac{(\partial c/\partial q)\Delta q+\widehat{\phi}\times c}{\delta^2}.
$$

每轴光学噪声标准差为 $10^{-6}$ rad，加速度噪声标准差为 $2\times10^{-5}$ m/s²。两次相对转动共用中间帧，转角差平方用 $1.5\sigma_\phi^2$ 归一化。加速度差平方用 $\sigma_a^2/144$ 归一化。前三包拟合，第四包单独复核。[排序规则](../viewer/orbit/survey.js)中，若标称分小于 46 且距最低分不足 16，优先保留标称。拟合分大于 64、留出分大于 32 或非标称前两名差距不足 16，均保留未知。这些是本实验选定的阈值。

- 假设集合包括标称、机身减重、左或右臂缺失且机身减重、左或右臂刚性载荷。每个变化模板只拟合一个标量。机身减重为躯干质量的 4% 至 19%，局部质心不变，惯量同比变化。缺臂移除前臂所在支链及相应喷口。扎古的背包和足底口不属于手臂。
- 单个载荷为 300 至 2,750 kg 的均匀球，半径 0.78 m，球心位于前臂局部质心矢量的 1.94 倍处。等质量双侧载荷用于范围外检验。引入的质量变化发生在试探前。断裂冲击、传感器偏置、绳索张力和推挤接触都未包含。另见[推拉与单臂任务](adaptive-learning.md)。
- [独立复测](../viewer/orbit/check_probe.mjs)覆盖 5 台机体、7 类条件和种子 36972 至 36983，共 420 项。假设内 360 项分类全部正确，质量绝对误差中位数 1.003 kg，最大 55.009 kg。双侧载荷 60 项均保留未知。该计数只验收辨识。不同质量分布可以产生相同惯量和质心，不能据此声称重建了任意载荷。

## 估计之后怎样选动作

转姿从最后一拍观测继续。对关节锁定、按估计模型协同、沿用原参数三个分支分别推演立即给定目标、用 6 秒或 12 秒平滑引入目标的策略。沿用原参数一组保留可观测到的支链缺失，忽略额外减重或载荷。每个方案均按最终目标打分。先要求通过 18 秒内的停稳、额外漂移、功率和行程检查，再看是否满足用户时限，最后比较[综合损失](orbit.md#怎样选择动作)。观测显示变化且原参数组有候选时，在估计身体中再推演一次原控制器。该次也合格且能降低损失时才选用。未找到合格方案的分支不派发，执行后按实际受扰机体的轨迹复核。

执行中角速度、机身姿态、关节角与速度按理想反馈处理。身体参数仍用估计值。界面与日志区分提议、选择、执行和验收。前一代训练的树没有参与本次决策。`ambac.orbit.survey.3` 的「载入论文参数」沿用 26 个方向中的转轴、条件、时限和种子。摆臂产生了新的光学和加速度序列，不能将它配作论文原有轮系观测。

在仓库根目录运行以下命令可重建测量并对照浏览器导出。完整复核也包含在 `viewer.orbit.qualify` 中。自定义日志可作为 `verify_log.mjs` 的最后一个参数。

```sh
. .venv/bin/activate
out=$(mktemp -d .local-study/limb-probe.XXXXXXXX)
python -m viewer.orbit.installation "$out/installed.json" --fixtures
node viewer/orbit/build.mjs "$out/installed.json" "$out/orbit.html"
node viewer/orbit/check_probe.mjs "$out/installed.json" "$out/reciprocal" 12
python -m viewer.orbit.check_monitor "$out/orbit.html" "$out/browser"
python -m viewer.orbit.check_paired "$out/orbit.html" "$out/paired" --sensors "$out/reciprocal"
node viewer/orbit/verify_log.mjs "$out/installed.json" "$out"/browser/*.json "$out"/paired/*.json
```

以下仅保留 `ambac.orbit.survey.1` 的历史训练与测试，使用当时的构型和轮系试探。依赖旧网页的 `.1` 或 `.2` 日志应使用当时的代码与标定复算。

## 早期构型换方向和转角后的独立测试

[逐项结果](../results/conference/survey.csv) · [训练与测试汇总](../results/conference/data/flight_survey.json) · [训练记录](../results/conference/data/survey/train) · [留出记录](../results/conference/data/survey/test)

练习包含 26 个机型与构型组合，各有 26 个方向和固定 30° 目标。测试对相同的 26 个组合各取球面均匀分布的 20 个新方向，交替在 20° 到 28° 和 32° 到 40° 两个区间采样。练习用 20310509 派生种子，留出用 20310510 和机型、条件、序号派生，种子不重合。每个任务复用一次试探，分别用三种时限执行。下表每列分母是 520 个任务，三列相关。

| 方法 | 6 s 按时 | 10 s 按时 | 18 s 按时 | 追加推演次数，依次为三种时限 |
| --- | ---: | ---: | ---: | ---: |
| 锁定关节 | 401 | 478 | 520 | — |
| 辨识后协同 | 439 | 512 | 520 | — |
| 沿用原参数 | 454 | 508 | 520 | — |
| 前两组择优 | 440 | 512 | 520 | 0 / 0 / 0 |
| 所有可用原方案都复核 | 457 | 512 | 520 | 371 / 413 / 420 |
| 只检查原模型预报冲量更低的方案 | 457 | 512 | 520 | 117 / 169 / 188 |
| 同样次数，按预报冲量比排序 | 457 | 512 | 520 | 291 / 191 / 137 |
| 学习何时复核 | 457 | 512 | 520 | 291 / 191 / 137 |

- **观测**　520 项均选中对应模板。420 项发生了实际变化，总质量绝对误差中位数 7.22 kg、P95 为 33.16 kg、最大 65.36 kg，重心误差依次为 0.212、3.676、20.877 mm。另做 130 项练习和 100 项测试的双侧载荷，均保留未知，未纳入上表。这些数值以题设的几何和传感器误差为前提。
- **时限**　沿用原参数的 6、10 秒组各有 4 项执行后超时。学习复核的 6、10、18 秒组分别有 63、8、0 项没有通过推演的建议，实际执行均按时。其中扎古减重样本 19 的 10 秒组有一拍阀值投影失败，该拍关闭姿控喷口，仍在 9.658 s 达标。其他时限没有这一问题。
- **收益来源**　6 秒组多完成的 17 项来自在前两组没有合格方案时追加复核。三种追加规则都保留了这一步。小模型的作用在于排序。在相同的额外复核次数下，比直接按预报冲量比排序的喷口总冲量分别低 0.558%、0.075%、0.050%。后者需要知道同批次得分才能严格对齐次数，仅作离线对照。仅预报更低才复核的规则前三组按时数相同，减少了前两个时限的推演量，6 秒时比学习法多用一些冲量。
- **计算量**　与逐项复核相比，学习法按时任务集合逐项相同，喷口总冲量分别高 0.036%、0.059%、0.016%。额外推演由 1,204 下降至 619 次。把 1,560 个请求中每项九次基本推演也计入，总数由 15,244 降至 14,659，降幅 3.84%。该数不计训练、特征计算、三组实际执行和离线额外对照的开销。
- **冲量**　只在两组都按时的任务上求和再比。学习复核相对关节锁定在 401、478、520 项中分别少用 15.70%、14.03%、16.50%。这部分也包括关节可动、选节奏和复用原方案的影响。沿用原参数、学习和辨识都允许关节及反作用轮保留新末态。不得把该比例外推为闭合周期的节剂率。

## 复算早期训练与测试

从仓库根运行，先按[轨道试飞场](orbit.md)准备依赖和五台机体的原网格。仅复查已公开的汇总与训练不需要重做所有轨迹。下面用 `.local-study/orbit-check` 保存日志和训练结果。

```sh
out=.local-study/orbit-check
mkdir -p "$out"
.venv/bin/python -m viewer.orbit.calibration "$out/models.json" --fixtures
.venv/bin/python -m viewer.orbit.measure
node viewer/orbit/practice.mjs "$out/models.json" results/conference/data/survey/train "$out/prior.json"
cmp results/conference/data/flight_prior.json "$out/prior.json"
node viewer/orbit/check_survey.mjs "$out/models.json"
```

下面重新生成完整试验。`--create` 会更新本地的本组汇总和表格，运行前保留原件。压缩方式或运行环境变化可能导致文件摘要改变。逐样本观测和 20 Hz 轨迹保存在本机，仓库保留请求、特征、预测与执行摘要及原始文件摘要。

```sh
for key in rx78 zaku ball zeong oggo
do
  node viewer/orbit/experiments.mjs "$out/models.json" "$out/train" "$key"
done
node viewer/orbit/practice.mjs "$out/models.json" "$out/train" "$out/prior.json"
cmp results/conference/data/flight_prior.json "$out/prior.json"
for key in rx78 zaku ball zeong oggo
do
  node viewer/orbit/challenge.mjs "$out/models.json" "$out/test" "$key" "$out/prior.json"
done
.venv/bin/python -m viewer.orbit.measure --create "$out"
.venv/bin/python -m pytest tests/test_orbit_survey.py
```

[复核程序](../viewer/orbit/measure.py)根据 MuJoCo 的惯性坐标系重建每种扰动后的惯量和质心，重新计算观测相容性、第四次残差、选择和计数。创建表格时还从原始样本重算光学转角、加速度、每帧误差、累计冲量单调性与末段保持。20 Hz 记录不能替代 120 Hz 步进中对每一拍的验收。
