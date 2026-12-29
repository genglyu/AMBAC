# 从一次成功到不同方向的复验

五台仿真机体分别试 26 个方向，每次从相同的登记初态出发，转角均为 30°。这个试验不要求把关节变回起始形状。两次积分和滑行验收沿用[路径与时间分配](spline.md)的设置。每次尝试包含形状优化和时钟优化，通过的方向还要分别以每秒 1,200 和 2,400 步前向计算。下文的通过数和按时数均按机体与方向去重。

## 有限搜索与经验

| 累计尝试 | 找到解 / 130 | 18 秒内 / 130 | 本轮处理 |
|---:|---:|---:|---|
| 130 | 104 | 97 | [固定设置](../results/conference/data/sphere.json)，每个方向一次 |
| 328 | 113 | 105 | [33 个未按时的方向](../results/conference/data/practice.json)分别给两种办法三次机会 |
| 400 | 127 | 108 | [17 个还没有解的方向](../results/conference/data/expanded.json)增加形状控制点 |
| 412 | 130 | 108 | 吉翁号的四个方向各试三次，控制点增加到 84 |

**三次重试怎么比较。** [初值对照](../scripts/conference/practice.py)一组用种子 0、2、3，另一组从本机首轮通过的其他方向里找三个方向，读取形状控制点。两组都重新解算，只有后一组在选取初值时考虑左右臂互换。具体地，用方向余弦比较原方向与镜像方向，镜像较近时交换左右三列。反射矩阵 $S=\mathrm{diag}(1,-1,1)$ 作用于旋转轴时使用 $\det(S)S$。三个起点来自三个不同的源方向。同一轮的结果不会进入后续方向的初值库。

| 重试范围 | 随机初值新解 | 已有动作新解 | 随机初值按时 | 已有动作按时 |
|---|---:|---:|---:|---:|
| 铁球 6 个 | 3 | 3 | 3 | 3 |
| 吉翁号 15 个 | 2 | 4 | 1 | 5 |
| 食人魔机动舱 12 个 | 2 | 0 | 0 | 0 |
| 合计 33 个，其中 7 个已有超时解 | 7 | 7 | 4 | 8 |

原先没有解的 26 个方向，两组各解出 7 个，并集有 9 个。两组按时方向的并集有 8 个，含先前超时的吉翁号方向。重用控制点有时缩短动作时间，也会错过随机初值能找到的解。这里只匹配候选次数，计算量和并发开销没有配平。集合是根据首轮结果挑选的，不能解释成在随机新方向上性能翻倍。

**扩展搜索。** [较大的样条](../scripts/conference/expand.py)按机体修改控制点数，铁球用 16 和 26，吉翁号用 64，食人魔机动舱用 54 和 64。每种设置用种子 1、0、2。最后四个方向 1、10、11、18 是在上一批结束前由中间结果选定，其中 11 已被前一批解出。两批属于观察失败后的追试，均已保留。把原始 130 次和两轮增加的 282 次尝试合并，取各任务通过者中的最短时间。首次命中数、搜索后的覆盖和用时必须分别报告。

## 候选库

| 机体 | 找到解 / 26 | 18 秒内 / 26 | 最短 / 中位 / 最长时间（s）| 仅喷口 18 秒通过 / 26 | 仅喷口推进剂中位数（kg） |
|---|---:|---:|---|---:|---:|
| 高达 | 26 | 26 | 0.56 / 0.76 / 0.92 | 26 | 1.456 |
| 扎古 | 26 | 26 | 0.64 / 0.84 / 1.00 | 26 | 11.375 |
| 铁球 | 26 | 26 | 2.68 / 3.62 / 5.80 | 26 | 1.392 |
| 吉翁号 | 26 | 16 | 10.60 / 16.08 / 47.96 | 26 | 5.273 |
| 食人魔机动舱 | 26 | 14 | 3.40 / 15.46 / 30.88 | 26 | 0.939 |

[纯肢体的系数](../results/conference/data/shapes.json)按登记机体和第几个方向存储。`index` 从 0 开始，指向依次拼接 `sphere`、`practice`、`expanded` 三个文件的 `results` 数组。另有[独立前向复算](../scripts/conference/library.py)从控制点和时钟系数开始，检查方向、机体、轨迹摘要、两个步长的全部记录、喷口关闭及滑行零力矩。[全部 130 条结果](../results/conference/data/review.json)在本机的 15 项最大差值均为 0。只验证离线数值结果。将来实际委托必须重新采样和验收。

[仅喷口](../results/conference/data/jet_sphere.json)固定 18 秒。五台机体分别使用初态可以开通的 23、18、18、27、21 个喷口，保持关节构型，使用流量优先分配和登记的单口及供给上限。表中的推进剂由推力标量积分除以 $9.80665\times2000$ 得出。保持构型时可以有非零关节力矩。26 个轴包含五机各自的开发方向，分布不均匀。表中覆盖仅限这些初态、角度和离散方向。

## 两个机理校验

- [同样的摆臂](../results/conference/data/holonomy.json)在六关节对称模型上试验。单独摆臂返回时偏航 0°，加上同时的髋部外展留下 +15°，沿相反次序遍历得到 −15°。单独外展也为 0°。用几何参数单独构造的标量公式做 32,768 段求积，再与两次 MuJoCo 前向仿真比较。含不复位的 50° 单程摆臂共五例，最大终姿差小于 $3.21\times 10^{-8}$ 度。这里测量的是路径终点，未加五机的两秒滑行。
- [提前撤力](../results/conference/data/coast.json)复用高达 0.64 秒转姿，在最后一个控制周期内注入故障，比计划早 2.5 毫秒撤去全部力矩。细步读数显示撤力时角差 0.000502°，角速度 0.54012°/s。再滑行两秒，最大角差升至 1.07421°，关节漂移达 1.64243°。按时撤力的最大角差为 0.00000264° 以内。故障时刻由积分器选取，常规外层命令周期仍为 40 毫秒。

## 复现

原始模型由用户提供，本仓库不重新分发外观资产。环境和刚体模型按[样条实验说明](spline.md#复现)准备。已有系数时可直接做复验。

```sh
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
out=.local-study/coverage
python -m scripts.conference.library "$out/check" --check results/conference/data --workers 3
python -m scripts.conference.holonomy "$out/model" --output "$out/principle"
python -m scripts.conference.coast --output "$out/principle/data/coast.json"
```

重新搜索时，须从第一次方向试验的完整工作目录读取控制点。执行下列各轮后，可把三份汇总与新的系数放到同一目录做复验。跨环境数值优化可能改变未通过方向，扩展试验会核对原试验的分母。

```sh
python -m scripts.conference.sphere "$out/first" --workers 3
python -m scripts.conference.practice "$out/retry" --source "$out/first" --workers 3
python -m scripts.conference.expand "$out/extra" --sphere "$out/first/sphere.json" \
  --practice "$out/retry/practice.json" --workers 3
python -m scripts.conference.library "$out/winners" --collect "$out/first" "$out/retry" "$out/extra"
cp "$out/first/sphere.json" "$out/retry/practice.json" "$out/extra/expanded.json" "$out/winners/"
python -m scripts.conference.library "$out/review" --check "$out/winners" --workers 3
python -m scripts.conference.jet_sphere "$out/jet" --workers 3
```
