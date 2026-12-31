> **历史资料 · 2026-12-30 及以前**　[本页当时的版本](https://github.com/genglyu/AMBAC/blob/552e694d10b977f52e02cb07b27caf9c7e28af7a/docs/spline.md)使用旧研究记录。下文的结果、路径和复现命令仅适用于当时的构型。当前研究限于[试飞场五机](installation.md)，参阅[试飞说明](orbit.md)和[织翎接入](weftlark.md)。

# 纯肢体转姿的路径与时间分配

**同一目标下，路径的选法能改变结论。** 原[五机候选集](../results/film/fleet/verified.csv)中有三台能在 18 秒内仅靠肢体完成 30° 复合转姿。改用连续关节路径并沿途改变运动节奏，在同五台仿真机体上都找到了按时通过的动作。换方向、增大行程余量或限制峰值功率时，结果会变。以下均为有界搜索得到的可行例。没有求最短时间下界。

## 任务与验收

机体从各自登记姿态、无自旋、无横向漂移开始。目标是绕本体初始坐标中的单位轴 $(−1,1,1)/\sqrt 3$ 旋转 30°。不要求关节复位。全程保留至少 1% 归一化行程，明确指定更大余量时取大值。检查上下限、速率、力矩、登记几何的自接触和禁用喷口。时间向上取到 40 ms 的整数倍。18 秒只计动作。

在独立前向计算中撤去驱动，额外自由滑行 2 秒。以整个滑行窗最坏读数验收，姿态误差和关节漂移各不超过 0.001°，角速度不超过 0.001°/s，质心位置残差不超过 0.1 mm，速度残差不超过 0.01 mm/s。两个积分步长分别为 1/1,200 秒与 1/2,400 秒。门槛服务于数值审计，无法据此推断实机精度。

[入口样例](../examples/weftlark/turn_spline.json)将 `options.mode` 设为 `ambac`，`options.search` 设为 `spline`。高达示例另限制正机械功率峰值 1,380 kW。命令在项目根目录运行，使用项目虚拟环境和[织翎接收器](weftlark.md)。

```sh
python -m ambac.twin.controller examples/weftlark/turn_spline.json --plan-only --output .local-study/turn-plan
python -m ambac.twin.controller examples/weftlark/turn_spline.json --output .local-study/turn-flight
```

仅开放五个完整的登记构型、标准关节初态、巡航系中静止的转姿。默认允许关节停在新位置。要求回到起始关节角时另用[闭合路径](closure.md)。保留输入的初始朝向、质心与巡航速度，已指定喷口轴向时保持其不变。撞后自旋、装备、指定其他末姿、断肢和未知拖拽有[独立的状态规划与辨识](adaptive.md)。该选项不覆盖默认策略。推演只产生建议，正式运行用新建仿真体和当次委托逐拍执行。

## 两层优化

1. **先找形状。** [五次 B 样条](../ambac/twin/control/spline_clock.py)表示 $q(s)=q_0+B(s)X$，两端各重复三份控制点，端点速度和加速度均为零。零角动量下，形状导数经机械连接给出机身角速度。按顺序右乘旋转增量，目标残差为 $\log(R_\star^\top R(1))^\vee$。用 [SO(3) 微分](../ambac/steering.py)计算残差对控制点的导数。短路径以 SLSQP 解等式约束，用接触法向和两个物质点的雅可比抑制近碰。长路径用有界 L-BFGS 逐步减小平滑项相对权重。两者均在更密的网格上重新积分和修正终点。
2. **再分配时间。** 令 $x(s)=\dot s^2>0$，则 $\ddot q=q''x+q'x'/2$。在自由飞行与零初始动量下，所需力矩可写成 $a(s)x+b(s)x'/2$。固定形状后，用正的样条系数表示 $x$，以 $\int_0^1 x^{-1/2}\,ds$ 为目标，施加力矩与速率限制。逐次加入违反的约束行，最后把网格加密三倍再缩放。形状和相位规律固定时，整体延长时间会使正功、峰值功率分别按 $T^{-2},T^{-3}$ 缩小。`bounds.work_kJ` 和 `bounds.peak_power_kW` 可据此进一步延时，再实测核验。
3. **重新验收。** [搜索器](../ambac/twin/control/spline.py)的关节行程内部留量、近碰软代价和时钟内缩系数用于生成初解。[前向执行](../ambac/twin/control/tracking.py)独立求解自由机身运动，检查实际速率、力矩、功率、正功和行程。载荷峰值按单轴绝对力矩与其额定值之比取全程最大。正机械功率对每个轴的 $\max(0,\tau_j\dot q_j)$ 求和，积分得到正功。正功没有计入静态保持、回收、电源效率或热限制。

| 机体 | 登记版本 | 自由控制点数 | 初始化种子 | 计时系数数目 | 速率与力矩内缩系数 |
|---|---|---:|---:|---:|---:|
| 高达 | `rx78_ms_grille` | 2 | 0 | 20 | 0.965 |
| 扎古 | `zaku_ms_outer` | 2 | 0 | 20 | 0.965 |
| 铁球 | `ball_ms_crown` | 10 | 1 | 20 | 0.965 |
| 吉翁号 | `zeong_ms_wire` | 42 | 1 | 63 | 0.950 |
| 食人魔机动舱 | `oggo_ms_rcs` | 36 | 1 | 54 | 0.950 |

高达和扎古直接由局部逆映射初始化。食人魔机动舱的两侧转鼓先限制在相对初态 ±8.55° 搜索盒内。吉翁号的[单臂碰撞引导](../ambac/twin/control/spline_clearance.py)固定另一臂，按 1.5° 对三个关节采样，在 28 mm 缓冲下从 815,859 格中找到 44,905 个与起点相连的自由格。平滑距离场只引导搜索。随后仍以双臂的连续路径离散采样，并在 MuJoCo 中检查登记碰撞对。几何体近似、时间离散和柔性变形都限制了结论。

## 标定方向上的对照

下表时间均为秒。前两列来自[原动作与相位对照](../results/conference/data/timing.json)，第三列的功率、正功、全程最小行程余量来自[纯肢体的细步复算](../results/conference/data/maneuvers.json)。最后两列只在[原先已通过的 17 个喷口增益组合](../results/conference/data/powered.json)内细化时钟。功率与正功两列只描述变速纯肢体动作。

| 机体 | 原动作 | 新路径等相速 | 新路径变速 | 峰值 / kW | 正功 / kJ | 余量 | 协同 | 仅喷口 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 高达 | 1.28 | 0.88 | 0.64 | 2,305 | 293.0 | 3.00% | 4.04 | 4.52 |
| 扎古 | 1.28 | 0.96 | 0.68 | 2,307 | 350.6 | 3.00% | 10.56 | 12.72 |
| 铁球 | 12.72 | 6.84 | 3.96 | 88 | 92.3 | 1.80% | 5.00 | 5.72 |
| 吉翁号 | 87.20 | 18.76 | 14.44 | 3,165 | 14,337.1 | 2.06% | 4.00 | 4.04 |
| 食人魔机动舱 | 48.00 | 19.20 | 14.48 | 284 | 397.4 | 1.69% | 3.56 | 3.40 |

- **路径和时钟。** 等相速列把同一新路径按统一相位速度执行，采用搜索器内缩后的采样限值。单独统一到 18 秒，吉翁号的等相速新路径也通过，食人魔机动舱则超限。原路径压到 18 秒时，吉翁号触发接触保护，食人魔机动舱超限。铁球两种新路径计时在 18 秒的正功分别为 3.87 和 4.47 kJ。最快候选在固定时长下未必省功。
- **电源假设。** 上表纯肢体动作只受单轴额定限制。另以[设定的标称出力](../ambac/twin/design_data.py)的全额或一半直接限制正机械功率峰值。高达的时间依次为 0.80 和 0.96 秒，扎古为 0.92 和 1.16 秒，其他三台不变。该项仅作灵敏度分析。每种工况从请求独立重解，同机的控制点与相位时钟系数摘要一致。共 15 次仿真、2,595 次按拍写入。三种接收器分别复核了各次记录。
- **关节余量。** [全程余量提高到 10%](../results/conference/data/reserve.json)后，高达、扎古、铁球、食人魔机动舱分别为 0.64、0.72、4.44 和 17.80 秒。吉翁号原种子未找到解，[另试十个种子](../results/conference/data/reserve_extra.json)得到 19.68 和 21.40 秒两条通过但超时的轨迹。原搜索留下的行程往往较大，表中加速包含改变行程使用方式的贡献。
- **喷口。** 固定增益族并沿用流量优先分配，按 40 ms 一拍缩小搜索区间，再从候选拍数向上复核。保留失败尝试。吉翁号两列只差一拍。新纯肢体与原协同族的形状自由度和搜索量不同，表中差异不能解释成某类执行器的最优性能差距。推进剂若采用 2,000 s 假设比冲，取 `kg_2000`。原仿真计量的 `fuel_kg` 用 220 s。
- **计算时间。** 运行记录的 `wall_s` 包含数值规划与仿真开销，受并发负载影响。动作时长由仿真时钟计量。没有测设备端实时性。

## 换方向

[方向试验](../results/conference/data/sphere.json)枚举 $\{-1,0,1\}^3$ 的 26 个非零向量并归一化，每个方向都要求 30°。只在编号 8 的方向开发和调整参数，之后每机对其余 25 个方向使用相同参数与种子各求一次。每条通过候选均做两个步长的前向检验，无执行委托。此处按方向计数，分布在球面上不均匀。

| 机体 | 通过 / 26 | 其中 18 秒内 | 去掉开发方向后按时 / 25 |
|---|---:|---:|---:|
| 高达 | 26 | 26 | 25 |
| 扎古 | 26 | 26 | 25 |
| 铁球 | 20 | 20 | 19 |
| 吉翁号 | 12 | 11 | 10 |
| 食人魔机动舱 | 20 | 14 | 13 |

合计 104 个通过、97 个按时。26 个未找到解的方向与 7 个超时的方向分开保留。[局部能力](../results/conference/data/authority.json)只描述初始姿态下的瞬时映射，有限幅度的转动还受行程、接触和可行路径制约。另有[旧动作同为 90 秒的对照](../results/conference/data/matched.json)用来检查时间缩放关系。

对还没有按时解的 33 个方向，另做了随机重试、使用已知动作和增加控制点的[分阶段追试](coverage.md)。保留前述首次结果。可用已保存的关节路径和时间系数直接复算各方向的停稳，并与仅喷口在 18 秒上的覆盖比较。

## 复现

使用 Python 3.14.4、MuJoCo 4.2.0、NumPy 2.5.5、SciPy 1.18.1。织翎参考实现 `5f66cee`、协议 `a01d966`。将 `WF` 指向已编译的织翎目录。若只运行离线数值对照，可直接读取入库的 `maneuvers.json`，省略第一条含接收器的命令。渲染使用单独导出的采样状态，原始轨迹、协议流和工作目录留在本机。

```sh
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export WEFTLARK_REPLAY="$WF/target/release/weftlark-replay"
out=.local-study/reproduce-turns
mkdir -p "$out"
python -m scripts.conference.maneuvers "$out/maneuvers" --workers 3 \
  --peer "$WEFTLARK_REPLAY" --peer "$WF/build/comparison/weftlark-replay" \
  --peer "$WF/examples/python_peer.py"
python -m scripts.conference.timing "$out/clocks" --workers 3 \
  --source results/conference/data/maneuvers.json
python -m scripts.conference.powered "$out/powered" --workers 3
python -m scripts.conference.sphere "$out/directions" --workers 3
python -m scripts.conference.sphere "$out/reserve" --directions 8 --reserve 0.1 --workers 3
for i in 0 2 3 4 5 6 7 8 9 10
do
  python -m scripts.conference.sphere "$out/seed-$i" --directions 8 --reserve 0.1 --only zeong --seed "$i"
done
python -m scripts.conference.matched "$out/matched" --workers 3
python -m scripts.conference.authority "$out/authority.json"
```

跨机器比较时请分别核对构型、种子、求解过程、通过状态和数值误差。浮点实现、优化器停止点、运行编号或性能计时不同都会影响文件摘要。

## 逐段动量与旋转积分的交叉检验

使用开发方向 08 上的 [5 条自由末姿路径](../results/conference/data/shapes.json) 和 [5 条复位路径](../results/conference/data/closed.json)。[逐项结果](../results/conference/data/crosscheck.json)记录每台机体的机身与总质量、分段自转与轨道项、初始角速度映射、全程 17 个相位样本上的最大矩阵差，以及不同积分规则的终姿角差。各项使用同一个模型和运动学数据。

1. 从每段主惯量、质心雅可比和质心位置加总，另用质量矩阵消去机身原点的平移。在 170 个构型上，最大相对矩阵差小于 `3.14e-16`。
2. 从完整的六维基座方程取速率，用 DOP853 在每段样条内积分四元数。相对容差由 `2e-11` 收紧至 `2e-13`，最大终姿变化小于 `6.04e-9°`。每段分为 100 个等宽小区间，两个小区间合成一个旋转步。对上述参照，直接累加三维角增量、按时序逐段相乘和另加局部叉积修正的最大误差分别约为 4.243°、`3.244e-4°` 和 `2.459e-7°`。
3. 各路径偏移量乘 0.72，逐条用 16 个高斯向量归一化，检查非零误差下的目标残差导数。种子为 20280720 至 20280729。中心差分步长 `1e-4` 和 `1e-5` 弧度各 160 项，差向量最大二范数均小于 `1.95e-7`。仅测试形状映射，不能据此推定无碰撞、关节跟踪或停稳。

从 AMBAC 仓库运行。第二条命令复算 `crosscheck.json`，工作副本可用 `--data` 指向另存的 `shapes.json` 和 `closed.json` 所在目录。

```sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -m scripts.conference.crosscheck
python -m pytest -q tests/test_conference_crosscheck.py
```
