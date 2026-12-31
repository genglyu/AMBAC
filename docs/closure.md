> **历史资料 · 2026-12-30 及以前**　[本页当时的版本](https://github.com/genglyu/AMBAC/blob/552e694d10b977f52e02cb07b27caf9c7e28af7a/docs/closure.md)使用旧研究记录。下文的结果、路径和复现命令仅适用于当时的构型。当前研究限于[试飞场五机](installation.md)，参阅[试飞说明](orbit.md)和[织翎接入](weftlark.md)。

# 关节复位要多长时间

端点停住与回到起始关节角是两项要求。自由末姿允许用一次摆动换取转角。要求关节复位时，去程和回程的路径需要有所不同，才可能留下净转角。下表全部针对[五机开发方向](spline.md)，从登记初态静止出发，机身转 30°，无喷口。动作后另加 2 秒撤力验收。

| 机体 | 原候选时间（s） | 原候选末姿差 | 变速自由末姿（s） | 自由末姿差 | 变速并复位（s） | 复位动作正功（kJ） |
|---|---:|---:|---:|---:|---:|---:|
| 高达 | 1.28 | 50° | 0.64 | 38.25° | 2.48 | 1,893 |
| 扎古 | 1.28 | 50° | 0.68 | 40.02° | 2.64 | 2,239 |
| 铁球 | 12.72 | 0° | 3.96 | 97.71° | 5.68 | 164 |
| 吉翁号 | 87.20 | 0° | 14.44 | 105.19° | 25.92 | 22,895 |
| 食人魔机动舱 | 48.00 | 0° | 14.48 | 70.44° | 16.16 | 417 |

**末姿差**按最后一帧各关节相对初始角度的绝对差取最大值。表中 0° 表示小于显示精度。复位栏实际检验整个无驱动滑行窗，每个采样点对起始角的偏离须在 0.001° 内。五个动作的原步长最大读数为 0.00000204° 以内。原动作库中的三条复位轨迹恰好都出现在以双臂为可动机构的机体上。即使要求关节复位，这三台上也找到比旧动作更快的例子。改变末姿要求后，可用候选、控制点数和初始化都可能改变。时间差不能全归于一个因素。

## 解法和复核

[实例](../examples/weftlark/turn_closed.json)设置 `options.mode = "ambac"`、`search = "spline"`、`closed = true`。用最后一个形状偏移恒为零的五次样条，直接消去最后一组优化变量。连续两端的关节速度和加速度均为零。密集积分的末端校正也沿此子空间进行。求解器验收关节返回量，执行完毕后另从实际仿真记录重算。给整段滑行加上相同的关节角偏移，可以让漂移量不变而复位失败。[测试](../tests/test_weftlark_spline_closed.py)覆盖了这一反例。

[筛选和验证记录](../results/conference/data/closed.json)保留 88 组参数，其中 43 组给出时间预测。开发时先为每机选两档样条大小，每档用 1、0、2、3 四个种子试算。吉翁号的首批预测耗时偏长且失败较多，追加 48 组不同控制点数或种子的组合。未在其他方向上挑选闭合路径参数。每机取一条预测时长最短的路径，从请求重新解算，由织翎委托执行并分别用原步长和半步长验证。五次共 1,322 拍控制记录，Rust、C++ 和 Python 接收器分别回放一致。

- 五台机体正式比较统一以 90 秒为上限，结果另按 18 秒计数。吉翁号还单独发出 18 秒请求，规划阶段因超时拒绝，未把超时解下发给更短的委托。
- 高达和扎古的配置均含五个偏移向量，种子 2。铁球为 18 个、种子 1，吉翁号为 78 个、种子 3，食人魔机动舱为 54 个、种子 1。每个列表末尾的一个偏移固定为零。
- [几何复核](../results/conference/data/clearance.json)另取自由末姿的吉翁号，单臂图在关节空间内辅助寻找可行路径，末检再对同时运动的双臂计算登记包围盒间距。4,201 个等相位采样点中，最小值出现在约 13.05 秒，右前臂与机身相距 13.98 毫米。外观网格和碰撞体有差异，采样不保证连续无碰撞。

## 复现

环境、模型与 `WF` 设置见[路径与计时实验](spline.md#复现)。使用新目录避免更改已保存记录。完整参数筛选和首次请求可分别执行。

```sh
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export WEFTLARK_REPLAY="$WF/target/release/weftlark-replay"
out=.local-study/shape-return
python -m ambac.twin.controller examples/weftlark/turn_closed.json --output "$out/one"
python -m scripts.conference.closure "$out/five" --workers 3 \
  --peer "$WEFTLARK_REPLAY" --peer "$WF/build/comparison/weftlark-replay" \
  --peer "$WF/examples/python_peer.py"
python -m scripts.conference.clearance "$out/clearance.json"
```

## 多次转姿的连续仿真

关节每次都回到登记位置时，可以重复利用同一条形状路径。设置 `cycles` 为 2 至 6 的整数，必须同时选择 `mode = "ambac"`、`search = "spline"` 和 `closed = true`。目标填写**完整的终姿**。默认只做一次。解算器沿相对姿态的主旋转弧分段求解，在一轮结束处只切换参考相位，仿真器不重置机身、关节、动量或能量。正功预算按周期数均分，峰值限制在每一轮生效。

[七条复验记录](../results/conference/data/repeat.json)均采用一次 90 秒委托上限。下表以各次累计转角和 18 秒为参照。90° 使用三次 30°，180° 使用六次。每项从请求独立求解并检查对应的单周期控制点和时间系数，均与[单周期记录](../results/conference/data/closed.json)逐元素相同。两次积分的每个中间节点都要满足姿态、转速和关节返回条件。只在全部周期末尾另有两秒撤力滑行。

| 机体 | 90°（s） | 其中 18 秒内 | 180°（s） |
|---|---:|---|---:|
| 高达 | 7.44 | 是 | 14.88 |
| 扎古 | 7.92 | 是 | 15.84 |
| 铁球 | 17.04 | 是 | 未试 |
| 吉翁号 | 77.76 | 否 | 未试 |
| 食人魔机动舱 | 48.48 | 否 | 未试 |

共 4,734 拍仿真写入，三种接收器分别复核。原步长下，在所有中间节点上，最大姿态角差小于 0.00000106°，最大关节返回偏差小于 0.00000020°，最大机身角速率小于 0.00000016°/s。以上试验不代表其他方向或有外部扰动的连续执行能力。

**半周的数值敏感性。** 恰好旋转 180° 时，两种旋转轴符号都满足终姿。对距半周不超过 $10^{-12}$ 弧度的任务，按起始机体系的 z、y、x 顺序使首个显著分量为正，并把总转角归一到 $\pi$。测试覆盖互为相反数的单位四元数。[仅约定符号、没有归一的记录](../results/conference/data/half_angle.json)与最终使用的单段旋转向量分量相差 $5.55\times10^{-17}$ 弧度。扎古求得的关节控制点最多相差约 0.083 弧度。原解每段 2.60 秒、正功约 2,359 kJ，统一后每段 2.64 秒、正功约 2,239 kJ。两条路径都完成半周，但只有后一条的参数与单次动作一致。[单独的动力学复算](../results/conference/data/cycle_check.json)直接读取两组候选的系数，不依赖优化器恰好找到相同解。

独立复验用下列命令。两个单独的请求示例另设 18 秒为硬期限。

```sh
python -m ambac.twin.controller examples/weftlark/turn_90.json --output "$out/ball90"
python -m ambac.twin.controller examples/weftlark/turn_180.json --output "$out/rx180"
python -m scripts.conference.repeat "$out/repeat" --workers 3 \
  --peer "$WEFTLARK_REPLAY" --peer "$WF/build/comparison/weftlark-replay" \
  --peer "$WF/examples/python_peer.py"
python -m scripts.conference.cycle_check "$out/cycle_check.json"
```
