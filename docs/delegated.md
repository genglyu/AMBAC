> **历史资料 · 2026-12-30 及以前**　[本页当时的版本](https://github.com/genglyu/AMBAC/blob/552e694d10b977f52e02cb07b27caf9c7e28af7a/docs/delegated.md)使用旧研究记录。下文的结果、路径和复现命令仅适用于当时的构型。当前研究限于[试飞场五机](installation.md)，参阅[试飞说明](orbit.md)和[织翎接入](weftlark.md)。

# 五机择优后的织翎执行

[选择表](../results/conference/selection.csv) · [执行摘要](../results/conference/data/delegated.json) · [执行入口](../ambac/twin/control/scheduled.py) · [实验与逐拍核对](../scripts/conference/delegated.py) · [授权机制](weftlark.md)

## 研究问题

[两轮求解](coupled.md)给出一组通过动力学检查的候选。将每个方向允许联合时实际选中的一个动作交给织翎，在只接受本拍有效命令的全新机体上，能否得到同一条轨迹，又能否在丢帧或撤销时停止写入？

这批试验在已知五机模型上进行。初态静止，目标是绕登记的 26 个有向轴各转 30°。初始关节角、逐轴限位、喷口可用性与供给倍率保持原判据。不另设关节总功率上限。参考动作生成时没有委托。新建的每个运行都有独立编号，仿真时钟在主机计算期间暂停。授权与撤销由织翎框架 `5f66cee`、协议 0.2 子模块 `a01d966` 的 Rust 入口处理，保留 Scope 1。MuJoCo 4.2.0 只在仿真中推进。

## 一条动作如何进入机体

1. 复核选择表里胜出动作的编号、机体、方向、时长和指令。129 项来自分段加速度与逐拍喷口程序，含通过关阀或修正回收的纯肢体解，另 1 项是铁球 15 轴的样条。原样条使用原有轨迹跟踪器。
2. 在获得任何写入权限前，分段程序通过 1,200 Hz 和 2,400 Hz 复算，检查命令、功率选项、力矩、速度、关节余量、动量、接触、喷流、质心和滑行。样条也按原方法复算。记录细步长的全部数组摘要，包含数组名、类型、形状和内容。
3. 重新实例化模型，取得本次有限时长的委托。每隔 40 ms 读取理想机体状态，提出本拍的有限长关节参考与阀门指令。平台检查后提交，收到同一序号、内容和终止时刻的写入结果才积分。下拍边界再确认上一拍已经积分完毕。喷口时序预先算定，关节力矩随跟踪状态计算。若委托被否决、撤销或换代，当前动作不能自行改换方案。
4. 关断后无驱动滑行 2 s。重新检查停稳、关节和动量约束，并逐数组核对与原细步长计算的一致性。若任何数组不同，拒用原先的几何和载荷证据。仿真验收和实物结果分别保存。
5. 核对事件次序、时刻、序号、指令内容、测量摘要与独立的停稳分项。用 Rust、C++、Python 各回放同一事件流。回放不增加仿真轮数，也不构成第二套物理引擎。

## 结果

五机各 26 项共 130 项通过，包括关阀 47 项、锁形仅喷口 15 项、两者同用 68 项。每项的细步长轨迹摘要都与新执行匹配。共记录 6,058 次观测、6,058 次写入、6,058 次回执和 31,200 个事件。滑行中最大的姿态误差为 0.000426°，最大角速率小于 0.0000524°/s，相应上限为 0.001° 和 0.001°/s。实物结果全部未知。

另用铁球 08 轴同一个 57 拍动作设置 4 个反例。完整动作在 2.28 s 关断，再检查 2 s。下表只计实际写入数。未完成时没有可报告的转姿用时。

| 中断条件 | 写入与回执各有几次 | 是否得到有效停稳结论 |
| --- | ---: | --- |
| 首拍提交前否决 | 0 | 未知 |
| 第 13 拍提交前撤销 | 12 | 未知 |
| 第 29 拍提交前重连 | 28 | 未知 |
| 第 57 拍缺少新帧 | 56 | 未知 |

缺帧时还记录一次求助。四次中断均未再写入，未保证失联后机体安全停稳。含反例共 134 个运行、31,703 个事件，各接收器逐事件返回结果一致。

本组只评估已知机体、理想状态读数和离线批准的参考。它不提供未知质量下复用旧程序的依据。若机体缺损、物体受力或模型证据改变，另走[传感器、试探与推演](optical.md)和[未知物体控制](adaptive.md)。[地面运动](locomotion.md)使用落地和下一步交接判据。

## 复现

在 AMBAC 根目录按[织翎控制链](weftlark.md)准备接收器与项目依赖。设 `WF_PIN` 为对应版本的框架目录。以下是只读摘要检查和一次完整的独立仿真。`--action collect` 仅在要从新运行重新生成仓内摘要时使用。运行编号和原始凭据随新委托改变。

```sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export WEFTLARK_REPLAY="$WF_PIN/target/release/weftlark-replay"
run=$(mktemp -d .local-study/selected.XXXXXXXX)
.venv/bin/python -m scripts.conference.delegated "$run" --action check
for phase in run audit
do
  .venv/bin/python -m scripts.conference.delegated "$run" --action "$phase" \
    --peers "$WEFTLARK_REPLAY" "$WF_PIN/build/comparison/weftlark-replay" "$WF_PIN/examples/python_peer.py"
done
.venv/bin/python -m pytest -q tests/test_conference_delegated.py
```

只检查铁球时，在运行和复核命令后加 `--only ball-08 ball-08-veto ball-08-revoke ball-08-reconnect ball-08-missing`。全部运行也可分片，按 `--shard i n` 为每一片分别执行，编号从 0 开始。核对仓内摘要需要已有数值档案，重做物理运行还需要本机几何数据。本轮原始轨迹、日志和事件流位于本机 `.local-study/siggraph/delegate-pilot/`。
