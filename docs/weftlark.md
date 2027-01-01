# AMBAC 的织翎控制链

[项目总览](../README.md) · [五机模型](installation.md) · [网页控制器](orbit.md) · [协议](https://github.com/genglyu/weftlark-protocol) · [基本请求](../examples/weftlark/turn_spline.json)

这里说明独立 MuJoCo 仿真如何向织翎提交候选、取得许可并复算。[网页动作集](actions.md)在离线练习中调用同一个织翎自我模型审查器，驾驶时优先复用通过验证的动作，自行积分和检查。120 Hz 的网页物理步、40 ms 的织翎任务周期和 MuJoCo 的内部步长分别计时。普通驾驶不依赖 Rust 进程，不会把一局试飞自动写回已采纳的技能。

## 运行

从 AMBAC 根目录使用已安装 `requirements-motion.txt` 和 `requirements-dev.txt` 的 Python。默认读取同级织翎仓库中的 release 程序。若指定 `WEFTLARK_REPLAY`，需将 `weftlark-lock`、`weftlark-forecast` 和 `weftlark-learn` 放在同一目录。以下命令使用新目录，保留旧观测。

```sh
(cd ../weftlark && cargo build --manifest-path crates/Cargo.toml --target-dir target --locked --release -p weftlark-replay -p weftlark-wire --bins)
. .venv/bin/activate
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mkdir -p .local-study
out=$(mktemp -d .local-study/weftlark-example.XXXXXX)
examples=examples/weftlark

python -m ambac solve "$examples/turn_spline.json" --plan-only --output "$out/plan"
python -m ambac solve "$examples/turn_spline.json" --output "$out/turn"
python -m ambac.twin.control replay "$out/turn"

python -m ambac.twin.feedback_flight "$examples/ball_recovery.json" --refine --output "$out/ball"
python -m ambac.twin.control archive "$out/ball"
python -m ambac.twin.control replay "$out/ball"

python -m ambac.twin.control adapt "$examples/adapt.json" --scene "$examples/rigid.scene.json" --output "$out/rigid"
python -m ambac.twin.control replay "$out/rigid"
```

- **30° 转姿**　高达从登记初态按样条请求在线求解，选择一个数值候选后在新建的模拟机体上逐次提交。原步长和半步长独立检查。此例转姿 0.80 s，另有 2 s 无驱动滑行。网页默认携带装备，判据也不同。
- **巡航复核**　铁球保持质心速度 (2, −2, 1) m/s。使用同一组 `request.json`、`feedback.json`、`refined.json`、`model.json` 和 `flight.npz`。40 ms 控制周期下，在 8.28 s 截止后另核对 2 s 滑行。原有速率扰动和速度要求更严的反例保留在 [ball_disturbed.json](../examples/weftlark/ball_disturbed.json)。
- **未知负载**　私有场景只用于建立模拟被控对象。控制器根据当时可见的运动和观测估计，比较策略，必要时重新推演。同一动作名可以对应更新过的轨迹和代价。测量不足或验收失败时保留结论。回放只能说明接收器对原事件的决定一致。

## 未知构型下的共同反馈方案

传感器可能无法精确区分载荷和局部缺损。可选的 `--common` 先用加速度、光学标记和关节反馈估计构型，再从[估计结果](../ambac/twin/control/adaptive/common.py)生成有限的候选情形。保留中心估计，载荷上下各偏移估计量的 2% 或光学误差尺度中的较大者，缺损比例上下各偏移其估计值的 2%。一次只改变一个量，并裁到标定范围。该集合不保证覆盖真实状态，更不表示统计置信度。

每个候选是带反馈的策略。模拟器分别改变被控对象，反馈器始终使用当时的中心估计。每个情形都重新模拟标记和惯性反馈。候选从两种时长和三种控制偏好组合而来。先按所有通过情形中的最大代价排序，再让 Rust `self_model` 选择同一列在全部情形都通过的首个方案。代价为动作时长的秒数、正功除以 20 kJ、力矩占用率及关节总行程弧度的 0.1 倍之和。任一情形失败或未知，整列不可选。表中没有独立观测可追加时，不伪造观测。

若中心估计通过、只有滑行关节漂移超限，且标记无噪声、处于自由或刚性接触状态，控制器可以尝试缩短光学滤波窗口至十拍。新候选仍要重跑整列。若无共同方案，记录推演和撤销，保留未知。行动中重新观测会更新委托和证据，旧表不能沿用。推演建议还要经过 Forecast、唯一写入和独立物理验收。离线 `abstraction` 复核会检查输入是否仍对应当时的记录。

在前面的环境中可复现这一组试验。若使用 `WEFTLARK_REPLAY`，两个示例程序应位于接收程序旁的 `examples/` 下。

```sh
(cd ../weftlark && cargo build --manifest-path examples/Cargo.toml --target-dir target --locked --release --features wire,grove --example self_model --example abstraction)
python -m ambac.twin.control adapt "$examples/adapt.json" --scene "$examples/rigid.scene.json" --common --output "$out/common"
python -m ambac.twin.control reconstruct "$out/common" --common
python -m ambac.twin.control replay "$out/common"
python -m scripts.study.common_strategy "$out/pairs"
```

[配对试验](../scripts/study/common_strategy.py)在 MuJoCo 4.2.0 下使用同样的请求和初次观测。12 个场景各用 5 和 2.5 ms 积分步长复测，控制周期为 40 ms，推演步长固定 5 ms。有噪声的重新规划使用种子 1797，其他为 0。情形包括五机缺损、刚性载荷、拖拽、推动、重新规划、两种转姿和遮挡。每种方法 24 场，步长复算不作为新场景。

| 方法 | 通过 | 未知 | 推演分支 | 每轮推演中位耗时 | 仅用传感器记录重建的指令 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 单一估计 | 20 | 4 | 132 | 146 ms | 1,352 |
| 共同反馈方案 | 20 | 4 | 610 | 1,423 ms | 1,352 |

首版共同策略在高达带载 18° 的两种步长下都放弃。增加十拍滤波候选后先推演 35 格，再分别通过，两次都保留了原先的拒绝记录。吉翁号缺损和遮挡下的外力各有两次未知。成功运行中，两组作动功率相对限制的峰值均为 0.460，力矩为 0.552，转速为 0.835。这组仿真未显示成功率增益。多情形推演耗时明显超过控制周期，适合离线练习或单独的异常复核，未放进网页的每个积分步。全部实机结果仍为未知。

## 证据和版本边界

当前接入使用协议 0.2。上面的未知构型配对试验固定织翎 `130ce31` 与协议 `f17a21a`。本文构建命令和网页动作集的发布版使用拆分后的框架 `7d99201` 和协议 `2c941ab`。此前的 `26adb2f` 和 `d8ab41f` 属于历史复核。模型由 [模型索引](../models/fleet.json) 和请求重新解析，`model.json` 引用清单及模拟机体摘要。独立估计模型另存摘要。检测到替换的 URDF、力学记录、装备或不对应的模型副本会拒绝复用。

- [观测与恢复](../tests/test_weftlark_adaptive.py)和[重新推演](../tests/test_weftlark_replanning.py)覆盖构型变化、接触扰动、结果未知和否决。[过程推演](../tests/test_weftlark_preview.py)用铁球前臂受损的实装仿真样例，在 1.60、2.56、3.60 s 校核余下轨迹。屏蔽私有场景后也要能按传感器记录重建各次修正。此处使用模拟传感器。
- [动作库](../ambac/twin/control/adaptive/path.py)、[提案器](../ambac/twin/control/adaptive/adviser.py)和[练习记忆](../ambac/twin/control/learning/bank.py)绑定机体清单。旧权重、历史单臂轨迹和训练结论不能直接用于现有构型。单元测试用临时参数校验格式和隔离，不能据此宣称已训练当前五机的小模型。
- [实装回归入口](../scripts/check_installed.sh)分开运行来源核对、浏览器构建和独立控制测试。已移除的 12/16 轴任务、旧地面计划、离线练习表和学习库没有新实测，保留对应回放的缺档标记。没有恢复地面训练或暂停的研究批次。

## 各环节的责任

| 环节 | 实现 | 约定 |
| --- | --- | --- |
| 身体、状态和任务 | [model.py](../ambac/twin/control/model.py) | `Request.parse` 解析 `state / goal / options`，保留机体、载荷、失效轴、构型、约束及供给。外部使用度、米、秒、千克和 wxyz 四元数。角速度在机体系，质心位置和速度在世界系 |
| 推演和选择 | [planning.py](../ambac/twin/control/planning.py) · [tracking.py](../ambac/twin/control/tracking.py) | 复用原有捕获、纯肢体、喷口、协同和接触反馈求解器。`plan` 与 `feedback_flight.predict` 不创建委托。比较和半步长复算不得使用执行回执 |
| 观测和局部技能 | [sensing.py](../ambac/twin/control/sensing.py) · [skills.py](../ambac/twin/control/skills.py) | 只读快照携带关节、质心、基座、触碰和已知失阀。局部运算使用弧度、牛顿和牛顿米。平移在跟随目标速度的惯性系中求解，导出还原到世界系 |
| 交付和执行平台 | [gate.py](../ambac/twin/control/gate.py) · [platform.py](../ambac/twin/control/platform.py) · [packet.py](../ambac/twin/control/packet.py) | 每个运行使用独立 `run`、`world=simulation`、协议 0.2 和 Scope 1。整机共用 `ambac.body` 资源，局部求解器只提议，平台独占提交。每个新场景从第 1 代开始 |
| 连续动力学 | [flight.py](../ambac/twin/flight.py) · [feedback_flight.py](../ambac/twin/feedback_flight.py) | 已提交的精确参考或加速度进入原 RK4 力矩内环。保留喷口、被动铰链、擦流、接触和积分限值。整拍积分完成才给出对应仿真回执 |
| 验收和留档 | [evidence.py](../ambac/twin/control/evidence.py) · [archive.py](../ambac/twin/control/archive.py) | 原控制器判据继续生效。另从完整测量数组检查目标、末端约束和全程条件。档案缺证保留 `unknown`，确证超限判 `failure` |

[controller.py](../ambac/twin/controller.py) 保留研究脚本使用的入口。`solution.json` 的 `trials` 记录比较和淘汰原因，`forecast`、`refined` 是原步长和半步长预测，`chosen` 和 `next_state` 来自新一轮受控仿真。反馈期间若发生求助，真实截止时刻可以不同于计划。直接调用 `feedback_flight.rollout` 则从首帧开始闭环控制。底层 `flight` 仍可供轨迹搜索和专项研究作数值积分，未经过委托的结果不能作为织翎执行记录。

### 提交和中断

- 飞行周期为 40 ms，物理接触应急恢复另支持 20 ms。时钟来自 MuJoCo，同步步进，采样和到达在同一模拟时刻，映射误差设为零。观测寿命为两拍，提交前复核目标、环境、代次、序号及时间窗。时间预算容许恰好在最后一拍结束。预算不足一拍时只允许检查初态。
- `ambac.body.v2` 的执行通道依次为本地程序序号、单阀峰值和辅助总供给占比（ppm）、总推力（cN）、四个 31 位程序标识、逐主动关节末速（µrad/s）、逐可用喷口推力（cN）和随动喷口末端方向（单位向量的 xyz，各为 ppm）。标识取精确程序 JSON 的 SHA-256 前四个 32 位字各自的低 31 位。精确推力、喷口端点和高频关节参考另存于只读程序，执行侧逐项检查。纯肢体委托把总量及每个喷口上限置零。绑定包含机体 XML 摘要、能力表和规范化请求。
- 观测通道独立声明。通用部分是基座四元数 wxyz（十亿分之一）、机体系角速度（µrad/s）、世界系质心位置（mm）和速度（µm/s）、全部关节位置及角速度（µrad、µrad/s）。飞行另带近期接触对数、按机体原端口顺序的可用标志及喷口方向，地面另带基座平移、线速度和当前接触数。超出有符号 32 位通道范围时拒绝该拍。控制与验收使用原浮点测量。配置、观测和候选中通道按名称对应，数组长度由该机体决定。
- `Supervision` 可注入丢帧、复核建议、平台否决、撤销或重连。丢帧后，状态反馈在等待期间撤去驱动，继续积分接触及惯性。`reobserve` 建议必须由之后的新观测复核，三拍内无复核则到期。按时间索引的参考在失帧时交还并要求重规划。提出候选后遇到屏障，该拍不下发。
- 接收器缺失、回复丢失、程序不匹配均终止本次运行，不自动重试。`uncertain` 区分未获可靠回复的提交。异常携带 `execution` 时可查看已经发生的事件。命令行把失败记录单独存入 `rejected/<id>/`。终止仿真不会伪造退出证明。
- `weftlark.jsonl.gz` 首行保存模型及接收器摘要、运行参数、能力、结论和配套文件摘要。随后逐行保存 `packet`、`reply` 和相应观测、候选程序或效果数据。模拟时钟在进程通信期间暂停。摘要用于核对文件，未建立可信签名、硬件实时性或外部授权。没有实体设备回执，`physical_outcome` 始终为 `unknown`。

### 停稳判据

`ambac.coast.v1` 复核整个 2 秒无驱动区间，包括首尾样本。姿态误差、机身角速度和关节漂移分别不超过 0.001°、0.001°/s 和 0.001°。相对目标巡航速度的速度误差不超过 0.00001 m/s，位置残差不超过 0.0001 m。线动量和角动量残差分别小于 0.002 N·s 和 0.002 N·m·s，喷口和电机峰值占比不超过 1.00001。全程还检查失阀、被动轴和速度约束。接触归档另核对接触冲量、功和不超过 0.5 J 的能量残差。

初态已经达标且没有任何提交时，观测可以通过，但不归功于本次任务。只有完成提交并具备截止后的证据，才向织翎提交任务验收。滑行期间角速度超限会导致失败，即使姿态角已经达标。资源退出和任务结论分别记录。
