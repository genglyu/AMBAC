# AMBAC 的织翎控制链

[未知构型与物体的闭环适应](adaptive.md)使用独立的 `adapt` 入口，从加速度与空间观测估计身体和接触，支持试探、推演、求助复核与经验候选。该实验使用较新框架的版本绑定和离线检查器，安装命令见专页。

[项目总览](../README.md) · [状态和机体参数](../results/twin/profiles/recovery/README.md) · [织翎协议](https://github.com/genglyu/weftlark-protocol/blob/ae52e95/SPEC.md) · [Scope 1](https://github.com/genglyu/weftlark-protocol/blob/ae52e95/SCOPE.md)

`solve(job)` 先在模型中比较候选，再让选中的技能控制一台新建的 MuJoCo 机体。每个控制周期都先取得织翎接收器的提交结果，内环才能使用这一拍的程序。验收器用无驱动滑行期间的完整观测复核结果。单次运行只管理一个机体，每次新建场景都重新申请委托。

## 运行

从 AMBAC 根目录使用已安装 `requirements-twin.txt` 的 Python。默认接收器是同级[织翎框架](https://github.com/genglyu/weftlark-framework)的 `target/release/weftlark-replay`。可用 `WEFTLARK_REPLAY` 指定支持协议 0.2 和 `--scope RUN` 的可执行文件。对应的已验版本为织翎 `71cff9e` 和协议 `ae52e95`。接收器的首次配置不兼容时立即中断，不自动降级。构建和安装完成后，这些试验在本地运行。

```sh
(cd ../weftlark && cargo build --release --locked)
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
out=.local-study/weftlark/demo
ms=results/twin/profiles/ms/examples

# 比较候选和半步长复算，无需接收器
python -m ambac.twin.controller "$ms/slew.json" --plan-only --output "$out/forecast"

# RX-78-2 的 30° 纯肢体转姿
python -m ambac.twin.controller "$ms/slew.json" --output "$out/slew"
python -m ambac.twin.control replay "$out/slew"

# 铁球消旋、消漂和 2 秒无驱动滑行，另按半步长复算
python -m ambac.twin.feedback_flight examples/weftlark/ball_recovery.json --refine --output "$out/ball"
python -m ambac.twin.control archive "$out/ball"
python -m ambac.twin.control replay "$out/ball"
```

`archive` 读取同组 `request.json`、`feedback.json`、`refined.json`、`plant.xml` 和 `flight.npz`，适用范围为 40 ms 接触恢复试验。已存档的 `results/twin/profiles/recovery/feedback/ball_intact/` 也可直接复核。`replay` 逐项比较记录中的协议输入和接收器输出，两条检查命令都不会推进仿真。回放一致表示接收器同意原决定，原决定可以是失败或未知。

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

## 飞行复核记录 · 协议 0.1 · 2026-12-29

本次使用 CPython 3.14.4、MuJoCo 4.2.0、织翎 Rust `4abe98a`、协议 `7938efe`，对照 AMBAC `02decb5`。固定 BLAS 和 OpenMP 为单线程。接收器的基础 67 案例、Scope 1 的 12 案例通过。另在织翎 `57718b9` 和协议 `6140a07` 的构建上核对铁球记录。这里使用基础协议和 Scope 1，没有声明 Lock 1 装载批准或 Learning 1 训练。

| 问题 | 结果 |
| --- | --- |
| 历史记录能证明什么 | 47 组保留配套请求、原步长轨迹、模型和两份报告，均通过。100 组随机试验缺少其中三项，离线复核给出未知 |
| 原始输入重新运行 | 五机标准组 47 条和随机组 100 条全部通过。RX-78-2 和扎古各 30 条，其余三机各 29 条。使用原 `input.json` 与 `disable.json`，生成随机组时的种子为 20261227，复跑时不重新抽样 |
| 同环境前后对照 | 独立取出 `02decb5`，两边分别运行 147 组，每组按 10 ms 和 5 ms 两种积分步长核对 12 项指标，全部一致。原步长 2,559 个数组逐元素相同。旧档中五个 `*_drift_native` 工况与重新运行的旧版已有微小差异，历史数字单列 |
| 织翎回放 | 68,256 次提交，68,256 次积分后回执。Rust、C++ 和独立 Python 对每份记录的全部 342,456 个事件逐行比较，包括最终写入内容和结论 |
| 另测入口 | 纯肢体、固定喷口、协同、带非零巡航速度的关节捕获、接触、铁球、锁臂、失阀和带载九组。相同入口与原代码的全部轨迹数组一致。铁球由 `solve` 进入时先规范化请求，直接 `rollout` 与其各自对照 |
| 拒绝和证据 | 第二拍被撤销、否决或重连后，只有第一拍进入动力学。丢帧时无残留输出，可复核后恢复或因求助到期退出。篡改中间帧、回执和跨运行消息均有反例 |

铁球原档于 14.36 s 截止。原步长滑行包含 201 帧，最大姿态误差约 0.000206°，最大角速度约 0.000133°/s。把半步长报告的角速度改为 0.00101°/s 后，目标项通过、末端约束失败，任务失败。反例在临时目录运行，原数据不变。

### 重跑对照

需要本机留存的 147 组输入。下列命令在新目录建立独立基线，保留原记录。运行前准备好接收器。对照用的 C++ 和 Python 可分别通过 `--peer` 加入。基线脚本只读取指定代码目录中的原版模块。

```sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
src=results/twin/profiles/recovery/feedback
mkdir -p .local-study
run=$(mktemp -d "$PWD/.local-study/recovery.XXXXXXXX")
mkdir "$run/old"
git archive 02decb5 ambac | tar -x -C "$run/old"
ln -s "$PWD/results" "$run/old/results"
ln -s "$PWD/assets" "$run/old/assets"
PYTHONPATH="$run/old" python scripts/study/recovery_baseline.py "$src" "$run/before" --workers 4
python -m ambac.twin.control.benchmark "$run/before" "$run/after" --workers 4 \
  --peer "${WEFTLARK_REPLAY:-../weftlark/target/release/weftlark-replay}" \
  --peer ../weftlark/build/comparison/weftlark-replay \
  --peer ../weftlark/examples/python_peer.py
python -m pytest -q tests/test_weftlark_control.py tests/test_weftlark_evidence.py
```

批次的 `results.json` 区分验收通过和逐值相等，任何差异均列出对应工况。本机分别保留 `.local-study/weftlark/baseline-recovery`、`regression-02` 和 `final-flight`。原始轨迹和逐拍记录不随代码提交。跨语言结果表示相同输入下的授权和验收一致，局部轨迹求解仍使用原有 Python 实现。

## 地面控制

[跑跳组合与平衡反馈](locomotion.md)的 `move` 入口在同一执行端增加足底载荷、动作阶段和落脚修正。下方的 `course` 保留原有地面试验用于对照。

安装 `requirements-motion.txt` 后可以直接使用已保存的规划结点。下列命令只写到指定的新目录，不覆盖原有运动报告。

```sh
python -m ambac.twin.control course zaku --step-us 500 --output "$out/ground"
python -m ambac.twin.control replay "$out/ground"
python -m ambac.twin.control course rx78-rifle --output "$out/loaded"
python -m ambac.twin.control course rx78-rifle --ablate --output "$out/ablation"
```

[地面平台](../ambac/twin/control/ground.py)与飞行共用委托、提交、回执、效果和退出流程。地面任务使用独立的重力模型、步长、技能与验收器。每个 `mj_step1` 之后记录基座、关节和质心状态，原有前馈和反馈合成力矩。`mj_step2` 之前检查授权和 20 轴能力，任一轴超限即中断。`ambac.ground.v2` 提交四个程序标识字及 20 个轴的力矩（dN·m）。实际执行始终使用精确的 N·m 值。末帧接触力也由积分产生，所以 13.48 s、250 µs 的一场包含 53,921 次提交。交接状态记录最后一次积分完成时的实际位置和速度。终点仍在前进，退出仅解除该运行的写入权。

`ambac.course.v1` 按 10 和 16 m/s 的分段目标、3 m 障碍净空、16 次交替支撑、冲量残差、关节余量及接触证据验收。速度允许误差为空载 0.05 m/s、带载 0.2 m/s。带载主步长另作网格检查，启用指向反馈时检查 95 分位和峰值。关闭指向反馈的对照保留原有前馈。测量来自 MuJoCo。产物包括 `plant.mjb`、`request.json`、`course.npz`、`course.json` 和逐拍记录。

### 地面对照 · 协议 0.1 · 2026-12-29

两台无装备机体和四个带载构型各做 125、250、500 µs 三种步长，再做四场主步长的关闭指向反馈对照。试验使用已选定的规划结点，无重新抽样。以 `02decb5` 为基线，协议 0.1 的 22 场全部通过，418 个轨迹数组逐元素一致，1,348,022 次提交和相同数量的回执，共 6,740,264 个事件。全部以 Rust `4abe98a` 执行，`57718b9` 回放。另用 `4abe98a` 的 C++ 和 Python 对照回放 500 µs 的扎古样例。本机保存 `.local-study/weftlark/course-baseline` 和 `course-weftlark`。

复用上文的 `$run/old` 目录和线程设置。逐拍记录量较大，`TMPDIR` 建议选空间充足的本机磁盘。

```sh
mkdir "$run/tmp"
export TMPDIR="$run/tmp"
PYTHONPATH="$run/old" python scripts/study/course_control.py "$run/course-before" --workers 4
PYTHONPATH="$PWD" python scripts/study/course_control.py "$run/course-after" \
  --reference "$run/course-before" --workers 4 \
  --peer "${WEFTLARK_REPLAY:-../weftlark/target/release/weftlark-replay}"
python -m pytest -q tests/test_weftlark_ground.py
```

## 协议 0.2 的复验与旧档

框架 `71cff9e` 固定协议 `ae52e95`。Rust、C++ 和独立 Python 均通过 73 个基础案例的 644 个事件以及 Scope 1 的 12 个案例、168 个事件。三种接收器读取同一份协议记录。数值求解和力矩内环保留在 Python 和 MuJoCo 中。

| 样例 | 观测 | 执行 | 附加检查 |
| --- | ---: | ---: | --- |
| RX-78-2 的 30° 纯肢体转姿 | 85 | 51 | 保持总推力字段为零，单独把一只喷口改为 0.01 N，接收器拒绝该候选 |
| 铁球固定喷口转姿 | 56 | 34 | 交换输入和执行向量长度，分别得到 `input_count` 和 `axis_count` |
| 双足地面动作 | 60 | 24 | 关节力矩和新测量分开，第二拍提交前否决后只积分一次 |

转向喷口的前一拍获准末端方向须与下一拍读到的方向一致。另测铁球的 `pitch_l` 初始速度为 1°/s，先制动 0.08 s，再按受限喷口表转姿。两个阶段共享能力表，制动时逐阀为零。132 次提交和回执完整。该工况及前述九组飞行的轨迹数组与 `02decb5` 逐元素一致，均通过三种接收器回放。

使用相同的原版输入和单线程数值库，复验结果如下。两批均用 Rust 执行。恢复组用 Rust、C++ 和独立 Python 逐条回放，地面组用 C++ 和独立 Python 逐条回放。没有改动原档。

| 批次 | 验收 | 与原版逐元素相同 | 提交和回执各 | 事件 |
| --- | ---: | ---: | ---: | ---: |
| 五机接触恢复，含半步长复核 | 147/147 | 2,559 个数组 | 68,256 | 342,456 |
| 两机地面及带载对照 | 22/22 | 418 个数组 | 1,348,022 | 6,740,264 |

本机 `.local-study/weftlark/` 下的 `protocol02-recovery`、`course-02` 和 `flight-02-confirm` 分别保存恢复、地面和十组单独对照。

### 回放 0.1 历史记录

旧档仍保存原协议和原通道定义。可在独立目录从已有的 Git 对象构建旧版，保留当前工作树。以下示例需要本机的旧档及框架和协议源码。`replay` 不会申请新的执行委托或改写输入文件。

```sh
mkdir -p .local-study
old=$(mktemp -d "$PWD/.local-study/receiver-01.XXXXXXXX")
mkdir -p "$old/protocol"
git -C ../weftlark archive 4abe98a | tar -x -C "$old"
git -C ../weftlark/protocol archive 7938efe | tar -x -C "$old/protocol"
(cd "$old" && cargo build --locked --release)
python -m ambac.twin.control replay .local-study/weftlark/regression-02/ball_intact \
  --receiver "$old/target/release/weftlark-replay"
```

复核该档的 359 次提交和 359 次回执与原记录一致。新执行只使用协议 0.2。

## 自定义航线

[命令行](../ambac/twin/__main__.py)和[本地试飞实验室](../ambac/twin/lab.py)共用[航线控制](../ambac/twin/control/route.py)。试算保留原有学习策略、时间重排、分配失败回退和喷流避障。只有最后通过的方案能取得一次委托。执行中重新建立机体，控制器按实测状态计算阀门供给。转向喷口在每个 RK4 子步使用已提交的方向，连续性、偏转锥及转速限值在写入前复核。运行中撤销不会重新进入筛选循环。

```sh
python -m ambac.twin --pure --goal 17 -21 33 --next-goal 28 -12 28 \
  --optimize-turn --output "$out/sequence"
python -m ambac.twin.control replay "$out/sequence"
python -m ambac.twin --vehicle rx78 --length 84 --turns 2 --optimize-vector \
  --plan-only --output "$out/transfer-plan"
```

仅推演时保存 `forecast.json`。执行成功后沿用 `custom.json` 和 `custom.npz`，另存 `plant.xml`、`request.json` 和织翎记录。`ambac.route.v1` 对每个目标建立独立的 2 s 滑行窗口，按指令的目标位置和姿态复算。运动状态含首尾样本，恢复时刻的新动作属于下一段。角度、角速度、位置、速度和关节漂移沿用原容差。按照[旧航线测试](../tests/test_twin.py)，线动量及角动量残差分别须小于 0.06 N·s 和 0.06 N·m·s，能量残差小于 2 J，三个执行限值占比均不超过 1.000001。这里使用双机共用刚体，五机独立标定组保留自己的验收标准。

2026-12-29 固定原版 `02decb5`、织翎 `71cff9e` 和协议 `ae52e95`，用同一组参数复跑纯肢体、连续转姿、喷流避障、固定喷口、到达后复位、喷口转向重排和仅姿控喷口七个工况。七组全部通过，136 个数组逐元素相同，4,679 次提交和同样数量的回执。Rust、C++ 和独立 Python 回放 23,544 个事件均一致。连续转姿的 3.64 至 5.64 秒内收到 50 次新观测，未提出或提交任何动作。中间窗口的角速度或力矩异常会判整场失败。原始记录在 `.local-study/weftlark/routes-old` 和 `routes-v02`。

复用恢复试验中的 `$run/old` 目录。该试验依赖本机留存的旧双机力学文件和策略。批次脚本创建新目录。

```sh
PYTHONPATH="$run/old" python scripts/study/route_control.py "$run/routes-old"
PYTHONPATH="$PWD" python scripts/study/route_control.py "$run/routes-new" \
  --reference "$run/routes-old" --peer ../weftlark/target/release/weftlark-replay \
  --peer ../weftlark/build/comparison/weftlark-replay --peer ../weftlark/examples/python_peer.py
python -m pytest -q tests/test_weftlark_route.py
```

## 早期 12 轴与 16 轴转姿

顶层 `python -m ambac turn`、`route`、`origin` 和本地对应试飞接口同样通过[织翎会话](../ambac/twin/control/session.py)下发。原有 `Mission.run` 与 `Transfer.run` 仍可独立做候选搜索。[执行器](../ambac/twin/control/articulated.py)只重跑获选方案。多目标执行时，在上一段滑行结束后读取实际状态，按该次动作的积分步长配置独立的运行，记录 `previous_run`，不复用上一段许可。筛选 16 轴动作使用状态副本，实跑保留同一个 MuJoCo 状态。

- 每次提交包含程序标识、每组姿态喷口供给上限和末端关节参考速度。只读程序保存 RK4 子步参考、喷口及制动包络。实际力矩和推力由局部内环计算。最后一个力矩采样在副本上计算，不再施加到已退出的机体。
- 积分步长由动作时长除以总步数得到。协议时钟 `mujoco.steps.ns` 每步前进四舍五入后的整数纳秒。记录原步长、比例和累计差值，积分按原浮点时间进行，每一步检查实际模拟时刻。滑行沿用用户指定的时长，原实验在 20 个区间上取得含首尾的 21 份记录。不能由此推知每个子步的停稳精度。
- 复核原始姿态、角速度与关节漂移上限 0.001°、0.001°/s、0.001°，保留原模型的接触间隙、相对动量、能量、速度与力矩约束。12 轴单次转姿的织翎记录与 `flight.json` 放在一起。多段路线和 16 轴记录位于 `weftlark/<段名>/`。本地浏览器接口返回对应结论，完整文件用命令行保存。

2026-12-29 用相同模型与权重对照 `02decb5`，共 8 条命令、10 个动作段，覆盖初始自旋、纯肢体、喷口、协同、固定轴和连续交接。285 个原有数组逐元素一致。25,200 次提交及回执，126,070 个事件，三个接收器回放一致。原始对照在 `.local-study/weftlark/turn-baseline` 和 `turn-02`。

```sh
git archive 02decb5 models | tar -x -C "$run/old"
PYTHONPATH="$PWD" python scripts/study/turn_control.py "$run/old" "$run/turn-original"
PYTHONPATH="$PWD" python scripts/study/turn_control.py "$PWD" "$run/turn-new" \
  --reference "$run/turn-original" --peer ../weftlark/target/release/weftlark-replay \
  --peer ../weftlark/build/comparison/weftlark-replay --peer ../weftlark/examples/python_peer.py
python -m ambac.twin.control replay "$run/turn-new/waypoints/weftlark/waypoint2"
```
