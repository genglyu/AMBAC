# 把跑步、越障与加速组合成一项技能

[织翎控制链](weftlark.md) · [动作与支撑状态](../ambac/twin/control/primitives.py) · [执行与验收](../ambac/twin/control/locomotion.py) · [成组复验](../scripts/study/locomotion_control.py) · [缺损与推拉辨识](adaptive.md)

`move` 在地球重力下驱动一套 20 轴双足模型。每次组合只创建一次 MuJoCo 状态，一次取得有界委托。跑、跳、加速共用逐拍反馈和单一力矩写入端。每个动作保留速度、预期支撑脚和允许的接触时间窗。机体在入口已有跑速，终点仍在运动。自由漂浮辨识与地面平衡使用各自的试验条件。

## 运行

在 AMBAC 目录安装 `requirements-motion.txt` 并按[框架配置](weftlark.md#运行)构建接收器。本次使用织翎框架 `4ec4ed9`、协议 `3544b5c` 的基础 0.2 和 Scope 1。长轨迹的临时文件和输出都需要足够的磁盘空间。

```sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
mkdir -p .local-study
out=$(mktemp -d "$PWD/.local-study/move.XXXXXXXX")
export TMPDIR="$out"
python -m ambac.twin.control move rx78 --sequence "run:4 jump run:4" \
  --side-push 4.14 0.13 --step-us 500 --output "$out/side"
python -m ambac.twin.control replay "$out/side"
python -m ambac.twin.control move zaku --sequence "run:4 jump run:4 jump run:4" \
  --output "$out/twice"
python -m ambac.twin.control move rx78-rifle --step-us 250 --output "$out/loaded"
python -m pytest -q tests/test_weftlark_locomotion.py tests/test_weftlark_ground.py
```

- `run:N` 和 `sprint:N` 分别以 10 和 16 m/s 为目标，N 为从左脚起算的偶数步。`jump` 在两段 `run` 之间插入起跳和接地，允许重复。`accelerate` 连接 `run` 与 `sprint`。连接处核对三项样条系数，下一段沿行进方向平移。只复用已求得的步态和过渡，拼接成功后还要前向验证。
- 默认 `run:4 jump run:2 accelerate sprint:6`，共 13.48 s、16 次交替支撑。空载支持 `rx78` 与 `zaku`。四个带载构型限定原有整条路线，沿用方向反馈，250 µs 加验设备网格。地面装备已知。
- `--side-push` 的两个值是从路线起点算起的秒数和侧向冲量除以总质量所得的 m/s。仿真器向躯干施加 80 ms 的力，记录在实验条件与 `external_N`，不提前发给平衡器。支撑时另有地面反力，质心速度变化可与该参数不同。
- 完整运行产生 `request.json`、`plant.mjb`、`course.npz`、`course.json` 和 `weftlark.jsonl.gz`。中断时在 `rejected/<run>/` 保存原因与已有的事件。命令行以非零状态返回。缺少完整效果时仍保留该场，结果为 `unknown`。

## 一次跨越如何进行

1. **观察支撑。** 读当前的基座姿态、角速度、关节位置和速度、质心位置与速度。双脚竖向载荷来自上一段已完成的积分，另记区间起点。第零拍没有压力样本，有效位为 0。后续缺帧、重复或非法载荷阻止下一次力矩提交。`ambac.biped.v1` 将两脚的力按 0.1 N 为单位编码，控制使用原精度。
2. **切换动作。** 计划给定左右脚和时限。预期脚超过 0.05 倍体重的连续受力累计到 0.003 倍体重·秒才开始承重。离地要求低于 0.03 倍体重至少 18 ms，支撑冲量至少 0.30 倍体重·秒。起跳还需要向上的速度，越过最高点并观察到下降才允许承认落地。错脚、过早、错过时限和无效承重会请求复核并撤销运行。
3. **保持平衡。** `joint` 只用原前馈和关节位置、速度反馈。`timed` 再用原有时变线性二次调节器和竖直落地时刻修正。`sensed` 还跟踪从离地起的质心横向速度变化，超过 0.005 m/s 时积分横移，根据当前高度、竖直速度和计划接地高度预估着地时的横移。将位移和速度修正加到全身反馈。首次再受力后，速度修正以 1 s 时间常数衰减，2 s 后逐步回到原路径。三种方式都监测支撑和失衡。额外的落脚增益 RX 为 0.19、扎古为 0.65，来自另外四个扰动时刻的离线筛查。
4. **提交和复核。** 每个积分步经织翎接收器核准才写入力矩。用实际运动复算跟踪误差，姿态不超过 12°，角速度不超过 65°/s。逐段平均速度容差为空载 0.05 m/s、带载 0.2 m/s。每次主支撑冲量须大于 0.35 倍体重·秒，另一脚小于 0.10 倍体重·秒。独立检查关节余量、速度、力矩、自碰、运动交接和外冲量平衡，冲量折算成速度的残差小于 0.03 m/s。每个障碍高 3 m，要求净空为正且连续腾空超过 1.7 s。障碍按运动包络复核，不产生碰撞力。

## 首轮对照 · 2026-12-29

使用新建的运行逐场取得授权。动作与外力使用表中给定的确定性输入，未采样随机数。两台裸机的整条路线来自相同的规划结点，额外组合按请求截取或拼接。试验号从 0 开始。

| 场景 | 通过 | 失败 | 未知 |
| --- | ---: | ---: | ---: |
| 2 台空载、4 个装备构型，500 和 250 µs | 12 | 0 | 0 |
| 两台空载各跑、快跑、单跳、加速和连续双跳 | 10 | 0 | 0 |
| 仅关节反馈，无扰动 | 0 | 0 | 2 |
| 跑步或快跑中侧推，开启全身反馈 | 8 | 0 | 0 |
| 腾空侧推，原全身反馈 `timed` | 14 | 0 | 10 |
| 同一批侧推，追加落脚修正 `sensed` | 24 | 0 | 0 |
| 同一批侧推，落脚修正，250 µs | 24 | 0 | 0 |
| 带载腾空侧推，使用裸机增益 | 7 | 0 | 1 |
| 空载腾空大扰动 | 0 | 1 | 3 |

- 首组与 `course` 协议 0.2 的逐场记录相比，19 项原始数组各 12 组，共 228 个数组逐元素一致。另记 `balance_offset` 和 `posture_error`。两次越障的组合共 15.84 s，障碍中心距起点分别 43.6 和 106.8 m，两个飞行窗口和净空分别核对。
- 常速与快跑侧推分别在 1.82、10.25 s，等效冲量为 ±0.12 m/s。额外空中修正在这些场次保持为零。跨越试验在 4.14、4.53、4.92 s 分别给 ±0.06 和 ±0.13 m/s，两个方向均测。`timed` 组 RX 完成 10/12、扎古 4/12，10 次中止均由状态或力矩越界触发。`sensed` 组全程姿态误差最大 1.892°，角速度误差最大 10.854°/s，终点横向位置偏差最大 15.45 mm。250 µs 复算对应 1.973°、9.849°/s、14.45 mm。
- 带载扰动在 4.23 s，等效冲量为 ±0.08 m/s。第 109 场 `zaku-rifle` 向 +Y 受扰，第 6.535 s 观测到左髋外展角越过下限约 0.0019°，写入中止。大扰动在 4.2 s，等效冲量为 ±0.30 m/s。RX 向 −Y 受扰完成全程，但未通过自碰检查。其他三场越界中止。以上各项均按原分母报告。
- 这组试验假设理想同步的基座姿态、角速度、关节、质心和足底观测。质心状态直接来自仿真，未计入定位误差或传感器时延。平台撤销后不继续积分，未验证受扰后自主停机或防摔。结果只说明给定仿真、输入和限值下的运动能力。

本机结果在 `.local-study/weftlark/locomotion-2/`。首个目录 `locomotion-1` 因临时文件配额中断，不计入。共 116 场，3,580,275 次提交及相同数量的仿真回执，17,902,155 个事件。Rust、C++ 和独立 Python 三种接收器回放全部一致，包括中止前的所有事件。

```sh
wf=../weftlark
PYTHONPATH="$PWD" python scripts/study/locomotion_control.py "$out/batch" \
  --workers 6 --peer "$wf/target/release/weftlark-replay" \
  --peer "$wf/build/comparison/weftlark-replay" --peer "$wf/examples/python_peer.py"
```

按[地面对照](weftlark.md#地面控制)生成 `course-after` 后，可增加 `--reference "$run/course-after"` 对比 228 个原数组。单跑某组用 `--suite air` 等。`--replay-only` 复用批次目录，配合一个或多个 `--peer`。只运行 Rust 时省略另外两项。回放复核事件和产物摘要，不重做物理仿真。
