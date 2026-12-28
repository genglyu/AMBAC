# RX-78-2 甩盾、回转与推进中取刀

[21 页报告](report.pdf) · [单文件阅读版](report.html) · [前臂开锁](../index.html#craft=rx78&view=armed&case=rifle&action=throw&camera=latch&t=7.6) · [早开回撞与制动](../index.html#craft=rx78&view=armed&case=rifle&action=early&camera=latch&brake=1&t=7.58) · [背包取刀](../index.html#craft=rx78&view=rush&case=powered&camera=rack&t=4.72) · [同时加速](../index.html#craft=rx78&view=rush&case=powered&camera=hull&t=6.68)

以左前臂挂盾、右手握步枪为起点。先单独检查护胸、抛盾和回撞，再从统一的冲刺起姿比较不同的脱盾方向和武器切换时机。冲刺组初始静止，要求完成约 13.09° 的三轴复合转姿，沿指定航向穿过目标平面。计时包含预摆、回转和推进。过线后继续飞行，没有制动到停。

## 到达 60 米时

| 左手起点 | 动作 | 时间 / s | 等效耗剂 / kg | 关节正功 / kJ | 速度 / m·s⁻¹ | 横向偏移 / m |
|---|---|---:|---:|---:|---:|---:|
| 已持刀柄 | [保盾](../index.html#craft=rx78&view=rush&case=keep&camera=nose&t=4.8) | 6.990 | 980.90 | 34.2 | 28.54 | 0.556 |
| 已持刀柄 | [斜后甩盾，回转 1.64 s](../index.html#craft=rx78&view=rush&case=oblique&camera=both&t=1.6) | 6.903 | 932.83 | 633.7 | 29.14 | 0.228 |
| 已持刀柄 | [斜后甩盾，回转 1.60 s](../index.html#craft=rx78&view=rush&case=oblique&turn=1.6&camera=hull&t=4.8) | **6.864** | 933.82 | 636.8 | 29.15 | 0.271 |
| 已持刀柄 | [偏背侧甩](../index.html#craft=rx78&view=rush&case=back&camera=both&t=2) | 7.287 | 944.37 | 238.1 | 29.19 | 1.122 |
| 已持刀柄 | [轻侧甩](../index.html#craft=rx78&view=rush&case=gentle&camera=both&t=2) | 7.688 | 947.28 | 56.6 | 29.21 | 0.426 |
| 已持刀柄 | [强侧甩](../index.html#craft=rx78&view=rush&case=side&camera=both&t=2) | 8.486 | 940.10 | 288.4 | 29.19 | 0.168 |
| 已持刀柄 | [举臂后松扣](../index.html#craft=rx78&view=rush&case=drop&camera=both&t=1.4) | 8.717 | 952.56 | 292.5 | 29.21 | 2.181 |
| 空手，刀柄在背包 | [先取刀再点火](../index.html#craft=rx78&view=rush&case=draw&camera=hull&t=6.68) | 12.387 | 934.10 | 188.4 | 29.11 | 0.254 |
| 空手，刀柄在背包 | [握柄时点火](../index.html#craft=rx78&view=rush&case=powered&camera=hull&t=6.68) | **8.401** | 960.45 | 318.5 | 28.89 | 0.00011 |
| 空手，刀柄在背包 | [近距配平](../index.html#craft=rx78&view=rush&case=quick&camera=hull&gate=30&ready=1&t=7.236) | 8.478 | 951.78 | 322.7 | 28.58 | 0.00009 |

表中均取 1 ms 积分记录，按首次过线的相邻样本插值，偏移为过线瞬时值。两组的手部机构和刀柄起点不同，分别比较。两组都由左手用刀，右手压低并保留步枪。没有模拟丢枪或换手。

- **预握刀柄。** 六个基准动作和 13 条变时长轨迹中，最快的斜后甩盾只领先保盾 0.126 秒。以 42° 向航向后方偏左甩出 3 吨盾，机体反冲速率约 0.18 m/s。保盾省去预摆和回摆，脱盾则有利于后段加速。只考虑过线偏移不超过 0.20 米时，19 条轨迹中只剩强侧甩。
- **从背包取刀。** 三条轨迹均在 0.56 秒向斜后方甩盾，机体反冲速率约 0.08 m/s。并行方案 1.12 秒开始伸手、收腿和转姿，4.24 秒握柄并启动背包双口和足底四口，5.24 秒抽出，7.20 秒亮刃，8.32 秒刀臂配平，9.04 秒关机。串行方案在 8.32 秒才启动主推进。并行缩短用时 3.986 秒，多用 26.35 千克等效推进剂和 130.2 千焦正功，过线速度略低。
- **刀臂就绪。** 并行方案在 7.180 秒通过 30 米，离亮刃约 20 毫秒，离配平约 1.14 秒。并行轨迹的最大偏移为 0.410 米，左脚和自由盾力学包围盒最小净距为 0.374 米。直接提前采用最终腿姿会在 5.52 秒左右出现包围盒相交。
- **近距配平。** [要求通过 30 米时刀臂已配平](../index.html#craft=rx78&view=rush&case=quick&camera=hull&gate=30&ready=1&t=7.236)，三条背包取刀轨迹中有两条满足。近距方案依旧在 4.24 秒握柄点火，5.00 秒抽出，6.32 秒亮刃，7.12 秒配平。7.237 秒过线，比原并行方案晚约 57 毫秒，比串行方案早 3.94 秒。左臂先平滑加速 0.44 秒，匀速 1.16 秒，再减速 0.44 秒。左肩峰值 90.97°/s，直接压缩原五次曲线则达到 133.78°/s，超过 95°/s 限速。

在交互页比较 30、60 或 100 米任务时，可修改时间、等效耗剂和关节正功的权重。先按装备、就绪状态与偏移筛选。每项减去同一候选集中的最小值，再分别除以 1 秒、20 千克和 100 千焦，最后算加权平均。代价越低越好。60 米预握组采用默认等权时为轻侧甩。盾牌留存价值、亮刃功耗及运动中被遮挡的视野均未定价。所有排序只覆盖已复核的离散轨迹。

## 挂载、接触与控制

1. [盾牌测点](../gear/rx78/shield.json)来自用户提供的盾牌 GLB。仓库内文件名为 `assets/test-MS-models/equipment/RX-78-2-shield.glb`。依据[万代装配说明书第 5 页](https://bandainamco-bcpombucket1.s3.amazonaws.com/docs/answers/url/4573102557971.pdf#page=5)选用左臂固定方式，左手可独立动作。骨架和表面网格用于定位与复核。机体标尺 18 米，裸机 60 吨，冲刺试验另配 3 吨盾、1.5 吨步枪和 250 千克刀柄。质量、惯量、关节极限、喷口能力和支座参数均按试验设定。
2. 解锁时拆分刚体，自由盾继承原有姿态、平动和自旋。没有额外弹射冲量。两体继续积分。独立的回撞试验使用接触模型传递冲量，并保留对应的无接触对照。冲刺候选一旦出现禁用的接触或喷流遮挡，保留首个事件，退出有效排名。
3. [左肩刀架](../gear/rx78/rack.json)以背包上的真实柄轴为准。新增左腕俯仰，肘、肩、腕协同够到刀柄。握柄瞬间从背包转交同一质量和惯量，随后沿轴抽出约 0.430 米。取刀模型含[带盾](powered/rigs/loaded.urdf)、[脱盾未握柄](powered/rigs/rack.urdf)和[握柄](powered/rigs/grip.urdf)三个 URDF，动力学使用同名 MJCF 和[自由盾](powered/rigs/shield.xml)。握持和脱扣按理想约束处理，未求手指接触与摩擦。
4. AMBAC 通过关节运动交换角动量，外部喷口补充所需的合力矩。背包喷管可偏转，足底喷口随腿运动。握柄后，原并行方案和近距方案分别用 102 和 72 个 40 毫秒控制周期规划阀门，周期内跟踪关节，周期边界再根据角动量修正出力。固定开度前约束横向位移和速度。关机后自由滑行一秒。
5. 每次用 2 毫秒及 1 毫秒步长独立积分，记录载荷交接、收支残差、关节限幅和几何检查。耗剂按标量冲量除以 220 s × 9.80665 m/s² 换算，一次燃烧内质量固定。关节只累加正机械功。喷流、接触和几何按采样复核，未估计推进剂晃动、热负荷、阀门延迟或结构弹性。

## 查阅数据

| 研究问题 | 数据 |
|---|---|
| 护胸、甩盾与开锁时机 | [15 组装备和动作](summary.csv) · [开锁偏移](timing/summary.csv) · [回撞](recontact/summary.csv) · [反馈恢复](recontact/feedback/summary.csv) · [制动](stop/summary.csv) |
| 预握冲刺、载荷变化与时间窗口 | [六组通过及四组排除](rush/summary.csv) · [首次过线](rush/crossings.csv) · [配平误差](rush/response.csv) · [时间扫描](rush/window.csv) · [另 13 条通过的轨迹](rush/retimed/catalog.json) |
| 从背包取刀 | [串行](draw/refined.json) · [并行](powered/refined.json) · [腿姿、推力分配与甩盾强度对照](powered/controls.json) · [并行末态](powered/final_state.json) |
| 在 30 米前完成配平 | [近距轨迹](quick/refined.json) · [四组肩关节转速](quick/rates.csv) · [左脚与尾流对照](quick/hip10_5.json) · [近距末态](quick/final_state.json) |

## 在仓库复算

从仓库根目录运行。试验环境用 Python 3.14，图文生成及回放检查另需 Chromium 或 Google Chrome、中文字体和 Playwright。若没有系统浏览器，可先运行 `python -m playwright install chromium`。以下命令把新轨迹写入 `results/twin/custom`，保留基准记录。

```sh
python -m pip install -r requirements-dev.txt -r requirements-twin.txt
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
sha256sum -c assets/test-MS-models.sha256
python -m ambac.twin.ms_scan assets/test-MS-models --check
python -m ambac.twin.ms_shield --check
python -m ambac.twin.ms_saber --check
ms=results/twin/profiles/ms
python -m ambac.twin.ms_armed --input "$ms/armed/rifle/throw/input.json" --output results/twin/custom/throw
python -m ambac.twin.ms_rush --case oblique --turn-s 1.60 --output results/twin/custom/rush
python -m ambac.twin.ms_draw --output results/twin/custom/draw
python -m ambac.twin.ms_powered --output results/twin/custom/powered --jobs 3
python -m ambac.twin.ms_quick --output results/twin/custom/quick
python -m ambac.twin.ms_view --preload-only
python scripts/ms_armed_check.py --private
python scripts/ms_rush_check.py --private
python -m pytest -q tests/test_twin_ms_armed.py tests/test_twin_ms_draw.py tests/test_twin_ms_rush.py
```

`ms_powered --replay-only` 只复算并行主轨迹。`python -m ambac.twin.ms_quick --rates-only --output results/twin/custom/rates` 可在无网格环境中独立复算四组速度对照。`ms_view --preload-only` 将仓库中的解压模型载入已有的离线回放，生成本地 `.local-study/registered/index.html`。要查看新求解的数值，应读取指定输出目录的 `result.json` 和 `refined.json`。只有重新生成整页后才会更新回放数据。

## 重建试验与报告

以下命令会更新本轮基准文件，需完整的解压模型。重建综合查看器还需要前三轮的数值记录和 Node.js 依赖。若使用单独的数值实验包，可直接用其中的记录和截图运行 `python scripts/ms_armed_report.py`，也可在不加 `--private` 的情况下检查离线回放。没有网格时，可给单项 `ms_armed` 命令加 `--numerical-only`，此时不出具原网格通过结论。

```sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -m ambac.twin.ms_armed --workers 6
python -m ambac.twin.ms_armed_timing --workers 6
python -m ambac.twin.ms_armed_contact --workers 6
python -m ambac.twin.ms_armed_stop --workers 6 --unprotected
python -m ambac.twin.ms_armed_stop --workers 6
python -m ambac.twin.ms_rush --workers 6
python -m ambac.twin.ms_rush_response
python -m ambac.twin.ms_rush_window --workers 6
python -m ambac.twin.ms_draw
python -m ambac.twin.ms_powered --jobs 3
python -m ambac.twin.ms_quick
npm ci
python -m ambac.twin.ms_view --local assets/test-MS-models
python scripts/ms_armed_check.py --private --capture
python scripts/ms_rush_check.py --private --capture
python scripts/ms_armed_report.py
```
