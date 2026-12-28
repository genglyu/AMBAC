# AMBAC　太空中，怎样转身？

[34 页中文报告](report.pdf) · [报告单文件网页版](report.html) · [本地成片](AMBAC.mp4) · [中文字幕 SRT](AMBAC.srt) · [WebVTT](AMBAC.vtt) · [Shotcut 工程](edit/AMBAC.mlt)

本阶段归档覆盖五种机体的零重力试验，以及高达、扎古在月面与地球的步态、起跳和着陆。外观只用[用户提供的解压模型和装备](../../assets/test-MS-models)。动力学采用自由基座、简化质量块和接触体。外观与受力模型的分工、资料出处、假设和失败对照均列在报告中。

## 主要发现

- **关掉喷口仍能改变朝向。** 总角动量为零时，可用不同顺序的肢体动作转身停稳。五机均找到完成同一 30° 三轴转姿的纯内部动作，耗时从 1.28 秒到 87.20 秒。撞击带来的净动量需要另外处理。
- **最优动作取决于终点条件。** 最快、最省推进剂、最小峰值关节利用率、最小关节正功四项独立选择。举盾、损伤、携带或抛离装备后，质量分配和可用喷口都要更新。
- **空中调姿与着陆缓冲各有分工。** 深蹲起跳后，中段关喷口 1.55 秒，高达和扎古分别偏航 10.002° 和 9.564°。下降助推使触地速度从约 27.4 降至 25.1 m/s，配合缓冲动作，需吸收的关节机械能减少约 15%。
- **极限动作依赖强假设。** 助跑越过 36 米虚拟墙需要约 51 倍自重的蹬地峰值。原地起跳的改良落地动作仍有约 37 至 38 倍自重的支撑力峰值。试验没有证明结构、乘员或地面能够承受。

## 影片与报告对照

时间向下取整到秒。[分镜表](chapters.json)记录 67 个镜头的起始帧、帧数和旁白时间。精确定位用 `at / 30` 秒，`voice` 给出相对本镜头开头的秒数。MP4 内含 12 个章节标记。字幕单独提供。

| 片中起点 | 报告页 | 主题 | 复核入口 |
| --- | --- | --- | --- |
| 00:00 | 1–3 | 原理与来源 | [解说稿](../../scripts/documentary/narration.txt) |
| 02:04 | 4–5 | 模型、解算器、全向验证 | [空间控制代码](../../ambac/twin/) |
| 03:40 | 6–8 | 耗剂与策略 | [排气假设](propulsion/engines.csv) · [四种策略](experiment/graded/winners.csv) |
| 06:40 | 9–16 | 五机对照 | [姿态轨迹](fleet/turns.csv) · [全向加速度](fleet/fields.json) |
| 11:33 | 17 | 连续变向 | [五机转弯记录](replay/measurements.json) |
| 12:16 | 18–19 | 自旋、接触与受损恢复 | [旧版模型各组试验](../twin/profiles/ms/README.md) |
| 13:28 | 20–21 | 重力与支撑 | [自由落体](gravity/freefall.csv) · [接触](gravity/contact.csv) |
| 15:10 | 22–24 | 步态、平衡与负载 | [步态复算](steps/gait-refined.json) · [反馈延迟](balance/brackets.csv) · [单臂举重](hoist/lift.csv) |
| 17:15 | 25–30 | 起跳、越障、调姿与制动 | [越障](bound/clearance.csv) · [关节上限](bound/motors.csv) · [深蹲与助推](crouch/catch.csv) · [落脚重排](flare/approach.csv) |
| 22:16 | 31 | 吉翁号双手异向运动与回收 | [线缆与对接](../twin/profiles/ms/turn/README.md) |
| 23:27 | 32–33 | 装备、甩盾与取刀 | [持械试验](../twin/profiles/ms/armed/README.md) |
| 25:01 | 34 | 结论与限制 | [成片技术校验](delivery.json) |

## 数据约定

报告中耗剂统一按比冲 2,000 秒、等效排气速度 19.6133 km/s 估算。该值是研究假设，固定推力下按标量冲量换算。早期 220 秒数据乘 0.11，已换算的表无需再乘。参见[换算脚本](../../ambac/twin/ms_propulsion.py)与[分项账](propulsion/ledger.csv)。不同实验的准备姿态、喷口可用性、关节上限和终点判据不同。表格中的成功只适用于对应试验。

- 转弯按 40 ms 区间核算。`lateral_at_radius_m_s2` 是最小半径处的法向加速度，`lateral_m_s2` 是变向段峰值。
- 越障用 `running`。深蹲用 `now`、`wait`、`shallower`。下降助推对照为 `coast` 和 `catch`。三组分别见对应目录中步长 0.00005 秒的行。
- 落地比较 `reach`、`long`、`fixed10` 与 `retime10`。后两者都将下降推力降为指令值的 90%。`landing_g` 是瞬时支撑力与自重之比，`avg_10ms_g` 是 10 毫秒滑动平均的最大值。

## 复核与剪辑

以下命令在仓库根目录运行。本机已配好 Python 环境、Chrome、FFmpeg 和 Shotcut。源模型校验不需要压缩包。可选的原始压缩包回读测试由环境变量 `AMBAC_MS_ARCHIVE` 指向用户原文件。归档时包含回读测试的 611 项检查全部通过。

```sh
source .venv/bin/activate
sha256sum -c assets/test-MS-models.sha256
python -m ambac.twin.ms_scan assets/test-MS-models --check
python -m pytest -q
python -m scripts.documentary.finish --check-only
```

如需重算，先保留本次结果。程序默认写入同名结果目录。四目标筛选从 `python -m ambac.priorities` 开始。五机与地面试验分别在 `ambac.twin` 的 `ms_comparison`、`ms_depart`、`ms_gravity`、`ms_boost`、`ms_gait_study`、`ms_balance`、`ms_hoist`、`ms_lift`、`ms_bound`、`ms_crouch` 和 `ms_flare` 中。完整旧轨迹存在时，可用 `python -m scripts.documentary.pack` 重新导出[逐镜头采样状态](replay/)。

**剪辑时请保留整个 edit 目录。** 本地工程使用相对路径引用 media、titles 和 audio 三个目录。旁白、标题与画面分轨。成片为 1920 × 1080，30 fps，H.264，48 kHz 双声道 AAC，长 26 分 08.733 秒。中文旁白采用本地 Kokoro 多语种 1.1 音色 94，以 SenseVoice 辅助核对。没有背景音乐。

[制作脚本](../../scripts/documentary/)使用 Playwright、Three.js、esbuild、Shotcut 的 melt 和 FFmpeg。重建语音另需 sherpa-onnx 与 pypinyin，以及本机 `.local-study/film/voice` 和 `.local-study/film/asr` 下的模型。重新生成会替换对应文件。

```sh
python -m scripts.documentary.speech
python -m scripts.documentary.render --overwrite
python -m scripts.documentary.edit --export
python -m scripts.documentary.finish
python -m scripts.documentary.art
python -m scripts.documentary.report
```

Git 保存报告、源代码、采样状态、试验表格、分镜、字幕、项目文件和校验记录。成片、分轨媒体、完整高频轨迹、编辑软件与语音模型保留在本机。成片的 SHA-256 和全片解码、逐镜头对比结果见 [delivery.json](delivery.json)。
