> **历史资料 · 2026-12-30 及以前**　[本页当时的版本](https://github.com/genglyu/AMBAC/blob/552e694d10b977f52e02cb07b27caf9c7e28af7a/docs/conference.md)使用旧研究记录。下文的结果、路径和复现命令仅适用于当时的构型。当前研究限于[试飞场五机](installation.md)，参阅[试飞说明](orbit.md)和[织翎接入](weftlark.md)。

# AMBAC 五机构型研究交接

阶段收尾于 2026-12-30。[主文](../results/conference/AMBAC.pdf)与[附录](../results/conference/supplement.pdf)采用 ACM TOG 双栏中文研究稿体例，未投稿。仿真和本地回放不构成实体控制许可。主文以自主学习控制为贡献，喷口与反作用轮一直保留为常规姿控基准。核对数据时请先看是否要求复位、何时停止驱动，以及是否独立观察了滑行。

| 入口 | 可核对的内容 |
| --- | --- |
| [织翎控制](weftlark.md) · [未知质量与接触](adaptive.md) · [练习与迁移](adaptive-learning.md) | 试探、辨识、动作候选、推演、委托、实际执行与双步长验收 |
| [自由转姿](turns.md) · [联合求解](coupled.md) · [等时耗剂](economy.md) | 允许关阀的缩时试验与 18 秒关节复位试验分列。初态不记作完成，未通过无有效时长 |
| [插图索引](../results/conference/publication.json) · [视频](movies.md) | 对应页、源文件和数据摘要，中文讲稿与字幕 |
| [自由飞行](orbit.md) · [感知试飞](orbit-survey.md) | `orbit.html` 单文件，F 收姿、C 制动回位、H 改键、T 换装、G 放盾、Y 转姿测试。选方向与「载入论文参数」重做试探。当前使用[实装测绘](installation.md)，五机均无动量轮，允许保留关节末姿。B 切换纯肢体，Shift 按速度选解。旧实验按原构型读取 |

## 未纳入本版的扩展

本机 `.local-study/siggraph/` 保留以下断点，按用户要求已暂停。不要从先完成的样本推断全组。没有后台排程。

- `budget/sweep` 中每方向的基础求解 `*-0.json` 已完成 130 份。扩展基函数 `*-3.json` 共完成 89/130。本文统一比较只使用基础求解，影片第 08 轴补充例子单独使用全部五台已完成的扩展求解。若恢复，按 `scripts.conference.budget_sweep` 的 `key axis extra output --folder` 参数仅补缺失组合。保留当前 `budget.csv` 的统一比较。
- `revision` 有五机共 130 个四次试探输入。尝试用游戏观测更新复位动作，策略为原经验、只修正模型、再加入末段轮反馈、锁关节加反馈。计划 520 个双步长组合，完整保存与核对 197 个，已单独落盘 400 次积分。中断的临时目录不参与统计。相关实现见 `ambac/twin/control/revision/` 与 `scripts/conference/revision/`。这是研究分支，不改变试飞场和默认控制器的行为。

如明确恢复第二批，使用本次固定的织翎接收器和模型。每个目录会检查来源后复用已有结果。接收器版本、标定、执行器或程序变动需要使用新目录。以下命令会继续仿真，本次交接未继续启动。

```sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export WEFTLARK_REPLAY="$PWD/.local-study/weftlark/framework-5f66cee/target/release/weftlark-replay"
r="$PWD/.local-study/siggraph/revision"
.venv/bin/python -m scripts.conference.revision.experiment "$r"
.venv/bin/python -m scripts.conference.revision.audit "$r"
.venv/bin/python -m scripts.conference.revision.report --create "$r"
```

## 本版只读检查

```sh
.venv/bin/python -m scripts.conference.publication --check
.venv/bin/python -m scripts.conference.screening
.venv/bin/python -m scripts.conference.learning.replication screen
.venv/bin/python -m scripts.conference.budget_report
.venv/bin/python -m scripts.conference.symmetry
```

本机复排需要工作区内的取景缓存、Tectonic、字体与依赖。`scripts.conference.publication` 从视图和源数据重绘插图并排版两册，`--tex-only` 复用插图。影片与试飞场的离线生成入口分别见上表。
