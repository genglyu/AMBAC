> **历史资料 · 2026-12-30 及以前**　[本页当时的版本](https://github.com/genglyu/AMBAC/blob/552e694d10b977f52e02cb07b27caf9c7e28af7a/docs/movies.md)使用旧研究记录。下文的结果、路径和复现命令仅适用于当时的构型。当前研究限于[试飞场五机](installation.md)，参阅[试飞说明](orbit.md)和[织翎接入](weftlark.md)。

# 面向未知构型与载荷的自主学习型 AMBAC 姿态控制

[长片逐镜头讲稿](../results/conference/AMBAC.md) · [短片讲稿](../results/conference/AMBAC-short.md) · [论文](../results/conference/AMBAC.pdf) · [试飞场](orbit.md)

[长片](../results/conference/AMBAC.mp4)长 19 分 53.67 秒，共 48 个镜头、11 章、35,810 帧、334 条画内字幕。[短片](../results/conference/AMBAC-short.mp4)长 8 分 52.33 秒，共 21 个镜头、9 章、15,970 帧、148 条画内字幕，另有独立结尾。两版均为 1920 × 1080，每秒 30 帧，中文合成旁白。随片的 SRT 与 VTT 供检索和剪辑，无须再叠加。大型视频与制作缓存保留在工作区，仓库保存讲稿、字幕、剪辑表、数值记录、合成代码和文件摘要。

## 长片章节

| 时间 | 内容 |
| --- | --- |
| 00:00 | 已有喷口和动量轮，肢体能做什么 |
| 00:51 | 角动量与关节回程 |
| 02:57 | 解算器与停稳判据 |
| 04:12 | 五种机体的转姿速度 |
| 07:10 | 同等时限下的推进剂与机械功 |
| 09:13 | 织翎如何估计缺损和载荷 |
| 11:22 | 从练习中学会选择动作 |
| 13:05 | 单臂转姿与未练过的方向 |
| 15:07 | 外力矩与高速机动 |
| 17:01 | 低重力、跑跳和装备指向 |
| 19:00 | 构型设计与学习的边界 |

效率镜头按原解库计算。两项用电机约束的对照分别取 130 项统一搜索和吉翁号 08 轴的补充搜索。反向迁移是论文单列的追加分析，未替换影片原解。单臂动作镜头保留直接迁移变慢的例子和新 360 项复测中改善有限的结果。

播放时刻向下取整到秒。关断时刻使用仿真时间，不随慢放、快放、分屏或剪辑位置改变。各对照的初始条件、可用执行器和判据见论文。所有画面为仿真或示意。机体外观与模型来自研究工作区提供的文件。

## 回读

在 AMBAC 仓库根目录使用项目的 Python 环境。第一条检查不需要本机配音模型或影片，第二条还要有两个成片、原模型文件、esbuild、FFmpeg 与 ffprobe。

```sh
.venv/bin/python -m scripts.conference.screening
.venv/bin/python -m scripts.conference.screening --movies --assets
.venv/bin/python -m pytest -q tests/test_conference_movie.py
```

[剪辑表](../results/conference/data/edit.json)保留起句和字幕的秒数，同时按帧存储各镜头长度。合成时使用左闭右开区间，把字幕首帧与停止帧都向上取整，禁止倒序、重叠和零长度。检查每段实际输入文件的摘要和音轨采样数。发行记录分别见[长片](../results/conference/AMBAC.json)与[短片](../results/conference/AMBAC-short.json)。交付时完整解码两条流，检查画面时间戳、章节位置、音频响度、真峰值与每个镜头相对原始语音的零延迟相关系数。两版的最低相关系数均超过 0.997，综合响度分别为 −16.40 与 −16.42 LUFS，真峰值分别为 −2.30 与 −1.93 dBTP。

## 重新制作

`scripts/conference/commentary.txt` 中竖线分隔同一句的字幕，方括号分别给出读音与展示文字。`brief.txt` 单列短片的尾声。[旁白工具](../scripts/conference/voice.py)继续使用原研究的 sherpa-onnx、pypinyin 与本地语音模型。需备好 `.local-study/film/voice/kokoro-multi-lang-v1_1` 与 `.local-study/film/asr/sherpa-onnx-sense-voice-zh-en-ja-ko-yue-2024-07-17`。发音人索引 94，速度系数 1.17。数值回放使用项目的 Three.js 与 esbuild、Playwright、支持 WebGL 的 Chrome 和 FFmpeg 的 libx264。所需数据来自 `results/film`、`results/motion`、`results/conference` 和 `assets/test-MS-models`。无需重新训练或再求一遍轨迹。

以下命令会更新本机同名产物。前两步可先看语音对齐和各镜头静帧。`film` 只复用输入、剪辑、生成代码与视频摘要均匹配的镜头。GPU 不支持 Vulkan 时可设 `AMBAC_RENDERER=default` 由浏览器选择渲染方式。

```sh
.venv/bin/python -m scripts.conference.voice --workers 3
.venv/bin/python -m scripts.conference.film --screen 3
.venv/bin/python -m scripts.conference.film
.venv/bin/python -m scripts.conference.delivery
.venv/bin/python -m scripts.conference.delivery --brief
.venv/bin/python -m scripts.conference.screening --publish
```

不同语音模型、浏览器、显卡或编码器版本可能改变时长、图像和二进制摘要。`--publish` 只写本机剪辑表，在两版成片与资源全部复核成功后才更新。
