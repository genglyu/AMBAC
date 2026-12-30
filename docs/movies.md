# AMBAC 能让机体转身，为什么还要喷口？

[长片逐镜头讲稿](../results/conference/AMBAC.md) · [短片讲稿](../results/conference/AMBAC-short.md) · [五机图谱](../results/conference/atlas.html) · [联合求解实验](coupled.md)

成片位于项目的 `results/conference/`。`AMBAC.mp4` 长 19 分 58.50 秒，共 48 个镜头、11 章、35,955 帧。`AMBAC-short.mp4` 长 5 分 21.47 秒，共 13 个镜头、6 章、9,644 帧。短片有独立收尾，便于只看原理和五机比较。均为 1920 × 1080、每秒 30 帧，合成中文旁白和画内字幕。随片的 SRT 与 VTT 供检索和剪辑，播放时无需再叠加。大型视频文件与制作缓存保留在工作区，仓库保存讲稿、字幕、剪辑表、数值记录、合成代码和文件摘要。

## 从哪些镜头核对

| 长片位置 | 对照内容 |
| --- | --- |
| 03:20 | [同一高达动作](../results/conference/data/coast.json)在 0.6400 秒关断，或提前 2.5 毫秒。两者关断时角差都很小，后者在滑行中偏离 |
| 04:31 | 原样条的高达 0.64 秒和扎古 0.68 秒。[初始比较](coverage.md)中的协同控制只搜索预定的摆幅和机身曲线 |
| 05:44 | 将[铁球三种动作](../results/conference/data/showcase.json)的物理时钟对齐。2.28 秒时，另两条轨迹还没有转到位 |
| 06:08 | 改用新解算器后的五机同轴任务。允许联合时两台双足机按并列省剂的规则关阀。另三台同时使用关节和喷口 |
| 07:23 | [全部 130 项](../results/conference/selection.csv)。逐项择优、强制同时使用及单用两个模式分别计数 |
| 12:37 与 14:02 | 先看[六种小动作的生成和筛选](adviser.md)，再看[单臂路径排序](optical.md)。两个模型族的任务、输入和分母不同 |
| 16:01 与 16:22 | 早期飞行试验的滚转和两机交错，按归档姿态、质心和喷口回放。属于有推进的轨迹 |
| 17:29 至 18:45 | 越障、落脚修正、指向和装备。保留重力与地面作用，不能当作真空零外力的试验 |

播放时刻向下取整到秒。关断时刻使用仿真时间，不随慢放、快放、分屏或剪辑位置改变。各对照的初始条件、可用执行器和判据见论文。所有画面为仿真或示意。机体外观与模型来自研究工作区提供的文件。

## 回读

在 AMBAC 仓库根目录使用项目的 Python 环境。第一条检查不需要本机配音模型或影片，第二条还要有两个成片、原模型文件、esbuild、FFmpeg 与 ffprobe。

```sh
.venv/bin/python -m scripts.conference.screening
.venv/bin/python -m scripts.conference.screening --movies --assets
.venv/bin/python -m pytest -q tests/test_conference_movie.py
```

[剪辑表](../results/conference/data/edit.json)保留起句和字幕的秒数，同时按帧存储各镜头长度。合成时使用左闭右开区间，把字幕首帧与停止帧都向上取整，禁止倒序、重叠和零长度。检查每段实际输入文件的摘要和音轨采样数。发行记录分别见[长片](../results/conference/AMBAC.json)与[短片](../results/conference/AMBAC-short.json)。交付时完整解码两条流，检查画面时间戳、章节位置、音频响度、真峰值与每个镜头相对原始语音的零延迟相关系数。两版的最低相关系数均超过 0.997，综合响度分别为 −16.39 与 −16.40 LUFS，真峰值分别为 −2.20 与 −2.27 dBTP。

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
