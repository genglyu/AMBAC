# AMBAC 五机姿态控制与轨道试飞场

用同一套机体、装备和实测喷口位置，在网页里驾驶，在独立仿真中复核。这里研究的问题是，**已有喷口的机体怎样用关节运动改善转姿、减少推进剂，并在机动中途改变目标**。关节能重分配角动量。没有外力时，单靠关节不能改变全机质心的线速度。

[试飞与解算原理](docs/orbit.md) · [织翎练习与加速动作集](docs/actions.md) · [机体与装备](docs/installation.md) · [织翎控制链](docs/weftlark.md) · [首次选解统计](results/flight/orbit-comparison.html#group=held&solver=1) · [750 个逐项对照](results/flight/AMBAC-paired.csv)

## 开始试飞

在仓库根目录运行。已有虚拟环境和 Node 依赖时只需最后一条。

```sh
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements-motion.txt -r requirements-dev.txt
npm ci
./start.sh
```

在本机以 Python 3.14、MuJoCo 4.2 和 Chromium 155 验证。启动时核对原模型，临时构建网页并打开本机地址。默认先尝试 8765，已占用时自动选择可用端口。只想检查构建可用 `npm run build`。要固定端口并手动打开网页，可运行 `./start.sh --port 10585` 后访问 [试飞场](http://127.0.0.1:10585/) 和 [对照页](http://127.0.0.1:10585/orbit-comparison.html#group=held&solver=1)。

- **直接试驾**　鼠标转视线，WASD、空格和 Ctrl 按镜头方向移动，Q/E 滚转。按住右键只转视线，按住左键制动、消旋并收姿。X 预配平，H 改键，B 切换纯肢体。触屏可开启体感并校准握姿。
- **加速驾驶**　按住 Shift 时，鼠标、拖动和体感转向加快 50%，Q/E 的视角滚转从 42°/s 加快到 63°/s。滚转跟随最多领先机体 45°。加速平移、加速转向和稳姿允许解算器按需使用短时峰值。三倍额定出力最多连续 2 秒，用尽后 8 秒恢复。设置中可关闭峰值做[额定对照](http://127.0.0.1:10585/orbit.html#burst=0)。
- **验证转向**　Y 从静止开始同目标对照，Shift + Y 按完成时间选解。两组均用额定出力。驾驶时的视角增益、机体滚过目标的用时、转姿停稳时间分别测量，见[操纵对照](docs/orbit.md#起效时间和推力)。
- **看解算过程**　驾驶时查看选解来源和动作代价。对照页可选转轴、展开首次决策分布，并下载逐项数据。普通模式有些方向以全程关阀获胜，实际协同量由同拍关节运动和喷口推力共同判定。

## 哪些部分在实时计算

**平移加速优先复用成功动作。** 默认装备、预备姿势、镜头对齐时，直接按 W 或组合键。织翎已在离线练习时比较不同初速和出力条件，起步时按机型、机体系方向和速度偏好直接查表。换朝向与惯性初速复测 260 项，249 项省去首次候选排序和轨迹拟合。其中 158 项符合 20% 横漂限制，91 项仅能复现近似方向。另有 11 项转入在线选解。详细条件和每机分母见[加速动作集](docs/actions.md)。

**从推进姿势接续下一步。** 另外保留 135 条以实际关节、喷管和相对姿态为起点的换向动作。五机按 W → W → W+D → D → S → W 连飞，普通和 Shift 共 60 段。直接查表 39 段，复查配平 9 段。进入在线拟合的段数从仅有起步库时的 40 降到 12。两组各有 56 段获得正向增速、36 段满足方向要求。见[逐段对照](results/flight/reuse.json)。

**执行与修正仍用实时反馈。** 机体以每秒 120 拍积分，核对关节功率、喷口转角、遮挡和剩余出力。换装、缺损、姿态或容差不符时，不能直接套用上述动作。连续追踪可沿路径重算速度、修改后半程或跨帧生成摆肢。下表单独统计定向转姿的首次选择。

| 默认协同，30° | 沿用候选 | 在线调速 | 修正轨迹 | 现场生成 | 在线估算 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 五机各 26 个标准方向 | 55 | 58 | 2 | 15 | 0 |
| 五机各 24 个留出方向 | 0 | 0 | 79 | 33 | 8 |

连续改变视线另作测试。两版控制代码使用同一套现行 URDF 与动作表。320 个留出请求中，旧版 274 个在 18 秒内停稳，当前版本 320 个。共同通过的 274 个里，186 个更快，72 个更慢，16 个相同。

**仍有三项操纵要求未通过。** 开发与回归组各有一次扎古转向未在 18 秒内停稳。高速松键后需要消旋的 312 次中，270 次按时完成。后续操作 128 次中有 112 次完成。保留[原验收要求](tests/test_flight_records.py)与[超时记录](results/flight/controls.json)，详见[操纵复测](docs/orbit.md)、[逐拍耗时](results/flight/timing.json)和[验收摘要](results/flight/flight.json)。这些是仿真和浏览器测量，不能外推到实机或任意输入。

## 模型来源和复算

[机体清单](models/fleet.json)是唯一入口。原始外观、装备和骨架在 [assets/test-MS-models](assets/test-MS-models/) 中。每台机体在 `models/<机名>/` 下各有一份 URDF 和一份 `rig.json`。五机共用一份[喷口测绘](models/survey.json)。装配、受损、载荷和推力试验在运行时派生。结果只记录引用和摘要，不能用结果目录替代模型。需要外带时可显式执行 `./start.sh --export /tmp/ambac-orbit.html`，目标必须不存在。

```sh
.venv/bin/python -m ambac.twin.installed
.venv/bin/python -m ambac solve examples/weftlark/turn_spline.json --plan-only --output .local-study/forecast
(cd ../weftlark && cargo build --manifest-path crates/Cargo.toml --target-dir target --locked --release -p weftlark-replay -p weftlark-wire --bins)
(cd ../weftlark && cargo build --manifest-path examples/Cargo.toml --target-dir target --locked --release --features wire,grove --example self_model --example abstraction)
./scripts/check_installed.sh
```

运行织翎委托、执行和回放时，需要同级的 [Weftlark](https://github.com/genglyu/weftlark-framework) 或设置 `WEFTLARK_REPLAY` 指向同目录带 lock、forecast、learn 检查器的接收程序。普通网页驾驶可以单独运行。传感器辨识、尝试后修正和小模型提案的验证范围见[织翎说明](docs/weftlark.md)。网页没有直接加载历史学习权重。

## 版本边界

本轮只保留试飞场的五台机体和匹配记录。早期论文、影片和其他构型的对照表已退出当前工作树，历史方法可查提交 `552e694`。依赖已移除数据的历史测试不属于当前验收，不能拿旧机体补齐。新的论文和影片、额外平滑基函数搜索和游戏观测接入全动力学的减重试验均暂停。网页验证命令见[试飞说明](docs/orbit.md#复现)。
