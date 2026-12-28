# 全向加速度、回转半径与非人形机体

[交互球面](../mobility.html#rx78_ready_500)　·　[飞行任务](../mobility.html#rx78_vector_fast)　·　[结构比较](../mobility.html#forms)　·　[报告第 9–16 页](../AMBAC-twin.pdf#page=9)　·　[返回总览](../README.md)

## 选择数据组

[五机独立标定](../mobility.html#rx78_design_nominal_500)使用每台机体各自的尺寸、质量和供给。见[标定说明](../profiles/README.md)、[18 组加速度](../profiles/fields.csv)和[7 条连续机动](../profiles/departures/summary.csv)。另有[9 组喷口位置与方向对照](morphologies/mounts/summary.csv)，仅更换早期六轴模型的部分安装点。两者与下述原有 101 组共 128 张加速度球面，每张含 10,242 个方向。

[无腿专题报告](../forms.html)保留铁球、吉翁号、食人魔的纯关节与喷口对照。要与 RX 和红扎古比较，请用[五机报告](../profiles.html)。两份报告分开计时和记录构型。

## 如何读机动性

1. **指定方向平移能力**取机体和四肢姿势固定、合力矩为零时，沿指定方向无侧向分量的最大加速度。喷口只能单向推，受开度、偏转锥、共享供给、喷流净空和关节保持力矩限制。准备时间 0、100、500 ms 决定大喷口能预先偏转多少，未计入摆肢所需时间。
2. **全向下限**是任何平移方向都能保证的加速度。对可行力集合求原点内切球，并检查内外界。球面图按 10,242 个方向采样，中位数等分位量按球面面积加权。最强方向可以和胸口方向相差很大。
3. **飞行回转半径**按实测质心速度和法向加速度计算。变向任务从有意义的有速段取值，完整绕圈另用 3 m/s 匀速验证。原地转身的速率主要看角速度和完成时间。只让机身自转，质心仍可沿直线运动。
4. **动作代价**同时记录时间、等效推进剂与正机械功。只有起点、目标和停稳要求相同的动作才适合直接比较。单次任务用时不能由最大加速度单独推断。

[人形与装备 51 组](envelopes.csv)和[非人形 50 组](morphologies/envelopes.csv)共求 1,034,442 个方向，另做 352 次一秒点火。每个方向由凸优化求出各喷口力矢量。大喷口的力限定在圆锥与推力球的交集中。扫过整个允许偏转锥都应避开机体，必要时缩小可用锥。原始球面坐标和面积权重见 [sphere.npz](sphere.npz)，逐方向解保存在完整包的 solutions 子目录。

## 早期基准的准备姿势

下表取喷口可提前偏转 500 ms 的结果。加速度单位 m/s²。最后一列是保持机身方向时已通过正向仿真的整圈半径，尚未证明它是全局最小值。

| 布局 | 最弱方向 | 球面中位 | 最强方向 | 3 m/s 圆周半径 m |
| --- | ---: | ---: | ---: | ---: |
| [RX](../mobility.html#rx78_ready_500) | 0.206 | 0.271 | 8.588 | 47.52 |
| [红扎古](../mobility.html#zaku_ready_500) | 0.240 | 0.292 | 6.417 | 41.41 |
| [足底改装](../mobility.html#kit_ready_500) | 0.241 | 0.299 | 6.835 | 40.72 |
| [吉翁号](../mobility.html#zeong_ready_500) | 0.457 | 0.579 | 7.662 | 17.95 |
| [铁球](../mobility.html#ball_ready_500) | 0.544 | 0.690 | 8.936 | 15.05 |
| [食人魔](../mobility.html#oggo_ready_500) | 0.474 | 0.600 | 7.953 | 18.33 |

非人形标称组把总推力的 10% 分给姿控。改成与人形相同的约 4.11%，三者最弱向分别降至约 0.188、0.223、0.195 m/s²。排名对姿控预算敏感。结构比较也给出了质量和可动部件占比的变化。

[42 次绕圈和 10 次减半步长复算](circles.csv)验证完整圆周。另有 [86 条飞行任务实测](missions.csv)覆盖速度、完成时间、角速度、航程和曲率。全向待机主要改善弱方向，强推构型需要平衡背部与腿部的俯仰力矩。看[相同 60 米转向点的比较](../operations/layouts/summary.csv)可区分静态配平与整段飞行表现。

## 非人形模型与资料

| 假设模型 | 尺寸与满载质量 | 力学文件 | 公开外观和尺寸出处 |
| --- | --- | --- | --- |
| MSN-02 吉翁号 | 高 17.3 m，231.9 t | [URDF](morphologies/zeong/zeong.urdf) · [MJCF](morphologies/zeong/zeong.xml) · [参数](morphologies/zeong/rig.json) | [资料记录](../references/zeong.md) |
| RB-79 铁球 | 高 12.8 m，25.0 t | [URDF](morphologies/ball/ball.urdf) · [MJCF](morphologies/ball/ball.xml) · [参数](morphologies/ball/rig.json) | [资料记录](../references/ball.md) |
| MP-02A 食人魔机动舱 | 高 7.8 m，长 11.6 m，宽 14.7 m，57.8 t | [URDF](morphologies/oggo/oggo.urdf) · [MJCF](morphologies/oggo/oggo.xml) · [参数](morphologies/oggo/rig.json) | [资料记录](../references/oggo.md) |

每台采用六轴简化机构。采用的尺寸、质量与总推力是用于本实验的选值，资料版本差异见对应记录。分件惯量、关节范围、喷口轴、推力分配与控制律由本项目另行设定。本地已核对三份公开外观。可移植包保留[几何测量](../references/landmarks.json)和来源记录，未附三份网格。

## 纯 AMBAC 和混合控制

[小角度实验](morphologies/turns/summary.json)从静止出发，沿立方体面、棱、角确定的 26 条有向轴分别转动。转 1° 时允许关节保留在新姿势，三者均能停稳。转 2° 时，单段动作在三台机体上分别有 17、20、26 个方向可行。改用[闭合回环](morphologies/turns/loops.csv)后三者都能完成 26 个方向。单段求解失败只表示该方法没有找到解。

| 机体 | 纯回环组合转 30° | 喷口快转 30° | 纯回环偏航 90° | 喷口快转 90° |
| --- | ---: | ---: | ---: | ---: |
| 吉翁号 | 37.80 s | 4.60 s | 72.00 s | 8.08 s |
| 铁球 | 112.80 s | 3.68 s | 468.00 s | 5.36 s |
| 食人魔 | 48.00 s | 4.96 s | 181.80 s | 9.88 s |

[大角度对照](morphologies/turns/large/summary.csv)的组合轴取 (−1, 1, 1) 归一化。闭合回环要求关节复位。若允许最后一段留下不同姿势，可能减少重复次数。铁球 90° 偏航使用了 90 个回环，说明可达性和限时机动能力有很大差别。

[等时混合控制](morphologies/hybrid/summary.json)固定 6 秒动作、2 秒反馈修正，再断控 2 秒核对。每台比较 41 个候选。按最低耗剂选，吉翁号约 150.77 → 128.57 kg，铁球 11.71 → 9.96 kg，食人魔 40.51 → 32.35 kg。若使用时间、耗剂、正功的综合权重，吉翁号和食人魔选择锁臂，铁球仅轻微摆臂。详见 [123 项记录](morphologies/hybrid/trials.csv)。

[食人魔转鼓实验](morphologies/roll/summary.csv)比较了摆到位、滚转、制动和复位的总时间。左右反向偏至 ±90° 可产生很强的滚转力偶，反向制动和转鼓准备却需时间。完成 90° 滚转加复位，从中立直接做约 7.28 秒，先偏到 ±90° 约 12.16 秒。[角加速度方向表](morphologies/angular.csv)和[转鼓角度扫描](morphologies/drums.csv)保留静态结果。

## 复算

```bash
python scripts/twin_mobility.py --only atlas pods --workers 8 --list
python scripts/twin_mobility.py --only atlas pods --workers 8
# 完整包可继续生成交互网页
python -m ambac.twin.mobility_export
```

第一条只列出命令。第二条按依赖顺序计算，缺少主试验轨迹时会先复算。各表中没有保留的网格、姿势和机械参数组合仍需单独求解与验证。
