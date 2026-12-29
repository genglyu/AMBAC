# AMBAC 空间与低重力机动实验

最新一轮采用五份新网格校准和可自碰撞的多体模型。[16 页复验报告](profiles/ms/report.pdf) · [五机回放与喷口核对](profiles/ms/index.html) · [吉翁号装配和分离](profiles/ms/README.md) · [带肢体状态的恢复求解器](profiles/recovery/README.md)。下方原报告继续作为独立的历史基准。

[39 页技术报告](AMBAC-twin.pdf)　·　[网页报告](report.html)　·　[三机同步视频](comparison.mp4)　·　[双机试飞](index.html)　·　[主试验数据](summary.csv)

## 五机独立标定

[五机参数工作簿](profiles/AMBAC-five.xlsx)　·　[五机标尺与试飞](profiles.html)　·　[五页 PDF](AMBAC-profiles.pdf)　·　[建模、来源与复算](profiles/README.md)　·　[无腿机体专题](forms.html)　·　[七页 PDF](AMBAC-forms.pdf)

[五机尺寸](profiles/dimensions.csv)和[关节、喷口坐标](profiles/coordinates.csv)采用米制。每台机体有各自的形状、质量分布和喷口预算。原有 RX 和扎古共用刚体的试验作为布局对照保留。报告第 27 至 33 页为无腿六轴对照，第 34 至 38 页才是五机独立标定。请按试验组比较。

| 研究问题 | 直接查看 |
| --- | --- |
| 哪些尺寸有万代原文，哪些来自投影估算 | [总表](profiles/catalog.json) · [高达](references/rx78.md) · [红扎古](references/zaku.md) · [铁球](references/ball.md) · [吉翁号](references/zeong.md) · [食人魔](references/oggo.md) |
| 喷口朝向、出力和肢体形态怎样影响平移 | [标定加速度球面](mobility.html#rx78_design_nominal_500) · [滑行与变向](profiles.html#play/ball/depart/blocks/ball_slanted) |
| 绕复合轴转动后还能否停下 | [微调](profiles.html#play/oggo/ambac/blocks) · [大角度](profiles.html#play/zeong/slew/blocks/zeong_slew_half_rcs) · [断控检验](profiles/attitude/rows.csv) |

五机交互报告有 379 条回放。无腿专题另有 48 条。两处“拟真外观”均为独立工程示意，可在同一帧切换力学刚体。三份第三方外观只用于本地静态标定，未包含在可移植包内。

![同一转向点的三种推进布局](comparison.jpg)

## 共用刚体的双机布局对照

**先后退再转身可以连续完成。** 质心速度与机身朝向必须分开控制。先屈髋、屈膝并后仰，用背包和腿部喷口拉开距离。转身时保持后退分量，让推力方向先越过新航向，再收回到出口速度方向。最后两秒大喷口持续满推，关机后机身应停转，质心继续匀速滑行。

| 入口 | 能核对的内容 | 详细说明 |
| --- | --- | --- |
| [脱离与地表](operations.html#arc) · [视频](operations.mp4) | 117 组回放，包括 61 组转向时机、三种布局同距转向、三处储箱、定距停稳和低重力跳跃 | [动作、数据与复算](operations/README.md) |
| [持握与抛盾](equipment.html#guard) · [视频](equipment.mp4) | 15 个动作，含盾牌防护投影、肩部喷流净空、一次性反冲、转向和减速 | [装备与释放模型](payload/README.md) |
| [机动性](mobility.html#rx78_ready_500) | 128 组加速度球面、86 条飞行任务、42 次绕圈、三种非人形结构 | [机动指标与简化结构](mobility/README.md) |
| [双机飞行](index.html#rx78_vector_fast) · [视频](flight.mp4) | 86 条三维飞行记录，含连续变向、偏转喷口、纯关节转向和多次停稳 | [逐次记录](flights/) · [本地试飞](#本地试飞) |

- [切换距离](operations.html#fire_088)的“动作对照”可以指定转向前的最小距离。门槛 60 m 时，当前 61 个候选中末速最高的一条在 8.92 秒已退至 61.21 m，22.8 秒以 111.23 m/s 离场。这个筛选固定关机时间与出口方向。
- [同距转向](operations.html#rx_gate)把转向起点统一为 11.2 s、60 m、24 m/s。RX 和原生扎古的末速相差约 0.27 m/s，所选后仰角却相差 51°。用下方切换按钮可保持同一播放时刻。
- [变质量对照](operations.html#pack_replay)另测随耗剂更新惯量的影响。背包储箱组照用定质量时序会在关机时保留 21.5°/s 的转动。转向中摆臂并反馈配平后，关机两秒后的机身姿态误差约 0.00031°。
- [纯 AMBAC 连续转向](index.html#rx78_sequence)在同一条积分轨迹上四次停稳，允许关节留在不同姿势。总动作时间 11.92 秒，关节正功 611.2 kJ，等效耗剂为零。强推脱离与纯关节转向是不同工况。

**外观与动力学分开建模。** 两套本地外观给出安装点和渲染参考。两个仿真实例共用同一副 18 m、60 t、20 轴自由漂浮多刚体，区别在喷口的位置、方向和供给。可以移走全部美术文件，单独构建力学模型、训练策略和进行数值实验。双机主试验使用裸机。装备试验另加 1.5 t 枪和 3 t 盾，分离前后分别求惯量。吉翁号、铁球、食人魔使用独立的六轴假设模型。

## 双机飞行的观看与核对

双击 `index.html`，使用支持 WebGL 2 的浏览器即可离线浏览 86 条轨迹。若环境禁用硬件加速或本地脚本，可用上方视频和报告。页面顶部切换布局，左上角标题切换实验。选“刚体”检查实际施力点，选“背视”看喷口，选“全程”看质心航迹。导出 CSV 使用回放采样，积分原始数据保存在 `flights/*.npz`。

**要自己试飞**，按[本地试飞](#本地试飞)安装 Python 依赖，运行 `python -m ambac.twin.lab --open`，点击“新试飞”。直接打开离线文件也可调整表单并复制命令。

| 想观察的问题 | 回放入口 | 控制条件 |
| --- | --- | --- |
| 背包和腿部允许偏转 | [RX](index.html#rx78_vector_fast) · [扎古](index.html#zaku_vector_fast) · [足底改装](index.html#kit_vector_fast) | 84 m 连续变向，分别优化出力轴和速度曲线 |
| 时间和机械正功如何取舍 | [三轴快转](index.html#rx78_mixed_fast) · [节能](index.html#rx78_mixed_eco) · [连续转向](index.html#rx78_sequence) | 不使用推进剂，按实际关节速度与力矩计功 |
| 如何在推进中连续变向 | [RX](index.html#rx78_range) · [扎古](index.html#zaku_range) · [足底改装](index.html#kit_range) | 同一路径，各自选择俯仰基准和速度曲线 |
| 仅改变喷口位置会怎样 | [同轨同姿](index.html#rx78_common) | 质心、姿态、关节、每一时刻的进度和供给上限相同 |
| 单看肢体运动有多少收益 | [摆肢](index.html#rx78_pair) · [锁定](index.html#rx78_pair_locked) | 同一布局两次飞行共用姿态与时刻表，各自跟踪关节指令 |
| 飞行中不许改变面朝方向 | [准备](index.html#rx78_omni_ready) · [预展开](index.html#rx78_omni) · [途中展开再复位](index.html#rx78_omni_deploy) | 保持偏航 35°、俯仰 −15°、滚转 12°，分别规划速度 |
| 途中多次折返 | [RX](index.html#rx78_weave) · [扎古](index.html#zaku_weave) | 92 m 三维航程，纵向速度多次变号，侧向运动保持连续 |
| 怎样用不同代价权重选动作 | [竞速](index.html#rx78_short) · [节能](index.html#rx78_short_eco) · [节能并摆肢](index.html#rx78_short_moving) | 60 m，相同初末姿态，节能组允许放慢相位时钟 |
| 抵达后怎样不用推进剂转身 | [RX](index.html#rx78_arrival) · [扎古](index.html#zaku_arrival) | 关喷口后继续用肢体转 22.16°，中间没有状态重置 |
| 怎样不耗推进剂掉头并复位 | [基准](index.html#rx78_halfturn) · [竞速](index.html#rx78_flip) · [均衡](index.html#rx78_flip_mid) · [节能](index.html#rx78_flip_eco) | 偏航 180°，初末关节角相同，全程无喷口推力 |

蓝色为主推排气，橙色为腿部排气，绿色为改装足底，淡紫色为姿态喷口。喷流沿推力反方向绘制，长度示意开度。黄箭头表示质心速度，青箭头表示合力。背景格距 10 m，没有地面或重力。动画使用实测姿态，相邻帧之间插值，喷口开度使用零阶保持。右侧显示的是力学关节角。三维画面和视频中的装甲骨架有独立安装偏角。

## 可以直接使用的文件

| 文件 | RX-78-02 | 红扎古 II |
| --- | --- | --- |
| 纯力学 URDF | [rx78.urdf](rx78/rx78.urdf) | [zaku.urdf](zaku/zaku.urdf) |
| 自由基座 MuJoCo | [rx78.xml](rx78/rx78.xml) | [zaku.xml](zaku/zaku.xml) |
| 质量、惯量、关节、推力轴与额定值 | [rig.json](rx78/rig.json) | [rig.json](zaku/rig.json) |
| 外观 URDF，需同目录 meshes | [rx78_visual.urdf](rx78/rx78_visual.urdf) | [zaku_visual.urdf](zaku/zaku_visual.urdf) |
| 重新绑定的全精度模型 | [rigged.glb](rx78/rigged.glb) | [rigged.glb](zaku/rigged.glb) |
| 烘焙仿真动作 | [flight.glb，12 条](rx78/flight.glb) | [flight.glb，10 条](zaku/flight.glb) |
| 外观骨架与喷口参考 | [appearance.json](rx78/appearance.json) · [分件](rx78/binding.json) | [appearance.json](zaku/appearance.json) · [分件](zaku/binding.json) |
| 外壳抽查 | [surface_check.json](rx78/surface_check.json) | [surface_check.json](zaku/surface_check.json) |

两套力学 URDF 都有 20 个转动关节，固定喷口框架的名字以 `jet_` 开头。局部 +Z 为反力轴。URDF 保留根连杆，使用 `ambac.twin.build.compile_urdf` 生成 MJCF 时添加自由基座、力矩电机和喷口 site。直接用固定基座导入器打开 URDF 适合检查几何。研究自由漂浮运动请使用 MJCF 与 `ambac.twin.flight`，单独打开 XML 还没有控制输入。

外观 URDF 只供显示和关节映射，没有惯量及碰撞几何。GLB 含根骨和 20 个活动骨节点，另有独立喷口节点。`flight.glb` 记录根位姿与各关节的仿真动画，喷流、遥测与相机由网页绘制。两个模型共有 `range`、`vector`、`short`、`arrival`、`pure`、`weave`、`omni_deploy`、`mixed_fast`、`mixed_eco`、`sequence`，RX 另有 `flip` 和 `flip_eco`。GLB 使用 Y 向上，仿真坐标 (x,y,z) 对应 GLB 的 (y,z,x)。

- RX 原有 65 个关节节点，按原分件重新归入动力学的同名骨架。原文件 5,142 个三角面，移除独立附件 1,058 面，飞行主体保留 4,084 面。
- 红扎古原文件只有外观网格。由几何连通性划分 1,605 个分件，再分到骨架。全精度保留 2,705,962 面，[轻量版](zaku/preview.glb)、外观 URDF 与动作 GLB 使用 261,068 面。GLB 中两条膝部软管采用双骨权重。URDF 和外壳检查使用刚性近似。
- 视觉缩放以 RX 约 18 m、扎古不含天线约 17.5 m 为参考。扎古右手原有持物姿势，按 `rig_offset_rad` 补偿。为防止两侧髋甲相交，扎古外观的髋内旋从 −6° 起平滑压缩至 −9° 附近。扎古显示骨架还从右肩俯仰 23° 起压缩外观角度，避免持物姿势与外壳相交。具体映射见 [rig.py](../../ambac/twin/rig.py) 的 `retarget`。力学关节限位、喷口方向与遥测不受显示映射影响。

## 本地试飞

自定义航线和本地试飞服务已接入[织翎逐拍控制与复核](../../docs/weftlark.md#自定义航线)。先构建同级织翎 0.2 接收器，或配置 `WEFTLARK_REPLAY`。命令行增加 `--plan-only` 时仅推演，不申请执行委托。

以下命令从项目根目录运行。已生成的网页、PDF 和视频无需安装 Python。测试环境使用 Linux、Python 3.14.4、Node.js 22.22.1。运行模型推理只需 NumPy，飞行与几何复核还使用 MuJoCo、SciPy、HiGHS、Clarabel 和 FCL。

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements-twin.txt
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -m ambac.twin.build --physics-only
python -m ambac.twin --help
```

`--physics-only` 可以在没有两个 GLB 的目录中执行。包内已有力学文件和模型权重，构建步骤也可省略。

### 在网页中试飞

完整包可直接使用现成的 `index.html` 和本机求解器，无需安装 Node.js。运行 `python -m ambac.twin.lab --open` 会启动只监听本机的服务，按 Ctrl+C 关闭。如需复用相同地址，可指定 `--port 8765`。

1. 点击“新试飞”，选择连续变向、飞行后关喷口转向或纯 AMBAC。推进航程为 50 至 112 m，可设 1 或 2 圈。面向可以固定，末端可输入绝对 ZYX 角或相对于抵达姿势的机体系旋转向量。
2. 例如选红扎古 II、飞行后关喷口转向、60 m、1 圈、保留摆肢、节能，保留默认的相对转向。点击“仿真并回放”，确认抵达后喷口推力降到零，关节仍运动，最后 2 秒进入断控漂浮。
3. 再次打开“新试飞”，只切换机体或权重。点“实验对照”查看本页已加载的自定义试飞，用统一权重重算损失。模型说明里保留各次求解的参数和计时。自定义实验有独立选时，严格对比布局可直接用预置的“同轨同姿对照”。

服务将每次成功试飞的输入、统计和积分数据分别保存到 `results/custom/twin/trial_…/` 中的 `parameters.json`、`custom.json` 和 `custom.npz`。用同一服务地址加原链接的 `#trial_…` 可恢复回放和试飞参数。新试飞逐积分帧检查简化模型的包络和喷流。下文装甲外观采样检查只覆盖预置回放。

### 从命令行试飞

命令行默认写入 `results/twin/custom` 下的 `custom.json` 和 `custom.npz`，同一输出目录会覆盖同名试飞。使用 `--output` 保存多次实验。加 `--html` 会另生成单次试飞的离线网页，需要先 `npm ci`，并保留外观输出。

```bash
# 84 m 连续变向。允许学习策略选择动作，再按硬件限额校正时长
python -m ambac.twin --vehicle rx78 --length 84 --turns 2 --moving --output results/custom/rx

# 允许背包和腿部偏转，并按可用方向重算速度
python -m ambac.twin --vehicle rx78 --length 84 --gimbal 15 10 30 45 --optimize-vector --output results/custom/vector

# 纯关节依次达到四个惯性系朝向，各段之间自由漂浮
python -m ambac.twin --pure --goal 17 -21 33 --next-goal 28 -12 28 --next-goal 11 -6 21 --next-goal 24 -14 15 --optimize-turn --output results/custom/sequence

# 扎古改装，先飞 76 m，再用纯 AMBAC 转到惯性系绝对姿态
python -m ambac.twin --vehicle zaku --variant kit --length 76 --side .47 --goal 17 -21 33 --output results/custom/zaku

# 定向飞行，途中展开和收回，随后追加机体系旋转向量
python -m ambac.twin --vehicle zaku --length 76 --face 42 -20 30 --stance deploy --turn-vector 3 -11 19 --output results/custom/hold

# 自定义时间、等效推进剂、关节正功权重，同时优化整体时间拉伸
python -m ambac.twin --vehicle rx78 --length 60 --turns 1 --weights 1 .85 .65 --moving --relax-time --output results/custom/cost

# 纯三轴转向，起点为单位朝向，保留末姿
python -m ambac.twin --vehicle zaku --pure --goal 13 -8 3 --output results/custom/slew

# 任意大角度的通用回环。另有针对 180° 的优化实验
python -m ambac.twin --pure --goal 180 0 0 --reset --output results/custom/reset
python -m ambac.twin.study --only flip flip_mid flip_eco
```

| 选项 | 含义 |
| --- | --- |
| `--variant native / kit / main / leg / rcs` | 原生、扎古加装足底、停用腿部主推、停用背推、只留姿态喷口。`main` 与 `leg` 仍可使用姿态喷口。`--shoulder-off` 只关闭左右肩侧两只 |
| `--fixed-nozzles` · `--gimbal 15 10 30 45` | 固定安装轴，或依次设定背包和腿部偏转锥半角及角速度上限，单位 ° 和 °/s。默认允许偏转 |
| `--optimize-vector` · `--optimize-turn` | 前者按偏转轴重新规划推进段时钟，后者搜索大角度关节动作的形状和时序 |
| `--next-goal Y P R` | 追加绝对末端朝向，可重复使用。各段保留上一段的实际状态 |
| `--bearing`、`--climb` | 旋转整条惯性系参考航线。机体系 X 向前、Y 向左、Z 向上。长度是质心航程，不是端点直线距离 |
| `--face Y P R`、`--goal Y P R` | 前者保持推进段朝向，后者在关喷口之后到达指定绝对朝向。均用内禀 ZYX 的偏航、俯仰和滚转角，单位度，按右手定则 |
| `--turn-vector X Y Z` | 关喷口瞬间机体系内的旋转向量，长度为转角，单位度。与 `--goal` 互斥 |
| `--pure`、`--reset` | 跳过有推力飞行、要求末端转向后四肢复位。默认允许用一次不复位的动作收尾 |
| `--stance ready / omni / deploy` | 全程保持准备姿势、全程保持全向待机姿势、途中展开再收回。接末段纯转向时需要回到准备姿势，可用 `deploy` |
| `--planner auto / learned / refine / search / baseline` | 域内自动用网络、指定网络、只精算网络选出的动作、数值搜索七种动作、固定参考形状再规划速度。`auto` 在训练域外改用数值基准 |
| `--preference fast / balanced / saving` | 三组无量纲权重。也可传 `--weights` 的三个数值。`--moving` 排除全程固定四肢的候选。`--relax-time` 允许进一步放慢推进时间 |
| `--resolution N` | 每秒积分 100 N 次。喷口控制频率仍为 25 Hz，普通单目标转向默认 400 Hz，优化转向或追加朝向时默认 600 Hz |

网络适用长度 50–112 m，`--turns` 取 1 或 2，`--side` 在 0.20–0.62，`--wave` 在 −0.10–0.14。适用于三种原始供给配置和默认姿态运动族。固定面向、关肩、折返、更多圈数或其他超出训练域的输入由 `baseline` 处理。`--weave` 选取连续折返路径。数值不可行、超限或断控验收失败时命令以非零状态退出，域外运动没有通过保证。

## 仿真和控制

[mechanical.py](../../ambac/twin/mechanical.py) 定义共同的解析模型，14 个均匀长方体、11 个主要刚体、10 个各 0.1 kg 的轴承占位体，合计恰为 60,000 kg。直立包络从 −10.45 m 到 +7.55 m，以平行轴定理合成惯量。每侧手臂有肩三轴和肘一轴，腿有髋三轴、膝一轴、踝两轴。各轴力矩上限为 400–950 kN·m，角速度上限为 85–115°/s，均为研究假设。

| 布局 | 背推反力轴相对 +Z 向前倾 | 腿部推进组 | 姿态控制 |
| --- | ---: | --- | --- |
| RX | 30° | 每脚四个假定喷口，各 15 kN | 每侧肩侧、肩顶及其他补充姿控喷口 |
| 扎古 | 51.47° | 每侧小腿三个斜喷口，各 20 kN | 与 RX 相同 |
| 扎古改装 | 51.47° | 每侧小腿三个各 10 kN，足底两个各 15 kN | 与 RX 相同 |

每个背推上限 220 kN，腿部合计 120 kN。25 个辅助喷口单口上限 4 kN，共享 24 kN。两只腰侧喷口因受遮挡保持禁用。扎古外观的背包和小腿喷口从喷口边缘估算位置和方向，再对称化移植到简化模型。未能从扎古外观确认成组的足底主推，故单独列为改装。所有配置都保留脚部小型姿控喷口。`rig.json` 和 URDF 列的是安装位置和额定值，实际试飞能力取决于 `Vehicle` 的阀组规则及每次试飞 JSON 中的 `caps`。

1. [path.py](../../ambac/twin/path.py) 同时给出系统质心、三轴组合朝向和四肢参考。推进过程中髋膝踝改变喷口轴，肘和肩也会改变质心与角动量。机体朝向和速度方向允许不同。
2. [effort.py](../../ambac/twin/effort.py) 用完整质量矩阵和偏置力求所需合力、质心力矩和电机负荷。喷口 i 提供 `uᵢ nᵢ` 和 `(rᵢ − c) × uᵢ nᵢ`，`uᵢ ≥ 0`。线性规划同时检查各阀、姿控总供给及电机承载，给定需求时最小化总推力。
3. [pace.py](../../ambac/twin/pace.py) 将相位速度平方表示为 B 样条，沿路径用峰值负荷问题的对偶约束求时间分配。标准规划将最小可行峰值负荷控制在 80% 左右。执行时重新按耗剂分配，个别阀仍可能开到 100%。
4. [flight.py](../../ambac/twin/flight.py) 在 25 Hz 下用质心位置、速度、SO(3) 姿态偏差和角速度反馈。每个 RK4 子步根据真实关节状态更新作用点，用 `mj_applyFT` 施加推力，再按逆动力学闭环控制关节。初始化之后不直接改写状态。主轨迹通常 100 Hz，纯转向按任务采用更高频率，优化转向默认 600 Hz。
5. [turn.py](../../ambac/twin/turn.py) 在零初始角动量下，求闭合关节路径的净旋转，重复小角度回环以积累转角。剩余小转角允许由学习逆解完成。姿态从四元数计算，不依赖欧拉角误差相减。[cycle.py](../../ambac/twin/cycle.py) 另对大转角回环形状和相位速度优化。

### 耗剂、做功与代价

- 等效推进剂质量 `m = ∫ Σ uᵢ dt / (220 × 9.80665)`，单位 kg。抵消的喷口仍消耗推进剂。双机主试验固定质量。另设[变质量脱离组](operations/depletion/summary.csv)，每步扣除燃料并更新惯量。
- 正机械功 `W₊ = ∫ Σ max(τⱼ q̇ⱼ, 0) dt / 1000`，单位 kJ。没有估计保持电流、再生制动、传动效率和热损耗。
- `J = w_t T / 30 + w_m m / 1000 + w_E W₊ / 300`。T 单位秒，包含推进后 3 s 修正和所选末段转向，排除最后 2 s 断控漂浮检查。纯 AMBAC 无推进修正段。竞速权重 (1, 0.07, 0.04)，综合 (1, 0.40, 0.15)，节能 (1, 0.85, 0.65)。
- 放慢时间 a 倍时，固定质量和相同形状下的理想推力、力矩随 1/a² 缩小。先对 `T a`、`m/a`、`W₊/a²` 构成的一维目标求极小值，取 a ≥ 1，再以离散时钟和重新分配的阀组正向验证。网页只对已有实验重算分数。选择动作、求速度和检验终点需要使用 Python。

## 结果与证据边界

### 允许偏转喷口，重新规划 84 米动作

| 布局 | 含修正用时 | 峰速 | 等效耗剂 | 关节正功 |
| --- | ---: | ---: | ---: | ---: |
| [RX](index.html#rx78_vector_fast) | 28.04 s | 5.26 m/s | 956.25 kg | 79.64 kJ |
| [扎古](index.html#zaku_vector_fast) | 23.44 s | 6.62 m/s | 1196.42 kg | 85.35 kJ |
| [扎古足底改装](index.html#kit_vector_fast) | 22.32 s | 6.86 m/s | 1224.88 kg | 104.90 kJ |

若保留 38.24 s 的同轨同姿时钟，仅改变喷口指向控制，三者的等效耗剂分别为 630.85、647.90、618.84 kg。允许偏转可以用来省剂，也可以用来缩短用时。下表使用固定安装轴，喷口仍随关节转动。

### 固定安装轴的对照组

| 84 m 独立时间规划 | 含修正用时 | 峰速 | 等效耗剂 | 关节正功 | 主推与腿部同时工作 | 腿部喷口指向变化 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| RX | 36.64 s | 3.84 m/s | 818.23 kg | 41.94 kJ | 30.04 s | 51.23° |
| 扎古 | 27.60 s | 5.82 m/s | 1,057.58 kg | 64.77 kJ | 21.56 s | 37.28° |
| 扎古足底改装 | 27.96 s | 5.25 m/s | 1,005.12 kg | 63.45 kJ | 22.20 s | 37.27° |

同时工作要求两组推力各自大于 1 kN。指向变化取同一腿部喷口工作在额定值 5% 及以上的时刻，计算它在躯干系内两两指向夹角的最大值。RX 和扎古左肘分别摆动约 19.9°，左膝约 25.2° 和 23.3°。两种原生布局在中间 90% 航程内最低速度分别为 2.31、2.85 m/s。终点与起点的直线距离为 63.15 m。

**控制变量的结果**

- 同一套 38.24 s 指令下，RX、扎古、足底改装依次消耗 754.56、739.49、701.42 kg 等效推进剂。最后一组保留小腿推力的一半，另一半移到足底。所有原生与改装的比较都基于假定的安装轴和推力上限。
- 保持同一布局、朝向和时刻表时，RX 摆肢比锁定省 11.75 kg，增加关节正功 36.39 kJ。扎古省 17.80 kg，增加 51.95 kJ。换速度曲线后结论可能变化。固定关节时仍需保持力矩。
- [质量敏感性](sensitivity.csv)另用 41.56 s 共用时刻表，手臂按原值的 80%、100%、120%，腿按 70% 到 130% 逐 10 个百分点改变。总质量固定，躯干补足差额，连杆惯量同比缩放。21 种质量分布、3 种布局共 63 次仿真均通过。手臂标称时，扎古相对 RX 从标称腿重下少耗 9.42 kg，到腿重增加 30% 后多耗 3.10 kg。三个手臂质量档都发生反转。每次规划与控制使用该次参数，没有测试质量未知时的自适应控制。
- [平行推力](boost.json)用预先摆好的姿势点火 1 s，比较轴向增速。RX 足底平行背推后，两组开满且关闭姿控喷口，初始俯仰力矩约 745 kN·m，一秒后偏转 18.45°。允许姿控补偿并要求合力矩为零时，准备、平行、平行加抬髋三种姿势的轴向增速分别为 4.01、5.75、6.90 m/s。这些点火结束时有速度，没有计入摆姿与制动。
- [全向能力](authority.json)对左右对称姿势作 1,025 个初值和六路局部搜索，共评估 3,521 个候选点，3,052 个通过可用喷口和刚体几何检查。取三套布局全向下限中的最小值作为评分，选得一套共用待机姿势。初始姿势下的全向下限分别为 10.01、13.70、13.94 kN，待机姿势下为 16.23、16.23、16.57 kN，关闭左右肩侧后为 12.33、12.18、12.54 kN。这里衡量固定姿势、初始无自旋、无合力矩的瞬时平移能力。
- 全向下限来自可行合力凸集的原点内切球。先在不同方向求支持点，再对内凸包最近面法向求一次真实支持值，两者夹住实际半径。输出中保留顶点、阀量和支持方向，测试重新解线性规划核对。另用每种布局 26 个轴向、边对角和体对角方向分别直接点火 1 s。这 78 个样本作为额外数值检查。候选姿势的搜索没有全局最优保证。
- [任意朝向样本](orientations.json)包含 9 个单轴、3 个组合和 36 个固定随机种子的三维朝向。48 项均通过静止验收，12 项要求四肢复位。最小行程余量 10.09%，最大姿态误差 0.000115° 以内。纯转向初始总角动量为零。已有净角动量时，要让所有连接部件同时静止，需要净外角冲量或把动量带出系统。

- [优化转向](orientations_search.json)和[相同 600 Hz 基准](orientations_600.json)都通过了全部 48 项。平均动作时长从 69.16 s 降到 37.95 s。将优化组[降到 400 Hz](orientations_search_400.json)时有 3 项关节漂移超限。这个差异是积分分辨率的警告，不能凭低频回放判断停稳。

### 两个本地模型

| 任务 | 训练 / 验证 / 留出 | 权重与记录 | 数值基线和模型加复核的中位耗时 |
| --- | --- | --- | --- |
| 局部三轴转向 | 8,192 / 512 / 256 | [权重](learning/slew.npz) · [标签](learning/slew_teacher.npz) · [逐次仿真](learning/slew_test.csv) | 15.96 ms → 0.981 ms，约 16.3 倍 |
| 推进动作和时长 | 768 / 96 / 192 | [权重](learning/policy.npz) · [标签](learning/teacher.npz) · [逐次对照](learning/transfer_test.csv) | 1,333.52 ms → 61.99 ms，约 21.5 倍 |

纯转向的单次非闭合动作适用范围为机体系旋转向量 (x,y,z)，使用角度单位，满足 `(x/9)² + (y/22)² + (z/28)² ≤ 1`。网络学习线性初值与非线性解的差，随后以割线迭代修正。256/256 个留出目标通过正向仿真。大转角先执行闭合回环。局部测速不包括回环求解、时间分配和正向仿真。

推进策略按三种硬件、两种圈数分别拟合，输入为航程、侧向幅度及二次谐波系数。相同航线在不同硬件和圈数下分到同一数据集。七种动作共 7,392 次教师优化，网络输出每种动作的 14 个相位速度系数和三个代价分量。先按用户权重选择，再在 151 个相位点上做硬件校核、统一缩放速度。`refine` 重新精算一个网络选定的候选，中位耗时 172.45 ms。默认推理使用 NumPy，不读取动画或联网。

[推进留出结果](learning/transfer_test.json)按竞速权重和标准时间曲线评估。192 个留出条件下，网络与七候选数值搜索各 192 次均通过，实际 J 的相对差平均 +0.58%，95 分位 +2.72%，最大 +6.83%。这是与七个候选比较，不代表与全局最优解的差距。模型的纯预测中位耗时 0.060 ms，不能代表一次完整规划。

[计时明细](learning/latency.json)是本机预热后的单进程测量，推进规划用 24 个条件，转向逆解用 256 个条件。两边均不含权重加载、完整积分、几何检查或磁盘读写。推进规划耗时高于喷口控制周期，故采用先规划、飞行中单独反馈分配的方式。计时不含额外的 `--relax-time` 搜索。

### 记录与验收

`summary.csv` 与 [summary.json](summary.json) 有 92 行，其中六项 `fine` 与 `vector_fine` 用 5 ms 步长重复 84 m 基准并只保存汇总。其余 86 条保留完整轨迹。`flights/<id>.json` 记录控制时钟、供给上限、末态、规划参数及验收结果。`flights/<id>.npz` 可用 `numpy.load(..., allow_pickle=False)` 读取。

| 数组 | 意义 |
| --- | --- |
| `t`、`qpos`、`qvel` | 秒，基座 xyz、四元数 wxyz、20 轴弧度，基座速度、机体系角速度、20 轴角速度 |
| `com`、`velocity`、`H`、`arc` | 系统质心、质心速度、绕质心的总角动量、累计质心弧长 |
| `u`、`tau` | 每个喷口的 N 和每个关节的 N·m。阀序见同名 JSON 的 `ports`。关节顺序见 `rig.json` |
| `gimbal` | 有偏转记录时，给出安装连杆坐标系下的推力单位向量，索引见 JSON 的 `gimbal.ids` |
| `force`、`moment`、`energy` | 合力、对质心的合力矩、动能，使用 SI 单位 |
| `integrals` | 前三列外冲量、再三列角冲量，之后依次为关节净功、关节正功、喷口外力做功、标量冲量 |
| `p_cmd`、`v_cmd`、`r_cmd`、`w_cmd`、`q_cmd` | 参考质心、速度、姿态、机体系角速度与关节角，仅用于跟踪和诊断 |

静止验收在全部驱动关闭后的 2 s 内取最大值。位置误差 ≤0.1 mm，速度 ≤0.01 mm/s，姿态误差及单关节漂移 ≤0.001°，角速度 ≤0.001°/s。92 项均达标。另对力矩、速度、行程、阀门和共享供给做硬限制检查，并以外冲量、角冲量和做功独立核对动量与动能。84 m 三组步长减半后，等效耗剂差均低于 0.000005 kg。

双机零重力主试验关闭接触响应。事后逐积分帧检查非相邻长方体以及所有工作喷口的尾流。尾流近似为半角 5°、从唇口外 32 mm 至 34 m 的实体外接十六边形截锥。外观网格另做每条 101 帧抽查，86 条未检出非相邻外壳及尾流相交。检查不覆盖所有帧间时刻、相邻关节内部、流场或热影响。理想阀门、连续推力、精确传感器、固定质量、无外扰，未模拟柔性、燃料输送、关节电耗和材料破坏。仿真精度不能推作实体机性能。

## 重建与测试

研究参数和代码在 [ambac/twin](../../ambac/twin)。建议在单独的工作目录进行完整重建，因为以下命令会改写对应结果。包中已附训练好的权重。只运行试飞无需重复训练。

```bash
# 已安装 requirements-twin.txt 并激活虚拟环境
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -m ambac.twin.build --physics-only

# 可选，重做两个监督学习数据集及模型
python -m pip install -r requirements-train.txt
python -m ambac.twin.teach --workers 12
python -m ambac.twin.teach_slew --workers 12
python -m ambac.twin.train --epochs 2400

# 纯力学。先算全向姿势，再做对照和共用时钟的敏感性分析
python -m ambac.twin.authority --workers 12
python -m ambac.twin.study --workers 10
python -m ambac.twin.sensitivity --workers 12
python -m ambac.twin.boost
python -m ambac.twin.coverage --workers 9
python -m ambac.twin.coverage --resolution 6
python -m ambac.twin.coverage --optimize-turn
python -m ambac.twin.coverage --optimize-turn --resolution 4
python scripts/twin_mobility.py --workers 8
python -m ambac.twin.benchmark --workers 12
```

机器核心较少时可减少 `--workers`。网络推理和教师的基础数值方法均运行在本机。不同求解器、BLAS 和处理器可能改变几乎并列候选的选择。计时结果随负载变化。

```bash
# 完整包重建外观与回放
npm ci
python -m ambac.twin.build --visual-only
python -m ambac.twin.visual_audit
python scripts/twin_human_fit.py
npm run build:twin

# 验证与视频、报告生成。需要本地 Google Chrome、FFmpeg 及中文字体
python -m pip install -r requirements-dev.txt
python -m pytest -q tests/test_twin*.py
python scripts/twin_check.py
python scripts/twin_atlas_check.py
python scripts/twin_live_check.py
python scripts/twin_movie.py --width 1920 --rate 30
python scripts/twin_movie.py --equipment --width 1920 --rate 25
python scripts/twin_movie.py --operations --width 1920 --rate 25
python scripts/twin_movie.py --compare --width 1920 --rate 25 --frame-cache /tmp/ambac-frames --workers 4
python scripts/twin_report.py
python scripts/twin_forms_check.py
python scripts/twin_pack.py
```

`--only` 可筛选实验，例如 `python -m ambac.twin.study --only range fine common`。`python -m ambac.twin.export --only html` 单独更新 HTML。生成视频和报告时网页仅从本地读取同一批遥测和外观。视频以 1920×1080 编码，双机飞行使用 30 帧/秒，另外三段使用 25 帧/秒。分屏视频使用同一仿真时钟，暂停画面标有“定格”。可选的 `--frame-cache` 复用已渲染的帧。

`python scripts/twin_mobility.py --list` 只列出数值实验的依赖顺序。`--only payload atlas pods retreat surface` 可以只选其中一组或多组。增加 `--base` 可重建基础力学模型，并在选择 atlas 时重新计算双机主试验。

## 外观来源

- [Gundam (THE ORIGIN ver)](https://sketchfab.com/3d-models/the-origingundamthe-origin-ver-b1fbcc97214a431bbc024f7bc929c41a)，作者 [みそ太郎](https://sketchfab.com/nama_140)。[工作区 GLB](../../assets/sketchfab/gundam-the-origin/gundam-the-origin.glb)。
- [Red Zaku](https://sketchfab.com/3d-models/red-zaku-2c4bbfc7eddb4ae7b66ace25d8929863)，作者 [wintrez](https://sketchfab.com/wintrez)。[工作区 GLB](../../assets/sketchfab/red-zaku/red-zaku.glb)。

两份素材均按工作区来源记录采用 [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)。保留原文件，派生模型做了分件、缩放、重绑骨架、喷口标记与仿真动作映射。扎古轻量预览另做减面。原素材动作不参与训练。Three.js 和 Tabler Icons 的许可说明已嵌入离线页面。

