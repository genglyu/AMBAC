# AMBAC 空间与低重力机动实验

## 面向未知构型与载荷的自主学习型 AMBAC 姿态控制

**当前仿真构型**　[五机共用 URDF 与喷口清单](docs/installation.md)由已有测绘生成。高达、扎古、铁球、吉翁号、食人魔机动舱分别安装 10、4、10、17、6 个喷口。关节和装备会进一步限制点火。下列论文、视频和历史对照表采用各自记录的实验构型，不能直接用于判定当前五机的机动能力。

[中文会议论文 · 48 页](results/conference/AMBAC.pdf) · [技术附录 · 16 页](results/conference/supplement.pdf) · [视频与章节](docs/movies.md) · [离线试飞场说明](docs/orbit.md) · [研究交接](docs/conference.md)

机体在失去肢体、质量变化或推拉陌生物体时，先由观测辨识身体与负载，在模型中试算，再复核实际响应。见[练习、推拉与单臂转姿](docs/adaptive-learning.md)、[小模型与感知试飞](docs/orbit-survey.md)。

**论文历史构型**　五机各 26 方向的 30° 仿真，固定 18 秒并要求关节及轮速复位。[协同组](docs/economy.md)比锁定关节的喷口与反作用轮基准少用 72.54% 总冲量，同时限制电机正功及峰值功率后少用 45.30%。[另一组缩时试验](docs/turns.md)允许关节末姿改变，四秒内纯肢体、仅喷口、允许联合分别通过 77、82、129 项。均未验证实体机体。

**当前试飞**　[进入试飞场](results/conference/orbit.html) · [五机分轴对照与 CSV](results/conference/orbit-comparison.html) · [五机分屏实录](results/conference/orbit-comparison.mp4) · [离线包](results/conference/AMBAC-flight.zip) · [损失、功率与漂移](docs/orbit.md) · [验收摘要](results/twin/installed/flight.json)。当前机体不装动量轮。默认按停稳时间、姿态偏离、关节正功和等效推进剂比较允许协同的候选。30° 标准组中，综合与 Shift 各 130/130 项停稳，平均 3.216 和 3.143 秒。实际摆肢与喷射重叠 42、55 项。只用喷口 28/130 项停稳。新关节姿势可以保留。

[改变损失权重](results/conference/orbit-comparison.html#view=weights&vehicle=zeong&axis=18&weights=15,10,15,60&compare=thrift,mixed-normal)可给八组已有轨迹重评分，再把权重带入试飞场重飞。[六组共 750 项](docs/orbit.md#六组请求中按住-shift-能快多少)的平均停稳时间为 6.811 / 6.733 秒，等效耗剂为 7.353 / 9.263 kg。

[实际联合动作](docs/orbit.md#真正同时摆肢与喷射时收益来自哪里)与只用喷口共同停稳的 94 项中，联合动作全部更快，67 项节剂。其中 92 项来自吉翁号。[大转角练习](docs/orbit.md#大角度转姿与练习对照)从摆肢试飞提取关节路径作为新初值。加入练习轨迹后，90° 组的综合模式平均由 14.949 降至 11.046 秒。[75° 新轴](results/conference/orbit-comparison.html#group=novel&vehicle=zaku&compare=mixed-normal,prior-normal&metric=settled_s)由 13.193 降至 11.195 秒，仍有 36/120 项变慢。

打开[扎古横滚](results/conference/orbit.html#vehicle=zaku&axis=1,0,0)，Y 做转姿对照，Shift + Y 只按预计速度选解，B 关闭所有喷口。按镜头方向移动，按住左键稳停，右键环视，F 收姿，C 返回标记点，T 换装，G 松盾或长按后抛。另有[换装实录](results/conference/zaku-exchange.mp4)。研究视频在 `results/conference/AMBAC.mp4` 和 `AMBAC-short.mp4`。大型成品与原始记录留在本机。仓库提供论文、代码、字幕与精简数据。

[早期结构讨论稿](docs/AMBAC-structure.md) · [原五机同目标转姿对照图](docs/fleet-turn.svg)

[五机转姿图谱与早期基线](results/conference/atlas.html) · [逐方向读数](results/conference/atlas.csv)　下载 HTML 后可离线调节时限、切换策略并查看各方向的耗剂和正功。限时 4 秒，130 项任务中纯肢体覆盖 73 项，固定增益协同覆盖 33 项，仅喷口覆盖 44 项，逐项择快共 116 项。放宽到 5.80 秒，择快覆盖这 130 项。时间只计算动作，不含求解与另验的 2 秒滑行。缩时与统一 18 秒两组数据分列，未找到可行解的格子保留原因。

## 织翎控制系统

[按时完成的学习排序](docs/optical.md#直接预测能否按时完成)在 600 个独立单臂仿真任务中，把 18 秒内完成数从 116 增至 134，最终通过数同为 508。变化集中在铁球。模型只调整起点顺序，完整保留推演、状态反馈和停稳验收。

[途中推演的配对计时](docs/optical.md#途中推演用时)复用 933 场原始传感器记录。筛选距离梯度保持 1,175,085 拍指令一致，3,604 次推演中超过 40 毫秒的从 437 次降至 109 次，仍不能保证实时性。

[单臂动作的学习排序](docs/optical.md#小模型先试哪种形状)在 240 个新任务里保持 201 个通过。首次即找到方案的任务增加 21 个，18 秒内完成的却从 40 个降至 36 个。默认仍按目标轴夹角排序。

[复用同一次决策内的推演](docs/optical.md#只在同一次决策里复用推演)在抽取的 90 项中保持所有指令和判断一致。78 对共同通过的任务，5 ms 批次从读数到建议的耗时中位数由 2.29 秒降至 1.82 秒。

[推演中的拍间检查](docs/optical.md#在两次反馈之间检查)阻止了两次把前臂带入机身的修正。复算原例时，指令两端还有 23.15 和 21.21 mm 间隙，拍内却有 4.42 mm 重叠。另抽的 240 个带载任务修复一例，仍有 15 个未知。离散检查无法保证连续无碰撞。

[相邻动作的再搜索](docs/optical.md#从另一种动作开始)只改关节路径的起点猜测，保留目标轴。另抽的 240 个单臂任务中，可验收动作从 167 增到 202。原有通过项的指令保持一致。新增 35 个解都超过 18 秒。

[在转身途中复估质量并提前修正](docs/optical.md#提前分摊末端误差)用已观测的整段运动校正推演副本，把角差分摊到剩余动作。三台单臂机体的 240 个新球面目标中，双步长通过数从 138 增到 151，按时数从 34 增到 40。另有刚性载荷反例，角差缩小但拍间发生擦碰。

[从传感器估计到五机 30° 重规划](docs/optical.md)把试探、单臂练习、变速路径和逐拍反馈接到同一条链。在 120 个球面随机目标和未知损失或负载的组合中，局部短时反馈通过 28 个，按估计修正路径后通过 85 个，加入单臂练习后通过 95 个。后两种在 18 秒内均通过 66 个。碰撞、无可用建议和按时完成分别记录。

[五机连续关节路径与变速转姿](docs/spline.md)在原 30° 复合目标上把 18 秒内完成的纯肢体候选从三机扩展到五机。[各试 26 个方向](docs/coverage.md)时，130 个任务中首次有 104 个通过、97 个按时。用其他方向的动作作初值、增加控制点等共追加 282 次尝试，130 个任务都找到停稳解，108 个按时。仅喷口按 18 秒执行全部通过。按开发目标固定协同增益后，116 个任务也通过了 18 秒复算，其中 93 个比仅喷口省推进剂，另做短时比较有 51 个比仅喷口快。另列功率、行程余量、等时正功与喷口协同的对照。

[所有关节必须复位](docs/closure.md)时，同一 30° 目标的纯肢体动作有四台能在 18 秒内完成。吉翁号用时 25.92 秒，严格 18 秒的请求被拒绝。重复闭合动作、全程连续积分，五机完成了[90° 转姿](examples/weftlark/turn_90.json)，高达和扎古还分别以 14.88、15.84 秒完成了[180° 转姿](examples/weftlark/turn_180.json)。

[保持总质量，改变前臂配重](docs/distribution.md)时，20 组改变配重的模型中有 19 组沿原路径停错方向，另 1 组超限。用设计参数重解后，20 组都能停稳，18 组在时限内。对照试验保留相同几何和关节额定值。

[三个小模型与冻结参数](docs/adviser.md)以试探和空间观测为输入，先提出解法，再由物理推演复核。独立抽取的 1,000 个高达小角度任务中，生成器完成 999 场，六选一完成 998 场。998 对共同通过的任务中，生成器平均正功下降 2.73%，峰值力矩占比相对上升 3.90%。边界复验显示一组缺臂拖拽对传感器噪声很敏感。

[变速试探](docs/adviser.md#弹性和阻尼难以分开时)在距离和速度同时变化时帮助区分刚度与阻尼。新增 480 场径向运动和 240 场弱阻尼推拉均通过。静止和横向运动组为 239/240，加入小模型后为 238/240。配置选项、边界复验与额外机械功分别记录。

[未知缺损、拖拽与推触](docs/adaptive.md)通过六拍试探和独立推演调整关节分配。任务文件不含缺损标签或物体参数。80 个新工况中，沿用标称参数完成 42 场，两种自适应方式各完成 80 场。练习记忆将总推演次数从 480 降到 120，仍需对新观测复核。仅限文中定义的零重力仿真。

对[起初静止的物体](examples/weftlark/rest.scene.json)，先观察两拍再决定后续试探方向。推拉时用机体和物体的光学轨迹继续校正质量与接触力。[复算和对照](docs/adaptive.md#推拉过程中继续辨识)包括横向运动、观测噪声、初始估计偏差和试探的额外机械功。[未知阻尼试验](docs/adaptive.md#推拉力随相对速度变化)还用推拉力随相对速度的变化区分弹性与阻尼。

[选择试探动作](docs/adaptive.md#按观测选择试探动作)用前 80 毫秒的距离变化和加速度估计速度余量，必要时比较五种零冲量动作。独立的一组 96 个物体与任务参数中，十倍噪声的 1,152 场推拉仿真均通过。

[补充观测与改判阻尼](docs/adaptive.md#延长观测与改判阻尼)在刚度或质量精度不足时多观察 80 或 160 毫秒。拖拽过程中会用后续受力读数复核速度相关的阻力。可复现[需要延长观察的任务](examples/weftlark/longer.json)和[中途发现弱阻尼的任务](examples/weftlark/weak-damping.json)。

[同时检查刚度和阻尼](docs/adaptive.md#同时检查刚度和阻尼)在 14 批共 17,088 场配对推拉仿真中完成 17,074 场，14 场证据不足。含多种初态、测量噪声和重复步长。[六进程并行推演](docs/adaptive.md#并行推演的耗时与复核)保留 322 对试验的逐拍指令。使用练习记忆时，160 次首次建议中仍有 2 次计算超过 40 毫秒。

[执行中重新推演](docs/adaptive.md#执行中重新推演)允许在新证据足够时替换当前策略。原批次因质量或目标间距修正过大而中止的 19 场都通过了复验，继续使用原来的委托期限和验收条件。

[决策计时](docs/adaptive.md#求助后的决策耗时)在两轮各 160 对试验中复核了策略和逐拍指令。加速后中位数约 29 ms，每轮仍有 31 次超过 40 ms。仿真时钟在解算期间暂停。

[只凭读数重建动作](docs/adaptive.md#只凭读数重建动作)可离线复算从试探到控制结束的完整决策。3,059 场完整记录中的 150,992 拍力矩均逐元素相同，另有 3 场缺少完整读数。

[自定义航线与本地试飞](docs/weftlark.md#自定义航线)支持一次转姿、连续停稳、飞行中喷口转向以及转移后调姿。七组对照保留原航线判据，逐拍检查所选方案，所有滑行窗口分别验收。

[执行流程、接收器配置和验证记录](docs/weftlark.md) · [状态控制入口](ambac/twin/controller.py) · [铁球消旋消漂输入](examples/weftlark/ball_recovery.json)

状态求解器先比较候选，再用织翎协议 0.2 和 Scope 1 逐拍授权所选技能。命令行执行需要织翎接收器，单独推演可用 `--plan-only`。五机 147 组恢复仿真均通过，原步长 2,559 个轨迹数组与改造前逐元素一致。原始请求、仿真回执和任务验收分开留存。尚未接入实体设备。

## 地球重力下的双足连续动作试验

[跑步、跳跃和加速组合](docs/locomotion.md)根据足底载荷确认支撑，跟踪姿态和质心速度，预估落地横移。两台空载机体在 24 组腾空侧推中，原全身反馈完成 14 场，加入落脚修正后完成 24 场。连续双跳、带载与大扰动分别统计。

[传感器闭环](docs/locomotion.md#从传感器维持平衡)用加速度计、陀螺仪、关节、足底和有延迟的空间观测维持平衡。加 `--sensors examples/weftlark/balance.json` 启用。24 场新扰动全部完成。带载迁移曾有两场髋关节越界，增加[落地后摆脚反馈](docs/locomotion.md#落地后再迈一步)后，两场复验和 16 场新侧推均通过。只凭请求和传感器记录即可复算下发前的力矩。

双足控制在每次施加力矩前取得织翎授权，终点按运动交接验收。[无装备、带载和关闭指向反馈的 22 场对照](docs/weftlark.md#地面控制)中，418 个数组与原控制器逐元素一致。

[持械四组同步对照](results/motion/armed/AMBAC-compare.mp4) · [逐机跟拍](results/motion/armed/AMBAC-armed.mp4) · [武器指向、肩托载荷与质心变化](results/motion/armed/README.md)

高达携左前臂盾牌，扎古保留原装肩甲。两机分别持枪和肩扛火箭筒，使用同一条跑道。四组均有关闭指向反馈的独立复算。

### 无装备基线

[高达与扎古连续跟拍，27 秒](results/motion/AMBAC-motion.mp4) · [固定机位越障对照，5.2 秒](results/motion/AMBAC-hurdle.mp4) · [动作分解、载荷与复算](results/motion/README.md)

两机以 10 m/s 跑入，单脚起跳越过 3 米高障碍，落地接步后加速到 16 m/s。试验采用高出力关节，关闭推进器。两段原速样片保存在本机，数据和拍摄脚本可单独复用。下方的原报告与长片尚未纳入这组新动作。

## 五机研究总览

[研究索引与复核命令](results/film/README.md) · [34 页中文报告](results/film/report.pdf) · [单文件网页版](results/film/report.html) · [本地成片](results/film/AMBAC.mp4) · [外挂字幕](results/film/AMBAC.srt) · [剪辑工程](results/film/edit/AMBAC.mlt)

影片长 26 分 09 秒。第 4 章比较五种机体的转姿与全向加速度，第 9 章分析双足蹬地、空中调姿、喷口辅助减速和着陆，第 10、11 章讨论有线回收与装备变化。总报告统一采用假设比冲 2,000 秒，早期专项记录保留各自原始口径。成片和工程分轨保留在本机。

此私有仓库备份源代码、轻量训练权重、测试和用户提供的[五机与装备](assets/test-MS-models)。23 个解压文件包括五机外观、骨架、动作、高达与扎古的武器，以及[高达盾牌](assets/test-MS-models/equipment/RX-78-2-shield.glb)。盾牌文件加了 `-shield` 后缀，内容未改。旧外观模型、预载页、早期报告和完整轨迹留在本机。

从仓库根目录执行 `sha256sum -c assets/test-MS-models.sha256` 可核对输入。配好 `requirements-twin.txt` 后，运行 `python -m ambac.twin.ms_scan assets/test-MS-models --check` 复核五机标定。

## RX-78-2 甩盾、小回转与推进中取刀

[21 页中文报告](results/twin/profiles/ms/armed/report.pdf) · [离线阅读版](results/twin/profiles/ms/armed/report.html) · [试验条件、数据与复算命令](results/twin/profiles/ms/armed/README.md) · [不含外观的交互回放](results/twin/profiles/ms/index.html#craft=rx78&view=rush&case=powered&camera=hull&t=6.68)

从仓库运行 `python -m ambac.twin.ms_view --preload-only`，用浏览器打开[前臂解锁](.local-study/registered/index.html#craft=rx78&view=armed&case=rifle&action=throw&camera=latch&t=7.6)、[斜后甩盾](.local-study/registered/index.html#craft=rx78&view=rush&case=oblique&turn=1.6&camera=both&t=0.56)、[左肩握柄](.local-study/registered/index.html#craft=rx78&view=rush&case=powered&camera=rack&t=4.24)、[推进中抽刀](.local-study/registered/index.html#craft=rx78&view=rush&case=powered&camera=hull&t=6.68)或[先取刀再加速](.local-study/registered/index.html#craft=rx78&view=rush&case=draw&camera=hull&t=6.68)。查看器支持外观、力学模型和叠加显示。

- 盾装在左前臂，右手始终持步枪。预先握刀时，19 条通过检查的轨迹里，斜后甩盾最快，用 6.864 秒通过 60 米，领先保盾 0.126 秒。计入关节正功、时间和推进剂并采用默认等权设置时，轻侧甩得分最好。
- 从背包取刀时，左手握柄后启动背包双口与足底四口，边抽边冲将 60 米用时从 12.387 秒缩至 8.401 秒，多用 26.35 千克等效推进剂与 130.2 千焦关节正功。原并行方案在 30 米处刀臂还未配平。各轨迹均从预摆前计时，过线后继续飞行。
- [近距配平](.local-study/registered/index.html#craft=rx78&view=rush&case=quick&camera=hull&gate=30&ready=1&t=7.236)保留握柄时点火的时序，调整前摆速度曲线。7.12 秒配平，7.237 秒过 30 米，比先取刀再点火快 3.94 秒。

## 吉翁号机动回收，及高达、扎古持械后的配平与恢复

[21 页中文报告](results/twin/profiles/ms/turn/report.pdf) · [单文件阅读版](results/twin/profiles/ms/turn/report.html) · [输入参数、判据和复算命令](results/twin/profiles/ms/turn/README.md) · [数值实验包](AMBAC-state-solver.zip) · [校验值](AMBAC-state-solver.zip.sha256)

在这台电脑上可以直接打开[吉翁号机动回收](.local-study/registered/index.html#craft=zeong&view=turn&case=turn&t=22.2)、[跟随母机](.local-study/registered/index.html#craft=zeong&view=turn&case=turn&camera=follow&t=20.2)、[左手捕获](.local-study/registered/index.html#craft=zeong&view=turn&case=turn&camera=l&t=53.28)、[放出后临时改向](.local-study/registered/index.html#craft=zeong&view=turn&case=redirect&t=32)、[高达持光束步枪](.local-study/registered/index.html#craft=rx78&view=gear&case=rifle&t=3)或[扎古持火箭筒](.local-study/registered/index.html#craft=zaku&view=gear&case=launcher&t=3)。[不含外观的离线版](results/twin/profiles/ms/index.html#craft=zeong&view=turn&case=turn&t=22.2)也能查看独立轨迹、当前缆线和关节配平。

- 两手沿相差 46.38° 的方向飞出，母机质心航迹长 67.66 米。速度方向改变 91.01°，机身转姿 45.18°。左右手先后在 53.28、56.36 秒进入导向套，62.68 秒完成锁合，母机仍以 1.30 m/s 平移并以 0.84°/s 转动。
- 两缆在母机坐标中分区，触及另一半区、导缆角过大或有异常松弛会被拦截。基准最小净距下界 12.06 米。[分布质量复核](results/twin/profiles/ms/turn/flex/summary.csv)使用飞行记录驱动端点，不能验证松缆打结或缠绕后的脱困。
- 在双手共同驻留时接受新指令，母机与双手一起更新后续轨迹。临时改变手部喷口预偏后通过了 [18 组调参目标](results/twin/profiles/ms/turn/retune/summary.csv)与 [32 个独立方向](results/twin/profiles/ms/turn/heading/summary.csv)。[轻微擦流复核](results/twin/profiles/ms/turn/edge/summary.csv)另外保留严格避让的结果。
- [收缆改向](.local-study/registered/index.html#craft=zeong&view=turn&case=inbound&metric=drive&t=26.8) · [左放右收](.local-study/registered/index.html#craft=zeong&view=turn&case=reserve&metric=drive&t=39.52) · [双手再展开](.local-study/registered/index.html#craft=zeong&view=turn&case=via&metric=bend&t=38.8) · [U15 的 20 秒变向](.local-study/registered/index.html#craft=zeong&view=turn&case=margin&metric=drive&t=38.8)。在 30.80 秒接入大幅改向后，左侧再放 1.31 米时右侧继续收缆，两手于 72.52 秒锁合。另有[同一时间表的路径对照](results/twin/profiles/ms/turn/via/summary.csv)和[有风险指令的回退](results/twin/profiles/ms/turn/via/guard/summary.csv)。
- 在 30.80 秒改向、用 20 秒转到新速度的同一批 32 个目标中，[直接收回](results/twin/profiles/ms/turn/via/direct/summary.csv)都能捕获，但 32 组均有持续喷流遮挡。[双手二次展开](results/twin/profiles/ms/turn/via/margin/summary.csv)使这 32 组全部通过，平均多用约 3.64 千克推进剂。与另两批方向合计 96 组，只有最后 32 组在确定策略后首次验证。
- 这次使用 `test-MS-models.zip` 中新增的两个装备集合。六件刚性装备可通过 `state.right_hand` 传给求解器。链锤只做几何测量。[同姿态配平](results/twin/profiles/ms/gear/summary.csv)和[抬臂途中受冲击](results/twin/profiles/ms/gear/recovery/summary.csv)各自记录了载荷假设。前两轮的空手及简化盾牌对照保留原始条件。

## 肩甲联动、短时擦流与有线手回收

[22 页中文增补报告](results/twin/profiles/ms/tether/report.pdf) · [离线阅读版](results/twin/profiles/ms/tether/report.html) · [方法、输入与复算](results/twin/profiles/ms/tether/README.md) · [数值实验包](AMBAC-state-solver.zip) · [校验值](AMBAC-state-solver.zip.sha256)

本地预载回放可直接核对外观和力学模型。打开[高达举盾](.local-study/registered/index.html#craft=rx78&view=guard&case=ambac&t=4)、[肩甲只随共同两轴](.local-study/registered/index.html#craft=rx78&view=guard&case=branch&t=4)、[扎古左背包擦过左足](.local-study/registered/index.html#craft=zaku&view=trim&case=brief&t=0.56)或[吉翁号放出双手](.local-study/registered/index.html#craft=zeong&view=tether&case=dual&t=17.2)。[不带外观的离线版](results/twin/profiles/ms/index.html#craft=zeong&view=tether&case=cruise_far_1700)也能调节时间、耗剂、正功三项权重和对接余量，回放通过验收的候选方案。

- 高达两肩各两口随肩甲改变位置与反力方向。四秒举盾试验用右臂和腿配平，左肩从 1.17 秒起连续无遮挡。若肩甲不随上臂轴向扭转，则为 1.21 秒。盾为 3 吨矩形载荷。
- 五机共 25 对制动任务分别采用严格避让和允许短时外缘擦流的策略。扎古一次反向制动中，网格复核发现约 45 至 50 毫秒擦流。另做截面遮挡及反冲复算。额度是实验假设，未作热安全校核。
- 吉翁号双手各前出 24 米、侧移 1 米后回收，基准记录从离销到锁合共 56.40 秒，母机最大偏角 0.169°。六组常用喷口故障单独复验，故障状态带入下一次转姿。

## 首轮五机换装复验与失稳恢复

[16 页研究报告](results/twin/profiles/ms/report.pdf) · [本地预载五机](.local-study/registered/index.html#craft=zeong&view=ready) · [吉翁号离销与减旋](.local-study/registered/index.html#craft=zeong&view=hand&assembly=free_lr_power) · [无网格回放](results/twin/profiles/ms/index.html) · [数据与复算](results/twin/profiles/ms/README.md) · [状态输入与自碰撞](results/twin/profiles/recovery/README.md)

首轮试验使用 `test-MS-models.zip` 重新校准五机。在吉翁号两侧肘销上装回前臂、手指和八个矩形口，并分别模拟离销、母机恢复与两手的独立推力。原始网格和私有装配文件仅用于本地核对。以下各节保留此前标定和布局作为对照。

## 按机设比例比较五台机体

[五机参数工作簿](results/twin/profiles/AMBAC-five.xlsx)　·　[本地五机等比例正投影](assets/public-models/index.html#compare)　·　[五机交互报告与 379 条回放](results/twin/profiles.html)　·　[标定报告 PDF](results/twin/AMBAC-profiles.pdf)　·　[完整报告](results/twin/AMBAC-twin.pdf#page=34)

![同一米尺上的五机外观](assets/public-models/preview.png)

| 机体 | 设定标尺 | 本地静态外观 | 独立刚体 |
| --- | --- | --- | --- |
| RX-78-02 THE ORIGIN | [头顶高 18.0 m](https://manual.bandai-hobby.net/pdf/89.pdf#page=1) | [头盔与足底](assets/public-models/index.html#rx78) | [URDF](results/twin/profiles/rx78/rx78.urdf) |
| MS-06S 夏亚专用扎古 II | [头顶高 17.5 m](https://manual.bandai-hobby.net/pdf/815.pdf#page=2) | [天线与举枪另计](assets/public-models/index.html#zaku) | [URDF](results/twin/profiles/zaku/zaku.urdf) |
| RB-79 铁球 | [全高 12.8 m](https://manual.bandai-hobby.net/pdf/424.pdf#page=1) | [线稿展钳与原收钳](assets/public-models/index.html#ball) | [URDF](results/twin/profiles/ball/ball.urdf) |
| MSN-02 无腿吉翁号 | [全高 17.3 m](https://manual.bandai-hobby.net/pdf/222.pdf#page=2) | [裙底七喷口](assets/public-models/index.html#zeong) | [URDF](results/twin/profiles/zeong/zeong.urdf) |
| MP-02A 食人魔 | [长宽高 11.6 × 14.7 × 7.8 m](https://bandai-a.akamaihd.net/bc/img/model/b/1000091948_10.jpg) | [收臂双鼓与展臂刚体](assets/public-models/index.html#oggo) | [收臂](results/twin/profiles/oggo/oggo.urdf) · [展臂](results/twin/profiles/variants/oggo_deployed/oggo.urdf) |

万代刊载的标尺、线稿比例估计、实物网格测量与控制器假设分别记录。只用简化刚体计算动力学。RX 质量与推力预算借用经典型，食人魔把包装尺寸解释为收臂包络。[外观来源和本地改动](assets/public-models/README.md)与[五机标定方法](results/twin/profiles/README.md)列出限制。

- 直接取数可用[尺寸表](results/twin/profiles/dimensions.csv)、[关节与喷口坐标](results/twin/profiles/coordinates.csv)、[机设来源](results/twin/profiles/catalog.json)及[全向加速度](results/twin/mobility.html#rx78_design_nominal_500)。
- [复合转 30° 后留姿](results/twin/profiles.html#play/rx78/slew/blocks/rx78_slew_combined_open)、[三轴掉头](results/twin/profiles.html#play/zeong/slew/blocks/zeong_slew_half_rcs)、[后退 60 m 再转向](results/twin/profiles.html#play/rx78/depart/blocks)可切换六个起始构型。另见[三台无腿机体专题](results/twin/forms.html)。
- [纯力学包](AMBAC-twin-core.zip)与[完整实验包](AMBAC-twin.zip)均含独立力学模型和五机数据。三份外部网格与内嵌网格的本地页不进入压缩包。

## 后仰拉开距离，再转向推进

[三机同步视频](results/twin/comparison.mp4)　·　[交互回放](results/twin/operations.html#arc)　·　[技术报告](results/twin/AMBAC-twin.pdf#page=19)　·　[试验方法和数据](results/twin/operations/README.md)

先屈膝后仰，用背部和腿部喷口建立后退速度。拉开距离后让机身滚转，同时把推力转到目标航向的外侧，抵消先前积累的横向速度。最后让推力与新速度对齐，关机后保持姿态匀速滑行。质心的转向依靠外冲量，关节运动用于调整姿态和推力线。

| 想看的动作 | 可直接复核的记录 |
| --- | --- |
| [选择转向时机](results/twin/operations.html#fire_088) | 打开“动作对照”，拖动距离门槛。在同为 22.8 秒的 61 条轨迹中，要求先退至少 60 m 时，末速最高的一条在 8.92 s 退至 61.21 m 后开始转向，以 111.23 m/s 离场 |
| [RX](results/twin/operations.html#rx_gate) · [原生扎古](results/twin/operations.html#zaku_gate) · [改装扎古](results/twin/operations.html#kit_gate) | 统一在 11.2 s 后退 60 m，速率 24 m/s。后仰角分别为 116°、167°、162.5°，25.2 s 的末速分别为 110.30、110.57、112.46 m/s |
| [背包储箱](results/twin/operations.html#pack_replay) · [动态配平](results/twin/operations.html#pack_adapt) | 从相同的 60 t 初始质量开始，逐步扣除推进剂。原时序关机时仍转动 21.50°/s，重新配平后断控两秒姿态偏差约 0.00031° |
| [定距停稳](results/twin/operations.html#flip_60) · [低重力跳跃](results/twin/operations.html#left) | 后退 60 m 并回到站姿，直立和翻转分别需 30.04 与 19.92 s。低重力试验测得腾空 2.522 s，零喷口转向 10.001° |
| [护胸与抛盾](results/twin/equipment.html#guard) · [侧甩](results/twin/equipment.html#sidestep) | 弯肘并旋转前臂让出肩喷口。3 t 盾侧向抛出 4.1 m/s，61.5 t 余机反向获得 0.20 m/s |
| [全向机动性](results/twin/mobility.html) · [无腿结构](results/twin/mobility/README.md) | 对照 128 组加速度球面、42 次整圈飞行和三种非人形简化机构 |

视频还可分看[脱离与低重力](results/twin/operations.mp4)、[双机变向](results/twin/flight.mp4)和[持握与抛盾](results/twin/equipment.mp4)。外观与数值模型独立。各项质量、供给、关节出力和储箱布局均有假设，具体数值仅适用于对应实验。

## 双机喷口布局与长距离变向

[交互回放](results/twin/index.html)　·　[一分钟视频](results/twin/flight.mp4)　·　[39 页报告](results/twin/AMBAC-twin.pdf)　·　[模型、数据与复现](results/twin/README.md)　·　[纯力学包](AMBAC-twin-core.zip)　·　[完整项目包](AMBAC-twin.zip)

本轮把工作区内的 RX-78-02 和红扎古 II 分别绑定骨架，外观用于渲染和喷口位置参考。两者共用独立的 18 米、60 吨、20 轴多刚体模型。切换到“刚体”可查看动力学计算中的几何和喷口。下方早期实验是不同的模型，数值分开比较。

| 直接打开 | 可观察的现象 |
| --- | --- |
| [RX 背推与足底](results/twin/index.html#rx78_range) · [扎古背推与小腿](results/twin/index.html#zaku_range) | 固定喷口轴随肢体运动，连续变向航程 84 m，净位移 63.15 m。独立规划分别用时 36.64 s 和 27.60 s |
| [同轨同姿](results/twin/index.html#rx78_common) · [足底改装](results/twin/index.html#kit_common) | 统一推进额度和关节指令后，三种布局均用时 38.24 s。腿部质量变化可使原生布局的耗剂排序反转 |
| [定向展开与复位](results/twin/index.html#rx78_omni_deploy) · [抵达后零耗剂转向](results/twin/index.html#zaku_arrival) | 途中调整作用线，或在关喷口后追加 22.16° 三轴转向。最后均断控检查 2 s |
| [纯 AMBAC 掉头](results/twin/index.html#rx78_flip) · [节能回环](results/twin/index.html#rx78_flip_eco) | 同样偏航 180° 并回到准备姿势，15.36 s 和 37.44 s 两个方案分别做正功 9.394 MJ 和 1.146 MJ |

安装 `requirements-twin.txt` 后，在本仓库运行 `./start.sh --twin`，点击“新试飞”，即可选机体、航线、末端朝向和损失权重并直接仿真。也可以运行 `python -m ambac.twin --vehicle zaku --length 76 --goal 17 -21 33` 规划并验证一条新航线。命令行加 `--html` 会通过 Node.js 生成单独的离线回放，首次构建需要 `npm ci`。模型、飞行和渲染的依赖在[双机说明](results/twin/README.md)中分别列出。

## 早期关节与载荷实验

**从静止出发，只靠四肢就能转到新的三维朝向并停住。** 在 60 吨自由漂浮刚体仿真里，偏航 17°、俯仰 −21°、滚转 33° 的组合目标，纯肢体方案用时 2.37 秒，关节机械正功 314 kJ，推进剂为零。双肘双膝锁住后，同一目标用时 4.84 秒。朝向、关节构型和质心速度分别验收。

## 先看 16 轴与 20 轴实验

顶层 `ambac turn`、`route` 与 `origin` 的新执行需要织翎 0.2 接收器。[12 轴和 16 轴控制、连续交接与复核记录](docs/weftlark.md#早期-12-轴与-16-轴转姿)说明了时钟、停稳采样及保存方式。已有报告和轨迹仍可直接阅读。

[打开交互实验室](results/origin/index.html)　·　[综合回放](results/origin/AMBAC-flight.mp4)　·　[全向机动](results/origin/AMBAC-omni.mp4)　·　[掉头制动](results/origin/AMBAC-reversal.mp4)　·　[技术报告 PDF](results/origin/AMBAC-flight.pdf)　·　[HTML 版](results/origin/report.html)　·　[模型说明与复现命令](results/origin/README.md)

| 想检验的问题 | 在实验室内选择 | 可复核结果 |
| --- | --- | --- |
| 肩部侧喷如何实现定姿横移 | [全向机动](results/origin/index.html#omni/omni_sweep) | 左臂盾原本会遮挡左肩。屈左肘并用肩、髋和膝配合，右移 20 cm 停稳用时从 9.95 秒降至 5.35 秒 |
| 全向待机用什么姿势 | [姿势选择与控制](results/origin/omni/README.md) | 11 种姿势、5 种阀组状态。联合待机在静止时可同时提供任意方向 1.11 kN 推力和任意轴 5 kN·m 力矩 |
| 连续换向时肩喷能省多少 | [空间曲线](results/origin/index.html#omni/omni_curve) | 同一轨迹、同一速度指令，快速展开省 53.1%，联合待机省 1.4%。[11 种姿势共 77 组](results/origin/omni/curves.csv) |
| 掉头后怎样刹车 | [两圈回环](results/origin/index.html#omni/omni_reverse) | 向右移动 20 cm，滑行中偏航 180°。起步、制动均开左肩及相同辅助阀。另测 [140 个目标组合](results/origin/omni/rotations.csv)均通过断控检查 |
| 一条手臂或腿能否独立调姿 | 三轴转向、单肢回环 | 标称模型在准备姿势附近的[全向可达性推导](results/origin/mobility/proof.md)和 [68 个单肢动作](results/origin/limb/summary.csv)通过复核。其余 13 轴需要承受保持力矩 |
| 肢体要不要回到准备姿势 | 三轴转向、连续机动 | [64 条第二段动作](results/origin/branches.csv)全部停稳。预留 20% 关节行程时，两段最慢共 5.82 秒 |
| 已经在转，收到新目标怎么办 | 中途改向 | [120 个指令组合](results/origin/retarget/verified.csv)均有零耗剂解，59 个按原计划停稳，100 个比完成原动作再转更快 |
| 控制器不知道真实载荷时怎么办 | 载荷反馈 | [25 Hz 闭环](results/origin/tracking/audit.json)在 80 ms 测量延迟、40 ms 计算周期、无测量噪声的 86 组动作中均达标。以每轴 0.005° 噪声另测，合并五次预测后只有 1/54 组达到 0.001° |
| 两脚和背包同向是否更快 | 同向推进 | [增速 5 m/s 对照](results/origin/boost/summary.csv)中，近乎平行比严格平行全开提前约 0.78 秒完成，计入摆姿时间 |
| 如何从静止出发，换向再制动 | 三维航线 | [随耗剂更新质量与惯量](results/origin/course/tank/adapt.json)，三次点火和四段肢体机动共 28.74 秒，耗剂 472.88 kg |
| 一次性抛盾能否卸掉自旋 | 一次性抛盾 | [3 吨外载分离](results/origin/release/summary.csv)可带走已有角动量，余机停转后仍以 0.0687 m/s 漂移 |

在本项目目录运行 `./start.sh --lab` 可在网页上规划新目标、途中改向、质心位移和三轴终点姿态。直接打开 HTML 可离线查看 384 个回放和导出 CSV。仿真使用自由基座、简化碰撞包络和假定的质量分布及驱动上限。单肢全向可达性结论要求从准备姿势静止出发，不限制用时。带载、带噪声、限时和受损状态仍需分别检验。数据中的秒数是仿真时间，离线动作搜索不计入其中。

系统初始总角动量非零、所有部件保持连接时，要让每个部件都停止转动，需要外界提供净角冲量。若允许外载分离，则外载可以带走角动量。内部动作本身无法改变整个封闭系统的质心速度。

## 复现一次掉头制动

```sh
source .venv/bin/activate
OPENBLAS_NUM_THREADS=1 python -m ambac.omni --pose rapid --warm --offset 0 -.2 0 --goal 180 0 0 --html
```

输出在 `results/custom/omni/`。加 `--after` 可对照先制动再转向，加 `--servo` 可对照用喷口同步跟踪平移和转向。两项互斥。上面三种方案都从已经摆好的快速展开姿势出发。删去 `--warm` 将摆姿时间和关节做功一并计入。肩部实验采用固定质量、总供给 4 kN、主推及足底停用的 O-20，参数与三维航线实验不同。详见[完整说明](results/origin/omni/README.md)。

## 早期基准与其他机构

以下是独立的 H–12 基准、机械臂和反作用轮实验。H–12 默认采用动作后完全复位的约束。它的关节布局、喷口配置与上面的 16 轴和 20 轴试验不同。姿态和运动由 MuJoCo 正向积分产生。训练没有使用动画、游戏或动捕数据。

| 入口 | 用途 |
| --- | --- |
| [三轴对照视频](results/AMBAC-3D.mp4) | 90 秒，比较三轴联动、屈肢与复位、锁住肘膝、损失权重、两种喷口及倒置 |
| [交互回放](index.html) | 52 个实验。选择机体，拖动相机和时间轴，查看三轴角速度、肘膝曲线、功率与角动量 |
| [全向转动地图](results/directions/index.html) | 保持转角为 90°，切换 266 根带符号的旋转轴、三种控制方式与指标 |
| [四段连续转向](results/route/index.html) | 播放后自动走完倾斜、垂直、倒置、回正。相邻两段使用同一个物理状态 |
| [途中改向](results/divert/index.html) | 关节与机体都在运动时更换目标，保持原定肢体动作，重算喷口 |
| [负载偏差与反馈修正](results/feedback/index.html) | 左前臂加重 10%，首次停转时还没有对准，观察后续微调 |
| [实验报告 PDF](results/AMBAC-report.pdf) · [HTML](results/report.html) | 曲线、动作快照、成本分解、适用条件与验证数据 |
| [单轴原理视频](results/AMBAC.mp4) | 48 秒，包含人形机构、机械臂、反作用轮和高负荷实验 |

直接打开 HTML 即可离线回放。三维显示需要支持 WebGL 2、DecompressionStream 的现代浏览器。红色箭头对应当前机头，浅蓝色箭头对应目标。菱形标出机顶，因此绕机头轴滚转也能看出区别。按空格切换播放，方向键逐帧查看，Home 和 End 跳到起点和终点。视频按画面标注的倍率播放，结束后保持末帧。计量和验收使用原始状态记录。

## 在本机规划 H–12 目标

当前工作区已经有虚拟环境与训练好的权重。打开终端进入此目录后运行

```sh
./start.sh
```

浏览器会打开 [本机实验室](http://127.0.0.1:8765/)。点“规划机动”输入目标。展开高级设置可改变起始姿态、自旋、关节上限、固定喷口、锁住肘膝和搜索量。点击下方“全向转动地图”可选定方向，再把目标带回求解表单。服务只监听本机，可用 `./start.sh --port 8766` 改端口，Ctrl+C 关闭。网页端新结果保存在本次页面中，刷新会清除，可事先导出 CSV。离线文件的规划按钮会生成命令。

在新机器上，建议用本实验验证过的 CPython 3.14。已有权重可用 NumPy 推理，无需安装 PyTorch 即可求解。

```sh
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python -m ambac serve --open
```

命令行可直接导出全精度数据和带有新动作的独立回放。下列示例相互独立。

```sh
export OPENBLAS_NUM_THREADS=1

# 等权，允许自动选择纯肢体、仅喷口或协同
.venv/bin/python -m ambac turn --goal 17 -21 33

# 纯肢体，时间优先，默认动作结束四肢复位
.venv/bin/python -m ambac turn --goal 17 -21 33 --mode ambac --weights 0 0 1 --out results/custom/dry

# 时间优先，复现 10.887 秒的协同试验
.venv/bin/python -m ambac turn --goal 17 -21 33 --mode hybrid --weights 0 0 1 \
  --refine 64 --multistart --out results/custom/fast

# 非零起点、接近竖直的目标、六向固定喷口
.venv/bin/python -m ambac turn --start 30 21 84 --goal 161 -88 129 --fixed-axes --out results/custom/axes

# 带自旋的全向制动
.venv/bin/python -m ambac turn --omega 2 -1 3 --goal 17 -21 33 --mode hybrid --out results/custom/brake

# 单程屈肢后停稳
.venv/bin/python -m ambac turn --goal 23 -8 6 --mode ambac --weights 0 0 1 \
  --allow-bent --out results/custom/bent

# 在原动作的 30% 处切换三轴目标，保持剩余屈伸动作
.venv/bin/python -m ambac.divert --source vector --at .30 --goal -24 8 55 --out results/custom/divert

# 连续指向。第三个目标用标量在前的四元数表达滚转 180°
.venv/bin/python -m ambac route --to 17 -21 33 --to 53 90 42 --to 0 1 0 0 --to 0 0 0 \
  --out results/custom/route
```

- `--start`、`--goal`、`--to` 使用内禀 Z–Y–X 偏航、俯仰、滚转角（度），也可传四元数 `w x y z`。非零四元数自动归一化。机体 +X 指向机头，+Y 向左，+Z 向上，各轴遵循右手定则。正俯仰绕 +Y，可将 +X 转向 −Z。机体系角速度 `--omega` 顺序为 X、Y、Z，单位 °/s。
- `--mode auto|ambac|jets|hybrid` 是允许搜索的动作族。`--weights` 顺序为推进剂、关节正功、时间。`--lock-bends` 将两肘两膝维持在 0°。`--allow-bent` 放开末端构型约束，仍要求全身停转。连续模式要求每段复位。
- `--cap 100 --rate 90` 设单电机扭矩上限 100 kN·m、速度上限 90°/s。`--fixed-axes` 用六个固定方向替换每组理想矢量喷口。`--dwell 2` 设置断控观察秒数。
- `--refine 0` 快速筛选，普通单次求解默认 36 步，连续指向默认每段 12 步。`--multistart` 对静止出发的单周期协同动作多组初值分别做局部搜索，可能耗时数分钟。自旋时按候选形状和时长重新求解，不能使用静止出发的时间缩放。
- `--steps 2400` 为每周期 RK4 步数，取 20 的正整数倍使脉冲边缘对齐。过粗的步长会使验收失败。`--no-html` 可跳过回放导出。`turn` 默认写入 `results/custom/`，`route` 默认写入 `results/route/`。若要保留多次实验，请给每次运行设置独立的 `--out`。

## 用同一目标比较 H–12 动作

起点姿态为单位四元数，目标偏航 17°、俯仰 −21°、滚转 33°。相对转动的最短角为 **44.736°**。下表均要求全关节复位，使用同一台 60 吨机体、标准关节上限和 4 组各 1 kN 的喷口。除注明固定喷口外，采用理想矢量喷口。

| 方案 | 时间 s | 推进剂 kg | 正功 kJ | 记录名 |
| --- | ---: | ---: | ---: | --- |
| 纯肢体，保持肘膝伸直，时间优先 | 35.058 | 0 | 593.9 | `locked` |
| 纯肢体，肘膝参与，时间优先 | 15.975 | 0 | 932.9 | `dry` |
| 仅用喷口，时间优先 | 15.689 | 22.568 | 0.0 | `fixed` |
| 协同，单初值，时间优先 | 12.158 | 14.088 | 218.1 | `sprint` |
| 协同，多初值，时间优先 | 10.887 | 11.183 | 242.9 | `deep_fast` |
| 协同，单初值，三项等权 | 16.380 | 6.637 | 104.2 | `vector` |
| 协同，多初值，三项等权 | 15.753 | 4.929 | 135.3 | `deep` |
| 六向固定喷口协同，多初值，时间优先 | 13.363 | 11.950 | 170.9 | `axes_deep_fast` |
| 六向固定喷口协同，多初值，三项等权 | 16.900 | 7.830 | 113.4 | `axes_deep` |

纯肢体开放肘膝将时间缩短约 54%，代价是更高的关节正功。多初值快速协同的左右肘分别弯曲至 105.9° 和 90.3°，两膝分别达 88.7° 和 88.6°。该动作约 95.5% 的时间里，三轴角速度分量的绝对值均超过 0.05°/s。累计角路程约 107.7°，纯肢体 `dry` 则为 202.5°。若要求视线始终处在某个窄锥内，需要另加路径约束。

另一个目标 23°、−8°、6° 的纯肢体快速动作，允许屈肢停稳时为 2.282 秒、88.1 kJ，复位时为 8.304 秒、292.1 kJ。屈肢终点会占用后续运动的关节行程。独立求解的起点均为四肢伸直且相对机体静止。

## 损失函数和验收

先满足物理、姿态和停稳要求，再根据同一组权重比较可行动作。采用无量纲加权和

```text
J = w_m × m / (10 kg) + w_E × W⁺ / (250 kJ) + w_T × T / (10 s)
m  = ∫ Σₚ ||Fₚ|| dt / (Isp × g₀)
W⁺ = ∫ Σⱼ max(τⱼ q̇ⱼ, 0) dt
```

- **推进剂**按各喷口推力大小分别积分，正向和反向喷射都计入。比冲假定 220 s，标准重力加速度取 9.80665 m/s²，仅用于[比冲换算](https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/specific-impulse/)。动力学中重力为零。质量和惯量保持常数，推进剂为事后估计。
- **关节正功**逐个电机累计正的机械做功。负功不抵扣，电机效率、保持转矩的电耗、冷却、制动损耗和再生回收均未建模。因此关节不动时保持力矩可以非零而正功为零。正功不能直接作为电池消耗。
- **时间**截止到机体和全部关节停稳。末尾的断控验证不计入 J。中途因反馈而再次测量、观察和修正的时间计入反馈实验。时间权重须大于零，其余非负。10 kg、250 kJ、10 s 是便于比较的假定尺度，可在 [mission.py](ambac/mission.py) 更换。
- 从静止出发并保持同一条规范化轨迹，时长放大 k 倍，速度缩为 1/k，力和力矩缩为 1/k²，推进剂估计为原来的 1/k，正功约为 1/k²。程序先从关节速度、扭矩、喷口上限确定时长下限并留约 0.7% 余量，再一维求解该路径的 J。接近最优的候选会重新加密计算。若正向仿真失败则换下一个候选。限定动作族、时间剖面与迭代次数，结果没有全局最优保证。
- 网页中的“比较权重”只重算现有动作的 J。“规划机动”会重新搜索动作和时间。比较时请检查起止姿态、初始自旋、硬件、末端是否复位及漂浮时长。不同权重下旧记录的 `loss` 不能直接互比。仅计时间时 J 就是秒数除以 10。

验收时使用相对四元数 `qₑ = inverse(q_goal) ⊗ q_actual`，姿态误差为 `2 atan2(‖qₑ.xyz‖, |qₑ.w|)`。这能区分相同机头方向下不同的滚转，也能处理竖直朝向、180° 和 q、−q 双重表示。终点和默认 2 秒断控观察期间姿态误差不超过 0.001°，机体角速度模长不超过 0.001°/s。每个关节的终点速度不超过 0.001°/s，要求复位时关节闭合误差不超过 0.001°，观察期关节漂移不超过 0.001°。断控后用 20 个时间区间检查，继续积分实际位置和速度。极小的非零残差是数值结果，长时间停留需单独核验。

## 机体如何转动

[H–12](ambac/articulated.xml) 是原创的约 18 米自由漂浮机构，躯干 30 吨，每臂 6 吨，每腿 9 吨。铰链按左臂、右臂、左腿、右腿排列。每肢有两个近端自由度及一个肘或膝的屈伸自由度。另有一个自由基座，三个平移和三个转动自由度都没有电机。初始整机质心惯量对角元约为 145.17、124.17、31.48 万 kg·m²。该分配会使不同轴的机动难度有明显差别。

1. **角动量关系。** [spatial.py](ambac/spatial.py) 从 MuJoCo 质量矩阵消去平动，得到关于系统质心的机体系角动量 `H = I(q) ω + B(q) q̇`。总角动量为零时，躯干角速度为 `−I(q)⁻¹ B(q) q̇`。关节路径改变了惯量和耦合系数。沿原路退回的有界单关节往返会抵消，多个关节按不同节奏形成闭合路径可以留下净转角。
2. **三轴耦合。** 按 `Ṙ = R [ω]×` 的时间顺序复合小旋转，使用带交换子修正的四阶积分。纯肢体动作由两组时间交叠的五次 B 样条脉冲组成。大角度目标可把整个相对旋转开多次方根再组合，每一段都保留三轴耦合。单程屈肢动作增加一个端点斜率和加速度为零的五次过渡。
3. **本地学习。** [learn_spatial.py](ambac/learn_spatial.py) 使用 PyTorch 独立计算各刚体惯量与动量，训练 3→64→64→12 的逆向网络，随机种子 1827，5200 次更新。目标旋转向量及其相反向量产生两组动作初值。训练目标包含终点误差和动作代价近似项。实际规划时用 [guidance.py](ambac/guidance.py) 做有边界的数值校正，纯肢体按三轴等式约束用 SLSQP 细化，协同用 L-BFGS-B 细化。在另取的 200 个单周期目标上，校正前后降阶模型的平均角误差约为 0.139° 和 9.62×10⁻⁹°。
4. **喷口。** [flight.py](ambac/flight.py) 在腕、踝的实时位置施力。规划机体系角动量脉冲，求外力矩时包括 `dH/dt + ω × H`。四个作用点以合力为零和指定总力矩为约束，最小化各点力的平方和。这种分配方法未直接最小化瞬时耗量。每个矢量组在局部 ±X、±Y、±Z 中挑最近的方向再偏转，角度上限 55°。固定组把力分解到三个局部轴上，按分量绝对值之和计算供给上限和推进剂。两种喷口均假设可瞬时切换和连续节流，无最小冲量、羽流遮挡、转向延迟或质量损失反馈。主推进器单独在单轴库中演示，纯姿态任务不点燃主推。
5. **正向验算。** [dynamics.py](ambac/dynamics.py) 计算所需电机扭矩，自由基座加速度只用于逆动力学消元。实际状态由 [simulate.py](ambac/simulate.py) 在每个 RK4 子步用受限电机和喷口点力推进。全程核对动量变化与外冲量、角动量变化与外角冲量、动能变化与有符号机械功。躯干可相对系统质心移动。
6. **几何。** 无地面、空气阻力、重力梯度和碰撞反力。三轴方案对每个积分记录的刚性包络求最小距离，关节球与母体安装面除外，发现穿插即拒绝。26 组标准三轴动作合计 74,426 个状态。另对其指令路径用速度上界细分检查采样间隔。六关节、机械臂和反作用轮使用较粗的非相邻连杆检查。渲染外壳仅供示意，未做结构强度、碰撞响应、挠曲、热或人体承载评估。

## 验证范围与边界

- **全姿态起止。** [coverage.csv](results/spatial/coverage.csv) 包含 96 组独立均匀随机姿态对、16 组随机起点小转角、16 组边界条件。每组测试纯肢体和协同，等权，快速筛选，每周期 1600 步。256 次全部通过，漂浮姿态误差最大约 1.00×10⁻⁵°，残余角速度最大约 1.84×10⁻⁷°/s。[局部秩检验](results/spatial/rank.json) 对一组往返动作做 12 个独立微扰，终点旋转增量的三个奇异值约为 0.1993、0.0683、0.0612。两项证据共同支持全向调姿。有限实验不能保证求解器对所有输入都收敛，更不能推断真实硬件精度。
- **同一转角。** [90° 方向扫描](results/directions/quarter_turn.csv) 从同一初始构型静止出发，方位角与仰角间隔 15°，两个极点各计算一次。在快速时间优先搜索下，三种控制方式共 798 次全部停稳。该网格的方向密度随纬度改变，中位数只描述此网格。
- **连续转向。** [四段线路](results/route/summary.csv) 共 114.36 秒，包含四次各 2 秒的断控漂浮。连续积分同一个 MuJoCo 状态。每一段的初始位置和速度与前一段漂浮结束逐元素相等。最大漂浮误差为 1.25×10⁻⁷°。
- **非零初始角动量。** [spin.csv](results/spatial/spin.csv) 起始角速度为 [2, −1, 3] °/s，总角动量约 57,527 N·m·s。强制关闭喷口，仍执行相同的关节路径，末速度约 3.36°/s。开启喷口后可卸掉角动量，16.36 秒、8.30 kg 后达到示例目标。[spin.py](ambac/spin.py) 对每个试探时长重新解出三维角动量脉冲。过大的自旋、过严的限制或单段动作族的局限可能导致无可行解。若转子等内部部件允许继续转动，也可以暂存角动量。
- **负载偏差。** [inertia.csv](results/spatial/inertia.csv) 给左前臂质量和惯量做 ±1%、±5%、±10% 扰动，内环知道真实模型，比较外层按标称和更新模型规划的结果。[另一个实验](results/feedback/summary.csv) 则对内外层都隐藏质量偏差，允许每次停稳后准确读取姿态，用新的纯肢体或喷口动作修正。7 种前臂载荷及 8 组全身连杆随机 ±5% 扰动，配两种初始动作和两种修正方式，60 组共 167 段通过。此项在各段额外预留 20% 运动时长和单周期 10% 的电机收敛时间，途中跟踪偏差容许 0.1°，停稳标准不变。仍假设无测量噪声、通信延迟或持续外扰。
- **关节强化。** 目标仍为 17°、−21°、33°，上限改成 1 MN·m、360°/s 时，纯肢体方案用时 5.034 秒，正功 9.145 MJ。另一个六关节偏航极限案例在 3 秒内完成 180°，要求约 37.2 MN·m 单关节峰值力矩、514 MW 总正功率峰值、760 MJ 正功，左腕峰值加速度约 252 g。它刻画理想刚体的负荷需求，无法据此认定材料或乘员可承受。

- **搜索深度。** [同一网格再做 36 步局部优化](results/directions/refine_36.csv)，仍以时间优先，三组各 266 次全部停稳。纯肢体时间中位数从 49.62 秒变成 42.03 秒，协同从 22.13 秒变成 18.33 秒，仅喷口保持 22.81 秒。协同在 264 个方向上比仅喷口更快，其中 189 个方向还少用了推进剂，代价包括关节做功。绕 ±Z 是本次搜索的例外，仅用喷口约 15.73 秒，协同约 15.89 秒。两种初值与搜索预算都不能证明各自最优。

- **中途改向。** [控制记录](results/divert/switch.json) 的原动作是等权单初值方案。在 4.914 秒时切换到 −24°、8°、55°，当时总角动量约 31,701 N·m·s，躯干角速度约 1.63°/s。沿用剩余屈伸动作，按时间优先改变喷射。共 21.567 秒、16.943 kg、105.4 kJ。先完成旧目标再从静止出发的两次独立运行相加为 26.824 秒，没有额外加上等待时间。改向仅支持库里从静止出发、复位的单周期记录，`--at` 在 0.02 至 0.98 之间。计算使用事先记录的切换时状态，验证从起点连续积分，切换前每步状态与原实验绝对误差不超过 10⁻¹⁰。此实验不计规划所需的墙钟时间，未验证实时控制能力。

## 单轴与其它机构

[六关节机体](ambac/vehicle.xml)、[折叠机械臂平台](ambac/platform.xml) 和 [反作用轮](ambac/wheel.xml) 都是自由基座。单轴实验对动作施加对称性，机身没有被限定在平面里。单轴库用独立的控制器与学习模型，与 H–12 的比较需留意关节布置和喷口数量。

- 仅用肩部往返摆动时瞬间偏航可达 ±19.17°，终点净偏航近零。相同肩部动作配合双腿开合，关节复位后保留 15°。这个对照展示了动作顺序和质量分布的作用。
- 48 吨舱体、7 吨双关节机械臂和 5 吨末端载荷组成的 60 吨平台，8.959 秒零推进剂净偏航 15°。途中偏航范围 −25.3° 到 40.2°，说明末态达标和稳定追踪是两个不同的任务。增加舱体惯量或改变末端载荷的结果见 [sensitivity.csv](results/studies/sensitivity.csv)。
- 反作用轮对照与六关节机体总质量及收拢偏航惯量相同。轮子相对壳体反转 2.91 圈后停下，6.175 秒完成偏航 15°，正功 68.6 kJ。轮子能连续转过多圈，有限行程的肢体则依靠多自由度路径。
- 单轴库还保留了主推偏心、刚性腕部喷口产生净力、没有配合的肩关节往返等对照。其中有意保留未到达指定角度或伴随平移的案例，便于检查失败机制。判读请看每项注释。

## 输出与代码入口

| 路径 | 内容 |
| --- | --- |
| [ambac/mission.py](ambac/mission.py) · [ambac/spin.py](ambac/spin.py) | 动作候选、损失、时间选择、局部优化与带自旋规划 |
| [ambac/route.py](ambac/route.py) · [ambac/divert.py](ambac/divert.py) · [ambac/feedback.py](ambac/feedback.py) | 连续多段、运动中改变目标和未知载荷修正 |
| [models/](models/) | 4 份本地网络权重、训练日志及单轴轨迹优化参数 |
| [三轴汇总](results/spatial/summary.csv) · [控制参数](results/spatial/plans.json) | 26 个经正向验算的三轴动作。名称对应同目录 traces/ 和 candidates/ |
| [单轴汇总](results/summary.csv) · [控制参数](results/plans.json) | 26 个单轴与其它机构的对照 |
| [步长收敛](results/spatial/refinement.csv) · [几何间隙](results/spatial/clearance.csv) | 每周期 600、1200、2400、4800 步的比较和三轴记录的间隙检验 |
| [喷口对照](results/spatial/nozzles.csv) | 保留矢量喷口原路径、只改硬件和时间的对照。独立重新优化的六向固定喷口方案见三轴汇总 |
| [训练校正](results/spatial/calibration.csv) · [单轴附加实验](results/studies/) | 200 个独立单周期目标的校正前后误差及 82 个单轴复核试验 |
| [viewer/](viewer/) · [scripts/](scripts/) | 本地 Three.js 回放器、生成方向图、浏览器验收、录制与报告脚本 |

`turn` 输出 `flight.json`、`trace.npz`、`trace.csv`、`candidates.csv`、`screening.json` 与可选的 `index.html`。候选表是筛选时的估算，未逐条做正向验证。最终全精度结果看 `flight.json` 中的 `stats` 和原始 NPZ。网页版 CSV 将轨迹降采样并四舍五入，时间和姿态用于观察，不能用它代替原始数值验收。

NPZ 默认为 SI 单位，后缀另有标注时依后缀。H–12 的 `qpos` 为基座原点世界坐标、标量在前的四元数、12 个关节角（弧度）。`qvel` 为原点世界线速度、机体系角速度、关节角速度。`tau` 是电机转矩，`com` 是整机质心，`H` 是关于质心的世界系总角动量。`hold` 的每行依次为断控相对时间、qpos、qvel。`jet_force` 是各组作用于机体的合力。固定喷口的实际总流量要按局部轴拆分。

`integral` 前三列为净线冲量，接着三列为关于质心的角冲量。下标 6 为所有喷口标量冲量之和，7 为喷口对机械系统做的有符号功，8 为电机净功，9 为电机正功。

## 复现实验

使用 CPython 3.14.4、MuJoCo 4.2.0、NumPy 2.5.5、SciPy 1.18.1、PyTorch 2.16.0 CPU 和 Node.js 22.22.1 验证。普通求解只用 `requirements.txt`。以下命令从项目根目录执行，会覆盖同名的派生结果。训练、求解、生成页面和导出视频可以分别运行。

```sh
. .venv/bin/activate
export OPENBLAS_NUM_THREADS=1

# 重学网络与重算单轴特殊轨迹，可直接复用项目附带的 models/ 跳过此段
python -m pip install torch==2.16.0 --index-url https://download.pytorch.org/whl/cpu
python -m pip install -r requirements-train.txt
python -m ambac.learn_spatial
python -m ambac.train
python -m ambac.optimize
python -m ambac.monotone

# 重建动力学记录
python -m ambac.experiment --jobs 6
python -m ambac.studies
python -m ambac.showcase --jobs 8
python -m ambac.coverage --jobs 8
python -m ambac.verify_spatial
python -m ambac.nozzles
python -m ambac.directions --jobs 10
python -m ambac.directions --jobs 10 --refine 36

# 重建页面和附加实验
npm ci
npm run build
python scripts/atlas.py
python -m ambac route
python -m ambac.feedback --jobs 8
python -m ambac.divert

# 验收和报告
python -m pip install -r requirements-dev.txt
python -m pytest -q
ruff check ambac scripts tests
python scripts/check_viewer.py
python scripts/report.py

# 两段无声 MP4，需要 FFmpeg 和浏览器 WebGL，软件渲染可加 --software
python scripts/render_film.py --spatial
python scripts/render_film.py
```

如仅修改了页面，运行 `npm run build` 后用 `python scripts/replays.py` 刷新三份专题回放即可。

生成脚本优先使用本机 Google Chrome。没有时可用 `python -m playwright install chromium` 安装 Playwright 自带的浏览器。生成中文报告和视频需要可用的中文字体，本次用 Noto Sans CJK SC。报告用浏览器排版，会检查每页页脚剩余空间。三维模型为程序化生成的独立设计，所有关节位置取自动力学记录。回放器内嵌了 Three.js 的许可文本。

## 物理与创作参照

- 德国航天中心的 [GETEX 在轨实验](https://www.dlr.de/en/rm/research/projects/completed-projects/getex) 涉及关闭卫星姿态控制后的自由漂浮机械臂。Nakamura 与 Mukherjee 的[空间机器人研究](https://ntrs.nasa.gov/citations/19900020481)讨论机械臂路径与基座姿态的非完整耦合。这些资料提供原理参照，文中的吨位、功率、喷口与结果均为本项目设定或测量。
- [NASA 小卫星姿态控制综述](https://www.nasa.gov/smallsat-institute/sst-soa/guidance-navigation-and-control/)涉及反作用轮和角动量卸载。[MuJoCo API](https://mujoco.readthedocs.io/en/latest/APIreference/APIfunctions.html) 提供刚体积分、作用点施力、角动量和几何间距接口。
- [岩田敏彰关于 AMBAC 的文章](https://www.jstage.jst.go.jp/article/sicejl1962/43/1/43_1_8/_article/-char/en)、[《THE ORIGIN》官方访谈](https://www.gundam-the-origin.net/special/interview28.html)和 [SUNRISE 的 EVOLVE 作品介绍](https://www.sunrise-inc.co.jp/work/detail.php?cid=200) 提供题材背景。未取得可逐帧核验的官方片段。动作完全通过运动学、动力学和优化求得。

## 归档

`python scripts/package.py` 生成两个通过逐文件 SHA-256 和 CRC 校验的包。离线浏览包 `AMBAC-flight.zip` 包含 16 / 20 轴回放、主要 CSV、技术报告和视频。早期实验的源代码、训练权重、原始记录、报告、离线回放和视频放入 `AMBAC-lab.zip`。不包含虚拟环境、Node 依赖和 `results/custom/`。五机与双机的完整包和纯力学包由 `python scripts/twin_pack.py` 生成。解压后可在相应归档的根目录执行 `sha256sum -c SHA256SUMS` 检查文件完整性。
