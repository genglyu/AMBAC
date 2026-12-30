# 五机共用的测绘构型

自 `ambac.installation.2` 起，五个基础机名直接读取 [installed 目录](../results/twin/installed/) 中的 URDF。逐个关节、逐个喷口与已有测绘构型核对后，由 [compile_urdf](../ambac/twin/build.py) 生成 MuJoCo 模型。质量、惯量、铰轴、限位和作用线在 URDF 内。每个 `jet_*` 固定子链接仅表示一个作用点，方向为该链接的 +Z，喷气反向。单口上限、供给组、偏转限制、遮挡和测绘出处见同目录 `rig.json` 及 [ms_vector](../ambac/twin/ms_vector.py)。网页也从这一批文件导出。

| 基础机名 | 准备构型下可参与分配的口 | 保留依据和限制 |
| --- | ---: | --- |
| [rx78](../results/twin/installed/rx78/rx78.urdf) | 10 | 背包 2、足底 4、肩甲方口 4。肩甲随臂动，盾牌可挡住左肩 |
| [zaku](../results/twin/installed/zaku/zaku.urdf) | 4 | 背包 2、足底 2。无肩口。少一条腿就少一个足底口 |
| [ball](../results/twin/installed/ball/ball.urdf) | 10 | 背后 2、下方 1、顶部 3、原测绘编号 14、16、18、20。剔除遮挡的四个侧口和顶后口 |
| [zeong](../results/twin/installed/zeong/zeong.urdf) | 17 | 裙甲前 2 后 5、胸部 2、双手 8。后壳收起。手部按装配时准许独立供给处理 |
| [oggo](../results/twin/installed/oggo/oggo.urdf) | 6 | 两个推进舱和四个测绘桶口。侧挂物和桶壁挡住的口保持关闭 |

47 是安装数。实际可用数随关节、喷管、装备和故障变化。上限与功率分配沿用研究模型，无法仅凭开口面积确定真机出力。原 [GLB 标记](../ambac/twin/ms_points.json) 和历史构型未修改。建立清单时用 `ms_authority.Station` 的 `visible` 模式、准备关节姿势和预偏位置重做遮挡检查，再单列本次允许在装配状态使用的八个手口。[回归测试](../tests/test_installed.py) 独立重建这一步。测绘数据、安装位置或文件内容被替换会中止构建，解不出目标也不会用额外的力偶补足。

## 方向与净空

- 高达和扎古左右背包各自绕测绘枢轴作两轴偏转。半锥角 15°，斜率变化率上限按 30°/s 换算。前向投影至少达到高达 13°、扎古 12°，另有横向限幅。冷启动越过阈值以前保持关阀，喷管旋转时口沿和力臂同时更新。
- 吉翁号裙甲前口和后口分别允许 3.9° 和 8° 的流向偏转，口沿固定。每侧四个手口跟随前臂。沿用 [独立手部](../ambac/twin/ms_module.py) 的单口 20 kN、每手合计 80 kN 和 [偏流模型](../ambac/twin/ms_reel.py) 的 32°、45°/s。每手独立，不能借用另一手的供给。绕过机体遮挡的方向需要实际检查。
- 在有原始 GLB 的工作区，反馈控制先查质量代理盒，再用 [三角面和方口喷流](../ambac/twin/surfaces.py) 复查。吉翁号前臂的实心质量盒封住了自身通道，该处直接检查方口实际四角和全机三角面。保留 32 mm 口沿偏移、5° 扩张和 34 m 检查深度。缺少原始模型时只能检查代理盒，`feedback.command` 返回 `mesh_checked=false`，手部可能全部受阻。离散检查不保证相邻采样间的连续净空。

## 仿真和装备

在仓库根目录运行以下命令。只在有意重新生成已审核构型时执行第一条。通常直接用后两条。

```sh
.venv/bin/python -m ambac.twin.installed
.venv/bin/python -m ambac.twin.feedback --template zaku
.venv/bin/python -m pytest -q tests/test_installed.py
```

`ambac.twin.condition.assemble`、`Request.parse`、反馈控制、织翎自适应辨识和网页读取同一基础构型。`state.loadout` 选择右手武器，同时把另一件计入挂架。高达可选 `rifle`、`saber`，扎古可选 `launcher`、`axe`。高达另加 `left_shield_kg`，脱离后省略。下例可存为 JSON 后用 `.venv/bin/python -m ambac.twin.feedback --request 文件名` 计算一拍。原来的 `right_hand` 单件载荷仍可独立使用，与成套换装互斥。

```json
{
  "state": {"vehicle":"rx78","loadout":"saber","left_shield_kg":3000},
  "goal": {"relative_rotvec_deg":[0,8,3]}
}
```

[装备定义](../ambac/twin/outfit.py) 使用原测绘的握点、腕轴、六段惯量代理和盾牌挂点。新增右柄为左背包刀柄关于中面的镜像，取出时右侧基座留在背包，左柄留在原位。沿用实验假设，每件步枪、火箭炮、热能斧 1,500 kg，新增刀柄 250 kg，盾牌 3,000 kg。光束本身无质量。高达带盾时共 64,750 kg，丢盾后 61,750 kg，扎古 77,500 kg。新挂位是建模选择，步枪收在腰后时仅豁免对背包喷流的遮挡，保留质量和碰撞盒。稳定构型在仿真中直接重建。网页连续转挂另计运动产生的角动量。

## 扎古右肩扛炮

使用工作区原有的扎古和武器 GLB，姿势参照[万代 MS-06 扎古Ⅱ说明书首页](https://manual.bandai-hobby.net/pdf/504.pdf#page=1)与[MG 扎古Ⅱ的肩扛、握把角度实拍](https://www.gunplablog.com/archives/gunpla/09090mg_ms06j_ver20/)。原实验以手臂下垂时避开机身为目标，火箭炮曾绕炮管滚转约 165°，套到肩扛姿势后弹匣翻到下方。现用[肩部标定](../ambac/twin/shoulder.py)重新关联握把、手腕和前臂。旧实验目录仍可独立读取。

- [武器测点](../results/twin/installed/zaku/shoulder.json)保留模型摘要、握把和原始顶点号。以握把为原点，肩扛时炮口向机体前方约 8.78 m，尾端向后约 6.65 m，弹匣顶部高于握把约 4.11 m。右臂四个关节依 URDF 顺序取 70°、16°、1°、60°。腕部补偿前臂旋转，手指随握把移动。右肩护板与炮身在该姿势下的三角面最近距离约 41 mm。
- 仿真的 `{"state":{"vehicle":"zaku","loadout":"launcher"}}` 同时装入斜挂的热能斧。`loadout` 改为 `axe` 时，炮口朝下，炮身斜挂在右后侧。若只需单件，可用 `{"state":{"vehicle":"zaku","right_hand":{"item":"launcher","mass_kg":1500}}}`，此时共 76,000 kg。两种入口用同一肩扛起姿和六个随前臂转动的质量盒。若显式指定关节状态，按该状态计算实际朝向。
- 网页和仿真共用[挂架几何与换装关节路径](../ambac/twin/transfer.py)。路径分为挂回原武器、空手移至另一挂点、取出新武器。另需按当前姿势预留让位时间。扎古三段共 831 拍，高达共 879 拍，均为 120 Hz。高达右手先沿镜像刀柄轴向抽出约 0.43 m，再摆向前方。挂位、握姿和关节路径是依据本地网格求出的建模选择。腕部只作运动学绑定，未给 URDF 增加控制轴。双机航线回放只展示原航线和固定轴实验，装备入口见五机状态请求与试飞场。
- `rig.json` 的 `vectoring` 按口保存方向机构、偏转范围、点火条件和速率。仿真载入前与测绘及供给逐项核对。构建网页时再对照实际 URDF、喷口几何和同一张限制表。旧固定姿态记录会校验端口顺序，新记录另核对构型、URDF 和测绘摘要。

## 旧实验边界

会议论文、影片、已有转姿库和部分学习记忆使用提交 `8b8815f` 时的实验构型，详细比较只适用于各自的输入。带 `_ms_` 后缀的历史实验名保持原定义。重放早期名义模型需明确用 `_nominal`，早期双机航线实验用 `--reference-layout`。测试中的 `archived_inertias` 只服务于固定历史输入和校验值。旧学习库直接加载到新机体会被标定检查拒绝，不能据旧库断言本次可达性或省剂率。

全套测绘和试飞构建依赖本地提供的模型。仓库保留 URDF、MJCF、测绘元数据和代码。GLB、嵌入网格的网页和临时轨迹保留在本机。
