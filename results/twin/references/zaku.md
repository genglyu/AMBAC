# MS-06S 夏亚专用扎古 II 的机设与外观尺度

**项目红扎古建议按经典 MS-06S 对照。** 工作区 `assets/sketchfab/red-zaku/red-zaku.glb` 署名 [wintrez · Red Zaku](https://sketchfab.com/3d-models/red-zaku-2c4bbfc7eddb4ae7b66ace25d8929863)。作者称其为 Red comet Zaku，说明上传时精简了内部结构，未指明作品版本。正背面可见指挥官天线、右肩盾、左肩刺、背包双大喷口和小腿下部小喷口。胸部未见《THE ORIGIN》图示的成对机炮，背包上方有一对矩形格栅，外观更接近经典 MG。这个归类仅供选取对照资料。

## 万代说明书与官方机设

页码按 PDF 从 1 起计。各栏只列夏亚的 MS-06S。F 型仅用于说明相对改进。

| 项目 | 经典《机动战士高达》 | 《THE ORIGIN》 |
| --- | --- | --- |
| 头顶高和宽度 | [HGUC 第 2 页左下 SPEC](https://manual.bandai-hobby.net/pdf/815.pdf#page=2) 明列「頭頂高」17.5 m。[第 1 页](https://manual.bandai-hobby.net/pdf/815.pdf#page=1) 英文 TOTAL HEIGHT 也写 17.5 m。未给含天线的独立数值 | [赤色彗星版第 1 页](https://manual.bandai-hobby.net/pdf/68.pdf#page=1)与[动画官网第 5 集](https://www.gundam-the-origin.net/mechanical/0501.html)均列头顶高 17.5 m、全宽 9.2 m、含尖刺 9.7 m。[早期官网](https://www.gundam-the-origin.net/mechanical/0102.html)把 17.5 m 写作全高，未交代天线 |
| 质量和发电机 | [HGUC 第 2 页](https://manual.bandai-hobby.net/pdf/815.pdf#page=2)与[MG Ver.2.0 第 6 页右半](https://manual.bandai-hobby.net/pdf/834.pdf#page=6)一致。本体 56.2 t、全备 74.5 t、发电机 976 kW | 所核资料未单列。若沿用经典数值，需标明是仿真假设 |
| 推力变化 | [2020 年 HG 第 1 页左上](https://manual.bandai-hobby.net/pdf/501.pdf#page=1)说明相对 F 型推力提高 30%。[MG Ver.2.0 第 2 页，印刷页 3](https://manual.bandai-hobby.net/pdf/834.pdf#page=2)分别讨论背包推力改进和腿部供给、喷口与消耗 | [动画官网第 5 集首条](https://www.gundam-the-origin.net/mechanical/0501.html)称解除推进器限制后，推力据称比一般机高约 30%，并提示过热风险。同页每腿三台大型推进器属于 MS-06R-1A |
| 喷口位置 | [初代 MG 第 3 页，印刷页 5](https://manual.bandai-hobby.net/pdf/406.pdf#page=3)图注限定鲁姆会战前的标准装备。18 号是背包下方双主喷口，19 号为小腿下部副喷口。[MG Ver.2.0 第 6 页](https://manual.bandai-hobby.net/pdf/834.pdf#page=6)另图示小腿、足底圆形开口及背包喷口摆动 | [初版 HG 第 4 页左侧「ランドセル」](https://manual.bandai-hobby.net/pdf/999.pdf#page=4)明写背包下部 2 台主推进器、上部 2 台辅助游标。同页另有胸部双机炮特写 |

**绝对总推力尚缺万代原始数值。** [第三方资料站 Gundam Channel](https://www.gundam-c.com/manual/mechanic/gundam/char-zaku.html)列 MS-06S 总推力 51,600 kg。若按 kgf 折算，约 506.02 kN，在 74.5 t 下全部同向的理想上限约 6.79 m/s²。这个数值可作敏感性分析，不能再叠加 30%。单喷口推力、摆角上限和关节出力在上述资料中均未量化。

## AMBAC 的直接依据

- [万代 RG 第 6 页左下](https://manual.bandai-hobby.net/pdf/657.pdf#page=6)的手臂栏明确写「AMBAC（質量移動による姿勢制御）」。腿部栏说明驾驶软件可把整条腿作为一个推进单元。肩甲栏还提到尖刺肩甲兼作另一侧盾牌的配重。
- [初代 MG 第 5 页，印刷页 9 右下](https://manual.bandai-hobby.net/pdf/406.pdf#page=5)小腿喷口图注为「AMBACシステムの補助用バーニアを再現。」因此宜分开记录纯肢体姿控、喷口辅助姿控和整腿改变推力方向三种工况。

## 用正侧视图核对简化模型

采用[万代 RG 第 10 页](https://manual.bandai-hobby.net/pdf/657.pdf#page=10)右半的前、后、侧视图。[BANDAI SPIRITS 产品页](https://www.bandaispirits.co.jp/products/search/detail.php?grp_id=5325&prd_id=4543112655110000)说明这款 RG 按实物尺度构思。以下是图面估读，未经设定确认的关节中心只作交叉检查。

用 `pdftoppm -f 10 -l 10 -singlefile -scale-to 2700 -png 657.pdf rg` 得 2700 × 1907 像素整页。以整页左上为原点，向右为 x、向下为 y。正视盔顶 y≈159.5，足底 y≈773.5，头顶高 H 对应 614 像素。离地高度比例为 `(773.5 − y) / 614`。侧视图足底 y≈1470，换算至正视图时减约 696.5 像素。

| 位置 | 正视 y 或侧视折算值 | 离地高度 / H | H 取 17.5 m | 项目外观骨架，米 |
| --- | ---: | ---: | ---: | ---: |
| 肩，沿上臂中心线 | 250 | 0.853 | 14.92 m | 左 14.94，右 15.04 |
| 肘，参照独立臂侧图圆轴 | 338 | 0.709 | 12.41 m | 左 11.40，右 13.07，持枪屈肘 |
| 髋，裙甲下估计 | 405 | 0.600 | 10.50 m | 10.57 |
| 膝，侧视圆轴 y≈1220.5 | 524 | 0.406 | 7.11 m | 7.00 |
| 踝，侧视足甲交界 y≈1394.5 | 698 | 0.123 | 2.15 m | 1.07 |

两上臂靠肩处中心线 x≈1683、1897，横距约 0.349H，即 6.10 m。工作区骨架肩横距为 6.67 m。独立臂侧图肘轴约在 (2096, 1200)，将其与正视图的肩刺尖端对齐，纵向平移约 −862 像素。表中小数为换算结果，定位相差 10 像素就会改变约 0.29 m。髋、踝被装甲遮住，踝部尤其只能读到护甲交界，不能据此确定内部轴高。

**含天线高度随画法变化。** RG 正视天线顶 y≈117.5，对应约 18.70 m。[初代 MG 第 3 页](https://manual.bandai-hobby.net/pdf/406.pdf#page=3)按相同参数输出整页 2700 × 1910 像素，正视盔顶、足底、天线顶 y≈301、883、248，对应约 19.09 m。

本地 GLB 经过节点变换后以 +Y 向上，足底、盔顶、天线顶、枪口最高点的原始 Y 分别约为 0.10872、116.207、126.833、152.523。按 `ambac/twin/rig.py` 中的 `17.5 / (116 − 0.10872)` 和 `PIVOTS["zaku"]` 复算上表外观骨架，盔顶约 17.53 m、天线顶约 19.14 m、举枪后最高点约 23.02 m。若按实测盔顶严格归一至 17.5 m，天线顶约 19.10 m。勿以举枪包围盒校准机体。

## 五机组的校正

上表外观列采用早期共用刚体项目的绑定姿势。[新的标定外观](../profiles/zaku/appearance.json)对整套红扎古网格、关节平移、逆绑定矩阵和标记统一校准，盔顶到足底 17.500 m。含指挥官天线约 19.10 m，举枪后外包约 22.97 m。[独立刚体](../profiles/zaku/rig.json)以 17.5 m 头顶高、74.5 t 全备质量、6.10 m 肩轴距、2.95 m 髋轴距和表内关节高度建模。背部与小腿保留主副喷口，另建[总推力备选组](../profiles/variants/zaku_alternate/rig.json)。原先共同 60 t 模型继续用于仅比较喷口布局。
