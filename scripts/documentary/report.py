"""A self-contained Chinese paper companion. Regenerate illustrations with art.py."""

import base64
import csv
import json
from pathlib import Path

from playwright.sync_api import sync_playwright

from scripts.documentary.art import IMGS
from scripts.documentary.edit import CHAPTERS, FPS, OUTPUT, WORK, scheduled

HERE = Path(__file__).resolve().parent
NAMES = {"rx78": "高达", "zaku": "扎古", "ball": "铁球", "zeong": "吉翁号", "oggo": "食人魔"}
IDS = dict(zip(NAMES, ("RX-78-2", "MS-06S", "RB-79", "MSN-02", "MP-02A"), strict=True))
GOALS = dict(time="最快", fuel="最少推进剂", load="最低峰值负荷", work="最小正功")
TITLES = "AMBAC　太空中，怎样转身？"
HAND = "https://manual.bandai-hobby.net/pdf/"
UC = "https://www.gundamunofficial.com/mslibrary/universalcentury.html"
BOX = "https://bandai-a.akamaihd.net/bc/img/model/b/1000091948_10.jpg"
NTR = "https://ntrs.nasa.gov/"
CITE = {
    "origin": ("关于《高达世纪》的访谈", "https://www.goodspress.jp/features/247398/3/"),
    "manual": ("万代手册中的 AMBAC", HAND + "4200.pdf#page=3"),
    "robot": (
        "Nakamura 与 Mukherjee 的空间机器人研究",
        NTR + "api/citations/19900020481/downloads/19900020481.pdf",
    ),
    "nozzle": (
        "NASA 推力方程与等效排气速度",
        "https://www.nasa.gov/aeronautics/aeronautics-stem/bga/thrust-equation/",
    ),
    "ntp": ("核热推进材料研究", NTR + "citations/20210026680"),
    "gas": (
        "气芯核裂变火箭理论研究，第 19 页",
        NTR + "api/citations/19690025296/downloads/19690025296.pdf#page=19",
    ),
    "fusion": (
        "直接聚变驱动器概念研究",
        NTR + "api/citations/20170003126/downloads/20170003126.pdf#page=2",
    ),
    "rx": ("万代 221，第 2 页", HAND + "221.pdf#page=2"),
    "gto": ("万代 89，第 1 页", HAND + "89.pdf#page=1"),
    "za": ("万代 815，第 2 页", HAND + "815.pdf#page=2"),
    "ba": ("万代 424，第 1 页", HAND + "424.pdf#page=1"),
    "ze": ("万代 222，第 2 页", HAND + "222.pdf#page=2"),
    "ze2": ("万代 517", HAND + "517.pdf"),
    "og": ("万代包装尺寸", BOX),
    "og2": (
        "万代 EX MODEL 35",
        "https://www.bandaispirits.co.jp/products/search/detail.php?grp_id=5325&prd_id=4543112492517000",
    ),
    "uc": ("Gundam Unofficial 的设定汇编", UC),
    "lip": ("Kajita 等的步态生成研究", "https://www.cs.cmu.edu/~cga/ew/kajita-icra02.pdf"),
    "pratt": (
        "Pratt 等的平衡控制研究",
        "https://groups.csail.mit.edu/robotics-center/public_papers/Pratt05.pdf",
    ),
    "dlr": (
        "DLR 的重心高度变化与捕获点控制",
        "https://elib.dlr.de/79926/1/JohannesEnglsberger_HumanoidsPaper_2012.pdf",
    ),
    "ground": ("NASA 近地喷流综述", NTR + "citations/19860003831"),
    "plume": ("多股喷流的地面相互作用", NTR + "citations/19980018639"),
}


def data(key):
    return json.loads((OUTPUT / (key + ".json")).read_text())


def csvrows(key):
    with (OUTPUT / (key + ".csv")).open() as f:
        return list(csv.DictReader(f))


def find(rows, **kw):
    return next(r for r in rows if all(r[k] == v for k, v in kw.items()))


def short(t):
    n = int(t)
    return f"{n // 60:02}:{n % 60:02}"


def image(key):
    return "data:image/webp;base64," + base64.b64encode((IMGS / (key + ".webp")).read_bytes()).decode()


def link(k, label=None):
    t, url = CITE[k]
    return f'<a href="{url}">{label or t}</a>'


def cite(*keys):
    return small("资料　" + "　·　".join(link(k) for k in keys))


def page(t, lead=""):
    return f"<h1>{t}</h1>" + (f'<p class="lead">{lead}</p>' if lead else "")


def h(s):
    return f"<h2>{s}</h2>"


def p(s):
    return f"<p>{s}</p>"


def small(s):
    return f'<p class="small">{s}</p>'


def note(title, s, hot=False):
    return f'<div class="note{" hot" if hot else ""}"><b>{title}</b>{s}</div>'


def math(s):
    return f'<div class="math">{s}</div>'


def two(a, b):
    return f'<div class="cards"><div>{a}</div><div>{b}</div></div>'


def band(*pairs):
    return (
        '<div class="band">'
        + "".join(f"<div><span>{name}</span><b>{amount}</b></div>" for name, amount in pairs)
        + "</div>"
    )


def table(head, rows, style="", tint=()):
    first = "".join(f"<th>{k}</th>" for k in head)
    lines = []
    for i, row in enumerate(rows):
        assert len(row) == len(head), row
        bg = ' class="tint"' if i in tint else ""
        lines.append(f"<tr{bg}>" + "".join(f"<td>{v}</td>" for v in row) + "</tr>")
    return (
        f'<table class="{style}"><thead><tr>{first}</tr></thead><tbody>{"".join(lines)}</tbody></table>'
    )


def meters(data, ceiling, unit):
    body = []
    for j, (label, val) in enumerate(data):
        y = 12 + j * 37
        body.append(
            f'<text x="0" y="{y + 16}" fill="#354d60" font-size="17">{label}</text>'
            f'<rect x="155" y="{y}" width="465" height="17" fill="#e7edf0"/>'
            f'<rect x="155" y="{y}" width="{465 * float(val) / ceiling:g}" height="17" fill="#087f73"/>'
            f'<text x="772" y="{y + 16}" text-anchor="end" font-weight="bold" font-size="18" fill="#142b3a">{val} {unit}</text>'
        )
    return f'<div class="graph"><svg viewBox="0 0 772 {len(body) * 37 + 5}">{"".join(body)}</svg></div>'


class Report:
    def __init__(self):
        self.d = data("replay/measurements")
        self.shots = {s["id"]: s for s in scheduled()}
        self.raw = []
        self.total = sum(s["frames"] for s in self.shots.values()) / FPS
        self.ix = {}
        self.clips = []

    def add(self, scene, body, source):
        self.raw.append((scene, body, source))
        ch = self.shots[scene]["chapter"]
        if ch not in self.ix:
            self.ix[ch] = len(self.raw) + 2

    def still(self, *items):
        imgs = []
        for k, caption in items:
            t = short(self.shots[k]["at"] / FPS)
            imgs.append(
                f'<figure><img src="{image(k)}" alt="{caption}"><figcaption><b>{t}</b>{caption}</figcaption></figure>'
            )
        return '<div class="stills">' + "".join(imgs) + "</div>"

    def pair(self, k, caption, title, content):
        return (
            '<div class="figtext">'
            + self.still((k, caption))
            + "<div>"
            + h(title)
            + p(content)
            + "</div></div>"
        )

    def cover(self):
        return f"""<article class="paper" id="cover">
        <div class="kicker"><span><b class="brand">AMBAC</b> 研究报告</span>多刚体动力学　 /　 姿态控制</div>
        <main><h1>太空中，怎样转身？</h1><div class="deck">从肢体摆动到矢量推进<br>五种机体的姿态、机动与着陆试验</div>
        <div class="label">零重力　/　月面　/　地球</div></main>
        <div class="orbit"></div><div class="orbit second"></div><img class="hero" alt="左臂挂盾的高达" src="{image("hero")}">
        <div class="aside"><b>H = 0</b>总角动量为零时，改变关节的运动顺序，可以改变机体最终的朝向。</div>
        <div class="formula">ΔP = ∫ F dt</div>
        <div class="data"><b>高达　·　扎古　·　铁球　·　吉翁号　·　食人魔机动舱</b>
        <span>MuJoCo 自由基座仿真　 /　 中文讲解影片 {short(round(self.total))}　 /　 12 章</span>
        <small>独立仿真研究　　外观取自用户提供的模型　　各项工程假设见正文</small></div></article>"""

    def contents(self):
        toc = []
        for n, sec in enumerate(CHAPTERS, 1):
            label = f"{n:02}"
            idx = self.ix[label]
            at = next(x["at"] for x in self.shots.values() if x["chapter"] == label)
            toc.append(
                f'<a href="#p{idx}"><b>{label}</b> {sec}<span>{short(at / FPS)}　 /　 {idx} 页</span></a>'
            )
        return (
            page(
                "先看结论",
                "四肢能改变机身的朝向。要让整机停止漂移，或把撞击带来的总角动量卸掉，还得把动量传给别的物体。",
            )
            + band(
                ("高达和扎古纯肢体转身 30°", "1.28 秒"),
                ("铁球协同转身 30°", "5.12 秒"),
                ("吉翁号移动中收回双手", "62.68 秒"),
            )
            + h("三个容易混淆的量")
            + p(
                "<strong>转身角与速度方向。</strong> 高达后撤后能滚转 180°，同一段的速度方向却只偏了约 33°。下一步要瞄准还是要躲开，会对应不同的控制目标。"
            )
            + p(
                "<strong>耗剂与关节正功。</strong> 十二轴基准中，零耗剂轨迹累计做正功约 963 kJ。让喷口代劳，关节可以保持静止，但电机仍要承受力矩。"
            )
            + p(
                "<strong>腾空与落地。</strong> 在假设的高出力关节下，两台人形机体都能跨过 36 米的虚拟墙。仅仅落地站稳，仍会经历数十倍自重的支撑力。"
            )
            + h("按影片章节查阅")
            + '<div class="toc">'
            + "".join(toc)
            + "</div>"
            + note(
                "阅读约定",
                "页眉时间对应影片镜头起点。报告插图取自仿真回放，慢放画面以图中仿真时钟为准。所有等效耗剂统一按比冲 2,000 秒折算，历史数据的口径另有标注。",
            )
        )

    def basics(self):
        self.add(
            "origin",
            page(
                "不喷气，为什么能转身？",
                "1981 年出版的《高达世纪》为人形机体补充了 AMBAC 这一解释。这里把它转化为一个可检验的问题。",
            )
            + p(
                "允许四肢活动，关掉全部喷口。机身能否转到新朝向，在所有关节停止后保持住？取整机质心为参考点，机身角速度和关节速度都对总角动量有贡献。"
            )
            + math("H = I(q) ω + A(q) q̇　　ω = −I(q)⁻¹ A(q) q̇　（H = 0）")
            + small("I 是当前构型的整体转动惯量，A 是关节速度对角动量的映射。各项用同一机身坐标系表达。")
            + self.still(
                ("loop", "手和腿走不同的去程与回程，留下净偏航。"),
                ("analog", "单臂平台与反作用轮都能交换角动量。"),
            )
            + h("单轴摆回原位，转角也会消失")
            + p(
                "只摆肩关节时，机身一度转了约 19°，沿原路径返回后净转角接近零。让双腿在去程与回程张开到不同程度，手臂在两段运动中引起的机身响应就不同。一次闭合动作可以留下 15° 净偏航。三维情况下，转动顺序也会影响结果。"
            )
            + table(
                ["机构", "构型或动作", "净偏航", "耗时"],
                [
                    ["六轴机体", "改变手脚回程", "15°", "6.175 s"],
                    ["单臂平台", "48 t 舱体、7 t 臂、5 t 载荷", "15°", "8.959 s"],
                    ["反作用轮", "相对壳体反转 2.91 圈", "15°", "6.175 s"],
                ],
                "compact",
            )
            + small(
                "三者均从静止出发，无推力。单臂平台途中偏航约 −25.3° 至 40.2°。若需要全程瞄准，就要把路径偏差也加入约束。"
            )
            + cite("origin", "manual", "robot"),
            "replay/mech-*.json　·　models/",
        )
        self.add(
            "solver",
            page(
                "从目标朝向到关节力矩",
                "把关节角、角速度、已锁死或失效的轴、剩余喷口和载荷都纳入状态。同一个朝向误差，可以对应完全不同的下一步动作。",
            )
            + self.pair(
                "solver",
                "学习初始猜测，再对终点误差做校正。",
                "先做便宜的预测",
                "十二轴基准使用本地训练的小网络提供关节动作的初值。训练数据来自动力学。200 个独立单周期目标的角度误差中位数由 0.119° 降到约 8 × 10⁻⁹°。这里测的是轨迹校正残差。",
            )
            + h("再用物理模型筛选候选")
            + table(
                ["环节", "输入和处理", "可能淘汰的原因"],
                [
                    ["设定目标", "相对四元数同时包含方向与滚转", "初始构型不合法"],
                    ["规划形状", "关节路径、周期、行程和剩余活动量", "限位、穿插或缺少可用轴"],
                    ["分配喷口", "补足剩余合力与力矩，限制阀门和总推力", "遮挡、摆速或供给不足"],
                    ["正向积分", "MuJoCo 自由基座只受关节和外力作用", "漂移、饱和或停不住"],
                ],
                "left compact",
            )
            + h("对准目标以后，关掉控制再看两秒")
            + p(
                "用相对四元数向量部和标量部求最短转角，因而能处理 180° 和四元数正负号。十二轴基准要求误差与关节漂移都不超过 0.001°，残余机身与关节速度不超过 0.001°/s。要求复位时还要核对每个关节的起止角。"
            )
            + note(
                "区分两个解算器",
                "五机研究使用测量后的机构、动作参数化、推力分配和几何复核。没有把十二轴网络直接移植到五台拓扑各异的机体。",
            )
            + small(
                "机身状态还包括质心位置、速度、姿态和角速度。若初始总角动量非零，需要单独处理它的去向。"
            ),
            "ambac/priorities.py　·　ambac/twin/controller.py",
        )
        self.add(
            "coverage",
            page(
                "全向转姿的证据有多强？",
                "三维转身需要同时满足航向、俯仰和滚转。机头指向相同的目标，仍可能差一个绕自身纵轴的滚转。",
            )
            + band(
                ("独立起止姿态对", "128 组"),
                ("两种策略停稳", "256 / 256"),
                ("90° 方向扫描", "266 个轴向"),
            )
            + self.pair(
                "coverage",
                "三种策略在同一批旋转轴上测试。",
                "从静止到静止",
                "96 组随机起止姿态、16 组小转角与 16 组边界条件都通过了纯肢体和协同测试。两秒内最大姿态漂移误差约 10⁻⁵°，最大残余角速率约 1.84 × 10⁻⁷°/s。",
            )
            + h("换一个旋转轴，协同还有用吗？")
            + p(
                "固定 90° 转角，沿方位和仰角每隔 15° 取样，两个极点各取一次。纯肢体、喷口和协同共 798 次都通过停稳检查。其中协同方案在 264 个方向上快于仅喷口，在 189 个方向上还节省了推进剂。代价可能是更多的关节功。"
            )
            + h("连续改变指向")
            + p(
                "四段连续机动沿用同一个仿真状态，每次都保留两秒断控观察。全程 114.36 秒，最大漂浮误差约 1.25 × 10⁻⁷°。关节允许单程摆动时，控制器还必须检查下一段能否从当前构型起步。"
            )
            + note(
                "证据的边界",
                "局部构型扰动的旋转映射有三个非零奇异值，支持在该点向任意轴做小调整。离散试验无法证明任意故障、时限和初始速度下都有解。经纬网格靠近极点更密，也不能直接当作球面积概率。",
                True,
            ),
            "spatial/coverage.csv　·　directions/quarter_turn.csv　·　route/summary.csv",
        )
        self.add(
            "exhaust",
            page(
                "喷口的气体有多快？",
                "主算例采用 2,000 秒比冲，等效排气速度约 19.61 km/s。只有在出口压力与环境压力相等时，它才等于喷口气体的轴向出口速度。",
            )
            + math(
                "F = ṁ v<sub>e</sub> + (p<sub>e</sub> − p<sub>a</sub>) A<sub>e</sub>　　v<sub>eff</sub> = F / ṁ = g₀ I<sub>sp</sub>"
            )
            + p(
                f"压力项未知，无法从一项总推力反推唯一的真实喷速。下表按照{link('nozzle', 'NASA 火箭推力方程')}，取 g₀ = 9.80665 m/s²。给定高达的总推力预算 544.27 kN，令压力项为零，热损失和效率损失都暂时忽略。"
            )
            + table(
                ["假设", "比冲 / s", "等效喷速 / km·s⁻¹", "流率 / kg·s⁻¹", "喷流功率 / GW"],
                [
                    [
                        name,
                        f"{i:,}",
                        f"{9.80665 * i / 1000:.2f}",
                        f"{55500 / i:.2f}",
                        f"{0.5 * 55500 * 9.80665**2 * i * 1.0e-9:.3f}",
                    ]
                    for name, i in [
                        ("历史仿真", 220),
                        ("核热参考", 900),
                        ("主算例", 2000),
                        ("聚变概念", 10000),
                    ]
                ],
                tint=(2,),
            )
            + h("为什么选这个范围")
            + p(
                f"{link('ntp', '核热推进材料研究')}给出约 900 秒以上的目标。{link('gas', '气芯核裂变火箭概念')}曾估算 1,500 至 2,500 秒。本片取中间值作为高温热推进的工程假设。另据{link('fusion', '直接聚变驱动器研究')}测试 10,000 秒这一更激进的情形。后者来自建模估计，未验证数百千牛级推力。"
            )
            + h("以相同推力飞行，喷得越快，流率越低")
            + p(
                "每个阀门都按推力大小累计冲量，对喷也要计费。理想喷流动能功率为 Fvₑ/2，喷速提高五倍，耗剂降到五分之一，功率却变成五倍。背包和腿部的推力分配仍受供给、力矩配平和方向约束。"
            )
            + note(
                "数据换算",
                "历史 220 秒比冲结果乘以 0.11，得到片中 2,000 秒下的等效耗剂。新试验已按新比冲记账。飞行段内各刚体质量固定，改变比冲仅换算耗剂与理想功率。",
            ),
            "propulsion/engines.csv　·　propulsion/ledger.csv",
        )
        w = self.d["winners"]
        rows = [
            [
                GOALS[k],
                {"ambac": "纯肢体", "hybrid": "协同", "jets": "仅喷口"}[r["kind"]],
                f"{r['duration_s']:.3f}",
                f"{r['propellant_kg'] * 0.11:.3f}",
                f"{100 * r['peak_utilization']:.2f}%",
                f"{r['positive_work_J'] / 1000:.2f}",
            ]
            for k, r in w.items()
        ]
        self.add(
            "race",
            page(
                "同一目标，四种最优动作",
                "十二轴基准质量 60 t，从静止出发。目标航向 17°、俯仰 −21°、滚转 33°，最短转角 44.736°。限时 18 秒，要求四肢复位。",
            )
            + table(
                ["优先项", "方式", "用时 / s", "耗剂 / kg", "峰值利用率", "正功 / kJ"], rows, tint=(0,)
            )
            + small(
                "分级力矩组有 380 条通过筛选的记录，再复核入围者。表中最优仅指相应候选集，验证用的断控两秒不计入动作时间。"
            )
            + self.pair(
                "race",
                "同一时钟下，四台模型各自完成任务。",
                "最快与最省推进剂",
                "把最快方案换成纯肢体方案，要多花约 4.44 秒，关节正功增加至约 3.1 倍，换回约 1.25 kg 推进剂。要求末端复位的代价，在这个比较里两者都承担。",
            )
            + h("四个量怎样合成一项损失")
            + math("J = wₜ T/T₀ + wₘ m/m₀ + wₗ L + wᵥ W⁺/W₀")
            + p(
                "先排除撞击、超限和停稳失败的候选，再对可行解排序。T 是完成时间，m 是按总冲量换算的等效耗剂，L 为所有关节在全程的最大额定力矩利用率。W⁺ 将每个关节的正机械功率分别积分，负功不抵扣。"
            )
            + note(
                "怎样调权重",
                "可用 10 秒、10 kg、250 kJ 作为量纲基准。表中按单个指标及同分规则选择。混合排序时，若沿用 220 秒口径的旧权重，需要同步缩放质量基准才能保持相同偏好。",
            ),
            "experiment/graded/winners.csv　·　experiment/graded/experiment.json",
        )
        self.add(
            "strength",
            page(
                "峰值负荷要按各关节自己的额定值算",
                "在零耗剂轨迹上，绝对力矩最大的关节是左髋。最接近自身上限的却是右肩。把所有电机看成同一规格，会改变这个判断。",
            )
            + math("L = max<sub>j,t</sub> |τⱼ(t)| / τ<sub>j,max</sub>　　 W⁺ = ∫ Σⱼ max(τⱼ q̇ⱼ, 0) dt")
            + table(
                ["单轴设计", "数量", "额定值 / kN·m", "零耗剂轨迹的分组峰值 / kN·m"],
                [
                    [
                        title,
                        n,
                        f"{limit:.2f}",
                        f"{max(v for j, v in w['fuel'].items() if j.startswith(code + '_') and j.endswith('_Nm')) / 1000:.2f}",
                    ]
                    for title, code, n, limit in [
                        ("肩部", "shoulder", 4, 90.4656),
                        ("肘部", "elbow", 2, 55.8758),
                        ("髋部", "hip", 4, 126.3858),
                        ("膝部", "knee", 2, 110.4213),
                    ]
                ],
            )
            + p(
                "左髋约 123.11 kN·m，占其上限的 97.4%。右肩俯仰承担 89.22 kN·m，占 98.6%。这些额度是同一 1,200 kN·m 总预算下的一组分配，用于研究相对强弱。"
            )
            + h("关节不动，也可能出力")
            + p(
                "喷口作用于可动连杆，电机需要反力矩才能保持关节角不变。即使 W⁺ 为零，电机仍可能耗电和发热。把零正功方案和低峰值方案都拉到 18 秒，前者峰值为 3.60%，后者为 2.39%。"
            )
            + h("强度排序有多敏感")
            + p(
                "保持总额度不变，等额度、分级和偏重末端的三组设计中，最低负荷方案的瓶颈依次变成右膝、左髋、右膝。该结论只适用于这组路径与额定值。"
            )
            + note(
                "更快的代价",
                "另一个六轴偏航案例用 3 秒完成 180°，需要约 37.2 MN·m 单关节峰值、514 MW 峰值正功率和 760 MJ 正功。这里没有乘员耐受与结构寿命验证。",
                True,
            ),
            "experiment/{graded,equal,distal}/winners.csv",
        )

    def fleet(self):
        d = self.d
        craft = d["craft"]
        source = {
            "rx78": link("rx", "万代 221"),
            "zaku": link("za", "万代 815"),
            "ball": link("ba", "万代 424"),
            "zeong": link("ze", "万代 222"),
            "oggo": link("og2", "EX 35"),
        }
        self.add(
            "fleet",
            page(
                "让五台机体面对同一项任务",
                "各机从自身准备姿势静止出发，绕单位方向 (−1, 1, 1) / √3 转动 30°。两秒断控观察内仍要保持目标姿态。",
            )
            + table(
                ["机体", "高度 / m", "全备 / t", "推力预算 / kgf", "尺度出处"],
                [
                    [
                        IDS[k],
                        f"{craft[k]['height']:.1f}",
                        f"{craft[k]['mass'] / 1e3:.1f}",
                        f"{craft[k]['kgf']:,.0f}",
                        source[k],
                    ]
                    for k in NAMES
                ],
            )
            + small(
                f"高达、扎古取头顶高。铁球与吉翁号取全高。食人魔取{link('og', '包装所列紧凑外廓')}。扎古、吉翁号和食人魔的总推力采用{link('uc')}，以下分机列出版本差异。"
            )
            + h("模型负责回答不同的问题")
            + p(
                "本片的外观取自提供的五台机体和装备文件。骨架给出安装关系，网格定位喷口、检查遮挡并渲染回放。动力学另用带质量、惯量和接触体的简化多刚体。装甲分件、玩具活动角度和外观体积都不足以直接确定机械参数。"
            )
            + h("换一副骨架，能沿用过去的动作吗？")
            + meters(
                [("全量换装后重放", "0"), ("重解关节路径", "114"), ("加入净空约束", "135")], 135, "/ 135"
            )
            + p(
                "首轮换装中，直接重放有 65 条未通过前向检查，另 70 条没满足终点要求。用新惯量重解，再把近接触点的雅可比纳入搜索，最终 135 项全部通过。只换主喷口的对照也通过 135 项。"
            )
            + note(
                "自由终姿",
                "五机对照允许关节停在新位置，所有轴至少保留 1% 的归一化行程余量。它不能保证下一步任意给定动作都可达。",
            ),
            "fleet/fields.csv　·　twin/profiles/ms/README.md",
        )

        def mode(r):
            return {"dry": "纯肢体", "jets": "仅喷口"}.get(r["kind"], "协同")

        self.add(
            "dryfleet",
            page(
                "无腿机体也能靠内部动作转身",
                "同一转角下，两台人形机体能一次完成。铁球、吉翁号和食人魔需要更长的动作序列，打开喷口通常能显著缩短时间。",
            )
            + h("纯肢体可行解的用时")
            + meters([(NAMES[k], f"{craft[k]['dry']:.2f}") for k in NAMES], 90, "s")
            + table(
                ["机体", "最快方式", "用时 / s", "耗剂 / kg", "正功 / kJ", "峰值负荷"],
                [
                    [
                        NAMES[k],
                        mode(r),
                        f"{r['time_s']:.2f}",
                        f"{r['fuel_kg'] * 0.11:.2f}",
                        f"{r['work_kJ']:.2f}",
                        f"{r['load'] * 100:.2f}%",
                    ]
                    for k in NAMES
                    for r in [craft[k]["wins"]["time"]]
                ],
            )
            + p(
                "在 18 秒内按单项指标选取可行方案。同分先比用时，再比推进剂，最后由轨迹编号打破平局。由此，吉翁号有两条 4.04 秒的方案，最快列选中了耗剂较少的协同方案。"
            )
            + h("如果只强化关节")
            + p(
                "让原有纯肢体轨迹加快四倍，同时把速度上限提高到四倍、额定力矩提高到十六倍。无重力、相同路径、从静止出发时，几何转角不变，理论峰值功率接近原来的 64 倍。"
            )
            + note(
                "时限改变选择",
                "高达缩至 0.32 秒，峰值正功率约 30.41 MW。吉翁号仍需 21.80 秒。食人魔可缩至 12 秒，能在本时限内不用推进剂转身。",
            ),
            "fleet/verified.csv　·　fleet/turns.csv　·　power/free.csv",
        )
        self.add(
            "maps",
            page(
                "把全向加速度画在球面上",
                "一个方向能推多快，要同时检查同一时刻的合力、合力矩和各关节负荷。喷口分布很不均匀，单报峰值会漏掉侧向弱点。",
            )
            + self.still(("maps", "允许提前 0.50 秒调向后的分布。亮区代表该方向的可用加速度更大。"))
            + table(
                ["机体", "T / m", "即时最强", "预摆最强", "预摆最弱", "预摆均值", "≥ 0.5 面积"],
                [
                    [
                        NAMES[k],
                        *[
                            f"{x:.3f}"
                            for x in (
                                a["ideal_m_s2"],
                                a["max_m_s2"],
                                b["max_m_s2"],
                                b["min_m_s2"],
                                b["mean_m_s2"],
                            )
                        ],
                        f"{b['area_05_pct']:.1f}%",
                    ]
                    for k in NAMES
                    for a, b in [
                        (find(d["fields"], id=k, mode="instant"), find(d["fields"], id=k, mode="swing"))
                    ]
                ],
                "compact",
            )
            + small(
                "加速度单位为 m/s²。T / m 只假想所有推力同向。每台在 2,562 个方向求解，均值与覆盖率按球面面积加权。极值仅取采样点。"
            )
            + p(
                "准备姿势下要求角加速度和关节加速度都为零。单向阀、供给预算、关节额定值、喷流净空和可调时间同时生效。先分配满足条件的推力，再由正向动力学检查。最强方向通常与机体坐标轴不重合。"
            ),
            "fleet/fields.json　·　replay/measurements.json",
        )
        cases = {
            "rx78": (
                "用肩甲引导侧推",
                "取 RX-78-2 满载 60 t 与 55,500 kgf。THE ORIGIN 的 RX-78-02 有独立头顶高记录，质量与总推力在这里借用经典型。当前模型按提供的 RX-78-2 对齐。",
                "两肩各两道百叶窗与上臂共同运动，肘部可以独立转动。背包双主口容许偏转 15°，摆速上限 30°/s，足底每侧两口。激活某个方向前还要检查盾牌、腿部和肩甲。",
                "允许提前半秒调向，最强加速度由 0.982 增到 7.558 m/s²，约为原来的 7.7 倍。最弱方向仍约 0.306 m/s²。需要连续闪避时，应先保留另一方向的侧推通道。",
                ("rx", "gto"),
            ),
            "zaku": (
                "同一外观，两种推力记录",
                "外观为提供的绿色 MS-06。研究沿用 MS-06S 的全备质量、推力资料和对照编号，不能据此判断外观的具体子型。主算例用 51,600 kgf，另算 48,500 kgf。",
                "两个背部主口采用与高达相同的摆角和摆速，足底每侧一个通道。部分辅助口向外移动 0.22 米属于工程改型。载荷或前臂位置改变后需要重新检查遮挡。",
                "较低推力预算下，预摆后最强方向由 5.221 降到 4.907 m/s²，约降低 6%。最弱方向从 0.068 降到 0.064 m/s²。布局造成的方向差异远大于两档总推力之间的差异。",
                ("za", "uc"),
            ),
            "ball": (
                "短臂的价值",
                "按单炮型全高 12.8 m、全备 25 t 配准，尺度包括炮架和钳端。炮管仰角和双臂起姿没有唯一标准。机械臂主动转姿是本研究增加的动作能力。",
                "炮座附近标记四向姿控口。向后的一路在准备构型被遮挡，保留测点并关闭阀门。两条短臂转动惯量有限，可以通过重复动作累积转角。",
                "四个目标分别选出四条轨迹。与仅喷口相比，最快的协同解提前 0.64 秒，代价是多消耗少量推进剂并产生正功。纯肢体仍能在 18 秒内完成。",
                ("ba",),
            ),
            "zeong": (
                "让裙底推力参与转向",
                "取 MSN-02 全高 17.3 m、全备 231.9 t。对齐外观时按含角高处理。假设两条手臂能够主动交换角动量。下表按双手在位计算，分离后另作三体回收。",
                "裙底前两大口和后五小口分别允许偏转 3.9° 与 8°。胸前两口和背后两口斜向下，仅作前后调向，幅度假设为 ±15° 与 ±12°。腰部圆形结构按武器处理。",
                "纯肢体方案需要 87.20 秒。喷口协同缩短到 4.04 秒，依赖准备姿势与主喷口分配。即使不预摆，最强方向也达 7.117 m/s²，来自相对集中的裙底推力。",
                ("ze", "ze2", "uc"),
            ),
            "oggo": (
                "圆筒上的喷口有多少可用？",
                "紧凑外廓取长 11.6 m、宽 14.7 m、高 7.8 m。收起和展开机械臂时包络差异很大。用紧凑尺寸确定比例，再分别量取活动部件的位置。",
                "两端各三个小口沿圆周间隔约 120°，筒身中央另有两个。左端的两路与载荷冲突，中间两路与筒壁重叠。严格净空试验中关阀，保留测点供改型复核。",
                "纯内部动作要 48 秒，最快的是 3.44 秒的仅喷口解。允许更长时间时，协同能把等效耗剂降到约 0.90 kg。预摆对这组固定准备姿态的方向极值没有明显改善。",
                ("og", "og2", "uc"),
            ),
        }
        for k, (topic, why, nozzles, take, refs) in cases.items():
            x = craft[k]
            fld = find(d["fields"], id=k, mode="swing")
            q = data("replay/" + k)
            vals = [
                ("基准高度", f"{x['height']:.1f} m"),
                ("全备质量", f"{x['mass'] / 1000:.1f} t"),
                ("关节轴数", str(len(q["joints"]))),
                ("推力预算", f"{x['kgf'] * 9.80665 / 1000:.1f} kN"),
                ("纯肢体用时", f"{x['dry']:.2f} s"),
            ]
            plate = (
                f'<div class="profile"><img alt="{NAMES[k]}" src="{image(k)}"><section>'
                + "".join(f"<div>{a}<b>{b}</b></div>" for a, b in vals)
                + "</section></div>"
            )
            rows = [
                [
                    GOALS[id_],
                    mode(r),
                    f"{r['time_s']:.2f}",
                    f"{r['fuel_kg'] * 0.11:.3f}",
                    f"{r['load'] * 100:.3f}%",
                    f"{r['work_kJ']:.3f}",
                ]
                for id_, r in x["wins"].items()
            ]
            self.add(
                k,
                page(NAMES[k] + "　" + topic)
                + plate
                + p(why)
                + p(nozzles)
                + h(IDS[k] + "　30° 三轴转姿，限时 18 秒")
                + table(
                    ["任务", "入选方式", "秒", "耗剂 / kg", "峰值利用率", "正功 / kJ"],
                    rows,
                    "compact",
                    tint=(0,),
                )
                + small(
                    "准备姿势预摆后，各机体轴向的加速度为 "
                    + "　".join(
                        f"{n} {fld[a]:.2f}"
                        for a, n in zip(
                            ("forward", "back", "left", "right", "up", "down"),
                            "前后左右上下",
                            strict=True,
                        )
                    )
                    + " m/s²。"
                )
                + note("解读", take)
                + cite(*refs),
                f"replay/{k}.json　·　fleet/turns.csv",
            )

    def render(self, proof=False):
        articles = [self.cover()]
        raw = [
            ("open", self.contents() if not proof else "", "随片目录　·　影片与本报告共用章节编号"),
            *self.raw,
        ]
        for i, (name, body, path) in enumerate(raw, 2):
            q = self.shots[name]
            cc = int(q["chapter"])
            first = f'<a href="#p2"><span class="brand">AMBAC</span>  {cc:02}　{CHAPTERS[cc - 1]}</a>'
            title = f'<div class="kicker">{first}<span>影片　{short(q["at"] / FPS)}</span></div>'
            marker = f"<footer><span>{path}</span><span>{i:02}　/　{len(raw) + 1:02}</span></footer>"
            articles.append(
                f'<article id="p{i}" class="paper">{title}<main>{body}</main>{marker}</article>'
            )
        script = """const sheets=[...document.querySelectorAll('.paper')];function size(){for(const e of sheets)e.style.zoom=Math.min(1,(innerWidth-10)/900)}size();addEventListener('resize',size);"""
        html = f'<!doctype html><html lang="zh-CN"><head><meta charset="UTF-8"><title>{TITLES}</title><meta name="viewport" content="width=device-width,initial-scale=1"><style>{(HERE / "report.css").read_text()}</style></head><body>{"".join(articles)}<script>{script}</script></body></html>'
        path = (WORK / "tmp" if proof else OUTPUT) / "report.html"
        path.write_text(html)
        with sync_playwright() as p:
            browser = p.chromium.launch(channel="chrome", args=["--disable-dev-shm-usage"])
            tab = browser.new_page(viewport={"width": 1000, "height": 1320})
            tab.goto(path.as_uri())
            tab.evaluate(
                "async()=>{await document.fonts.ready;await Promise.all([...document.images].map(img=>img.decode()))}"
            )
            box = tab.evaluate("""()=>[...document.querySelectorAll('article')].slice(1).map(el=>{
            const bottom=el.querySelector('main').getBoundingClientRect().bottom
            return [el.id,Math.round(el.querySelector('footer').getBoundingClientRect().top-bottom),el.querySelector('h1')?.innerText, [...el.querySelectorAll('td,th,h1,table,.profile')].filter(e=>e.scrollWidth>e.clientWidth+2).map(e=>e.textContent.slice(0,9))]
            })""")
            for row in box:
                print(*row)
            tab.pdf(
                path=path.with_suffix(".pdf"),
                print_background=True,
                prefer_css_page_size=True,
                tagged=True,
                outline=True,
            )
            browser.close()
        if not proof and any(row[1] < 8 for row in box):
            raise ValueError("Page overflow")

    def operations(self):
        rows = []
        for r in self.d["departures"]:
            name = NAMES[r["case"]]
            cols = [
                "exit_m_s",
                "radius_m",
                "speed_at_radius_m_s",
                "lateral_at_radius_m_s2",
                "lateral_m_s2",
            ]
            rows.append(
                [
                    name,
                    *[f"{float(r[k]):.2f}" for k in cols],
                    f"{float(r['fuel_kg']) * 0.11:,.1f}",
                    f"{float(r['work_kJ']):.2f}",
                ]
            )
        self.add(
            "retreat",
            page(
                "后撤六十米，能转多急？",
                "从静止出发，11.2 秒后通过正后方六十米处，速度为 24 m/s。随后用 12 秒变向，再沿目标方向加速 2 秒。关机后还要保持 2 秒。",
            )
            + self.still(
                ("retreat", "背包和足底随肢体调整推力方向。"), ("radius", "比较转弯时的速度与曲率。")
            )
            + h("相同门点和时间预算下的实测值")
            + table(
                ["机体", "末速度", "最小半径", "该时速度", "该时 a⊥", "峰值 a⊥", "耗剂 kg", "正功 kJ"],
                rows,
                "compact",
                tint=(1,),
            )
            + small(
                "速度为 m/s，半径为 m，a⊥ 为垂直于速度的加速度，单位 m/s²。末速度取 25.2 秒关机时刻。"
            )
            + p(
                "每 40 毫秒用速度增量求加速度，去掉与平均速度同向的分量。半径 R = v² / a⊥。高达在 15.42 秒转弯最紧，17.46 秒才达到法向加速度峰值。扎古的半径最小，过弯时也较慢。"
            )
            + p(
                "若锁住关节，高达与扎古的末速降至 109.71 和 70.77 m/s，推进剂用量也随之减少。铁球展臂至 70° 协助调向。吉翁号与食人魔这次保持关节静止。"
            )
            + note(
                "角度要分开读",
                "机体绕自身轴滚转 180°。质心速度相对初始后撤方向只改变了 33.23°，末速度仍然有很大的向后分量。",
            ),
            "ms/departures/summary.csv　·　replay/measurements.json",
        )

        self.add(
            "spin",
            page(
                "撞击之后，如何停止自旋？",
                "给十二轴基准机体一个初始角速度 (2, −1, 3) °/s，初始总角动量大小为 57.53 kN·m·s。两次都跟踪同一条关节目标轨迹。",
            )
            + self.still(
                ("spin", "比较总角动量与机身角速度。"), ("impact", "吉翁号手臂撞击躯干，画面慢放。")
            )
            + table(
                ["16.36 秒后", "机身角速率", "姿态误差", "剩余角动量", "等效耗剂"],
                [
                    ["关闭喷口", "3.36 °/s", "16.74°", "57.53 kN·m·s", "0 kg"],
                    ["协同卸载", "< 10⁻⁸ °/s", "< 10⁻⁸°", "< 10⁻⁸ kN·m·s", "0.913 kg"],
                ],
                tint=(1,),
            )
            + p(
                "伸展肢体可以降低机身角速度，也可以临时用运动部件储存角动量。若冲击带来了净角动量，要求所有部件最终一起停住，就需要外力矩。净漂移也要靠外冲量消除。"
            )
            + h("打开自接触，冲量怎样传到躯干？")
            + p(
                "对五机的肢体与躯干、两台人形的脚与脚，分别以 12 和 28 °/s 入射。记录接触力积分，再复核各连杆子树的动量变化。14 组均能在主动控制下恢复。"
            )
            + p(
                "吉翁号高速档被动碰撞传递 54.48 kN·s 的法向冲量。与禁止接触的对照相比，躯干角速度相差 2.56 °/s。加入主动控制，法向冲量降至 47.37 kN·s。"
            )
            + note(
                "内部冲量的边界",
                "把初态总角动量配成零后，另 14 组都能关喷口停稳。碰撞能耗散机械能，系统内部成对出现的接触冲量仍相互抵消。",
            ),
            "spatial/spin.csv　·　ms/contacts/summary.csv　·　ms/contacts/ambac/",
        )

        self.add(
            "recovery",
            page(
                "失去一条手臂之后",
                "恢复控制要知道关节当前的位置、速度和可用状态。锁死、脱落和完全失驱会留下三种不同的动力学系统。",
            )
            + table(
                ["故障", "模型如何更新", "后续动作"],
                [
                    ["锁死", "用固定连接保留质量和惯量", "重算可用喷口与作用臂"],
                    ["脱落", "扣除离去部分携带的动量", "重算质心、惯量和阀组"],
                    ["失驱", "保留关节自由度，驱动力矩为零", "预测被动摆动并预留限位余量"],
                ],
                "compact left",
            )
            + p(
                "在复合机动中插入偏心冲击、锁死或肢体脱落，22 组最终都恢复。四组人形冲击任务的关节转速短时超限，最高达额定值的 1.36 倍。还需要单独检查结构承受能力。"
            )
            + self.pair(
                "recovery",
                "铁球用尚能活动的右臂让出喷口。",
                "一个容易漏掉的恢复动作",
                "左臂已锁死。右臂遮住 7 号阀，1.6 秒又失去 9 号阀。保持原姿 90 秒仍未恢复。把右臂外展角从 6° 调到 20°，7 号阀重新可用，22.16 秒达标。",
            )
            + h("两组试验分别说明了什么？")
            + p(
                "铁球使用早期安装座改型，两个阀移位约 70 mm，总推力不变。先筛选能让开喷流的姿势，丢阀时重新求解。允许双臂一起选姿后，168 组均通过，含 60 组留出样本。"
            )
            + p(
                "另取八种自由摆动的失驱关节，要求两档步长都在 48 秒内恢复。无阻尼时有 2 组通过，加入假设的被动阻尼后有 7 组通过，食人魔的转鼓仍然失败。"
            )
            + note(
                "适用范围",
                "铁球案例来自增加炮座四向小喷口之前的布局。它验证了选姿逻辑。更换阀位之后仍要重新检查遮挡与故障可控性。",
                True,
            ),
            "ms/events/　·　ms/passive/　·　ms/guidance/paired.csv",
        )

    def gravity(self):
        self.add(
            "uniform",
            page(
                "重力改变了多少转身时间？",
                "用相同初态和关节动作，在零重力、月面和地球三种环境中自由飞行。暂时拿走地板，关闭喷口，忽略大气与重力梯度。",
            )
            + self.still(
                ("uniform", "同一时刻，朝向相同，高度不同。"),
                ("stance", "双脚支撑时，地面能够传递力矩。"),
            )
            + table(
                ["环境", "重力 / (m/s²)", "1.28 秒后下落", "从静止下落 2 米"],
                [
                    ["零重力", "0", "0 m", "不会自行下落"],
                    ["月面", "1.624", "1.33 m", "1.57 s"],
                    ["地球", "9.80665", "8.03 m", "0.64 s"],
                ],
            )
            + p(
                "均匀重力通过质心，对整机质心的合力矩为零。两台人形机体在三种环境中的朝向差均小于 2.1 × 10⁻¹⁴ 度。表中最后一列只计算质点自由落体，屈腿会改变脚底净空。"
            )
            + h("脚一着地，就要检查支撑力")
            + p(
                "左右脚的载荷会随姿势转移。高达在地球上用居中的压力目标移重，左踝所需力矩达到额定值的 120.3%。把压力目标后移 0.34 米，最吃力的关节变成膝盖，最大利用率降到 78.5%。"
            )
            + p(
                "扎古保留居中的压力目标即可通过，膝关节达到 92.7%。两台人形机体采用相同的地面摩擦系数 0.7，脚底自由接触，地面不主动固定脚掌。"
            )
            + note(
                "试验范围",
                "地面动作只评估高达和扎古。其余三机缺少相应的着地和行走结构，零重力下的测量结果已在第 4 章给出。",
            ),
            "gravity/freefall.csv　·　gravity/contact.json",
        )

        moon = [
            find(data("gravity/contact"), vehicle=k, id="lunar", step_s=0.00025)
            for k in ("rx78", "zaku")
        ]
        earth = [r for r in data("power/jump") if r["step_s"] == 0.00005 and r["servo_x"] > 1]
        self.add(
            "lunar",
            page(
                "离地之后再转十度",
                "双脚蹬地，等两脚完全离开地面再执行内部动作。落地后还要让姿态和速度重新稳定。全程不使用喷口。",
            )
            + self.still(("lunar", "月面起跳。腾空期间的转角单独计量，排除蹬地和落地转向。"))
            + table(
                ["工况", "机体", "腾空时间", "空中转角", "力矩利用率", "速度利用率"],
                [
                    [
                        "月面基准" if r in moon else "地球强化",
                        NAMES[r["vehicle"]],
                        f"{r['air_s']:.3f} s",
                        f"{r['turn_in_air_deg']:.3f}°",
                        f"{r['torque_fraction']:.1%}",
                        f"{r['speed_fraction']:.1%}",
                    ]
                    for r in moon + earth
                ],
                "compact",
            )
            + p(
                "月面设定离地竖直速度 2.12 m/s。若在地球上以相同速度起跳，等高返回只需 0.432 秒。把原动作压进这段时间，高达和扎古的髋关节转速分别需要基准的 5.45 与 5.63 倍。"
            )
            + note(
                "强化条件",
                "将额定力矩提高到 16 倍、转速上限提高到 4 倍，起跳速度目标提高至 5.21 m/s，并把伺服响应加快约 2.46 倍。仅提高额定值而保留原响应时，扎古未通过落地检查。",
            ),
            "gravity/contact.json　·　power/jump.json",
        )
        steps = data("steps/gait-refined")
        gait = []
        for task, c, label in [
            ("straight", "tuned", "地球直行"),
            ("arc", "tuned", "地球弯道"),
            ("pivot", "tuned", "地球转身"),
            ("arc", "fast", "地球强化弯道"),
            ("arc", "moon", "月面弯道"),
        ]:
            a, b = [find(steps, vehicle=k, case=c, task=task) for k in ("rx78", "zaku")]
            gait.append(
                [
                    label,
                    f"{a['command_window_s']:.3f} s",
                    *[
                        v
                        for r in [a, b]
                        for v in [f"{r['displacement_m']:.2f} m", f"{r['final_yaw_deg']:.2f}°"]
                    ],
                ]
            )
        self.add(
            "walk",
            page(
                "先把重量交给下一只脚",
                "双足行走分为落脚规划、支撑力预估、全身修正和自由接触验证。机体必须靠关节力矩完成动作，仿真中没有外力托住躯干。",
            )
            + self.still(("walk", "换脚前移动压力中心。"), ("pivot", "用脚印方向控制转弯与转身。"))
            + p(
                "先用线性倒立摆模型，根据下一串脚印预估质心运动。用整体惯量和四肢加速度修正压力中心，摆臂配合躯干倾斜。最后检查支撑脚滑动、摆动脚净空、关节限值及站稳后的漂移。"
            )
            + table(
                ["四步任务", "指令时长", "高达位移", "转角", "扎古位移", "转角"],
                gait,
                "compact",
                tint=(1,),
            )
            + small(
                "指令时长只覆盖动作窗口。另有准备、稳定和观察时间，例如地球基准弯道整段记录长 38.656 秒。原地转身允许质心小幅偏移。"
            )
            + h("为什么同一节奏不能直接照搬？")
            + p(
                "地球弯道节奏缩至 8.88 秒时，高达通过，扎古髋部力矩超限。放慢至 10.656 秒，两台都能完成。力矩和转速分别升至 4 倍和 2 倍后，可用 5.49 秒完成。月面采用更长的换脚时间。"
            )
            + cite("lip", "pratt", "dlr"),
            "steps/gait-refined.json　·　ambac/twin/ms_walk.py",
        )
        brackets = csvrows("balance/brackets")
        rows = []
        for k in ("rx78", "zaku"):
            for r in brackets:
                if r["vehicle"] != k or r["scale"] != "1.0" or r["torque_x"] == "16.0":
                    continue
                rows.append(
                    [
                        NAMES[k],
                        "地球" if float(r["gravity"]) > 2 else "月面",
                        "基准" if r["torque_x"] == "1.0" else "强化",
                        *[f"{float(r[x]):.3f} s" for x in ["fall_s", "low_s", "high_s"]],
                    ]
                )
        self.add(
            "tipping",
            page(
                "十八米的机体，来得及纠偏吗？",
                "绕脚尖从临界角外 2° 倒至 35°，两台相似模型用时相差 3.16 倍。",
            )
            + band(("1.8 米缩尺对照", "1.243 s"), ("18 米高达", "3.930 s"), ("时间比", "√10"))
            + p("相似形状下，倾倒时间随 √(长度 / 重力加速度) 增长。")
            + self.pair(
                "push",
                "同样的扰动与延迟，两种关节上限。",
                "解锁后再推一下",
                "在质心附近向前推 0.1 秒。其他关节维持姿势，只有踝部的平衡反馈延后接入。对每台机体逐步增加延迟，找到相邻的通过和失败样本。",
            )
            + table(
                ["机体", "环境", "关节", "锁定倾倒", "延迟仍通过", "再延迟失败"],
                rows,
                "compact",
                tint=(0, 4),
            )
            + small("强化指力矩上限 ×4、转速上限 ×2。月面与地球按相似的无量纲扰动比较。")
            + note(
                "如何使用这些数值",
                "这次高达接近四秒才倒下，踝部反馈晚到一秒就难以恢复。",
            ),
            "balance/brackets.csv　·　balance/refined.csv",
        )
        r = csvrows("hoist/lift")[0]
        self.add(
            "hoist",
            page(
                "单手举起一台扎古，需要多少力？",
                "用一个 74.5 吨的理想点载荷代替整台扎古。将它固定到高达左手附近，在地球重力下用三秒屈臂抬高 2.90 米。",
            )
            + self.still(("hoist", "载荷随手移动。握力、物体转动惯量、装甲接触和载荷变形均未模拟。"))
            + band(
                *[
                    (title, f"{float(r[x]):.2f} MN·m")
                    for title, x in [
                        ("肩部峰值", "shoulder_MNm"),
                        ("肘部峰值", "elbow_MNm"),
                        ("踝部峰值", "ankle_MNm"),
                    ]
                ]
            )
            + p(
                "把各关节额定力矩分别放大至自身基准的十倍。最接近上限的是左踝，达原额定值的 7.85 倍。重物势能增加 2.12 MJ，整机累计关节正功约 2.15 MJ，压力中心最小余量约 9.7 厘米。"
            )
            + note(
                "把手臂平伸会怎样？",
                "保持相同的下肢构型，把水平力臂增至约 5.97 米，静态支撑所需的压力中心超出边界 0.90 米。还需要移步、后仰或施加外力。",
                True,
            ),
            "hoist/static.csv　·　hoist/lift.csv",
        )

    def jumps(self):
        rows = []
        for case, label in [
            ("earth_free", "地球，关喷口"),
            ("earth_power", "地球，助推"),
            ("moon_free", "月面，关喷口"),
            ("moon_half", "月面，助推"),
            ("moon_sprint", "月面，提高初速并助推"),
        ]:
            a, b = [
                find(data("lift/jump"), case=case, vehicle=k, dt_s=0.00025) for k in ("rx78", "zaku")
            ]
            rows.append(
                [
                    label,
                    f"{a['jet_m_s2']:.2f}",
                    *[v for r in (a, b) for v in (f"{r['range_m']:.2f}", f"{r['fuel_kg'] * 0.11:.2f}")],
                ]
            )
        self.add(
            "fixed",
            page(
                "推力不够起飞，还能帮多少忙？",
                "满载时，即使所有推力同时朝上，高达与扎古在地球的推重比也只有 0.925 和 0.693。把腿锁住，单靠喷口无法从静止起飞。",
            )
            + self.still(
                ("fixed", "月面允许足底排气，双足离地。"), ("range", "在地球上比较有无空中助推。")
            )
            + p(
                "固定站姿下兼顾配平，可实现的向上推力除以质量分别为 2.608 和 2.082 m/s²。月面重力加速度为 1.624 m/s²，两台都能升起约一米并悬停。封住足底喷口，同一姿势无法完成。"
            )
            + h("允许蹬地，比较腾空期间的质心前移量")
            + table(
                ["工况", "空中助推", "高达 / m", "耗剂 kg", "扎古 / m", "耗剂 kg"],
                rows,
                "compact",
                tint=(1, 3),
            )
            + small(
                "空中助推按向上加速度分量计，单位 m/s²。地球组实测离地竖直速度约 6.95 m/s。月面前两组约 5.18 m/s，末组提高至约 6.98 m/s。扎古月面关喷口组落地后未及时站稳。"
            )
            + note(
                "脚底喷流与地面",
                "计算中不额外奖励地效。近地多股喷流可能改变底部和地面的压力分布，现有模型无法据此确认贴地滑行的收益。",
                True,
            )
            + cite("ground", "plume"),
            "lift/fixed.json　·　lift/jump.json",
        )

        bound = [
            find(data("bound/clearance"), case="running", vehicle=k, dt_s=0.00005)
            for k in ("rx78", "zaku")
        ]

        def compare(rs, pairs):
            return [[label, *[f"{r[key]:.{digit}f}" for r in rs]] for label, key, digit in pairs]

        self.add(
            "runup",
            page(
                "能跳过两台高达叠起来的高度吗？",
                "设置高 36 米、厚 1 米的虚拟障碍。直接给定最后一步的入射状态，水平速度 6 m/s，竖直向下 2 m/s。没有模拟此前的助跑。",
            )
            + self.still(
                ("runup", "最后一步先屈膝，再伸展发力。"), ("wall", "用碰撞盒检查越过墙体的全过程。")
            )
            + p(
                "双脚接触地面约 55 毫秒后开始蹬伸，发力约 87 毫秒。背包在离地前参加推进，随后喷口提供约 1.75 m/s² 的向上加速度。以相同离地速度计算完全关机的弹道升高量，作为对照。"
            )
            + table(
                ["地球重力，积分步长 0.05 ms", "高达", "扎古"],
                compare(
                    bound,
                    [
                        ("实测竖直离地速度 / (m/s)", "vz", 3),
                        ("若从离地起关机，质心升高 / m", "same_entry_coast_m", 2),
                        ("继续助推，质心升高 / m", "rise", 2),
                        ("最高点附近足底高度 / m", "apex_sole_m", 2),
                        ("所有碰撞盒最小过墙净空 / m", "wall_margin_m", 3),
                        ("腾空期间水平位移 / m", "range_m", 2),
                        ("等效耗剂 / kg", "fuel_kg", 2),
                    ],
                ),
                "compact",
                tint=(4,),
            )
            + p(
                "两台机体通过了这道虚拟墙，扎古的余量更小。缩短水平行程并改变障碍位置后，扎古最小净空只剩约 1.7 厘米。只观察质心顶点会漏掉脚尖、脚跟和身体倾斜的影响。"
            )
            + note(
                "反事实对照",
                "约 32 米的弹道升高量已经包含离地前喷口的贡献。不能把它解释成单凭腿部就能达到的高度。",
            ),
            "bound/clearance.json　·　running / short",
        )
        motors = [
            r
            for r in csvrows("bound/motors")
            if r["case"] == "running" and r["vehicle"] == "rx78" and float(r["step"]) == 0.00005
        ]
        names = [
            "肩俯仰",
            "肩外展",
            "肩旋转",
            "肘屈伸",
            "髋俯仰",
            "髋外展",
            "髋旋转",
            "膝屈伸",
            "踝侧倾",
            "踝俯仰",
        ]
        axes = [r for r in motors if r["axis"].endswith("_l")]
        self.add(
            "pulse",
            page(
                "要付出多大的关节负荷？",
                "用强度不同的关节模拟科幻设定。表中上限是本次极限动作的短时假设，实际峰值取高达助跑越障轨迹的左右较大值。",
            )
            + table(
                ["关节轴", "假设上限 MN·m", "峰值 MN·m", "限速 °/s", "峰值 °/s"],
                [
                    [
                        label,
                        f"{float(r['limit_Nm']) / 1e6:.0f}",
                        f"{max(float(a['peak_Nm']) for a in pair) / 1e6:.2f}",
                        f"{float(r['rated_deg_s']):.0f}",
                        f"{max(float(a['peak_deg_s']) for a in pair):.2f}",
                    ]
                    for label, r in zip(names, axes, strict=True)
                    for pair in [[a for a in motors if a["axis"][:-2] == r["axis"][:-2]]]
                ],
                "compact",
                tint=(4, 7, 9),
            )
            + h("离地与着地都很苛刻")
            + table(
                ["指标", "高达", "扎古"],
                compare(
                    bound,
                    [
                        ("蹬地峰值反力 / 自重", "takeoff_reaction_g", 1),
                        ("着地峰值反力 / 自重", "landing_reaction_g", 1),
                        ("关节合计峰值正功率 / MW", "peak_sum_MW", 1),
                    ],
                ),
                "compact",
            )
            + p(
                "推重比不足一，仍可通过地面反力积累向上动量。但此处蹬地与落地的峰值反力都在自重的五十倍左右。这个倍数是双脚合力与整机重量之比，不能直接当作驾驶舱加速度。"
            )
            + note(
                "证据的边界",
                "通过的是这组刚体、关节和接触参数下的轨迹。地面承载、脚底材料、内部传动、供电、散热和乘员保护都没有通过本试验得到验证。",
                True,
            ),
            "bound/motors.csv　·　bound/clearance.csv",
        )

        def take(key, case):
            return [find(data(key), vehicle=k, case=case, dt_s=0.00005) for k in ("rx78", "zaku")]

        wait = take("crouch/catch", "wait")
        self.add(
            "store",
            page(
                "蹲得更深，还是多等三秒？",
                "原地起跳单独试验。把膝关节从约 44° 弯到 99°，与只弯到 91° 对照。两种动作的离地速度都在 25 m/s 左右。",
            )
            + self.pair(
                "store",
                "同一离地目标下比较蹬地反力。",
                "行程比静止等待更直接",
                "增加八度屈膝行程，高达的蹬地峰值由自重的 58.70 倍降至 43.53 倍，扎古由 59.92 倍降至 44.07 倍。深蹲后单纯延长等待，跳高变化不到一厘米。",
            )
            + h("若把下蹲负功也回收到储能器")
            + p(
                "假设负机械功有 60% 能回收，低位等待期间高达与扎古的 1.38 和 0.976 MW 发电功率全部用于充能。统计发力阶段的功率缺口和累计能量缺口，喷口另计。"
            )
            + table(
                ["低位停留 3 秒", "高达", "扎古"],
                compare(
                    wait,
                    [
                        ("起跳前可用能量 / MJ", "ready_MJ", 2),
                        ("所需缓冲储能 / MJ", "buffer_required_MJ", 2),
                        ("还需提前充能 / s", "additional_charge_s", 2),
                        ("峰值放电功率 / MW", "buffer_peak_MW", 1),
                    ],
                ),
                tint=(1,),
            )
            + p(
                "即便充电没有额外损耗，高达也需要在下蹲之前就开始充能。若储能器早已充满，延长停留对这条固定关节轨迹没有直接收益。"
            )
            + note(
                "建模约定",
                "仿真驱动器按给定力矩工作。储能需求由轨迹反算，未构造实际能在约九十毫秒内输出这些功率的储能和传动装置。",
                True,
            ),
            "crouch/catch.json　·　shallower / now / wait",
        )
        catch = take("crouch/catch", "catch")
        coast = take("crouch/catch", "coast")
        self.add(
            "apex",
            page(
                "空中调姿，末段开喷口",
                "在深蹲起跳的最高点附近安排 1.55 秒无喷流窗口。收腿后让左右肢体错开，再回到空中姿势。下降时重新打开喷口，纠正余差并减小触地速度。",
            )
            + self.still(
                ("apex", "目标偏航 10°，关喷口完成主要转角。"), ("brake", "比较末段滑落与主动向上推。")
            )
            + table(
                ["同一起跳，末段策略不同", "高达", "扎古"],
                compare(
                    catch,
                    [
                        ("无喷流窗口内偏航 / °", "coast_yaw_deg", 3),
                        ("着陆站稳后姿态误差 / °", "hold_angle", 4),
                    ],
                )
                + [
                    [name, *[f"{a[key]:.2f} → {b[key]:.2f}" for a, b in zip(coast, catch, strict=True)]]
                    for name, key in [
                        ("触地速度 / (m/s)", "contact_speed_m_s"),
                        ("着陆关节吸收能量 / MJ", "descent_absorbed_MJ"),
                        ("全程等效耗剂 / kg", "fuel_kg"),
                        ("触地峰值反力 / 自重", "landing_g"),
                    ]
                ],
                "compact",
                tint=(2, 3),
            )
            + small("箭头左侧为关闭下降喷口，右侧为向上助推并匹配屈膝缓冲。两组在上升阶段都用过推进剂。")
            + h("下落仍在加速，为什么落地更轻？")
            + p(
                "向上推力对应约 1.8 m/s²，低于地球重力加速度。它使下落速度增长得更慢。与关闭喷口相比，两台机体着陆时关节要吸收的机械能都减少了约 15%。剩余速度仍由触地后的屈膝消除。"
            )
            + note(
                "不能把峰值下降全部归给喷口",
                "触地时序与缓冲轨迹也随之改变。峰值反力还对接触刚度与积分步长敏感，下一页同时列出十毫秒平均值。",
            ),
            "crouch/catch.csv　·　coast / catch",
        )
        reach = take("flare/approach", "reach")
        fault = []
        for c, label in [("fixed10", "沿用原计划"), ("retime10", "按实测重算")]:
            for r in take("flare/approach", c):
                fault.append(
                    [
                        NAMES[r["vehicle"]],
                        label,
                        f"{-1000 * r['timing_error_s']:.2f}",
                        f"{100 * r['landing_drift_m']:.2f}",
                        f"{r['avg_10ms_g']:.2f}",
                        "通过" if r["passed"] else "失败",
                    ]
                )
        self.add(
            "reach",
            page(
                "用最后六十八毫秒重排落脚",
                "对同一条原地起跳轨迹，在计划触地前关阀。根据实测高度、下降速度和剩余行程，调整双腿伸展与屈膝的时序，让支撑力分布得更均匀。",
            )
            + self.still(
                ("reach", "先伸脚，留出更长的缓冲行程。"),
                ("retime", "推力不足时按实测状态更新落脚时间。"),
            )
            + p(
                "正常推力下，把计划触地时刻提前 8 毫秒，增加约 20 厘米行程。高达和扎古的峰值反力分别为自重的 %.2f 和 %.2f 倍，10 毫秒滑动平均的最大值分别为 %.2f 和 %.2f 倍。提前到 12 毫秒时，扎古力矩需求达到额定的 129.6%%。"
                % (
                    reach[0]["landing_g"],
                    reach[1]["landing_g"],
                    reach[0]["avg_10ms_g"],
                    reach[1]["avg_10ms_g"],
                )
            )
            + h("把下降段实际推力削减 10%")
            + p(
                "关阀时，高达和扎古比预报位置分别低了 10.85 和 13.45 厘米。对同一机体保持喷口指令和实际耗剂相同，只切换双腿时序。"
            )
            + table(
                ["机体", "腿部策略", "早触地 ms", "脚底滑动 cm", "10 ms 峰值倍数", "判定"],
                fault,
                "compact",
                tint=(2, 3),
            )
            + note(
                "判据和局限",
                "脚底滑动上限 10 厘米。两台都能在实测后重排动作并站稳，但计算假设无额外测量和控制延迟，未证明能承受真实的测量噪声与地形误差。",
                True,
            ),
            "flare/approach.csv　·　reach / long / fixed10 / retime10",
        )

    def conclusions(self):
        self.add(
            "deploy",
            page(
                "吉翁号能一边转向，一边收回双手吗？",
                "把两手视为两个受控刚体。每手四个 20 kN 喷口，可偏转 32°。左右手实测伸出方向相差 46.38°，卷扬机最大收放速度为 4 m/s。",
            )
            + self.still(
                ("deploy", "两手异向飞离，线缆只传递拉力。"), ("wire", "母机仍在变向，双手先后对接。")
            )
            + p(
                "用只受拉的弹簧阻尼器表示缆线，刚度 200 kN/m，阻尼 6.5 kN·s/m，张力上限 24 kN。根据张力和作用点预先分配母机补偿推力，每 40 毫秒用姿态和速度误差修正。"
            )
            + table(
                ["时间 / s", "双手与母机的状态"],
                [
                    ["0", "双手弹出，母机承受每侧 16 kN·s 的反冲。"],
                    ["19.20 至 32.00", "母机速度方向转过 91.01°。右手先返航，左手随后返航。"],
                    ["53.28 与 56.36", "依次进入导向机构，横向误差 7.20 和 10.68 mm。"],
                    ["62.68", "双侧锁合前，母机速率为 1.301 m/s，角速率为 0.841 °/s。"],
                ],
                "compact left",
                tint=(3,),
            )
            + p(
                "母机沿途飞行 67.66 米，机身净转角 45.18°。三体合计等效耗剂约 135.44 kg。锁合时合并线动量和角动量，重新确定系统质心。"
            )
            + note(
                "缠绕检查",
                "在 12,536 个区间检查线缆扫过的区域与松弛余量。两缆最小净距下界约 12.06 米，最大相对绕转 3.86°。会交叉的改道指令在执行前被拒绝。模型未验证大幅松缆后的打结和自动解缠。",
            ),
            "ms/turn/README.md　·　ms/turn/turn/refined.json",
        )
        self.add(
            "guard",
            page(
                "持械和举盾如何改变控制？",
                "右手载荷随前臂运动，左臂盾牌会改变惯量和喷口净空。解算前要更新载荷、握持位置与遮挡状态。",
            )
            + table(
                ["机体", "右手装备选项", "对照载荷"],
                [
                    ["高达", "光束步枪、火箭筒、军刀柄", "每件 1.5 t"],
                    ["扎古", "机枪、火箭筒、热能斧", "每件 1.5 t"],
                ],
                "left",
            )
            + p(
                "两台机体共六件装备。按空手参数抬臂，机身偏转 2.10° 至 4.47°。把装备的质量和惯量加回前臂后，六组都能关喷口保持朝向。把载荷另改为 1.2 或 1.8 吨，十二组错配试验也都能通过重新配平恢复。"
            )
            + self.pair(
                "guard",
                "左前臂挂盾，移到机身前方。",
                "盾牌与肩部侧推能否兼得？",
                "假设盾重三吨。左臂外展、屈肘、旋转前臂，右臂和双腿补偿。四秒内完成举盾，关节正功约 343 kJ，喷口不出力。",
            )
            + h("把姿势固定，单独检查肩部喷口")
            + meters([("关闭左肩两口", "0.264"), ("保留左肩两口", "0.436")], 0.5, "m/s²")
            + p(
                "在同一个举盾末姿，左肩两个可用喷口把球面平均加速度提高约 65%。这个比例衡量的是侧推通道的贡献，不能用来推断任意举盾姿势都更灵活。"
            )
            + note(
                "简化方式",
                "装备的质量分配和三吨盾重为试验假设。防御动作只检查构型、控制和净空，不对盾牌的防护强度作判断。",
            ),
            "ms/gear/summary.csv　·　ms/gear/mass/summary.csv　·　ms/armed/README.md",
        )
        self.add(
            "throw",
            page(
                "甩盾和取刀，哪一步值得抢时间？",
                "右手始终持步枪。比较从预摆前开始计时、飞过六十米时的状态。过线时仍在加速或滑行，任务没有要求在终点刹停。",
            )
            + self.still(
                ("throw", "盾脱锁后，单独积分自由盾的运动。"), ("draw", "左手握住刀柄时，主喷口点火。")
            )
            + table(
                ["左手初态", "方案", "用时 / s", "耗剂 kg", "正功 kJ", "末速 m/s"],
                [
                    [start, action, f"{t:.3f}", f"{kg * 0.11:.2f}", f"{work:.1f}", f"{v:.2f}"]
                    for start, action, t, kg, work, v in [
                        ("已握柄", "保盾", 6.990, 980.90, 34.2, 28.54),
                        ("已握柄", "斜后甩盾", 6.864, 933.82, 636.8, 29.15),
                        ("已握柄", "轻侧甩", 7.688, 947.28, 56.6, 29.21),
                        ("刀在背包", "先取刀后点火", 12.387, 934.10, 188.4, 29.11),
                        ("刀在背包", "握柄同时点火", 8.401, 960.45, 318.5, 28.89),
                        ("刀在背包", "近距配平", 8.478, 951.78, 322.7, 28.58),
                    ]
                ],
                "compact",
                tint=(1, 4),
            )
            + p(
                "已握柄的 19 条通过轨迹中，斜后甩盾比保盾快 0.126 秒。盾带走动量，机体还减了重，但关节正功增加约 603 kJ，盾也无法继续使用。"
            )
            + p(
                "刀仍在背包时，4.24 秒握住刀柄即开启背包双口和足底四口，节约了 3.986 秒，代价是多用约 2.90 kg 推进剂。"
            )
            + note(
                "把终点改到三十米",
                "原并行方案 7.180 秒过线，刀臂还未配平。近距方案 6.32 秒亮刃，7.12 秒配平，7.237 秒过线。晚到 57 毫秒，换得 117 毫秒的就绪余量。",
            ),
            "ms/armed/README.md　·　ms/armed/draw/　·　ms/armed/rush/",
        )
        self.add(
            "boundaries",
            page(
                "这组试验能说明什么？",
                "在给定关节、推力和初始状态的多刚体模型里，AMBAC 可以改变最终朝向。控制的关键是区分目标朝向、总动量和下一步需要的姿势。",
            )
            + self.pair(
                "close",
                "五种机体使用同一套动量与能量账。",
                "如何选择策略",
                "零初始角动量、时间充裕时，先尝试纯内部动作。需要改航向、卸载冲击或赶上截止时间时，再加入喷口。着地后重新把接触力和足底净空纳入计划。",
            )
            + h("如何查回每条证据")
            + table(
                ["问题", "记录位置", "建议核对"],
                [
                    ["为何选择这条轨迹", "experiment/graded/", "候选、时间限制与逐轴额定值"],
                    ["五机是否可比", "fleet/turns.csv、fields.json", "姿态、推力供给和可达方向"],
                    ["重力与地面动作", "gravity/、steps/、balance/", "压力中心、延迟及落地保持"],
                    ["蹬地和空中助推", "bound/、crouch/、flare/", "功率、喷口积分与接触步长"],
                    ["有线手和装备", "ms/turn/、ms/armed/", "任务初态、锁合与终点判据"],
                    ["成片与数值", "chapters.json、replay/", "帧号、镜头名称与采样状态"],
                ],
                "compact left",
            )
            + small(
                "相对路径以 results/film 为起点。ms/ 指 results/twin/profiles/ms/，spatial/ 指 results/spatial/。原始表中有按 220 秒计算的历史耗剂，统一到 2,000 秒时乘 0.11。已按新比冲计算的结果不再折算。"
            )
            + h("哪些结论必须保留条件？")
            + p(
                "通过离散目标不能证明所有姿态都有解，候选集中胜出也不能证明全局最优。外观模型提供尺度和安装线索，关节、惯量、矢量偏角、真实喷流和接触材料仍需独立数据。跳跃结果尤其依赖假设的瞬时功率。"
            )
            + note(
                "复核入口",
                "正文页眉链接回目录。各章采用影片时间，图中时钟采用仿真时间。研究目录提供原始脚本、分镜与数据索引。",
            ),
            "results/film/README.md　·　scripts/documentary/　·　ambac/twin/",
        )


def main():
    doc = Report()
    doc.basics()
    doc.fleet()
    doc.operations()
    doc.gravity()
    doc.jumps()
    doc.conclusions()
    doc.render()


if __name__ == "__main__":
    main()
