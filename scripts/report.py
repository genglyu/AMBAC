"""Build a self-contained scientific report from recorded MuJoCo data."""

import csv
import json
import shutil
from pathlib import Path

import numpy as np
from playwright.sync_api import sync_playwright

if __package__:
    from .twin_appendix import attach
else:
    from twin_appendix import attach

ROOT = Path(__file__).resolve().parents[1]
R = ROOT / "results"
S = R / "spatial"
RED = "#cb3921"
TEAL = "#00768b"
SLATE = "#485566"
GOLD = "#ac660a"


def read(path):
    with path.open(encoding="utf8") as f:
        return list(csv.DictReader(f))


def traces(name):
    p = S / "traces" / f"{name}.npz"
    return np.load(p if p.is_file() else R / "traces" / f"{name}.npz")


def table(labels, rows, focus=-1):
    head = "".join(f"<th>{v}</th>" for v in labels)
    body = ""
    for i, row in enumerate(rows):
        body += (
            "<tr"
            + (' class="em"' if i == focus else "")
            + ">"
            + "".join(f"<td>{v}</td>" for v in row)
            + "</tr>"
        )
    return f"<table><thead><tr>{head}</tr></thead><tbody>{body}</tbody></table>"


def legend(labels):
    items = "".join(f'<span><i style="background:{c}"></i>{name}</span>' for name, c in labels)
    return f'<div class="legend">{items}</div>'


def plot(
    data,
    yticks,
    xmax,
    *,
    xticks=None,
    unit="s",
    width=690,
    height=170,
    points=False,
    xmin=0.0,
    markers=False,
):
    """Inline vector plot. All traces are sampled from actual state logs."""
    x0, x1 = 43, width - 35
    y0, y1 = height - 29, 14
    if xticks is None:
        xticks = np.linspace(xmin, xmax, 5)
    lo, hi = yticks[0], yticks[-1]

    def px(x):
        return x0 + (x - xmin) / (xmax - xmin) * (x1 - x0)

    def py(y):
        return y0 - (y - lo) / (hi - lo) * (y0 - y1)

    result = [f'<svg viewBox="0 0 {width} {height}" style="display:block;width:100%">']
    for val in yticks:
        y = py(val)
        color = "#98a0a4" if val == 0 else "#d8dcdf"
        result.append(f'<path d="M{x0} {y}H{x1}" stroke="{color}"/>')
        result.append(f'<text x="{x0 - 9}" y="{y + 4}" text-anchor="end">{val:g}</text>')
    for v in xticks:
        x = px(v)
        result.append(f'<path d="M{x} {y0}V{y1}" stroke="#d8dcdf" stroke-dasharray="2 4"/>')
        result.append(f'<text x="{x}" y="{y0 + 19}" text-anchor="middle">{v:g}</text>')
    result.append(f'<text x="{width - 2}" y="{y0 + 19}" text-anchor="end">{unit}</text>')
    for t, v, c in data:
        if points:
            for x, y in zip(t, v, strict=True):
                result.append(
                    f'<circle cx="{px(x):.2f}" cy="{py(y):.2f}" r="2.7" fill="{c}" opacity=".7"/>'
                )
        else:
            subset = np.unique(np.linspace(0, len(t) - 1, min(620, len(t)), dtype=int))
            coords = " ".join(f"{px(t[i]):.2f},{py(v[i]):.2f}" for i in subset)
            result.append(
                f'<polyline fill="none" stroke-width="2.1" stroke-linejoin="round" stroke="{c}" points="{coords}"/>'
            )
            if markers and c != SLATE:
                for x, y in zip(t, v, strict=True):
                    result.append(f'<circle cx="{px(x):.2f}" cy="{py(y):.2f}" r="4" fill="{c}"/>')
    return "".join(result) + "</svg>"


def bars(summary, names):
    data = []
    for k, title in names:
        r = summary[k]
        data.append(
            (
                title,
                [
                    float(r["propellant_kg"]) / 10,
                    float(r["positive_work_J"]) / 250000,
                    float(r["duration_s"]) / 10,
                ],
            )
        )
    maximum = max(map(lambda x: sum(x[1]), data))
    html = ""
    for title, vals in data:
        tags = "".join(
            f'<i style="width:{100 * v / maximum:.4f}%;background:{color}"></i>'
            for v, color in zip(vals, (TEAL, SLATE, RED), strict=True)
        )
        html += f'<div class="bar"><div>{title}</div><div>{tags}</div><b>{sum(vals):.3f}</b></div>'
    return legend([("推进剂", TEAL), ("关节正功", SLATE), ("时间", RED)]) + html


def render_views(page):
    page.goto((ROOT / "index.html").as_uri())
    page.wait_for_function("!!window.lab?.scene")
    return page.evaluate("""()=>{
      const scene=new lab.scene.constructor(document.createElement('canvas'));
      const db=Object.fromEntries(lab.db.cases.map(c=>[c.name,c]));
      const pics={};
      for(const [key,name,u,az,el] of [
        ['start','deep_fast',0,42,22],['fold','deep_fast',.405,42,22],['end','deep_fast',1,42,22],
        ['arm','platform',.48,-72,58],['fly','wheel',.47,-42,46],['back','turn',.55,-36,21],
        ['vectorjets','deep_fast',.25,36,20],['axesjets','axes_deep_fast',.20,36,20]]){
        scene.setCase(db[name]);scene.resize(key.endsWith('jets')?790:560,478);scene.az=az;scene.el=el;scene.showTrail=false;
        scene.draw(u);pics[key]=scene.canvas.toDataURL('image/jpeg',.96);
      }
      return pics;
    }""")


def strip(pics, items):
    html = "".join(
        f'<figure><img src="{pics[key]}" alt="{name}"><figcaption>{name}</figcaption></figure>'
        for key, name in items
    )
    return '<div class="strip">' + html + "</div>"


def page(n, title, tag, body):
    return f"""<section><header><b>AMBAC</b><span>零重力姿态控制实验</span><strong>{tag}</strong></header>
    <main><h1>{title}</h1>{body}</main>
    <footer><span>MuJoCo 4.2.0　/　RK4　/　零重力自由基座</span><b>{n:02d}　/　10</b></footer></section>"""


def document(pics):
    summary = {x["name"]: x for x in read(S / "summary.csv")}
    base = {x["name"]: x for x in read(R / "summary.csv")}
    cases = [
        ("deep_fast", "协同，多初值时间优先"),
        ("fixed", "仅喷口，时间优先"),
        ("dry", "纯肢体，时间优先"),
        ("deep", "协同，多初值等权"),
        ("locked", "纯肢体，固定肘膝"),
    ]

    def comparison(data, items):
        rows = []
        for key, title in items:
            s = data[key]
            rows.append(
                [
                    title,
                    f"{float(s['duration_s']):.3f}",
                    f"{float(s['propellant_kg']):.3f}",
                    f"{float(s['positive_work_J']) / 1000:.1f}",
                    f"{float(s['peak_torque_Nm']) / 1000:.1f}",
                ]
            )
        return table(["动作方案", "用时 / s", "推进剂 / kg", "正功 / kJ", "峰值扭矩 / kN·m"], rows, 0)

    pages = []
    pictures = strip(
        pics, [("start", "从静止出发"), ("fold", "屈肘屈膝，三轴联动"), ("end", "到达目标，四肢复位")]
    )
    pages.append(
        page(
            1,
            "靠四肢改变三维姿态",
            "实验结论",
            f"""
    <p class="lead">在自由漂浮、初始角动量为零的模型里，机体能靠四肢转向，停在指定姿态，并把全部关节收回原位。整个过程可以不消耗推进剂，但仍须为运动供能。</p>
    {pictures}
    <p class="cap">上图为快速协同动作。红色代表机体当前方向，蓝色代表目标。箭头标出机头方向，菱形标出机顶方向。</p>
    <h2>同一个目标，四肢和喷口如何分工</h2>
    <p>目标为偏航 17°、俯仰 −21°、滚转 33°，相对起点的最短转角为 44.74°。以下方案均从静止出发并复位。单关节上限 100 kN·m、90°/s，每个腕踝喷口组上限 1 kN。</p>
    {comparison(summary, cases)}
    <div class="pair">
      <article><h3>放开肘膝，时间缩短 54%</h3><p>在纯肢体的时间优先方案中，用时从 35.06 秒降至 15.98 秒，正功从 594 增至 933 kJ。关节更多，动作可以更快，也可能更耗能。</p></article>
      <article><h3>协同加速，少用 11.38 kg 推进剂</h3><p>与仅用喷口的时间优先方案相比，协同方案提前 4.80 秒停稳，代价是约 243 kJ 关节正功。这些数字来自同一组设备假设和目标。</p></article>
    </div>
    <p class="smallnote">H–12 为原创 60 吨、约 18 米的理想刚体。数值来自正向动力学积分。动力学可行性与材料承载能力是两项不同的检验。</p>
    """,
        )
    )
    vector = traces("vector")
    t = vector["t"]
    w = np.rad2deg(vector["qvel"][:, 3:6])
    q = np.rad2deg(vector["qpos"][:, [9, 12, 15, 18]])
    colors = [RED, SLATE, TEAL, GOLD]
    omega = plot(
        [(t, w[:, i], colors[i]) for i in range(3)],
        [-5, 0, 5, 10],
        t[-1],
        xticks=[0, 4, 8, 12, 16],
        height=155,
    )
    joints = plot(
        [(t, q[:, i], colors[i]) for i in range(4)],
        [0, 25, 50, 75, 100],
        t[-1],
        xticks=[0, 4, 8, 12, 16],
        height=160,
    )
    pages.append(
        page(
            2,
            "把转到目标与真正停稳分开验收",
            "姿态与关节",
            f"""
    <p class="lead">机头朝前时，机体既可以正立，也可以倒立。只比较视线方向会漏掉滚转。这里检查完整姿态、机体角速度和每一个关节的速度。</p>
    <div class="formula">姿态误差　θ = 2 atan2( ‖向量部(qₑ)‖, |标量部(qₑ)| )</div>
    <p>相对四元数 qₑ = q<sub>目标</sub>⁻¹ ⊗ q<sub>当前</sub>。取标量部绝对值，确保 q 和 −q 表示同一个姿态。界面使用 Z–Y–X 顺序输入角度，求解时直接合成旋转，在俯仰 ±90° 也能使用。</p>
    <h2>三轴角速度 <small>机体系 · °/s</small></h2>
    {legend(list(zip(["滚转 X", "俯仰 Y", "偏航 Z"], colors[:3], strict=True)))}
    {omega}
    <p class="cap">单初值等权方案中，有 89.1% 的采样时刻三个分量的绝对值都超过 0.05°/s。它们是机体角速度在三个机轴上的分量。</p>
    <h2>肘和膝独立屈伸 <small>关节角 · °</small></h2>
    {legend(list(zip(["左肘", "右肘", "左膝", "右膝"], colors, strict=True)))}
    {joints}
    <p>右肘最多弯曲 98.3°，左肘为 24.4°。两膝在不同时间达到 82.7° 与 88.6°。不对称动作改变各轴的惯量及腕踝喷口相对于质心的位置。</p>
    <h2>停稳标准</h2>
    <p>终点姿态误差与要求复位时的关节误差均不超过 0.001°。机体和关节末速均不超过 0.001°/s。关掉电机和喷口再漂浮 2 秒，继续检查姿态、角速度和关节漂移。提前扫过目标不算完成。</p>
    <p class="cap">途中允许回摆。首页纯肢体快速方案实际累计转过 202.5°，多初值快速协同方案为 107.7°。两者的净转角都是 44.74°。损失函数未限制整个过程中机头偏离目标的角度。</p>
    """,
        )
    )
    components = bars(
        summary,
        [
            ("vector", "协同，三项等权"),
            ("sprint", "协同，时间优先"),
            ("light", "仅喷口，节省正功"),
            ("fixed", "仅喷口，时间优先"),
            ("save", "纯肢体，节省推进剂"),
            ("dry", "纯肢体，时间优先"),
            ("locked", "纯肢体，固定肘膝"),
        ],
    )
    rows = []
    for key, choice in [("vector", "协同"), ("sprint", "协同"), ("light", "仅喷口"), ("save", "纯肢体")]:
        s = summary[key]
        rows.append(
            [
                " / ".join(f"{float(s['weight_' + k]):g}" for k in ("fuel", "work", "time")),
                choice,
                f"{float(s['duration_s']):.2f}",
                f"{float(s['propellant_kg']):.2f}",
                f"{float(s['positive_work_J']) / 1000:.1f}",
            ]
        )
    decisions = table(
        ["权重　推进剂 / 正功 / 时间", "选择", "时间 / s", "推进剂 / kg", "正功 / kJ"], rows
    )
    pages.append(
        page(
            3,
            "用同一把尺衡量三项成本",
            "损失函数",
            f"""
    <p class="lead">先剔除未到位、未停稳、越限或发生干涉的动作。对通过检验的动作计算无量纲分数 J，越小越好。每项的分母和权重都代表设计偏好。</p>
    <div class="formula">J = wₘ × m / 10 kg　+　w<sub>E</sub> × W⁺ / 250 kJ　+　w<sub>T</sub> × T / 10 s</div>
    <p>将每个喷口的推力大小对时间积分后相加，除以比冲 220 s 与标准重力加速度的乘积，得到推进剂估计量 m。推进剂消耗不反写进机体质量。W⁺ 对每个关节的正功率 max(τᵢ q̇ᵢ, 0) 分别积分。T 截止到停稳，不计随后的漂浮验证。</p>
    <h2>单初值动作按相同权重重新打分 <small>三项均为 1</small></h2>
    {components}
    <p class="cap">条形长度表示等权总分。表中方案名称沿用产生动作时的搜索偏好。各关节正功忽略电机效率、保持转矩的电耗与制动能量回收。</p>
    <h2>改变权重后重新规划 <small>仍以 17°、−21°、33° 为目标</small></h2>
    {decisions}
    <div class="pair"><article><h3>为什么时间要有代价</h3><p>从静止出发，保持同一条关节与姿态路径，将时长放大为 k 倍。推力与扭矩约为原来的 1/k²，推进剂约为 1/k，正功约为 1/k²。时间项能防止把动作拖到无限慢。</p></article>
    <article><h3>怎样使用这些分数</h3><p>交互表可以即时重排已算过的动作。重新求解还会改变动作、喷射时间和周期数。受候选动作族和搜索次数限制，分数最低的方案仍有改进空间。</p></article></div>
    <p class="smallnote">对非零初始角动量，时间缩放关系不再成立。此时逐个试算时长，重新解出能满足终点姿态的三轴喷射指令。</p>
    """,
        )
    )
    coverage = read(S / "coverage.csv")
    scatter = []
    rows = []
    for mode, word, color in [("ambac", "纯肢体", SLATE), ("hybrid", "协同", RED)]:
        group = [r for r in coverage if r["mode"] == mode and r["valid"] == "True"]

        def series(k, group=group):
            return np.array([float(x[k]) for x in group])

        scatter.append((series("target_angle_deg"), series("duration_s"), color))
        rows.append(
            [
                word,
                f"{len(group)} / {len(coverage) // 2}",
                f"{np.median(series('duration_s')):.2f}",
                f"{max(series('hold_error_deg')):.3e}",
                f"{max(series('hold_omega_deg_s')):.3e}",
            ]
        )
    tests = table(
        ["方案", "通过 / 总数", "中位时间 / s", "最大姿态误差 / °", "最大残余角速度 / °·s⁻¹"], rows
    )
    distribution = plot(
        scatter,
        [0, 40, 80, 120, 160, 200],
        180,
        xticks=[0, 30, 60, 90, 120, 150, 180],
        unit="°",
        height=192,
        points=True,
    )
    calibration = read(S / "calibration.csv")
    raw, corrected = [
        np.mean([float(x[key]) for x in calibration]) for key in ("raw_deg", "corrected_deg")
    ]
    rank = json.loads((S / "rank.json").read_text())["trials"][-1]
    sv = "、".join(f"{v:.4f}" for v in rank["singular_values"])
    waypoints = read(R / "route" / "summary.csv")
    waypoints_data = table(
        ["连续指向", "偏航 / 俯仰 / 滚转　°", "时间 / s", "推进剂 / kg", "正功 / kJ", "漂浮误差 / °"],
        [
            [
                r["leg"],
                " / ".join(f"{float(x):g}" for x in r["goal"].split()),
                f"{float(r['duration_s']):.2f}",
                f"{float(r['propellant_kg']):.2f}",
                f"{float(r['positive_work_J']) / 1000:.1f}",
                f"{float(r['hold_error_deg']):.2e}",
            ]
            for r in waypoints
        ],
    )
    pages.append(
        page(
            4,
            "全向转动与连续停稳测试",
            "覆盖与复核",
            f"""
    <p class="lead">从不同方向出发，两种控制方式分别完成 128 组任务。每组都要在相同目标上停稳并复位。测试包含垂直指向、原地滚转半圈以及微小转角。</p>
    <h2>目标转角与完成时间 <small>横轴为最短相对转角，纵轴为秒</small></h2>
    {legend([("纯肢体", SLATE), ("协同", RED)])}{distribution}
    {tests}
    <p class="cap">96 组独立均匀抽取的三维起止姿态、16 组随机起点小转角、16 组特定边界条件。等权、每周期 1600 步，不做局部成本优化。误差取终点至断控漂浮 2 秒内的最大值。点重叠时只见一个标记。</p>
    <div class="pair">
    <article><h3>为什么可以组合三轴</h3><p>在一组往返动作附近，对两次关节动作施加相反的小变化。最终转角对 12 个变化量的导数矩阵有三个非零奇异值，约为 {sv}。这支持局部三轴可控，有限数值测试无法保证求解器对所有输入都成功。</p></article>
    <article><h3>训练模型负责给出初值</h3><p>本地训练的网络为两组关节角提供初值。另取 200 个单周期目标，降阶模型中的平均角误差由 {raw:.3f}° 降至 {corrected:.2e}°，改善来自数值校正。所有入选动作仍要在 MuJoCo 中正向积分。</p></article>
    </div>
    <h2>连续指向四个目标 <small>含四次漂浮共 {float(waypoints[-1]["end_of_hold_s"]):.2f} s</small></h2>
    {waypoints_data}
    <p class="cap">动作之间原样传递自由漂浮后的全部位置和速度。连续实验每段局部搜索最多 12 次，独立多初值动作每项最多 64 次，因而第一段用时略有不同。</p>
    """,
        )
    )
    k1, k2 = traces("manual"), traces("reciprocal")
    response = plot(
        [(k1["t"], k1["yaw"], RED), (k2["t"], k2["yaw"], SLATE)],
        [-20, -10, 0, 10, 20],
        k1["t"][-1],
        xticks=[0, 2, 4, 6, 8, 9.24],
        height=150,
    )
    compare = comparison(
        base, [("limbs", "六关节机体"), ("platform", "双关节机械臂平台"), ("wheel", "单轴反作用轮")]
    )
    examples = strip(
        pics, [("back", "四肢改变质量分布"), ("arm", "单臂与末端载荷"), ("fly", "反作用轮")]
    )
    pages.append(
        page(
            5,
            "角动量守恒，为什么还能转身",
            "物理对照",
            f"""
    <p class="lead">总角动量守恒限制了速度的组合。改变四肢构型会改变转动惯量，让去程和回程的反向转动不再完全抵消。全部关节复位后，躯干就能留下净转角。</p>
    {examples}
    <h2>手臂同样往返一次，腿的动作改变了结果 <small>偏航角 · °</small></h2>
    {legend([("同时开合双腿", RED), ("双腿不动", SLATE)])}{response}
    <p class="cap">六关节对照机从静止出发。只摆臂时，偏航一度达到 ±19.17°，最后回到原点。双腿按另一节奏开合时，最后留下 15°。两组均关闭喷口。</p>
    <h2>三种结构都能在零推进剂下完成偏航 15°</h2>
    {compare}
    <p>机械臂平台包括 48 吨舱体、7 吨机械臂和 5 吨载荷。手臂收回后平台保持新姿态，过程中偏航范围为 −25.3° 至 40.2°。单轴反作用轮相对壳体反向转动 2.91 圈，最后也停转。三种系统质量相同，构型和路径约束各异。</p>
    <p class="smallnote">在轨参照见德国航天中心的 <a href="https://www.dlr.de/en/rm/research/projects/completed-projects/getex">GETEX 实验</a>，其中有关闭姿态控制后的机械臂自由漂浮实验。关于转动次序和路径依赖，参见 <a href="https://ntrs.nasa.gov/citations/19900020481">Nakamura 与 Mukherjee 的研究</a>。本页的质量、动作和数值均为独立模拟设定。</p>
    """,
        )
    )
    spin = read(S / "spin.csv")
    spin_table = table(
        [
            "带自旋的同一条关节路径",
            "末角动量 / N·m·s",
            "末角速度 / °·s⁻¹",
            "到位误差 / °",
            "推进剂 / kg",
        ],
        [
            [
                label,
                f"{float(r['final_H_Nms']):.4g}",
                f"{float(r['final_omega_deg_s']):.4g}",
                f"{float(r['attitude_error_deg']):.4g}",
                f"{float(r['propellant_kg']):.3f}",
            ]
            for label, r in zip(["禁用喷口，未停稳", "允许喷口，停稳"], spin, strict=True)
        ],
    )
    pages.append(
        page(
            6,
            "理想动作离工程实现还有多远",
            "边界与复现",
            f"""
    <p class="lead">“任意朝向停稳”需要说明初始条件。若系统原本就在自旋，且要求机身和每个活动部件都停下来，就必须让外界带走初始角动量。</p>
    <h2>加入初始机体系角速度 [2, −1, 3] °/s</h2>
    {spin_table}
    <p>初始角动量大小为 57 527 N·m·s。禁用喷口后，改变形状能重新分配角动量，却无法让它消失。反作用轮可以暂时储存角动量，达到转速上限后仍需外力矩卸载。参见 <a href="https://www.nasa.gov/smallsat-institute/sst-soa/guidance-navigation-and-control/">NASA 姿态控制综述</a>。</p>
    <h2>四个会改变结论的工程条件</h2>
    <div class="pair">
    <article><h3>喷口能否瞬间调向</h3><p>腕踝各一组 1 kN 喷口。理想模型在六个方向中选最近轴，再偏转最多 55°。换成六向固定喷口且每组仍共享 1 kN，单初值等权动作沿原路径需要从 16.38 秒放慢至 20.89 秒，消耗从 6.64 kg 升至 7.97 kg。</p></article>
    <article><h3>末端负载是否已知</h3><p>左前臂质量与惯量增加 10%，原方案放慢两成，内环知道实际惯量。外层仍按标称路径运行，纯肢体与协同漂浮误差分别达 0.290° 和 0.131°。更新外层规划后均低于 0.000001°。</p></article></div>
    <div class="pair">
    <article><h3>机体需要复位吗</h3><p>目标改为 23°、−8°、6°，仅靠四肢且允许屈肢停住，2.28 秒、88 kJ 就能完成。要求复位时，变成 8.30 秒、292 kJ。前者用掉了下一次动作可用的一部分关节行程。</p></article>
    <article><h3>关节能承受多少负荷</h3><p>单关节提高至 1 MN·m、360°/s，首页纯肢体方案可缩短至 5.03 秒，正功约 9.14 MJ。另一台六关节模型在 3 秒内偏航 180°，腕端峰值加速度约 252 g，峰值机械正功率约 514 MW。</p></article></div>
    <h2>如何复核仿真</h2>
    <p>三轴方案使用无重力、无地面接触的自由基座。在每个 RK4 子步由电机力矩和喷口点力驱动。对照外力冲量、角冲量、功与动能变化。对首页纯肢体方案，每周期积分步数由 600 提高到 4800，最大角动量残差从 0.0178 降至 0.0000043 N·m·s。</p>
    <p>检查了 {len(summary)} 组三轴动作的 {sum(int(x["points"]) for x in read(S / "clearance.csv")):,} 个记录状态，并用关节速度上界加密检验参考路径。碰撞检查使用刚性包络，关节安装面除外。未模拟结构弹性、热负荷、喷流干涉、测量噪声与外部扰动。数值误差不能解释为实机精度。</p>
    <p class="smallnote">打开 <code>index.html</code> 查看动作，<code>./start.sh</code> 在本机求解新目标，<code>README.md</code> 列出命令与数据字段。喷口质量换算参见 <a href="https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/specific-impulse/">NASA 比冲定义</a>，动力学接口见 <a href="https://mujoco.readthedocs.io/en/latest/APIreference/APIfunctions.html">MuJoCo 文档</a>。动画仅提供动作灵感，网络训练使用理想刚体模型。</p>
    """,
        )
    )

    def extra_line(key, label):
        s = summary[key]
        fuel = float(s["propellant_kg"])
        work = float(s["positive_work_J"]) / 1e3
        seconds = float(s["duration_s"])
        price = fuel / 10 + work / 250 + seconds / 10
        return [label, f"{seconds:.3f}", f"{fuel:.3f}", f"{work:.1f}", f"{price:.3f}"]

    extra = table(
        ["喷口结构与搜索方式", "时间 / s", "推进剂 / kg", "正功 / kJ", "等权 J"],
        [
            extra_line(key, label)
            for key, label in [
                ("vector", "矢量 · 单初值"),
                ("deep", "矢量 · 多初值"),
                ("axes", "固定 · 单初值"),
                ("axes_deep", "固定 · 多初值"),
                ("axes_deep_lock", "固定 · 多初值，锁肘膝"),
                ("axes_only", "固定 · 仅喷口"),
            ]
        ],
        1,
    )
    views = strip(pics, [("vectorjets", "矢量调向 · 时间优先"), ("axesjets", "六向固定 · 时间优先")])
    pages.append(
        page(
            7,
            "用肘和膝改变喷射方向",
            "喷口配置与搜索",
            f"""
    <p class="lead">关节同时影响三件事。四肢搬运角动量，腕踝移动改变喷口力臂，而前臂和小腿的转动还能改变固定喷口相对机身的朝向。</p>
    {views}
    <p class="cap">两侧均为三轴时间优先动作，图中喷流与推力反向。左侧用时 10.89 秒，消耗 11.18 kg，右侧用时 13.36 秒，消耗 11.95 kg。两边均从多个初值重新搜索关节动作。</p>
    <h2>仍给每个腕踝 1 kN 的总供给</h2>
    <p>先把所需外力矩分摊给四个作用点，要求合力为零，最小化各点力的平方和。矢量组按合力的模计费。固定组沿前臂或小腿的局部 ±X、±Y、±Z 分解推力，按三个分量绝对值之和计费，逐个作用到相应刚体。两种结构都允许连续节流。</p>
    <h2>同一个等权目标，改变初值数量</h2>
    {extra}
    <p class="cap">单初值在初筛后选一个动作细化，最多 36 步。多初值把四种幅度与四种喷射时长组合成 16 个初始动作，每项至多 64 步。多初值搜到较低成本，但此处的分配方法仍有优化空间。</p>
    <p class="smallnote">对比上页的原路径减速实验。将固定喷口的方向和流量约束直接纳入搜索后，固定组可比沿用矢量动作快约 4 秒，推进剂用量略降，关节正功增加。原始结果位于 <code>results/spatial/nozzles.csv</code> 和 <code>summary.csv</code>。</p>
    """,
        )
    )
    feedback = read(R / "feedback" / "summary.csv")
    history = read(R / "feedback" / "steps.csv")
    examples = [r for r in feedback if r["plant"] == "p10"]

    def word(key):
        return {"dry": "纯肢体", "vector": "协同", "ambac": "肢体", "jets": "喷口"}[key]

    matrix = table(
        ["初次动作 → 修正", "次数", "额外时间 / s", "额外正功 / kJ", "额外推进剂 / kg", "最终误差 / °"],
        [
            [
                word(r["source"]) + " → " + word(r["correction"]),
                r["corrections"],
                f"{float(r['extra_time_s']):.2f}",
                f"{float(r['extra_work_J']) / 1e3:.1f}",
                f"{float(r['extra_propellant_kg']):.3f}",
                f"{float(r['final_error_deg']):.2e}",
            ]
            for r in examples
        ],
        0,
    )

    def points(method):
        rows = [r for r in history if r["task"] == "p10_dry_" + method]
        return (np.arange(len(rows)), np.log10([float(r["hold_error_deg"]) for r in rows]))

    graph_data = [(*points("ambac"), TEAL), (*points("jets"), RED)]
    feedback_plot = plot(
        graph_data + [(np.array([0, 3]), np.array([-3, -3]), SLATE)],
        [-5, -4, -3, -2, -1, 0],
        3,
        xticks=[0, 1, 2, 3],
        unit="次",
        height=196,
        markers=True,
    )
    pages.append(
        page(
            8,
            "载荷未知时，停下来再校正",
            "姿态反馈",
            f"""
    <p class="lead">给左前臂增加 345 kg，并按相同比例增加转动惯量。规划器和电机控制器继续用原来的 60 吨模型。第一次纯肢体动作结束时，关节都停了，姿态却偏了 0.291°。</p>
    <h2>按测得的剩余角度重新规划 <small>零次对应第一段动作结束</small></h2>
    {legend([("纯肢体修正", TEAL), ("仅喷口修正", RED), ("验收阈值 0.001°", SLATE)])}{feedback_plot}
    <p class="cap">纵轴为姿态误差（度）的常用对数。向下一格表示误差降为原来的十分之一。两条曲线起点完全一致，各点对应一次停稳后的测量。达到阈值后停止修正。</p>
    <h2>修正成本也要算进去 <small>左前臂质量和惯量均增加 10%</small></h2>
    {matrix}
    <p class="cap">额外时间从第一段动作完成起算，包含每次修正前 2 秒的断控观察和电机收敛时间，未计最终通过后的 2 秒验证。仅用喷口修正时电机保持关节角度，正功低于 0.001 kJ。</p>
    <div class="pair"><article><h3>不消耗推进剂也可以校正</h3>
    <p>纯肢体动作后再次靠四肢修正，连续三次把偏差降至 0.000092°，额外付出约 82 kJ。若改用喷口，能在两次修正后通过检查，节省接近 12 秒。</p></article>
    <article><h3>试验覆盖 {len(feedback)} 组任务</h3><p>7 种左前臂载荷设定和 8 组多连杆随机质量偏差，分别测试两种初次动作及两种修正方式。共 {len(history)} 段，{sum(r["reached"] == "True" for r in feedback)} 组在限定次数内达到停稳标准。姿态测量假设无噪声、无延迟。</p></article></div>
    <p class="smallnote">为预留扭矩，参考动作时间乘 1.2，再增加一个周期的 10% 用于电机收敛。本项允许运动中的关节跟踪误差达 0.1°，终点要求不变。每段从上一段漂浮后的真实状态出发。详见 <code>results/feedback/index.html</code> 与 <code>steps.csv</code>。</p>
    """,
        )
    )
    atlas = read(R / "directions" / "refine_36.csv")
    groups = {
        k: sorted([r for r in atlas if r["mode"] == k], key=lambda r: int(r["case"]))
        for k in ("ambac", "hybrid", "jets")
    }

    def gains(key):
        return [
            100 * (1 - float(a[key]) / float(b[key]))
            for a, b in zip(groups["hybrid"], groups["jets"], strict=True)
        ]

    def heat(key):
        measures = gains(key)
        out = ['<svg style="display:block;width:100%" viewBox="0 0 690 208">']

        def color(gain):
            frac = np.clip(abs(gain) / (35 if gain >= 0 else 22), 0, 1)
            base = np.array([236, 238, 235])
            end = np.array([0, 107, 132] if gain > 0 else [191, 59, 29])
            return "rgb(" + ",".join(str(int(x)) for x in base + (end - base) * frac) + ")"

        for r, value in zip(groups["hybrid"], measures, strict=True):
            el, az = int(r["el_deg"]), int(r["az_deg"])
            x = 50 + 25 * ((az + 180) / 15)
            y = 5 + (90 - el) / 15 * 13.5
            if abs(el) == 90:
                x = 50
            width = 599 if abs(el) == 90 else 24
            out.append(f'<rect x="{x}" y="{y}" width="{width}" height="12.5" fill="{color(value)}"/>')
        for a in range(-180, 180, 45):
            x = 62 + 25 * (a + 180) / 15
            out.append(f'<text x="{x}" y="198" text-anchor="middle">{a}°</text>')
        for a in range(-90, 91, 30):
            y = 15 + (90 - a) / 15 * 13.5
            out.append(f'<text x="41" y="{y}" text-anchor="end">{a}°</text>')
        return "".join(out) + "</svg>"

    times, fuel = gains("duration_s"), gains("propellant_kg")
    atlas_summary = []
    for name, mode in [("纯肢体", "ambac"), ("协同", "hybrid"), ("仅喷口", "jets")]:
        rows = groups[mode]

        def sample(k, rows=rows):
            return [float(r[k]) for r in rows]

        ts = sample("duration_s")
        atlas_summary.append(
            [
                name,
                f"{min(ts):.2f} – {max(ts):.2f}",
                f"{np.median(ts):.2f}",
                f"{np.median(sample('propellant_kg')):.2f}",
                f"{np.median(sample('positive_work_J')) / 1e3:.1f}",
            ]
        )
    pages.append(
        page(
            9,
            "同样转 90°，怎样选择控制方式",
            "全向比较",
            f"""
        <p class="lead">固定净转角，改变旋转轴的方向。采用与首页相同的关节上限和矢量喷口，按时间搜索，每种方向最多做 36 步局部优化，共 798 次通过停稳验证。</p>
        <h2>协同比仅喷口节省多少时间 <small>方位角向右，仰角向上</small></h2>
        {legend([("节省 35% 或更多", TEAL), ("接近相同", "#c9cecb"), ("多用 22% 或更多", RED)])}
        {heat("duration_s")}
        <p class="cap">节省比例为 1 − 协同用量 / 仅喷口用量。{sum(x > 0 for x in times)} 个方向协同更快，节时比例中位数为 {np.median(times):.1f}%。上下两条分别对应 ±Z 轴，单独用喷口反而快约 0.17 秒。</p>
        <h2>同一批时间优先的动作能否节省推进剂 <small>颜色含义与上图相同</small></h2>
        {heat("propellant_kg")}
        <p class="cap">在 {sum(t > 0 and f > 0 for t, f in zip(times, fuel, strict=True))} 个方向上，协同用时和推进剂同时下降。橙色区域表示追求速度会增加耗量。若任务优先省推进剂，应提高对应权重后重新搜索。</p>
        {table(["方式", "时间范围 / s", "中位时间 / s", "中位推进剂 / kg", "中位正功 / kJ"], atlas_summary)}
        <p class="smallnote">每个格子代表一根旋转轴，正负极各只计算一次。方位角从 +X 向 +Y 测量，仰角朝 +Z 增大。网格间隔为 15°，在球面上不等面积。中位数只描述这张网格。打开 <code>results/directions/index.html</code> 可逐点检查并切换优化深度。</p>
    """,
        )
    )
    diversion = json.loads((R / "divert" / "switch.json").read_text())
    record = np.load(R / "divert" / "trace.npz")
    t = record["t"]
    q = record["qpos"][:, 3:7]
    stats = diversion["stats"]

    def goalerror(goal):
        dot = np.abs(q @ np.asarray(goal))
        return np.rad2deg(2 * np.arccos(np.clip(dot, 0, 1)))

    x = stats["switch_s"]
    first = goalerror(diversion["original"]["goal"])
    second = goalerror(diversion["new_goal"])
    high = int(np.ceil(max(first.max(), second.max()) / 20) * 20)
    angleplot = plot(
        [(t, first, SLATE), (t, second, TEAL), ([x, x], [0, high], RED)],
        list(range(0, high + 1, 20)),
        t[-1],
        xticks=[0, 5, 10, 15, 20],
        height=196,
    )
    w = np.rad2deg(record["qvel"][:, 3:6])
    upper = int(np.ceil(abs(w).max() / 3) * 3)
    velplot = plot(
        [(t, w[:, i], colors[i]) for i in range(3)] + [([x, x], [-upper, upper], GOLD)],
        [-upper, -upper / 2, 0, upper / 2, upper],
        t[-1],
        xticks=[0, 5, 10, 15, 20],
        height=165,
    )
    totals = read(R / "divert" / "summary.csv")
    compare = table(
        ["策略", "总时间 / s", "推进剂 / kg", "正功 / kJ"],
        [
            [
                name,
                f"{float(r['duration_s']):.2f}",
                f"{float(r['propellant_kg']):.2f}",
                f"{float(r['positive_work_J']) / 1e3:.1f}",
            ]
            for name, r in zip(["途中改向", "先完成原任务再转向"], totals, strict=True)
        ],
        0,
    )
    pages.append(
        page(
            10,
            "还在转动时换一个目标",
            "途中改向",
            f"""
        <p class="lead">先按第 2 页的动作起步。第 {x:.2f} 秒，目标变为偏航 −24°、俯仰 8°、滚转 55°。此时躯干角速度为 {stats["switch_body_rate_deg_s"]:.2f}°/s，最快的关节达到 {stats["switch_joint_rate_deg_s"]:.2f}°/s。</p>
        <h2>同一条轨迹相对两个目标的角误差 <small>角度 · °</small></h2>
        {legend([("原目标", SLATE), ("新目标", TEAL), ("切换时刻", RED)])}
        {angleplot}
        <p class="cap">切换时距新目标还有 57.59°。此后机体与原目标的角误差一度继续减小，距新目标的角误差则持续下降。最终断控 2 秒的最大误差为 {stats["hold_error_deg"]:.2e}°。</p>
        <h2>切换时角速度连续 <small>机体系 · °/s</small></h2>
        {legend([("滚转 X", RED), ("俯仰 Y", SLATE), ("偏航 Z", TEAL), ("切换时刻", GOLD)])}
        {velplot}
        <p>沿用原本的关节动作，按交接时的实际惯量、姿态和角动量重算后续喷射。从起点连续积分，切换前每步的位置与速度均与原实验一致。再过 {stats["remaining_s"]:.2f} 秒，机体到达新目标并停稳。</p>
        {compare}
        <p class="smallnote">参考时间为两次独立任务时间之和，不加中途等待。改向实验保留原关节轨迹，只搜索喷射剖面和剩余时间。这是离线重规划演示，忽略计算延迟，不保证任何切换时刻都能找到合适脉冲。完整回放位于 <code>results/divert/index.html</code>。</p>
    """,
        )
    )
    css = Path(__file__).with_name("report.css").read_text()
    return (
        f'<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>AMBAC · 零重力姿态控制实验</title>'
        f"<style>{css}</style><body>" + "".join(pages) + "</body></html>"
    )


def build():
    with sync_playwright() as pw:
        browser = pw.chromium.launch(
            executable_path=shutil.which("google-chrome"), args=["--enable-unsafe-swiftshader"]
        )
        tab = browser.new_page(viewport={"width": 1312, "height": 1130})
        pics = render_views(tab)
        html = R / "report.html"
        html.write_text(attach(document(pics)), encoding="utf8")
        tab.emulate_media(media="print")
        tab.goto(html.as_uri())
        tab.evaluate("document.fonts.ready")
        gaps = tab.evaluate("""()=>Array.from(document.querySelectorAll('section')).map(
            s=>Math.round(s.querySelector('footer').getBoundingClientRect().top-s.querySelector('main').getBoundingClientRect().bottom))""")
        print("Clearance to footer (px)", gaps)
        tab.pdf(path=R / "AMBAC-report.pdf", print_background=True, prefer_css_page_size=True)
        tab.locator("section").first.screenshot(path=R / "overview.png")
        browser.close()
        if min(gaps) < 12:
            raise ValueError("Adjust pagination before distributing")


if __name__ == "__main__":
    build()
