"""Build the Chinese AMBAC flight report from the stored simulation and the 3-D player."""

import argparse
import csv
import json
from html import escape
from pathlib import Path

import numpy as np
from playwright.sync_api import sync_playwright

if __package__:
    from .twin_appendix import attach
else:
    from twin_appendix import attach

BASE = Path(__file__).resolve().parents[1]
DEST = BASE / "results" / "origin"
COLORS = ["#00756e", "#c45821", "#385aa4", "#913f72"]
PAPERS = []
SHOTS = {
    "revstart": ["omni", "omni_reverse", 0.15, 70, 17, 1.03],
    "revstop": ["omni", "omni_reverse", 23.08, 70, 17, 1.03],
    "shoulder": ["omni", "omni_sweep", 1.70, 68, 13, 1.03],
    "mixed": ["omni", "omni_ready6", 0.0, 76, 9, 1.05],
    "lost": ["omni", "omni_feedback", 1.91, 62, 12, 1.03],
    "cover": ["turn", "early", 1.43, 63, 10, 1.23],
    "align": ["boost", "full90", 2.44, 28, 9, 1.11],
    "release": ["drop", "brake", 4.0, 59, 12, 1.1],
    "route": ["course", "tank_adapt", 13.55, 53, 11, 1.12],
    "late": ["switch", "edit_x_12_90", 4.15, 67, 10, 1.19],
}


def read(key):
    return json.loads((DEST / (key + ".json")).read_text())


def rows(key):
    with open(DEST / (key + ".csv")) as f:
        return list(csv.DictReader(f))


def index(key):
    return {x["name"]: x for x in rows(key)}


def pictures(browser):
    page = browser.new_page(viewport={"width": 1480, "height": 940}, device_scale_factor=1.5)
    page.goto((DEST / "index.html").as_uri())
    page.wait_for_selector("#heading")
    shots = {}
    for k, v in SHOTS.items():
        shots[k] = page.evaluate(
            """([mode,id,t,a,e,z])=>{
            const c=el('space');
            c.style.cssText='width:1024px!important;height:680px!important;max-width:none!important;max-height:none!important';
            select(mode,id,false);
            Object.assign(view,{az:a,elev:e,zoom:z,labels:mode==='omni'&&id!=='omni_ready6',trails:true});
            seek(t);
            return c.toDataURL('image/jpeg',.95);
        }""",
            v,
        )
    page.close()
    return shots


def graph(t, series, labels, title, *, high=None, low=None, w=620, h=200, marks=(), ticks=5, xunit="s"):
    """Plot recorded samples with shared time, numerical axes and event markers."""
    a = np.asarray(series)
    t = np.asarray(t)
    xmax = float(t.max())
    xmin = float(t.min())
    if high is None:
        high = float(a.max())
    if low is None:
        low = float(min(a.min(), 0))
    l, r, b, top = 56, w - 35, h - 30, 14

    def x(v):
        return l + (r - l) * (v - xmin) / (xmax - xmin)

    def y(v):
        return b - (b - top) * (v - low) / (high - low)

    s = [f'<div class="plot"><div class="legend"><b>{title}</b>']
    for i, k in enumerate(labels):
        s.append(f'<span style="--c:{COLORS[i]}">{k}</span>')
    s.append(f'</div><svg viewBox="0 0 {w} {h}" width="100%" role="img" aria-label="{title}">')

    def label(xx, yy, s, anch="middle"):
        return f'<text x="{xx:.2f}" y="{yy:.2f}" text-anchor="{anch}" class="tick">{s}</text>'

    for v in np.linspace(low, high, 5):
        s.append(
            f'<path d="M{l} {y(v):.2f} H{r}" stroke="{"#849e9d" if abs(v) < 1e-6 else "#cedbd7"}"/>'
        )
        s.append(label(l - 9, y(v) + 5, f"{v:.4g}", "end"))
    for j, v in enumerate(np.linspace(xmin, xmax, ticks)):
        s.append(
            label(
                x(v), h - 6, f"{v:.2f}".rstrip("0").rstrip(".") + (" " + xunit if j == ticks - 1 else "")
            )
        )
    for v in marks:
        s.append(f'<path d="M{x(v):.2f} {top} V{b}" stroke="#939c9d" stroke-dasharray="4 4"/>')
    for i, vec in enumerate(a):
        path = " ".join(f"{x(u):.2f},{y(v):.2f}" for u, v in zip(t, vec, strict=True))
        s.append(
            f'<polyline points="{path}" fill="none" stroke="{COLORS[i]}" stroke-width="2.85" stroke-linejoin="round"/>'
        )
    return "".join(s) + "</svg></div>"


def table(labels, values, emph=(), cls=""):
    s = (
        '<table class="'
        + cls
        + '"><thead><tr>'
        + "".join(f"<th>{x}</th>" for x in labels)
        + "</tr></thead><tbody>"
    )
    for i, row in enumerate(values):
        s += (
            ('<tr class="emph">' if i in emph else "<tr>")
            + "".join(f"<td>{v}</td>" for v in row)
            + "</tr>"
        )
    return s + "</tbody></table>"


def photo(shot, caption, style=""):
    return f'<figure style="{style}"><img alt="{escape(caption)}" src="{shot}"><figcaption>{caption}</figcaption></figure>'


def sheet(section, title, sub, body, source, *, dense=False):
    i = len(PAPERS) + 1
    PAPERS.append(f"""<article class="{"dense" if dense else ""}">
        <header><strong>AMBAC</strong><span>零重力机动实验室</span><b>{section}</b></header>
        <div class="main"><h1>{title}</h1><p class="lead">{sub}</p>{body}</div>
        <footer><span>数据　{source}</span><b>{i:02d}　/　NN</b></footer></article>""")


def number(num, unit, ex):
    return f'<div class="value"><strong>{num}</strong> <small>{unit}</small><p>{ex}</p></div>'


def columns(one, two, split="1fr 1fr"):
    return (
        f'<div class="cols" style="grid-template-columns:{split}"><div>{one}</div><div>{two}</div></div>'
    )


def band(text):
    return f'<div class="band">{text}</div>'


def metrics(*blocks):
    return '<div class="metrics">' + "".join(number(*args) for args in blocks) + "</div>"


def omni_report(shots):
    """Shoulder ports, finite impulses, and a simultaneous six-axis command."""
    tests = {r["case"][5:]: r for r in rows("omni/flights")}

    def case(k):
        return read("omni/flights/omni_" + k)["stats"]

    def pose(n, m="arm"):
        return read("omni/maps/" + n + "_" + m)

    def basic(names):
        values = []
        for n, k in names:
            a = tests[k]
            values.append([n] + [f"{float(a[u]):.2f}" for u in ("total_s", "fuel_kg", "work_kJ")])
        return table(["算例", "用时 s", "耗剂 kg", "正功 kJ"], values, cls="matrix")

    raw, balanced = case("raw"), case("trim")
    geometry = []
    for name, k, m in [
        ("原姿势 38°", "home", "arm"),
        ("只改左肘 64°", "bend", "arm"),
        ("改肘，固定肩架", "bend", "collar"),
        ("改肘，停用双肩", "bend", "off"),
    ]:
        a = pose(k, m)
        geometry.append([name] + [f"{a[j]:.3f}" for j in ("left", "right", "rF")])
    sheet(
        "15　/　肩部侧喷",
        "肩部在质心上方，侧推也会让机身滚转",
        "O-20 左臂持盾。左肩向左排气、反力朝右，右肩反之。上臂转动时，喷口轴线随之改变。",
        columns(
            photo(shots["shoulder"], "展开中向右加速。金色代表肩部排气，青色箭头为合力，白圈标出质心。")
            + '<p class="minor">背部与小腿各两路，每路有六个固定方向。左右肩各一路单向侧喷。每路上限 1 kN，总供给上限 4 kN。主推及脚底大喷口关闭。</p>',
            "<h2>横向合力同为 0.951 kN</h2>"
            + f"<p>原姿势单开右肩 1 秒，滚转力矩为 {raw['moment_body_kNm'][0]:.2f} kN·m。关机后仍以 {raw['cutoff_rate_deg_s']:.3f}°/s 转动。让背部、小腿参与配平，角速度接近零，耗剂从 {raw['fuel_kg']:.2f} 增至 {balanced['fuel_kg']:.2f} kg。</p>"
            + "<h2>左肘会改变右移能力</h2>"
            + table(["构型", "向左 kN", "向右 kN", "全向 kN"], geometry, [1], cls="matrix")
            + "<p>左臂盾会挡住左肩。只改肘角是预置对照，固定肩架时仍有遮挡。以半角 5°、壳间余隙 10 mm 计算，随臂侧喷避开盾牌的肘角约为 57.28° 至 122.72°。</p>",
            "1.03fr 1fr",
        )
        + band("平移控制要同时满足两个条件。三维合力沿所需方向，所有外力对整机质心的合力矩为零。"),
        "omni/arm.xml　·　elbow.csv　·　stances.csv　·　flights/omni_raw.json　·　flights/omni_trim.json",
    )
    named = [
        ("原姿势", "home"),
        ("短程让盾", "clear"),
        ("快速展开", "rapid"),
        ("宽展待机", "standby"),
        ("侧移准备", "side"),
        ("联合待机", "mixed"),
        ("力矩优先", "moment"),
        ("深屈肘膝", "tuck"),
        ("大推力姿势", "full90"),
    ]
    time = {v["stance"]: v for v in rows("omni/times") if v["mount"] == "arm"}
    values = []
    for label, k in named:
        p = pose(k)
        v = time[k]
        values.append(
            [
                label,
                "预置" if k == "full90" else f"{float(v['prep_s']):.2f}",
                f"{p['rF']:.2f}",
                f"{p['rM']:.2f}",
                f"{float(v['worst_20cm_s']):.2f}",
            ]
        )
    a = pose("mixed")["angles_deg"]
    failures = read("omni/policy")["either_loss"]

    def outage(name):
        return float(time[name]["prep_s"]) + failures[name] * np.sqrt(0.2)

    sheet(
        "16　/　全向姿势",
        "临时避让和提前待机，适合不同的姿势",
        "保持躯干朝向，先展开再点火。快速展开和宽展待机各测 266 个方向，532 次均停稳。准备时间会改变短程动作的选择。",
        columns(
            "<h2>定姿平移与原地转向的独立上限</h2>"
            + table(["姿势", "准备 s", "力 kN", "力矩 kN·m", "最慢 s"], values, (2, 5), cls="matrix")
            + '<p class="minor">力与力矩分别为球面最弱方向上的上限，另一项为零。末列取已摆好姿势后，任意方向移动 20 cm 并停稳的最慢时间。</p>'
            + "<p>计入准备，快速展开最慢也只需 6.08 秒。预先摆好侧移姿势，左右各约 4.16 秒。</p>",
            photo(shots["mixed"], "联合待机正面。双膝保留屈曲空间，左肘多弯一些，给盾牌留出通道。")
            + f"<p>左、右肩外展 {a[1]:.0f}°、{a[5]:.0f}°，肘 {a[3]:.0f}°、{a[7]:.0f}°。双髋外展 {a[9]:.0f}°、{a[15]:.0f}°，双膝约 {a[11]:.0f}°。最少保留 {100 * pose('mixed')['reserve']:.1f}% 关节行程。</p>",
            "1.09fr 1fr",
        )
        + band(
            f"若方向未知且点火前可能失去任一肩喷，计入准备后，力矩优先最慢 {outage('moment'):.2f} 秒，快速展开要 {outage('rapid'):.2f} 秒。"
        ),
        "omni/times.csv　·　policy.csv　·　stopping.csv　·　maps/mixed_arm.json　·　search/refined.json",
        dense=True,
    )
    cert = read("omni/wide_combined")

    def safe(key, moment):
        z = cert[key]
        if moment > z["rM"]:
            return 0.0
        return min((1.0 - b * moment) / a for a, b in z["lines"] if a > 1.0e-9)

    order = [("arm", "正常"), ("no_left", "左肩失效"), ("no_right", "右肩失效"), ("off", "双肩停用")]
    x = np.linspace(0.0, 8.0, 181)
    joint = graph(
        x,
        [[safe(k, z) for z in x] for k, _ in (order[0], order[1], order[-1])],
        ["双肩", "仅右肩", "双肩停用"],
        "推力下限 / kN",
        high=2.0,
        h=273,
        marks=(3.0, 5.0),
        xunit="kN·m",
    )
    numbers = [[label] + [f"{safe(k, m):.3f}" for m in (0.0, 3.0, 5.0)] for k, label in order]
    sheet(
        "17　/　力与力矩同步",
        "给转向留出力矩，平移还能用多大推力？",
        "联合待机姿势。这里把排气半角从 5° 扩至 7°，安全余隙从 10 mm 提高到 25 mm。力与力矩的方向可以彼此独立。",
        columns(
            joint
            + """<p class="minor">横轴为预留的任意轴力矩，纵轴为全方向均能给出的平移推力。曲线下方的命令组合可分配。只剩左肩时曲线和双肩停用相近。</p>
         <p>将力和力矩合为六维向量。枚举全开或关闭的阀序，每路最多开一阀，最多同时开四路。连续节流允许按比例组合。</p>""",
            "<h2>不同力矩余量下的全向推力，单位 kN</h2>"
            + table(["肩喷状态", "0 kN·m", "3 kN·m", "5 kN·m"], numbers, (0, 3))
            + "<h2>直接检验整组指令</h2><p>对可行域的每个边界平面 a·F + b·M ≤ c，要容纳任意方向的推力 f 与力矩 m，就要求每个平面都满足</p>"
            + '<div class="formula">‖a‖ f + ‖b‖ m ≤ c</div>'
            + "<p>这里从静止起步。转动中还要计入陀螺力矩，每次联立求解六个分量。</p>",
        )
        + band(
            "双肩正常，预留 5 kN·m 仍有 1.11 kN。双肩都不可用，预留 3 kN·m 仍有 1.14 kN。数值依赖喷口与载荷布置。"
        ),
        "omni/wide_combined.json　·　coupled.csv　·　ambac/omni_coupled.py　·　ambac/omni_search.py",
        dense=True,
    )
    with np.load(DEST / "omni/flights/omni_sweep.npz") as d:
        f = np.linalg.norm(d["jet_force"].reshape(len(d["t"]), -1, 3)[:, -2:], axis=2) * 0.001
        t = d["t"]
        moving = graph(
            t, f.T, ["左肩", "右肩"], "右移时的侧喷 / kN", high=1.2, h=187, marks=(1.36, 3.618, 5.629)
        )
    sheet(
        "18　/　边动边推",
        "先判断哪一侧能刹住，再决定何时点火",
        "前两次侧移使用同一个展开动作。左肩从第 1.36 秒才参与右移。左移所需的右肩可以更早参与。时间均从原准备姿势开始。",
        columns(
            moving
            + basic(
                [
                    ("右移，先展开", "side"),
                    ("右移，同时点火", "sweep"),
                    ("左移，先展开", "port"),
                    ("左移，同时点火", "spread"),
                ]
            )
            + "<p>每 10 ms 重算喷口方向和力臂，保持该周期各阀流量。检查整个周期的排气锥，预留运动造成的相对位移。展开后按实测位置与速度计算制动时刻。</p>",
            "<h2>滑行时让出点火时间，交给肢体转向</h2>"
            + "<p>质心移动 (16, −24, 12) cm，目标朝向为 ZYX (17°, −21°, 33°)。加速后关闭喷口，肘、膝等关节完成一圈回环。到达新的机身朝向，再按反向速度分配制动力。</p>"
            + basic([("先停再转", "after"), ("滑行中转向", "turn"), ("等权折中", "slowturn")])
            + "<p>纯肢体转向不改变质心速度。转向与滑行重叠后，加速段可达到更低的峰值速度。等权方案进一步放慢关节动作，降低正功。</p>"
            + '<div class="formula">J = m / 10 + W⁺ / 250 + T / 10</div>'
            + '<p class="minor">等权示例用 kg、kJ、s。比冲 220 s，质量固定，未计姿势保持的电耗。加速和制动在离散节流档中比较。</p>',
        )
        + band(
            "右移 20 cm 的短程例子里，直接让盾并同步点火用 5.35 秒，低于完整侧移展开的 5.63 秒。先选适合路程的动作。"
        ),
        "omni/flights.csv　·　flights/omni_sweep.npz　·　ambac/omni_sweep.py　·　ambac/omni.py",
    )
    batch = read("omni/rotations")
    flip = case("reverse")
    v = flip["burn"]
    sheet(
        "19　/　掉头制动",
        "同一个肩喷口，掉头后用来刹车",
        "快速展开姿势已就绪。向右移动 20 cm，同时让躯干偏航 180°。两张图使用相同的相机方位，青色箭头为世界坐标中的合力。",
        columns(
            photo(shots["revstart"], f"加速 {v['push_kN']:.3f} kN，点火 {v['push_s']:.3f} 秒。")
            + photo(shots["revstop"], "制动时 26 个阀的指令与起步相同。"),
            "<h2>加速时就规划好制动方向</h2>"
            + f"<p>起步时左肩向机体左侧排气，背部和小腿参与配平。关机后以 {100 * flip['max_speed_m_s']:.3f} cm/s 滑行 {flip['turn_s']:.2f} 秒。肢体完成两圈相同的闭合动作，每圈偏航 90°。机身朝后时，再开左肩即可帮助制动。</p>"
            + basic(
                [
                    ("滑行时掉头", "reverse"),
                    ("先停再掉头", "revlater"),
                    ("等权折中", "reveco"),
                    ("喷口同步跟踪", "revservo"),
                ]
            )
            + '<p class="minor">末项固定关节，用喷口跟踪五次曲线，含 3 秒收敛。正功只计关节。四项都不计起始摆姿时间。先停再转需要在短时间内完成平移，因此需要更高的峰值速度。</p>'
            + "<h2>换成其他起止姿态</h2>"
            + f"<p>另测 {batch['count']} 组位移和转向，包含 96 组随机起止姿态、28 组半转和 16 组小转角。{batch['cycles']['1']} 组用一圈，{batch['cycles']['2']} 组用两圈，全部通过断控检查。</p>",
            "1fr 2.4fr",
        )
        + band(
            "制动要抵消质心在惯性系中的速度。这里掉头后，同一组阀门恰好能制动。换成其他转角，要按终点朝向重新分配。"
        ),
        "omni/rotations.csv　·　flights/omni_reverse.json　·　ambac/omni_turns.py　·　AMBAC-reversal.mp4",
        dense=True,
    )
    loaded = read("omni/loaded")
    fault = []
    for title, k in [
        ("正常跟踪", "nominal"),
        ("左肩丢失，开环", "blind"),
        ("左肩丢失，反馈", "feedback"),
        ("快速姿势，原计划", "limited"),
        ("快速姿势，放慢", "replan"),
    ]:
        a = case(k)
        fault.append(
            [
                title,
                f"{a['total_s']:.2f}",
                f"{a['fuel_kg']:.2f}",
                f"{1000 * a['hold_position_m']:.3f}" if a["hold_position_m"] >= 1.0e-6 else "＜0.001",
                "通过" if a["arrived"] else "偏离",
            ]
        )
    sheet(
        "20　/　备用推力",
        "单肩突然失效，先保姿态，再检查余下时间",
        "宽展待机，质心移动 (−9, −20, −6) cm，目标 ZYX (1.7°, −2.1°, 3.3°)。在 1.28 秒失去左肩，40 ms 后获知故障。",
        columns(
            photo(shots["lost"], "左肩失效后的闭环飞行。蓝色表示速度方向，合力仍可指向其他方向。")
            + "<p>每 40 ms 根据质心位置、速度、相对四元数和角速度修正指令。推力不足时依次保留力矩、平移分量，最后降低总耗剂。若剩余时间不足，延长轨迹。</p>",
            table(["预置出发", "总秒数", "耗剂 kg", "误差 mm", "停车"], fault, (2, 4), cls="matrix")
            + '<p class="minor">前 3 项从宽展待机出发，末 2 项改用快速展开姿势。总时长含 3 秒收敛窗口，不含关机后 2 秒的自由漂移。误差为漂移期间最大位置误差。</p>'
            + "<h2>失效瞬间确实在点火的样本</h2>"
            + f"<p>另做 {loaded['count']} 对偏向左肩出力的随机任务。{loaded['affected']} 对在故障时的左肩指令超过 10 N。照原计划继续点火，{loaded['open']['arrived']} 次达标。反馈重分配，{loaded['closed']['arrived']} 次达标。</p>"
            + "<p>这里假定已知失效阀门、精确测量、连续节流。延长轨迹的方案按检测时刻预计算，不含求解延迟。</p>",
            "1fr 1.11fr",
        )
        + band(
            "另一组联合待机任务从一开始就知道双肩能否使用。正常用 11.60 秒、6.99 kg，双肩关闭用 12.80 秒、6.49 kg。"
        ),
        "omni/loaded.csv　·　mixed.csv　·　flights.csv　·　ambac/omni_feedback.py",
    )
    bits = rows("omni/trim")
    policy = ["locked", "late", "spread"]
    label = ["锁定姿势", "后段微调", "分散微调"]

    def pulse(k, fail="False", bit="5.0"):
        return next(r for r in bits if r["method"] == k and r["fault"] == fail and r["bit_ms"] == bit)

    flight_data, stop_data = [], []
    for name, key in zip(label, policy, strict=True):
        r = pulse(key)
        flight_data.append(
            [
                name,
                f"{float(r['max_delta_deg']):.2f}",
                f"{float(r['work_kJ']):.3f}",
                f"{float(r['peak_tracking_deg']):.5f}",
            ]
        )
        stop_data.append(
            [
                name,
                f"{1000 * float(r['hold_position_m']):.5f}",
                f"{float(r['hold_error_deg']):.6f}",
                "通过" if r["arrived"] == "True" else "偏离",
            ]
        )
    sweep = []
    for width in ["10.0", "5.0", "2.0", "1.0"]:
        sweep.append(
            [f"{float(width):.0f} ms"]
            + [
                str(sum(pulse(k, v, width)["arrived"] == "True" for v in ("True", "False"))) + " / 2"
                for k in policy
            ]
        )
    sheet(
        "21　/　离散阀门",
        "阀门只能全开或关闭，肢体还能补偿吗？",
        "宽展待机出发，沿用上一页的同步斜移与转向。固定每个阀的点火时序，仅用关节改变喷口朝向、力臂和机身姿态。",
        columns(
            "<h2>同一串 5 ms 脉冲，正常双肩</h2>"
            + table(["动作", "关节变化 °", "正功 kJ", "途中角差 °"], flight_data, [2], cls="matrix")
            + "<p>每次用时 12.40 秒，均有 2,815 个单阀点火时隙，耗剂 6.524 kg。关节偏移和途中角差取最大值。</p>"
            + "<h2>关机后再漂浮 2 秒</h2>"
            + table(["动作", "位置误差 mm", "角差 °", "停车"], stop_data, [2], cls="matrix")
            + "<p>固定姿势途中跟踪最紧，关机后误差逐渐累积。分散微调减小了集中补偿造成的姿态偏离。</p>",
            "<h2>每档测正常、左肩失效各一次</h2>"
            + table(["脉宽", *label], sweep, [1], cls="matrix")
            + "<p>表中为停车达标数，步长减半结论相同。另测 0.5 ms，这两例即使固定姿势也达标。</p>"
            + "<h2>控制分两步</h2><p>先按各路欠缺的冲量分配时隙。再估计关节微调怎样改变最终位置、速度、姿态与角动量，用自由飞行仿真校正。</p>"
            + '<p class="minor">停车要求关机后 2 秒内位置误差小于 0.1 mm，速度小于 0.01 mm/s，姿态与关节角误差小于 0.001°，角速度小于 0.001°/s。</p>',
        )
        + band(
            "微调利用尚未结束的喷射。完全关机后，内部动作无法消除剩余总动量。这里离线计算，预知脉冲与故障时序。"
        ),
        "omni/pulsed.csv　·　trim.csv　·　ambac/omni_valves.py　·　ambac/omni_trim.py",
        dense=True,
    )

    track = case("curve")
    with np.load(DEST / "omni/flights/omni_curve.npz") as history:
        time = history["t"][::8]
        pos = (history["com"][::8] - history["com"][0]).T * 100
        rates = np.rad2deg(history["qvel"][::8, 3:6]).T
    marks = track["gate_s"][1:-1]
    curves = {(r["stance"], r["mount"], r["schedule"]): r for r in rows("omni/curves")}
    same_speed = []
    for name, k in [
        ("快速展开", "rapid"),
        ("侧移准备", "side"),
        ("联合待机", "mixed"),
        ("平移优先", "sphere"),
    ]:
        off = curves[k, "off", "adaptive"]
        on = curves[k, "arm", "matched"]
        x, y = float(off["fuel_kg"]), float(on["fuel_kg"])
        same_speed.append(
            [name, f"{float(off['total_s']):.2f}", f"{x:.2f}", f"{y:.2f}", f"{(1 - y / x) * 100:.1f}%"]
        )
    sheet(
        "22　/　连续换向",
        "连续穿过四个航点，什么时候值得开肩喷？",
        "沿 1.644 m 曲线连续调整偏航、俯仰和滚转。左图是联合待机调速回放，虚线标出各航点通过时刻。",
        columns(
            graph(
                time, pos, ["X", "Y", "Z"], "惯性系质心位移 / cm", high=36, low=-28, marks=marks, h=170
            )
            + graph(
                time, rates, ["X", "Y", "Z"], "机体角速度 / °·s⁻¹", high=3, low=-3, marks=marks, h=170
            )
            + f"<p>四次通过时速率依次为 {'、'.join(f'{v * 100:.2f}' for v in track['gate_v'][1:-1])} cm/s。最后一个点才要求平移和转动都停止。</p>"
            + "<p>全部从预置姿势起步，按沿途推力和力矩调速时预留 20%。用时含 3 秒收敛，另做 2 秒断控检查。</p>",
            "<h2>换姿势或改时间表</h2>"
            + basic(
                [
                    ("联合待机，五段等时", "curveflat"),
                    ("联合待机，调速", "curve"),
                    ("侧移准备，调速", "curveside"),
                ]
            )
            + "<h2>同一时间表，肩喷能省多少耗剂</h2>"
            + table(["姿势", "时间 s", "停用 kg", "启用 kg", "节省"], same_speed, [0, 2], cls="matrix")
            + "<p>每行沿用关肩时的轨迹和速度。快速展开靠肩喷补足侧推，联合待机靠背部与小腿也能配平。</p>",
        )
        + band("11 种姿势共 77 组都未触发推力削减且停稳。假定精确测量、连续节流与固定质量。"),
        "omni/curves.csv　·　flights/omni_curve.npz　·　ambac/omni_curve.py　·　ambac/omni_curve_study.py",
        dense=True,
    )


def plot_report(shots):
    PAPERS.clear()
    flight = index("flights") | index("extended/summary")
    edits = rows("retarget/verified")
    audit = read("retarget/audit")
    early = flight["early"]
    route = read("course/tank/adapt")
    tank = route["stats"]
    summary = metrics(
        (f"{float(early['duration_s']):.2f}", "s", "三轴合成转角 44.74°"),
        (f"{audit['verified']} / {audit['requests']}", "", "中途改向后零耗剂停稳"),
        (f"{tank['propellant_kg']:.2f}", "kg", "三次点火的储箱减重"),
    )
    sheet(
        "01　/　试验结论",
        "零重力下，怎样转身并停住？",
        "MuJoCo 自由漂浮多刚体试验　·　16 轴姿态控制与 20 轴推进控制　·　名义满载 60 吨",
        columns(
            photo(shots["cover"], "三轴转向　/　1.43 s　　彩色曲线为腕部和足底轨迹，白圈标出质心。"),
            """<h2>角动量不变，机身朝向可以改变</h2>
          <p>从静止出发，肩、髋、肘、膝配合运动。机身反向转动，四肢在新构型停下，机身也能停在目标朝向。</p>
          <h2>在运动中更换目标</h2>
          <p>在 3.20 秒的原计划上改写剩余动作。120 个样本中，59 个保住原定完成时刻，100 个比完成原动作再转更快。</p>
          <h2>需要改变飞行速度时再点火</h2>
          <p>除喷口方向外，还要控制合力线与质心的相对位置。储箱减重会改变配平条件和下一段的转向效果。</p>""",
            "1.24fr 1fr",
        )
        + summary,
        "flights.csv　·　retarget/verified.csv　·　course/tank/adapt.json",
    )
    with np.load(DEST / "traces/early.npz") as f:
        t = f["t"]
        omega = np.rad2deg(f["qvel"][:, 3:6]).T
        bends = np.rad2deg(f["qpos"][:, [10, 14, 18, 22]]).T
    g1 = graph(t, omega, ["X", "Y", "Z"], "机体角速度　°/s", low=-32, high=32, w=590, h=214)
    g2 = graph(t, bends, ["左肘", "右肘", "左膝", "右膝"], "关节角　°", low=0, high=120, w=590, h=214)
    sheet(
        "02　/　运动原理",
        "一个三维转向动作，四肢怎样参与？",
        "初始角动量为零。目标为机体内禀 Z–Y–X 旋转 (17°, −21°, 33°)，用旋转矩阵间的最短转角计误差。",
        columns(g1, g2)
        + columns(
            """<h2>从总角动量解出机身角速度</h2>
          <div class="formula">H = I(q) ω + B(q) q̇ = 0</div>
          <p>在随体坐标系中，以整机质心为基准。I 是锁定全部关节时的惯量，B 把关节速率映射到角动量。沿动作积分 ω，得到三维朝向。关节停止时，ω 也回到零。</p>""",
            f"""<h2>肘膝改变质量分布和转动惯量</h2>
          <p>这次右肘从 {bends[1, 0]:.0f}° 弯至 {bends[1, -1]:.1f}°，双膝从 30° 弯至 {bends[2, -1]:.1f}° 和 {bends[3, -1]:.1f}°。左肘变化较小，左臂仍通过肩部转动带动外载。三轴角速度绝对值均超过 0.05°/s 的时长占比约 {float(early["simultaneous_xyz_fraction"]):.0%}。</p>
          <p>锁住双肘和双膝重新求解，同一目标用了 <b>4.84 秒</b>。四肢还可以沿不同路径回到起点，留下净转角。</p>""",
        )
        + band("反作用轮也利用内部动量交换。这里可动部件有行程限制，规划器还要决定各关节停在哪里。"),
        "traces/early.npz　·　flights.csv　·　ambac/origin.py",
    )
    comparisons = [
        ("early", "纯肢体，时间优先"),
        ("hybrid", "肢体 ＋ 矢量喷口"),
        ("hybrid_fixed", "肢体 ＋ 固定阀"),
        ("jets", "仅姿态喷口"),
        ("balanced", "纯肢体，三项等权"),
        ("bend_locked", "锁住双肘双膝"),
        ("closed", "肢体完全复位"),
    ]

    def compare(keys):
        return table(
            ["策略", "用时 s", "耗剂 kg", "正功 kJ", "峰值 kW"],
            [
                [
                    nm,
                    f"{float(flight[k]['duration_s']):.3f}",
                    f"{float(flight[k]['propellant_kg']):.3f}",
                    f"{float(flight[k]['positive_work_J']) / 1e3:.1f}",
                    f"{float(flight[k]['peak_power_W']) / 1e3:,.1f}",
                ]
                for k, nm in keys
            ],
            emph=[0, 4],
        )

    sheet(
        "03　/　规划目标",
        "用 1.80 千克推进剂换 72 毫秒，值得吗？",
        "同一目标、同一质量分布。比较可行候选的推进剂、关节机械正功和机动时间。表内时间均不含求解和验收。",
        '<div class="formula center">J = wₘ · m / 10 kg　+　wₑ · W⁺ / 250 kJ　+　wₜ · T / 10 s</div>'
        + columns(
            compare(comparisons)
            + '<p class="minor">常规驱动限幅 100 kN·m 和 90°/s。四组姿态喷口各限 1 kN，比冲取 220 s。固定阀对照使用相同推力预算。</p>',
            """<h2>先满足约束，再按成本选动作</h2>
          <p>终点姿态和速度、关节行程、扭矩、角速率、碰撞间隙及可选总功率均需满足要求。候选中选择 J 较小的方案。也可单独加入终姿复位偏好。</p>
          <h2>机械正功怎样计量</h2>
          <p>对每个电机取 max(τᵢ q̇ᵢ, 0)，求和后再对时间积分。负功不抵扣，也未计入电机损耗、维持扭矩的发热或其他用电。</p>
          <p>耗剂按各喷口推力大小之和积分，再除以有效排气速度。产生纯力矩的喷口即便合力为零，也会消耗推进剂。</p>""",
            "1.28fr 1fr",
        )
        + band("三项等权时，用时从 2.37 秒增加到 4.34 秒，机械正功从 314 kJ 降至 54 kJ，节省约 83%。"),
        "flights.csv　·　ambac/mission.py　·　ambac/origin_turn.py",
    )
    delay_table = []
    for f in (0.15, 0.35, 0.55, 0.75, 0.9):
        b = [r for r in edits if abs(float(r["switch_fraction"]) - f) < 1e-7]
        add = [float(r["extra_s"]) for r in b]
        delay_table.append(
            [
                f"{f:.0%}",
                f"{3.2 * f:.2f}",
                sum(x < 1e-5 for x in add),
                sum(float(i["total_s"]) < float(i["wait_s"]) for i in b),
                f"{np.median(add):.3f}",
                f"{max(add):.3f}",
            ]
        )
    ed = table(["进度", "时刻 s", "按时", "更快", "中位延时 s", "最大延时 s"], delay_table, emph=[4])
    sheet(
        "04　/　中途改向",
        "最后 0.32 秒收到新指令，还能改向吗？",
        "从预留 20% 行程的动作出发，将原计划放慢至 3.20 秒。指令到达时延续实际运动状态，保持关节位置、速率和加速度连续。",
        columns(
            ed
            + """<p class="minor">每行 24 组。“按时”指在 3.20 秒内停稳。“更快”指比先完成原动作再转向更快，两段之间不加等待。延时是相对 3.20 秒的增加量。</p>
          <h2>六根有向轴，四种追加角度</h2>
          <p>在原目标坐标系中绕 X、Y、Z、(1, −1, 1)、(−1, 1, −1) 或 (−2, −3, 1) 追加 1°、3°、6° 或 12°。120 组均找到零耗剂方案，终点各轴留出至少 10% 行程。</p>""",
            photo(shots["late"], "2.88 s 时收到绕 X 轴追加 12° 的指令。上图为 4.15 s。")
            + "<p>这一例在 <b>5.80 秒</b>停稳。先完成原指令再转，所选对照用了 12.70 秒。最后一行仍有 14 组先完成原计划更快。</p>",
            "1.25fr 1fr",
        )
        + band(
            "姿态喷口在 11 组中把用时进一步缩短至少 1 ms。例如第 1.12 秒沿斜轴改向 6°，耗剂 1.65 kg，提前 49 ms。"
        ),
        "retarget/verified.csv　·　retarget/audit.json　·　retarget/wait.csv",
    )
    directions = ["x+", "x-", "y+", "y-", "z+", "z-", "xyz+", "xyz-"]
    branches = rows("branches")
    bkeys = [
        ("no_margin", "不限制"),
        ("early", "留 10%"),
        ("reserve15", "留 15%"),
        ("reserve20", "留 20%"),
        ("bias05", "偏好 0.05"),
        ("bias20", "偏好 0.2"),
        ("bias50", "偏好 0.5"),
        ("closed", "完全复位"),
    ]
    data = []
    for name, label in bkeys:
        seed = float(flight[name]["duration_s"])
        values = {r["direction"]: float(r["duration_s"]) for r in branches if r["origin"] == name}

        def color(u):
            return f'<span class="cell" style="background:rgba(8,120,111,{min(0.45, 0.04 + u / 11):.3f})">{u:.2f}</span>'

        data.append(
            [
                label,
                f"{seed:.2f}",
                *[color(values[k]) for k in directions],
                f"{seed + np.mean(list(values.values())):.2f}",
                f"{seed + max(values.values()):.2f}",
            ]
        )
    sheet(
        "05　/　连续机动",
        "为下一次动作，应该留多少行程？",
        "从同一目标的八种停姿出发，再向八个方向各转 20°。原样继承上一段的完整仿真状态。所有 64 条分支都通过停稳检查。",
        table(
            [
                "首段约束",
                "首段",
                "+X",
                "−X",
                "+Y",
                "−Y",
                "+Z",
                "−Z",
                "+XYZ",
                "−XYZ",
                "总时均值",
                "最慢总时",
            ],
            data,
            cls="matrix",
        )
        + '<p class="minor">单位均为秒。色块表示第二段用时，越深越慢。斜轴为 ±(1, 1, 1) 归一化方向。最右两列包含首段。复位偏好系数越大，末姿越靠近准备姿势。</p>'
        + columns(
            """<h2>兼顾最慢方向</h2><p>预留每轴总行程的 20% 时，两段最慢合计 <b>5.82 秒</b>。若以八个方向等概率计，轻微偏好准备姿态的方案平均更快。最佳选择取决于下一次指令的分布。</p>""",
            """<h2>同向连续转过一整圈</h2><p>连续 16 次同向旋转 22.5°，交替使用两种动作，每段停稳后各轴仍至少留 15% 行程。有效运动共 77.90 秒，另有 32 秒的断控验证。</p>""",
        ),
        "branches.csv　·　plans/*.json　·　orbit/stops.csv",
    )
    jet = index("boost/summary")
    takeoff = table(
        ["脚底状态", "左 / 右夹角", "用时 s", "耗剂 kg"],
        [
            [
                nm,
                f"{float(jet[k]['angle_l_deg']):.1f}° / {float(jet[k]['angle_r_deg']):.1f}°",
                f"{float(jet[k]['time_for_5_s']):.3f}",
                f"{float(jet[k]['kg_for_5_m_s']):.3f}",
            ]
            for k, nm in [("quick90", "快速起步"), ("near90", "近乎平行"), ("full90", "平行全开")]
        ],
        emph=[1],
    )
    sheet(
        "06　/　喷口配平",
        "脚底和背包同向，什么时候最有用？",
        "双踝各增加俯仰与侧倾。用四组单向喷口改变速度，脚底占用原辅助推力预算。背包推力轴从机体 +Z 向 +X 量取安装角 β。",
        columns(
            photo(shots["align"], "β = 90°　/　2.44 s　　合力线穿过质心，四组喷口同时全开。")
            + "<p>整机 60 吨，准备 2.136 秒，合推力 <b>544.27 kN</b>。保持全推力 0.60 秒可增速 5.443 m/s。右表另做相同增速对照。</p>",
            "<h2>目标增速均为 5 m/s，计入准备时间</h2>"
            + takeoff
            + """<p>近乎平行的姿势比严格平行全开提前 0.78 秒完成，只多耗约 9 克推进剂。若已摆好姿势，全开后的加速最快。</p>
          <h2>背包角度不同，结果也会反过来</h2>
          <p>β = 30° 时，平行全开的合力线至少偏离质心 4.86 厘米。降低推力配平后可用 307.9 kN，允许脚底偏转可达 332.4 kN。β = 50° 的两个结果是 333.8 和 411.8 kN。</p>""",
        )
        + band(
            "平移时还要满足 Σ (rᵢ − r质心) × Fᵢ = 0。要同时检查各喷口的力矩、喷流遮挡、关节保持扭矩和可达姿势。"
        ),
        "boost/summary.csv　·　boost/full90.json　·　ambac/soles.py",
    )
    with np.load(DEST / "course/tank/adapt.npz") as f:
        z = f["trace"]
    marks = [x["start_s"] for x in route["stages"][1:]]
    g3 = graph(
        z[:, 0],
        z[:, 57:60].T,
        ["X", "Y", "Z"],
        "世界系速度　m/s",
        high=6,
        low=-2,
        marks=marks,
        w=660,
        h=208,
    )
    g4 = graph(
        z[:, 0], [z[:, 77]], ["总量"], "累计推进剂　kg", high=500, low=0, marks=marks, w=660, h=180
    )
    sheet(
        "07　/　三维飞行",
        "速度转过 90°，推力要转过 135°",
        "速度指令依次为 (5, 0, 0)、(0, 4, 3)、(0, 0, 0) m/s。最后还要转到 (17°, −21°, 33°)，终点位置自由。",
        columns(
            g3
            + g4
            + '<p class="minor">虚线为相邻阶段的交界。最后两秒关闭所有电机与喷口，验证无控滑行。</p>',
            photo(shots["route"], "第二次点火　/　13.55 s　　青色为合力，橙色为质心速度。")
            + """<p>第二次速度增量为 (−5, 4, 3) m/s，与第一次推力的夹角为 135°。与第三次制动推力的夹角也是 135°。仅约束点火朝向时，绕推力轴的转角可以自由优化。</p>""",
            "1.33fr 1fr",
        )
        + metrics(
            (f"{tank['elapsed_s']:.3f}", "s", "四段肢体机动，三次点火"),
            (f"{tank['work_J'] / 1e6:.3f}", "MJ", "全程关节机械正功"),
            (f"{tank['mass_kg'] / 1e3:.3f}", "t", "终点质量，已扣除推进剂"),
        ),
        "course/tank/adapt.npz　·　course/tank/adapt.json　·　ambac/tank.py",
    )
    conv = rows("course/tank/convergence")
    labels = {"blind": "沿用固定质量指令", "balance": "仅重配喷口", "adapt": "重配喷口与肢体"}

    def show(x):
        return f"{float(x):.5f}" if abs(float(x)) >= 1e-4 else f"{float(x):.2e}"

    tab = table(
        ["策略", "用时 s", "耗剂 kg", "残速 m/s", "残余角速率 °/s", "断控后角差 °"],
        [
            [
                labels[r["mode"]],
                f"{float(r['elapsed_s']):.3f}",
                f"{float(r['propellant_kg']):.3f}",
                *[show(r[k]) for k in ("speed_m_s", "omega_deg_s", "hold_error_deg")],
            ]
            for r in conv
            if r["slices"] == "24" and r["resolution"] == "1"
        ],
        emph=[2],
    )
    last = conv[-1]
    sheet(
        "08　/　质量与惯量",
        "质量减少不到 1%，原来的指令还能用吗？",
        "同一条航线。以四组平行喷口的固定质量解为基准，将储箱置于背包，分片扣除与储箱共同运动的质量。",
        tab
        + columns(
            """<h2>仅调节推力可以停转，仍有末端误差</h2>
          <p>减重后，质心位置和转动惯量都在变化。只修正点火时的力矩，肢体路径仍按旧惯量执行。即便末尾的角速度接近零，机身仍会偏离目标约 <b>0.80°</b>。</p>
          <p>每次点火后更新惯量、下一段肢体路径和配平，机体才同时满足朝向和速度要求。质量通量也计入线动量与角动量的核算。</p>""",
            f"""<h2>用不同离散步长重算</h2>
          <p>每段点火分别使用 12、24 和 48 片。表内为 24 片。使用 48 片并再将积分步长减半，协同更新方案的末端残速为 {show(last["speed_m_s"])} m/s，断控后角差为 {show(last["hold_error_deg"])}°。</p>
          <p>这是一项已知储箱位置与耗率的数值试验。它没有模拟液体晃动、阀门延迟、传感器噪声或柔性振动。极小的残差仅用于检查数值实现。</p>""",
        )
        + band(
            "静态载荷也会影响结果。保持满载质量不变，将左臂外载从 3 吨改为 4.5 吨，旧肢体动作的终点约偏 2.05°。"
        ),
        "course/tank/convergence.csv　·　sensitivity/mass.csv",
    )
    course = index("course/summary")
    routeCases = [
        ("fast", "时间优先"),
        ("flat", "相同路径，原时间分配"),
        ("thrifty", "平行全开"),
        ("trade", "三项等权"),
        ("heavy", "提高驱动上限"),
        ("limited", "高出力，限总功率"),
    ]
    comparison = table(
        ["固定质量的同一航线", "用时 s", "耗剂 kg", "正功 MJ", "峰值 MW"],
        [
            [
                label,
                *[
                    f"{float(course[k][col]) / d:.3f}"
                    for col, d in [
                        ("total_s", 1),
                        ("propellant_kg", 1),
                        ("work_J", 1e6),
                        ("peak_power_W", 1e6),
                    ]
                ],
            ]
            for k, label in routeCases
        ],
        emph=[0, 3],
    )
    sheet(
        "09　/　速度与能耗",
        "把关节出力提高十倍，能快多少？",
        "保持质量 60 吨，对照时间分配与驱动能力。常规上限为 100 kN·m、90°/s，高出力上限为 1 MN·m、360°/s。",
        comparison
        + columns(
            """<h2>沿相同关节路径改变运动节奏</h2>
          <p>让规划器在低负荷区间提速，接近关节极限时减速。两个方案的肢体运动路径和喷口姿势相同，完成时间从 37.63 秒缩短到 28.36 秒，机械正功增加约 91%。</p>""",
            """<h2>独立对照只做偏航 180°</h2>
          <p>常规上限下可用 6.69 秒。提高扭矩与转速后为 2.71 秒，峰值机械功率 5.82 MW。若再将总机械正功率限制到 1.38 MW，时间回升到 3.64 秒。</p>""",
        )
        + band(
            "高出力方案没有评估结构强度和散热。上述用时是搜索到的可行值，仍有可能找到更快或更省的动作。"
        ),
        "course/summary.csv　·　extended/summary.csv　·　ambac/retiming.py",
    )
    shield = index("release/summary")
    b = shield["brake"]
    u = table(
        ["解锁条件", "残余自旋 °/s", "余机漂移 m/s"],
        [
            [name, show(shield[k]["final_omega_deg_s"]), f"{float(shield[k]['drift_m_s']):.5f}"]
            for name, k in [
                ("准确释放", "brake"),
                ("提前 10 ms", "dt-10"),
                ("延迟 10 ms", "dt+10"),
                ("外载多 300 kg", "dm+300"),
            ]
        ],
        emph=[0],
    )
    sheet(
        "10　/　一次性动量转移",
        "抛盾可以制止自旋，但会留下反冲",
        "起始机体角速度为 (1, −1, −1) °/s。左臂挥动 1.80 秒，在第 0.90 秒解锁 3 吨外载。分离瞬间继承各自的位置和速度。",
        columns(
            photo(shots["release"], "4.00 s　/　盾的自旋和相对平移共同带走角动量。")
            + "<p>从静止直接解锁，盾和余机仍然静止。若从静止执行同一挥盾指令，余机会反向旋转，速率约为 1.69°/s。</p>",
            "<h2>同一指令对时刻与质量的敏感性</h2>"
            + u
            + f"""<p>准确释放后，余机每十秒仍漂移约 <b>{float(b["coast_distance_m"]):.3f} 米</b>。通过后续转向同时修正漂移，仿真耗剂 1.95 千克。</p>
          <h2>抛盾后立即转入加速</h2>
          <p>转用 20 轴机体，避让 0.25 秒后，按 57 吨余机的质心与反冲速度重新配平。自开始挥盾至向前达到 5 m/s，共 5.03 秒。点火阶段距盾至少 0.57 米。</p>""",
        )
        + band(
            "整个系统的角动量仍守恒。丢弃 3 吨外载只能用一次，代价还包括碰撞风险、设备损失和反冲修正。"
        ),
        "release/summary.csv　·　release/handover/summary.csv　·　combined/summary.csv",
    )
    tr = read("tracking/audit")
    tm = read("tracking/benchmark")
    fb = index("tracking/fixed")

    def load_row(tag, label):
        return [
            label,
            *[
                show(fb[k]["hold_error_deg"])
                for k in (f"blind_{tag}_80_800", f"track_{tag}_80_800", f"track_{tag}_80_800_diag3")
            ],
        ]

    loads = table(
        ["实际装载", "原指令", "反馈", "反馈改向"],
        [
            load_row(k, nm)
            for k, nm in [
                ("rated", "标称装载"),
                ("light", "盾 1.5 吨"),
                ("heavy", "盾 4.5 吨"),
                ("tool", "右臂 2.7 吨"),
                ("pack", "背包储备 5.8 吨"),
                ("shins", "余载 60% 入小腿"),
                ("arms", "四肢结构增重 12%"),
                ("core", "四肢结构减重 12%"),
                ("actual", "混合装载 61.25 吨"),
            ]
        ],
        emph=[2],
    )
    sheet(
        "11　/　闭环控制",
        "不知道实际载荷，能在运动中修正吗？",
        "内环使用标称惯量和当前关节读数。外环每 40 ms 接收一次延迟 80 ms 的观测，预测终点。再过 40 ms 才开始执行新指令。",
        columns(
            loads
            + '<p class="minor">表中数字为断控两秒内的最大角差，单位为度。前两列目标相同，最后一列在 1.12 秒沿 (1, −1, 1) 追加 3°。本页不加测量噪声。</p>',
            f"""<h2>把误差分给 16 个关节</h2>
                  <p>用测得的姿态、关节位置和已发指令推算最终朝向。在原动作上叠加五次多项式，保持位置、速度与加速度连续。靠近其他部件时，用几何距离的梯度调整各关节的分工。</p>
                  <h2>相同时间预算，关节保留余量</h2>
                  <p>原定动作 3.20 秒，留 0.80 秒修正和 0.32 秒电机收敛，合计 4.32 秒。所有动作均禁用喷口。另选 24 种随机载荷，测试维持原目标、沿斜轴改向、换轴改向三种任务。</p>
                  <p>合并相同条件后，<b>{tr["refined"]["passed"]} / {tr["refined"]["count"]} 组闭环试验</b>在 2 ms 和 1 ms 的积分步长下均满足 0.001° 验收要求，终点最少保留 {tr["refined"]["min_reserve"]:.1%} 关节行程。</p>""",
            "1.14fr 1fr",
        )
        + band(
            f"抽测 {tm['count']} 次外环更新，单进程中位用时 {tm['median_ms']:.2f} ms，95 分位 {tm['p95_ms']:.2f} ms，最大 {tm['max_ms']:.2f} ms。尚未验证全系统的实时性能。"
        ),
        "tracking/fixed.csv　·　tracking/refined.csv　·　tracking/compute.csv　·　ambac/tracking.py",
    )
    timing = table(
        ["测量延迟", "留给修正", "达标数", "最大角差 °"],
        [
            [
                str(z["delay_ms"]) + " ms",
                str(z["extra_ms"]) + " ms",
                f"{z['passed']} / {z['count']}",
                show(z["worst_deg"]),
            ]
            for z in tr["timing"]
        ],
        emph=[3],
    )
    r0, r1 = tr["raw"], tr["averaged"]
    paired = table(
        ["预测方法", "中位 °", "95 分位 °", "≤ 0.001°", "≤ 0.01°"],
        [
            [
                name,
                f"{r['median_deg']:.5f}",
                f"{r['p95_deg']:.5f}",
                f"{r['passed']}/{r['count']}",
                f"{r['within_01']}/{r['count']}",
            ]
            for r, name in ((r0, "单次更新"), (r1, "五次合并"))
        ],
        emph=[1],
    )
    rawname = "track_heavy_80_800_diag3_n50_2473"
    noise = []
    for suffix in ("", "_avg"):
        with np.load(DEST / ("tracking/" + rawname + suffix + ".npz")) as f:
            ix = f["t"] >= 3.65
            clock = f["t"][ix]
            noise.append(f["error_deg"][ix])
    high = np.ceil(max(np.max(x) for x in noise) * 1000 / 4) * 4
    noiseplot = graph(
        clock,
        np.array(noise) * 1000,
        ["单次", "合并"],
        "左盾 4.5 吨　角差 / 0.001°",
        high=high,
        low=0,
        w=600,
        h=170,
        marks=[4.0],
    )
    sheet(
        "12　/　延迟与噪声",
        "测量误差会限制最终精度",
        "沿斜轴追加 3°。左表比较测量延迟和修正时间，右侧在 80 ms 测量延迟、0.80 秒修正时间下，改变姿态测量噪声的处理方法。",
        columns(
            timing
            + """<p class="minor">左表使用相同的九种载荷，无测量噪声。新指令生效时，观测已过去“测量延迟 + 40 ms”。</p>
                   <h2>越晚看见误差，越难在截止前修正</h2>
                   <p>修正时间较短时，最后一次可用的观测仍处于运动阶段，后续累积的角差可能保留到停转后。</p>""",
            noiseplot
            + paired
            + f"""<p>每轴独立高斯噪声的标准差为 0.005°。九种载荷各配六组噪声序列，共 {r0["count"]} 对。</p>
          <p>合并最后五次预测，{tr["improved_pairs"]} 对角差减小，仍有 {r1["count"] - r1["passed"]} 组未通过严格阈值。虚线标出关节指令终点。</p>""",
            "1fr 1.13fr",
        )
        + band(
            "0.01° 只用于描述误差分布，正式验收阈值保持 0.001°。这里测试的是独立观测噪声，持续偏置可能产生不同结果。"
        ),
        "tracking/timing.csv　·　tracking/noise.csv　·　tracking/audit.json",
    )
    verification = read("verification")
    g = read("mobility/rank")["tests"][-1]
    gap = verification["gap_lower_m"] * 1000
    hold = audit["step_refinement_deg"]
    sheet(
        "13　/　可信度与适用范围",
        "如何判断确实转到了，而且真的停了？",
        "使用 MuJoCo 自由基座与 RK4 积分。由关节力矩和实际安装点的推力驱动，终点切断驱动后继续仿真，检查位置与速度的演化。",
        columns(
            """<h2>全向能力的证据</h2>
        <p>可复位动作由闭合的关节路径构成。在一个参考动作附近，终点转角对路径参数的雅可比矩阵秩为 3，最小奇异值约 %0.4f。这个结果支持该邻域的三轴调节能力。</p>
        <p>另取 42 个不同方向的 3° 小转角、32 个服从均匀旋转分布的随机姿态、4 个斜轴半转。78 个样本均用纯肢体完成。有限覆盖不能保证每种初态、时限和目标都能成功。</p>
        <h2>关节与碰撞</h2>
        <p>刚体外形由简化几何包络检查，排除同体和指定关节连接处。对指定轨迹另用速度上界扣除采样间移动量。主实验与续转分支的指令间隙下界最小为 %.2f 毫米。</p>"""
            % (g["singular_values"][-1], gap),
            f"""<h2>冻结动作，重新正向积分</h2>
        <p>常规验收要求切断控制后 2 秒，角差与残余机体角速率分别低于 0.001° 与 0.001°/s，同时核查关节速率与行程。29 个基准和 64 个续转在加密时步下的最大角差为 {verification["hold_error_deg"]:.2e}°。</p>
        <p>120 个改向方案加密积分后的最大角差为 {hold:.2e}°。峰值扭矩 {audit["peak_torque_Nm"] / 1000:.2f} kN·m，关节峰值速率 {audit["peak_rate_deg_s"]:.2f}°/s，实测最小包络间隙 {audit["clearance_m"] * 1000:.1f} 毫米。</p>
        <h2>模型边界</h2>
        <p>自由基座无重力、无阻力。初始角动量非零、没有分离物时，若所有部件都要停转，须由外部提供净角冲量。除闭环实验外，规划假设已知参数，离线求解耗时未计入机动时间。</p>""",
        )
        + band(
            "验证的是刚体模型内的可行性。仿真中的数值误差、工程上的控制精度和可证明的全局最优是三个不同指标。"
        ),
        "mobility/rank.json　·　mobility/summary.csv　·　verification.json　·　retarget/audit.json",
    )
    access = read("mobility/access")
    single = index("limb/summary")
    groups = dict(left_arm="左臂", right_arm="右臂", left_leg="左腿", right_leg="右腿")
    values = []
    for k, label in groups.items():
        sample = single["solo_" + k + "_mixed"]
        endpoints = access["groups"][k]["determinant"]
        det = sum(map(int, endpoints)) / (2 * int(access["scale"]))
        values.append(
            [
                label,
                f"{1e4 * det:.3f}",
                f"{float(sample['duration_s']):.2f}",
                f"{float(sample['positive_work_J']) / 1.0e6:.3f}",
                f"{float(sample['held_torque_Nm']) / 1000:.2f}",
            ]
        )
    worst = max(float(s["hold_error_deg"]) for s in single.values())
    sheet(
        "14　/　单肢回环与全向可达性",
        "只动一条手臂或一条腿，能转到任意朝向吗？",
        "可以。O-16 从准备姿势静止出发，外力矩和总角动量为零，总用时不限。其余 13 轴保持原角度并承受力矩。",
        columns(
            """<h2>从很小的转向开始</h2>
            <p>选肩或髋的俯仰、外展，加肘或膝屈伸。每次用两轴走一个小矩形。躯干的净转角近似正比于有向面积，反走则反转。</p>
            <p>把三对轴的单位面积转角按列排成 F。借助整数区间运算，四种选法的行列式都严格小于零。准备姿势下 344 对包络的间隔均超过 0.297 米。</p>
            <h2>从局部推广到整个姿态空间</h2>
            <p>三个矩形各固定长度 h，另一个边长可正可负。在零宽度处，复合转角对宽度的导数为 hF 加高阶项。h 足够小且为正时导数可逆，因此能覆盖单位旋转的一个邻域。</p>
            <p>沿同一轴把目标角分成足够小的等份。每圈复位停稳，重复便能累积到目标。放慢动作可降低所需速度和力矩。</p>""",
            """<h2>同一 44.74° 目标，指定做 15 圈</h2>"""
            + table(["活动部位", "10⁴ det F", "用时 s", "正功 MJ", "保持 kN·m"], values, cls="matrix")
            + f"""<p class="minor">末列为保持轴的最大实测力矩。F 的列按俯仰与外展、外展与屈伸、屈伸与俯仰排列。</p>
            <h2>数值验证与时间代价</h2>
            <p>68 组动作以每圈 800 步和 1,600 步验收，均零耗剂停稳。细步长断控 2 秒最大角差 {worst:.2e}°。</p>
            <p>全身配合达到同一目标，要求复位用时 6.93 秒，允许屈肢停稳用时 2.37 秒。</p>""",
            "1fr 1.04fr",
        )
        + band("这里证明理想机构存在可行路径。单肢试验采用指定回环数，耗时与耗能只代表实际找到的动作。"),
        "mobility/access.json　·　mobility/proof.md　·　limb/summary.csv　·　ambac/access.py",
    )
    omni_report(shots)
    sheet(
        "23　/　复现与资料",
        "从一条动作指令复现实验",
        "完整项目中同时保存了关节曲线、喷口指令、原始轨迹与验证结果。回放为降采样数据，计算请读取相应 CSV、JSON 和 NPZ。",
        columns(
            """<h2>打开实验室</h2>
          <p>离线打开 results/origin/index.html 即可查看预计算结果。若需自定目标，在项目根目录配置好 Python 环境，执行下面的命令。</p>
          <pre>./start.sh --lab</pre>
          <h2>重新积分三轴转向与中途改向</h2>
          <pre>source .venv/bin/activate
export OPENBLAS_NUM_THREADS=1
python -m ambac.origin_replay --workers 8
python -m ambac.retarget_audit --replay --workers 8</pre>
          <h2>重新积分飞行与减重过程</h2>
          <pre>python -m ambac.course --replay --verify --workers 8
python -m ambac.tank --workers 7
python -m ambac.omni --pose rapid --offset 0 -.2 0</pre>""",
            """<h2>尺寸和出力从何而来</h2>
          <p>18 米级尺寸、背包和腿部的相对布置参考<a href="https://manual.bandai-hobby.net/pdf/89.pdf#page=1">公开机设说明</a>、<a href="https://bandaihobbysite.cn/index/index/detail/id/2401">装备差异</a>与<a href="https://manual.bandai-hobby.net/pdf/623.pdf#page=11">三视比例图</a>。关节行程独立设定。模型采用机体 +X 向前、+Y 向左、+Z 向上。</p>
          <p>43.4 吨轻载和 60 吨满载，以及 1.38 MW 与总推力，仅借用<a href="https://manual.bandai-hobby.net/pdf/221.pdf#page=2">初代对照数据</a>的量级。<a href="https://gundamunofficial.com/archive/specscomparison.html">喷口分配资料</a>用于选取量级。足底布置、力矩、比冲、外载质量和驱动惯量均为试验假设。</p>
          <h2>自由漂浮机械臂</h2>
          <p><a href="https://www.robotic.dlr.de/fileadmin/robotic/lampo/ets7-tokyo.pdf#page=7">DLR 关于 ETS-VII 的研究</a>可供对照自由漂浮基座和关节运动的耦合。报告中的动作和测量值均由本项目独立计算。</p>""",
            "1.06fr 1fr",
        ),
        "README.md　·　ambac/origin.py　·　ambac/soles.py　·　scripts/origin_pdf.py",
    )
    css = (BASE / "scripts/flight_report.css").read_text()
    return (
        '<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>AMBAC · 零重力下的转向、改向与推进</title><style>'
        + css
        + "</style><body>"
        + "".join(PAPERS).replace("　/　NN", "　/　" + str(len(PAPERS)))
        + "</body></html>"
    )


def main():
    opt = argparse.ArgumentParser(description=__doc__)
    opt.add_argument("--cache", type=Path, help="reuse or store renders in this JSON file")
    args = opt.parse_args()
    with sync_playwright() as p:
        browser = p.chromium.launch(
            channel="chrome", args=["--no-sandbox", "--enable-unsafe-swiftshader"]
        )
        if args.cache and args.cache.is_file():
            shots = json.loads(args.cache.read_text())
        else:
            shots = pictures(browser)
            if args.cache:
                args.cache.write_text(json.dumps(shots))
        filename = DEST / "report.html"
        filename.write_text(attach(plot_report(shots)))
        proof = browser.new_page(viewport={"width": 1320, "height": 930})
        proof.goto(filename.as_uri())
        proof.emulate_media(media="print")
        proof.evaluate("document.fonts.ready")
        measured = proof.evaluate("""()=>Array.from(document.querySelectorAll('article'),s=>{
            const a=s.querySelector('.main').getBoundingClientRect();
            const b=s.querySelector('footer').getBoundingClientRect();
            return [Math.round(b.top-a.bottom),s.scrollWidth-s.clientWidth];
        })""")
        print("Clearance from footer in px:", measured)
        if any(x < 4 or y > 1 for x, y in measured):
            raise ValueError("Content extends past page area")
        proof.pdf(
            path=DEST / "AMBAC-flight.pdf",
            print_background=True,
            prefer_css_page_size=True,
            tagged=True,
            outline=True,
        )
        browser.close()


if __name__ == "__main__":
    main()
