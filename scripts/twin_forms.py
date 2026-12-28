"""Self-contained report chapters for the three six-axis MuJoCo experiments.

The illustrations are orthographic projections of the simulation boxes and
actual attachment points. The same pages also form the short standalone PDF.
"""

import json
from itertools import product

import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

NAMES = {"ball": "铁球", "zeong": "吉翁号", "oggo": "食人魔"}
SPECS = "https://www.gundamunofficial.com/mslibrary/universalcentury.html"
BAND = "https://manual.bandai-hobby.net/pdf/"
VIEWS = {
    "front": np.array([[0, 1, 0], [0, 0, -1]]),
    "plan": np.array([[0, -1, 0], [-1, 0, 0]]),
    "side": np.array([[1, 0, 0], [0, 0, -1]]),
}
CORNERS = np.array(list(product((-0.5, 0.5), repeat=3)))


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def pose(rig, angles, root):
    """Forward kinematics in SI. Omit the massless visual bearing shapes."""
    tree = {"hull": (np.zeros(3), root)}
    for j, angle in zip(rig["joints"], angles, strict=True):
        p, rot = tree[j["parent"]]
        local = Rotation.from_rotvec(angle * np.asarray(j["axis"])).as_matrix()
        tree[j["link"]] = (p + rot @ j["origin"], rot @ local)
    shapes = []
    total = np.zeros(3)
    mass = 0.0
    for link, data in rig["links"].items():
        p, rot = tree[link]
        total += data["mass"] * (p + rot @ data["com"])
        mass += data["mass"]
        for box in data["boxes"]:
            points = (CORNERS * box["size"] + box["center"]) @ rot.T + p
            shapes.append((link, points))
    ports = []
    for port in rig["ports"]:
        if port["group"] == "main":
            p, rot = tree[port["link"]]
            ports.append((p + rot @ port["pos"], port["limit"]))
    if abs(rig["spec"]["gross_kg"] - mass) > 1.0e-4:
        raise ValueError("Mismatch in drawing mass")
    return shapes, ports, total / mass


def caption(x, y, text, *, size=12, color="#365464", anchor="start", bold=False):
    weight = 700 if bold else 400
    return f'<text x="{x:.1f}" y="{y:.1f}" text-anchor="{anchor}" font-weight="{weight}" font-size="{size}" fill="{color}">{text}</text>'


def hull(rig, view, x, width, *, qpos=None, scale=None):
    """Plot projected convex outlines. Draw the farthest boxes first."""
    if qpos is None:
        angles, root = np.deg2rad(rig["reference_pose_deg"]), np.eye(3)
    else:
        angles = qpos[7:]
        root = Rotation.from_quat(qpos[3:7], scalar_first=True).as_matrix()
    shapes, ports, com = pose(rig, angles, root)
    proj = VIEWS[view]
    depth = np.cross(proj[1], proj[0])
    shapes.sort(key=lambda item: item[1].mean(0) @ depth)
    bounds = np.vstack([a for _, a in shapes] + [p for p, _ in ports]) @ proj.T
    center = 0.5 * (bounds.min(0) + bounds.max(0))
    if scale is None:
        scale = min((width - 38) / np.ptp(bounds[:, 0]), 145 / np.ptp(bounds[:, 1]))

    def project(p):
        return (p @ proj.T - center) * scale + np.array([x + width / 2, 113.0])

    svg = ""
    joints = {x["link"]: x for x in rig["joints"]}
    first = "drum_" if rig["key"] == "oggo" else "pitch_bearing_"
    for side in ("l", "r"):
        j = np.asarray(joints[first + side]["origin"])
        a, b = project(root @ j)
        u, v = project(np.zeros(3))
        svg += f'<path d="M{u:.1f},{v:.1f}L{a:.1f},{b:.1f}" stroke="#6d8692" stroke-dasharray="2 2" stroke-width="1.6"/>'
    for label, corners in shapes:
        xy = project(corners)
        outline = xy[ConvexHull(xy).vertices]
        pts = " ".join(f"{a:.2f},{b:.2f}" for a, b in outline)
        if label.startswith("drum"):
            fill, line = "#fdd6a8", "#ad5b23"
        elif label.startswith("fore"):
            fill, line = "#58b1ae", "#146875"
        elif label.startswith("upper"):
            fill, line = "#afe1d5", "#146875"
        else:
            fill, line = "#d1e2eb", "#54798d"
        svg += f'<polygon points="{pts}" stroke="{line}" stroke-width="1.2" fill="{fill}"/>'
    max_force = max(f for _, f in ports)
    for p, force in ports:
        u, v = project(p)
        radius = 7.1 * np.sqrt(force / max_force)
        svg += f'<circle cx="{u:.2f}" cy="{v:.2f}" r="{radius:.2f}" fill="#cf6425" stroke="#fff" stroke-width="1.2"/>'
    a, b = project(com)
    svg += f'<g transform="translate({a:.2f} {b:.2f})"><circle r="5" fill="white" stroke="#102f42" stroke-width="1.7"/><path d="M-8,0H8M0,-8V8" stroke="#102f42" stroke-width="1.6"/></g>'
    if view == "side":
        # The two full-flow main positions coincide in the side projection.
        # At the gate the force and velocity point in the -X direction.
        end = a - 57
        svg += f'<path d="M{a - 9:.1f},{b:.1f}H{end:.1f}m9,-5l-9,5l9,5" fill="none" stroke="#ac481d" stroke-width="2.6"/>'
        face = root[:, 0] @ proj.T
        svg += f'<g transform="translate({a:.2f} {b:.2f}) rotate({np.rad2deg(np.arctan2(face[1], face[0])):.2f})"><path d="M9,0H45m-7,-4l7,4l-7,4" fill="none" stroke="#5b489c" stroke-width="2.3"/></g>'
    return svg


def chart(rig, field):
    name = NAMES[rig["key"]]
    s = [
        f'<svg role="img" aria-label="{name}准备姿势、主喷口布置及六向平移加速度" viewBox="0 0 688 213">',
        '<path fill="#f2f7f9" d="M0,0H688V213H0Z"/><path stroke="#d7e4ea" d="M220,12V201 M439,12V201"/>',
        caption(12, 21, "正视  /  上方为头顶", bold=True),
        caption(232, 21, "俯视  /  上方为正前方", bold=True),
        caption(451, 21, "定向加速度  /  m/s²", bold=True),
        hull(rig, "front", 0, 220),
        hull(rig, "plan", 220, 219),
    ]
    for i, (key, label) in enumerate(
        zip(("forward", "back", "left", "right", "up", "down"), "前后左右上下", strict=True)
    ):
        val = field["tests"][key]["a"]
        y = 39 + i * 27
        s += [
            caption(453, y + 11, label),
            f'<rect x="480" y="{y}" width="140" height="11" fill="#dfe9ed"/>',
            f'<rect x="480" y="{y}" width="{140 * val / 10:.2f}" height="11" fill="#087889"/>',
            caption(671, y + 11, f"{val:.3f}", anchor="end", bold=True),
        ]
    s += [
        "</svg>",
        '<p class="capt">两图分别缩放。青色为臂，橙点为主喷，十字为质心。图中省略姿控喷口。满格 10 m/s²。</p>',
    ]
    return "".join(s)


def gate_chart(rig, folder, rows):
    s = [
        '<svg role="img" aria-label="食人魔在后退 60 米时的三种机身与转鼓角度" viewBox="0 0 688 223">',
        '<path fill="#f2f7f9" d="M0,0H688V223H0Z"/><path stroke="#d7e4ea" d="M229,10V213 M459,10V213"/>',
    ]
    for i, angle in enumerate((0, 90, 150)):
        key = f"oggo_{angle:03}"
        row = rows[key]
        with np.load(folder / (key + ".npz")) as z:
            t = row["stages"][1]["t_s"]
            sample = z["qpos"][np.argmin(abs(z["t"] - t))]
        x = i * 229.3
        s.append(caption(x + 114, 22, f"两鼓同转 {angle}°", anchor="middle", size=13, bold=True))
        s.append(hull(rig, "side", x, 229.3, qpos=sample, scale=12))
        s.append(caption(x + 114, 211, f"机身后仰 {row['tilt_deg']:.2f}°", anchor="middle", size=13))
    return "".join(s) + "</svg>"


DETAIL = {
    "ball": (
        "RB-79 铁球",
        "铁球的六个主喷口向下排气，最容易沿机体上方加速。两条机械臂能做小角度修正。大角度偏航需要反复回环，时间成本很快超过喷口转向。",
        f'<a href="{BAND}424.pdf#page=1">万代标准型资料</a>给出标称高度 12.8 m。模型把顶部载荷和伸直的双臂计入全高，球舱用边长 7 m 的盒体代替。<a href="{BAND}541.pdf#page=2">过渡型示意图</a>另有斜置背喷。',
        "每臂占整机 3.5%，由俯仰、外展、屈肘驱动。两只后喷各分主推的 20%，四只腹喷各分 15%。准备姿势下前臂挡住两只姿控喷口，分配器将其关闭。",
        (("ready", "准备姿势"), ("extend", "双臂伸直"), ("fold", "屈肘前收"), ("cant", "后喷前倾 27°")),
        "伸臂后正上方加速度提高，最弱方向几乎不变。改变后喷的安装角可以增强正前方推力。这里的 27° 是独立安装方案，另允许喷口在该轴附近偏转。",
        "能否无耗剂转身，还要看需要多久",
        "偏航 90° 需要连续做 90 个闭合回环。若只需校正 1°，26 个方向都能用单次摆臂停稳。高频小修正比限时大角度掉头更适合这两条轻臂。",
    ),
    "zeong": (
        "MSN-02 吉翁号",
        "两条重臂给了吉翁号很强的偏航能力。裙底喷口负责平移，收臂会改变质心与推力线的位置。把喷口全部固定为平行轴时，差动推力无法提供绕主推轴的力矩。",
        f'<a href="{BAND}222.pdf#page=2">万代规格表</a>给出全高 17.3 m。按<a href="{BAND}517.pdf#page=10">万代裙底布置图</a>，前方两只大喷口与后缘五只小喷口合成七条推力线。图中前后位置可供参考。',
        "模型把两条臂各设为整机质量的 10.5%，每侧肩部两轴、肘部一轴。两只大喷各分主推的 32%，五只小喷各分 7.2%。不模拟手臂分离与有线运动。",
        (
            ("ready", "准备姿势"),
            ("extend", "双臂伸直"),
            ("fold", "屈肘前收"),
            ("lighter_arms", "双臂质量减半"),
        ),
        "收臂后正上方推力变化很小。真正沿后方全推时，质心前移使所需的后仰角从 90.96° 增至 92.84°。双臂质量减半时，将减下的质量补回主体。",
        "重臂能换取转角，也需要输入机械功",
        "纯关节偏航 90° 用时在三种无腿机体中最短，代价是约 74 MJ 正功。若必须在 8 秒内完成组合转向，允许摆臂能省剂，是否合算取决于供能与推进剂的相对成本。",
    ),
    "oggo": (
        "MP-02A 食人魔机动舱",
        "食人魔的机械臂和主喷装在同一对转鼓上。两鼓同转可以改变强推力的方向，两鼓反转可以产生滚转力偶。转鼓本身有质量，转动时舱体会受到反作用。",
        '<a href="https://bandai-a.akamaihd.net/bc/img/model/b/1000091948_10.jpg">万代 EX MODEL 35 包装</a>给出长、宽、高 11.6、14.7、7.8 m。早期对照将直臂状态放进这组尺寸，五机标定组另分收拢与展开。',
        "每鼓占整机 16.5%，另带 5% 的机械臂。两鼓可独立转到 ±180°，限速 60°/s。各分一半主推，喷管还能相对鼓架偏转。左右独立驱动和两级偏转均为假设。",
        (("ready", "转鼓中立"), ("diagonal", "同向 45°"), ("up", "同向 90°"), ("split", "反向 ±45°")),
        "同转 90° 会把最强方向从前方移到上方。同转 45° 时两股主推仍大致平行，沿斜向很强。反转 ±45° 后要平衡滚转力矩，零力矩平移的峰值降到约 0.96 m/s²。",
        "机身转动和推力转向可以分工",
        "若任务还要求转鼓复位，靠中立姿势完成 90° 滚转约需 7.28 s。先反向转到 ±90° 的方案约需 12.16 s。把转鼓准备和回收时间计入后，瞬时力矩的优势可能消失。",
    ),
}


def chapters(out, table, lineplot):
    root = out / "mobility"
    pods = root / "morphologies"
    fields = {r["id"]: r for path in (root, pods) for r in read(path / "envelopes.json")["cases"]}
    turns = read(pods / "turns/summary.json")
    large = read(pods / "turns/large/summary.json")
    hybrid = read(pods / "hybrid/summary.json")
    circles = {r["id"]: r for r in read(root / "circles.json") if r["step_s"] == 0.01}
    departures = read(pods / "departures/summary.json")
    cases = departures["cases"]
    rigs = {k: read(pods / k / "rig.json") for k in NAMES}
    pages = []
    for k, (name, lead, source, model, poses, trade, title, note) in DETAIL.items():
        rig = rigs[k]
        spec = rig["spec"]
        ready = fields[f"{k}_ready_500"]
        rows = []
        for pose_name, label in poses:
            a = fields[f"{k}_{pose_name}_500"]
            rows.append(
                [
                    label,
                    *[f"{a['tests'][key]['a']:.3f}" for key in ("forward", "left", "up")],
                    *[f"{a[key]:.3f}" for key in ("min_m_s2", "median_m_s2", "max_m_s2")],
                ]
            )
        turn_rows = []
        for target, label in ((30, "三轴组合 30°"), (90, "偏航 90°")):
            sample = {
                r["mode"]: r
                for r in large
                if r["key"] == k and r["resolution"] == 6 and r["goal_deg"] == target
            }
            a, b = sample["ambac"], sample["rcs"]
            turn_rows.append(
                [
                    label,
                    a["count"],
                    f"{a['total_s']:.2f}",
                    f"{a['work_kJ']:,.1f}",
                    f"{b['total_s']:.2f}",
                    f"{b['fuel_kg']:.2f}",
                ]
            )
        pages.append(
            (
                k,
                name,
                f"""
        <h2>{name}</h2>
        <p class="lead">{lead}</p>
        {chart(rig, ready)}
        <p><b>六轴对照</b>　{source} 全备质量 {spec["gross_kg"] / 1000:.1f} t，额定总推力按 {spec["thrust_kgf"]:,.0f} kgf 换算为 {spec["thrust_kgf"] * 0.00980665:,.2f} kN。</p>
        <p><b>仿真假设</b>　{model}</p>
        <h3>保持机身朝向时，能向哪里加速</h3>
        {table(["构型", "正前", "向左", "向上", "全向下限", "球面中位", "峰值"], rows, [0])}
        <p class="capt">加速度单位为 m/s²。主喷可预偏转 0.5 秒，姿控占总推力的 10%。每一方向都要求侧向合力与合力矩为零。</p>
        <p>{trade}</p>
        <h3>{title}</h3>
        {table(["目标", "回环次数", "纯关节 s", "正功 kJ", "锁臂喷口 s", "耗剂 kg"], turn_rows)}
        <p class="capt">大角度纯关节组完成后全部关节复位，耗剂为零。组合轴为单位化的 (−1, 1, 1)。锁臂组只用喷口，以 220 s 比冲折算耗剂。</p>
        <div class="note">{note}</div>
        """,
            )
        )
    comparison = []
    angular = []
    gains = []
    for k, name in (("rx78", "RX-78-02"), ("zaku", "红扎古 II"), ("kit", "足底改装"), *NAMES.items()):
        key = k + "_ready_500"
        f = fields[key]
        match = fields[k + "_matched_500"] if k in NAMES else f
        comparison.append(
            [
                name,
                "10.00%" if k in NAMES else "4.11%",
                f"{f['min_m_s2']:.3f}",
                f"{match['min_m_s2']:.3f}",
                f"{match['max_m_s2']:.3f}",
                f"{circles[key]['radius_m']:.2f}",
            ]
        )
        if k not in turns:
            continue
        d = turns[k]
        angular.append(
            [
                name,
                *[f"{r:.2f}" for r in d["axes_deg_s"]],
                f"{d['ambac']['median_time_s']:.2f}",
                f"{d['open_2deg_pass']}/26",
            ]
        )
        if k in hybrid:
            c = hybrid[k]
            gains.append(
                [
                    name,
                    *[f"{c[a]['fuel_kg']:.2f}" for a in ("locked", "elbows_fixed", "fuel")],
                    f"{100 * (1 - c['fuel']['fuel_kg'] / c['locked']['fuel_kg']):.1f}%",
                    f"{c['fuel']['work_kJ']:.1f}",
                ]
            )
    pages.append(
        (
            "balance",
            "三种无腿机体与人形机",
            f"""
      <h2>姿控供给和机械臂分别贡献了什么</h2>
      <p class="lead">三台无腿机体使用六轴简化模型，每台另设 24 只小喷口。两台人形机与改装型使用同一副 18 m、60 t、20 轴刚体。先统一姿控份额比较平移，再把喷口全部关闭比较转身。</p>
      <h3>固定机身和四肢，先看最弱的平移方向</h3>
      {table(["机体", "原姿控份额", "原下限", "同份额下限", "同份额峰值", "原配置半径 m"], comparison)}
      <p class="capt">加速度单位为 m/s²。每台都取准备姿势。维持总推力，将姿控供给统一为 24 / 584 ≈ 4.11%，余量全部归主推。半径列来自未改供给的独立 3 m/s 匀速整圈仿真，保持机身朝向。</p>
      <p>原配置的铁球能在约 15 m 半径内绕圈。把姿控份额调低后，它的全向下限由 0.544 降到 0.223 m/s²，低于红扎古的 0.240 m/s²。只比较原配置会高估结构本身的优势。</p>
      <h3>零角动量下的轴向转速与实际停稳</h3>
      {table(["机体", "滚转 °/s", "俯仰 °/s", "偏航 °/s", "转 1° 中位 s", "单次转 2°"], angular)}
      <p class="capt">前三列是准备姿势下受关节限速约束的瞬时上界。后两列从静止起步，沿 26 条有向轴分别试转，允许关节停在新姿势。改用闭合回环，三台无腿机体均通过全部 26 个 2° 目标。</p>
      <p>相同的六个活动轴，吉翁号偏航最强，食人魔俯仰最强。前者利用两条远离中心的重臂，后者能围绕横轴转动两只带臂鼓架。所有数字都依赖假定的分段惯量、关节限速与出力。</p>
      <h3>同样用 8 秒完成三轴组合转向 30°</h3>
      {table(["机体", "锁臂 kg", "只锁肘 kg", "全关节 kg", "省剂比例", "全关节正功 kJ"], gains)}
      <p class="capt">各比较 41 个候选，按耗剂最少选取。动作 6 s，修正 2 s，另断控 2 s 检查。省剂比例相对于锁臂。允许摆臂组均恢复初始关节角。全程零重力，固定质量，忽略关节维持力矩的电损耗。</p>
      <div class="note">吉翁号解锁肘部后多省约 7.27 kg，全部关节正功却升至约 931 kJ。若按时间、耗剂和正功的综合代价选择，吉翁号和食人魔会保持锁臂，铁球只需轻微摆动。</div>
    """,
        )
    )
    human = read(out / "operations/layouts/summary.json")["cases"]
    variants = {
        "rx_gate": "RX-78-02",
        "zaku_gate": "红扎古 II",
        "kit_gate": "足底改装",
        "ball_ready": "铁球",
        "zeong_ready": "吉翁号",
        "oggo_090": "食人魔 / 90°",
    }
    rows = []
    for key, label in variants.items():
        row = human[key] if key in human else cases[key]
        c = row["exit_course"]
        if not row["passed"] or max(row["gate_position_error_m"], row["gate_speed_error_m_s"]) > 1.0e-5:
            raise ArithmeticError("Unmatched departure " + key)
        rows.append(
            [
                label,
                f"{row['tilt_deg']:.2f}°",
                f"{c['final_speed_m_s']:.2f}",
                f"{c['min_radius_m']:.1f}",
                f"{row['fuel_kg']:,.1f}",
                f"{100 * row['fuel_kg'] / row.get('mass_kg', 60000):.2f}%",
                f"{row['work_kJ']:.1f}",
            ]
        )
    series = []
    for key in ["ball_ready", "zeong_ready", "oggo_090", "rx_gate"]:
        folder = out / "operations/layouts" if key in human else pods / "departures"
        with np.load(folder / (key + ".npz")) as z:
            keep = np.flatnonzero(z["t"] <= 25.200001)[::8]
            if z["t"][keep[-1]] < 25.1999:
                keep = np.append(keep, np.argmin(abs(z["t"] - 25.2)))
            series.append((variants[key], z["t"][keep], np.linalg.norm(z["velocity"][keep], axis=1)))
    speed_error = max(
        abs(
            a["exit_course"]["final_speed_m_s"]
            - departures["half_step"][k]["exit_course"]["final_speed_m_s"]
        )
        for k, a in cases.items()
    )
    burn_error = max(abs(a["fuel_kg"] - departures["half_step"][k]["fuel_kg"]) for k, a in cases.items())
    if max(speed_error, burn_error) >= 0.00001:
        raise ArithmeticError("Review departure convergence before publishing")
    pages.append(
        (
            "departure",
            "六种布局的同距转向",
            f"""
      <h2>后撤 60 米再转向，谁能更快离场</h2>
      <p class="lead">从静止开始，11.2 秒时各机体必须同时到达原后方 60 米，速度为正后方 24 m/s，横向位移和速度均为零。接着用 12 秒滚转半圈并改变航向，最后让大喷口持续满推 2 秒。</p>
      {lineplot("速率 m/s　横轴为秒", series, [0, 4, 8, 11.2, 15, 19, 23.2, 25.2], [0, 25, 50, 75, 100, 125], h=163)}
      <p class="capt">初始朝向 +X。出口速度从 −X 向 −Y 偏 30°，再上仰 15°，与原后方相差 33.23°。所有方案采用相同的转弯时间和 46° 的额外推力摆角指令。23.2 秒结束滚转，25.2 秒关机。</p>
      <h3>比较同一关机时刻的状态与累计成本</h3>
      {table(["机体", "后仰", "末速 m/s", "最小 R / m", "耗剂 kg", "占整机", "正功 kJ"], rows, [3, 4, 5])}
      <p class="capt">最小 R 取转向段内速度与法向加速度算出的曲率半径。每 40 ms 重新分配推力。占整机一列为等效耗剂除以初始质量，未模拟燃料耗尽和储箱位置变化。食人魔这一行取双鼓同转 90°。</p>
      <p>铁球的出口速率最高，转弯半径也最大。相同的转向点并没有限定中间每个时刻的速度。偏向高速离场的时序，与低速保持机身朝向绕圈的任务要分开看。</p>
      <h3>双臂在强推阶段能帮多少忙</h3>
      {table(["构型", "后仰角", "末速 m/s", "耗剂 kg", "正功 kJ"], [[NAMES[a["key"]] + suffix, f"{a['tilt_deg']:.2f}°", f"{a['exit_course']['final_speed_m_s']:.3f}", f"{a['fuel_kg']:,.1f}", f"{a['work_kJ']:.2f}"] for key, suffix in (("ball_fold", "收臂"), ("zeong_fold", "收臂")) for a in [cases[key]]])}
      <p>两台机体各从准备姿势出发，把双肩俯仰多转 22°、双肘多弯 34°。铁球仅多得约 0.03 m/s，吉翁号多得约 0.15 m/s，两者都增加了耗剂和做功。锁臂保持力矩在此不计电耗。</p>
      <div class="note">各自保留原有总推力与姿控份额，故表中差异同时包含质量、布局和控制选择。11 组无腿机体方案均以 100 Hz 和 200 Hz 正向复算，两档末速差低于 0.00001 m/s，耗剂差低于 0.00001 kg。所有机体关机后继续漂浮 2 秒，姿态和关节应保持静止。</div>
    """,
        )
    )
    sweep = [r for r in cases.values() if r["key"] == "oggo"]
    rows = [
        [
            f"{r['drum_deg']}°",
            f"{r['tilt_deg']:.2f}°",
            len(r["blocked"]),
            f"{r['exit_course']['final_speed_m_s']:.2f}",
            f"{r['fuel_kg']:,.1f}",
            f"{r['work_kJ']:.1f}",
            f"{100 * r['reserve']:.1f}%",
        ]
        for r in sweep
    ]
    a, b = cases["oggo_000"], cases["oggo_150"]
    pages.append(
        (
            "drums",
            "食人魔的后撤动作",
            f"""
      <h2>让转鼓代替机身完成大部分后仰</h2>
      <p class="lead">在食人魔上，主喷管会随鼓架一起转。保持 60 米处的速度、后续转弯、关机时刻相同，让左右转鼓先朝同一方向转动，就能控制后撤时舱体朝向原目标的程度。</p>
      {gate_chart(rigs["oggo"], pods / "departures", cases)}
      <p class="capt">11.2 秒的侧视投影，初始正前方朝右。紫箭头指舱体正前，橙箭头指满推配平后可用的反力方向。图中两侧的鼓架和机械臂重叠。质心为十字标记。转鼓中立时两个箭头几乎同向。</p>
      <h3>更少的机身俯仰，需要多少关节行程</h3>
      {table(["转鼓角", "机身后仰", "禁用喷口", "末速 m/s", "耗剂 kg", "正功 kJ", "行程余量"], rows, [5])}
      <p class="capt">从中立姿势出发，前 10 秒逐渐调节机身和鼓架。禁用数来自摆动途中可能被部件遮挡的小喷口，整次飞行将它们关闭。余量取所有关节离最近限位的最小距离，按各自行程归一化。</p>
      <p>两侧转鼓各转 150° 时，机身在后撤阶段只需仰起 30.78°。相较中立方案，末速低 {a["exit_course"]["final_speed_m_s"] - b["exit_course"]["final_speed_m_s"]:.2f} m/s，少用 {a["fuel_kg"] - b["fuel_kg"]:.1f} kg 等效推进剂，多做 {b["work_kJ"] - a["work_kJ"]:.1f} kJ 正功。此前提下机身正前方向更接近原朝向，未计算传感器视场与目标遮挡。</p>
      <h3>机身转向时怎样调节主喷</h3>
      <p>先把两股满推合力的作用线对准即时质心。进入转弯段后，控制器从逆动力学求需要的三轴力矩。两喷管同向微调分担俯仰，反向微调借助 11.3 m 横向间距产生滚转力偶，剩余力矩由各阀分配。末段恢复平行满推，推力与速度同向。</p>
      <div class="note">150° 方案在七个样本中耗剂最低。继续转到 160°，机身只需后仰 20.78°，但余量降到约 5.6%。这些方案允许关机时保留转鼓姿势。若要求立刻反向翻转或回到中立，还要单独核算回收时间和做功。</div>
    """,
        )
    )
    if __package__:
        from .twin_spec_pages import mounts
    else:
        from twin_spec_pages import mounts
    pages.append(mounts(out, table))
    return pages
