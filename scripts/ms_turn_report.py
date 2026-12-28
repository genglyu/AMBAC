"""Rebuild the Chinese rendezvous report from saved trajectories and mesh tests."""

import numpy as np
from ms_print import print_supplement
from ms_report import (
    BASE,
    BLUE,
    GOLD,
    GRID,
    INK,
    PINE,
    ROSE,
    RUST,
    box,
    chart,
    pair,
    photo,
    pick,
    place,
    read,
    table,
)
from scipy.spatial.transform import Rotation

PAGES = []
P = BASE / "turn"
RUN = pick("turn/summary", "id")
R = read("turn/turn/result")
T = R["tracking"]
C = R["cables"]
E = T["events"]
STRESS = read("turn/stress/summary")
FLEX = read("turn/flex/summary")
LOADS = read("gear/summary")
MASS = read("gear/mass/summary")
TURN = {
    "turn": "基准",
    "economy": "低耗",
    "short": "短程",
    "split": "高低分离",
    "swap": "交换目标",
    "fast": "快速原案",
    "wide": "快速修订",
    "failure": "三阀失效",
    "fast_clear": "外移关机点",
}
LABEL = {
    "rx78": {"rifle": "光束步枪", "launcher": "火箭筒", "hilt": "军刀柄"},
    "zaku": {"rifle": "机枪", "launcher": "火箭筒", "axe": "热能斧"},
}
CRAFT = dict(rx78="高达", zaku="扎古")
XT = [0, 10, 20, 30, 40, 50, 60, 64]
MARK = [(19.2, "开始变向"), (32, "新航向"), (38.2, "双手关阀"), (56.36, "双侧捕获")]


def series(name):
    with np.load(P / (name + ".npz")) as f:
        return dict(f)


Z = series("turn/flight")
t = Z["t"]


def stage(section, title, lead, body, src):
    PAGES.append((section, title, lead, body, src))


def info(header, body):
    return f"<h2>{header}</h2><p>{body}</p>"


def small(body):
    return f'<p class="small">{body}</p>'


def frame(name, caption=""):
    return photo("turn_" + name, caption)


def hero(name, caption):
    keys = "".join(
        f'<span style="--c:{c}">{s}</span>'
        for c, s in [
            ("#f5f7ff", "母机"),
            ("#62dfc7", "左手"),
            ("#ffcc77", "右手"),
            ("#ff8974", "当前缆线"),
        ]
    )
    return '<div class="mainphoto">' + frame(name, caption) + '<div class="key">' + keys + "</div></div>"


def metrics(vals):
    return (
        '<div class="findings">'
        + "".join(f"<div><strong>{n}</strong><p>{s}</p></div>" for n, s in vals)
        + "</div>"
    )


def fixed(x, p=2):
    return f"{x:.{p}f}"


def vec(v, p=2):
    return "（" + "，".join(fixed(a, p).replace("-", "−") for a in v) + "）"


def norm(v):
    return np.linalg.norm(v, axis=-1)


def case(k):
    return read("turn/" + k + "/result")


def grip(r):
    return CRAFT[r["machine"]] + " · " + LABEL[r["machine"]][r["item"]]


def names(r):
    return (r["machine"], r["item"])


def triple(items):
    return '<div class="triple">' + "".join(items) + "</div>"


def cover():
    body = hero(
        "station",
        "20.20 秒，左手刚到达驻留位置。实线为已飞航迹，虚线为后续轨迹。红色只表示同一时刻的两条缆线。",
    )
    body += metrics(
        [
            (f"{T['turn_deg']:.1f}°", "母机速度方向的变化，机身朝向同时改变了 45.2°。"),
            (f"{R['duration_s']:.2f} s", "从弹出到双方机械锁合。锁合前母机仍在平移和旋转。"),
            (f"{C['clearance_m']:.2f} m", "计入线径和帧间运动之后，基准试验两缆净距的保守下界。"),
        ]
    )
    body += info(
        "结论取决于回收末段的控制",
        "吉翁号可以在持续机动中收回双手。先预测两个接口的位置和速度，再错开关阀时刻。回收中途变向时，短暂放缆能给手部留出避开母机的空间。高达与扎古的换装试验也表明，持械后需要按新惯量重算全身配平。",
    )
    body += (
        '<div class="nav">'
        + "".join(
            f'<a href="#p{n}"><b>{n:02d}</b>{s}</a>'
            for n, s in [
                (2, "三条航迹和两个转角"),
                (4, "推力、张力与能耗"),
                (5, "进销、捕获与锁合"),
                (6, "缠绕和柔性缆线"),
                (8, "方案与失败边界"),
                (10, "放出后临时改向"),
                (11, "球面航向复核"),
                (12, "短时擦流的代价"),
                (13, "收缆途中再改向"),
                (14, "左侧放、右侧收"),
                (15, "二次展开与防缠绕"),
                (16, "全向改向复核"),
                (17, "锁合后接续机动"),
                (18, "高达与扎古的装备"),
                (20, "持械受冲击后恢复"),
                (21, "复算与适用范围"),
            ]
        )
        + "</div>"
    )
    stage(
        "03　机动回收与手持载荷",
        "双手放出后，母机还能怎样机动？",
        "自由基座仿真研究　／　吉翁号有线手部　·　RX-78-2 与 MS-06 装备配平",
        body,
        "AMBAC    /    THIRD STUDY      •      ZERO GRAVITY",
    )


def map_view():
    paths = [Z[k][:, :3] - Z["com"][0] for k in ("com", "pod_l", "pod_r")]

    # Different horizontal and vertical scales. Positive body y points left
    # at release, while the chart keeps its inertial orientation throughout.
    def uv(x, y):
        return 251 - 7 * y, 234 - 5.1 * x

    def line(p, q, color, style=""):
        a, b = uv(*p)
        c, d = uv(*q)
        return f'<path d="M{a:.2f},{b:.2f}L{c:.2f},{d:.2f}" stroke="{color}" {style}/>'

    def text(x, y, v, color=INK, anchor="middle"):
        return f'<text x="{x:.1f}" y="{y:.1f}" text-anchor="{anchor}" style="fill:{color}">{v}</text>'

    def tag(x, y, r, c):
        return f'<circle cx="{x:.1f}" cy="{y:.1f}" r="{r}" fill="{c}" stroke="#fff" stroke-width="1"/>'

    s = []
    for y in range(-40, 31, 10):
        s.extend((line((-2, y), (44, y), GRID), text(uv(0, y)[0], 260, y)))
    for x in range(0, 41, 10):
        s.extend((line((x, 30), (x, -40), GRID), text(25, uv(x, 0)[1] + 4, x)))
    s.extend([text(20, 14, "X / m"), text(562, 260, "Y / m")])
    for j, (key, color, label) in enumerate(
        zip(paths, [INK, PINE, RUST], ["母机质心", "左手质心", "右手质心"], strict=True)
    ):
        pts = " ".join("%.2f,%.2f" % uv(*p[:2]) for p in key[::5])
        s.append(
            f'<polyline points="{pts}" stroke="{color}" stroke-width="2.2" fill="none" stroke-linejoin="round"/>'
        )
        s.extend([tag(573, 41 + j * 24, 4, color), text(586, 46 + j * 24, label, color, "start")])
        for x in [0, 20.2, 32, 62.68]:
            i = np.argmin(abs(t - x))
            s.append(tag(*uv(*key[i, :2]), 3.6, color))
    for x, name, dx, dy in [
        (0, "放出", -32, -2),
        (20.2, "20.2 s", 32, 10),
        (32, "32 s", -26, -10),
        (62.68, "锁合", -29, 2),
    ]:
        i = np.argmin(abs(t - x))
        a, b = uv(*paths[0][i, :2])
        s.append(text(a + dx, b + dy, name))
    s.extend(
        [text(569, 164, "圆点为同时刻", INK, "start"), text(569, 182, "的三处质心。", INK, "start")]
    )
    return (
        '<figure class="schematic"><svg viewBox="0 0 674 270">'
        + "".join(s)
        + "</svg><figcaption>图 1　惯性系俯视投影。母机初始质心为原点。两轴刻度不同，角度从三维速度向量计算。</figcaption></figure>"
    )


def motion():
    body = map_view()
    body += table(
        ["时刻 / s", "事件", "速度分量 / (m/s)", "速率", "转角 / °", "角速率 / (°/s)"],
        [
            [
                fixed(e["t_s"]),
                label,
                vec(e["velocity_m_s"]),
                fixed(e["speed_m_s"], 3),
                fixed(e["attitude_deg"]),
                fixed(e["spin_deg_s"], 3),
            ]
            for e, label in [
                (E[k], n)
                for k, n in (
                    ("turn", "第一航向"),
                    ("second", "第二航向"),
                    ("l_capture", "左侧捕获"),
                    ("r_capture", "右侧捕获"),
                    ("stop", "机械锁合"),
                )
            ]
        ],
        "compact",
        high=("62.68",),
    )
    body += info(
        "速度方向和姿态分开控制",
        f"19.2 秒与 32 秒的速度向量夹角为 {T['turn_deg']:.2f}°。机身从初始朝向到最终朝向的最短旋转为 {R['final_angle_deg']:.2f}°。前者由质心合力改变，后者由合力矩改变。航迹长 {T['path_m']:.2f} 米，首尾直线距离 {R['max_displacement_m']:.2f} 米。",
    )
    body += info(
        "怎样判断母机没有先停车",
        f"从第一只手开始回收起，母机速率最低为 {T['min_return_speed_m_s']:.3f} m/s，角速率最低为 {T['min_return_spin_deg_s']:.3f}°/s。回收期间机身又转过 {T['spin_during_return_deg']:.2f}°。锁合前最后 40 毫秒的平均加速度模为 {E['stop']['norm_a_m_s2']:.4f} m/s²。",
    )
    body += box(
        "坐标约定",
        "初始机身 X 向前，Y 向左，Z 向上。表中速度取未装回双手的母机质心，转角是相对于初始姿态的三维转角。",
    )
    stage(
        "01　任务与坐标",
        "改变航向和改变朝向是两项任务",
        "仿真从整体静止开始，弹出双手的冲量先使母机后坐。7.8 秒起，母机一边平移，一边绕三轴转动。",
        body,
        "turn/turn/flight.npz    •    tracking.events",
    )


def schedule():
    g = T["schedules"]
    body = pair(
        frame("follow", "基准动作，母机视角。两根缆线分别向机体左右两侧展开。"),
        frame("split", "高低分离。左手相对本侧导轨抬高 1.55 米，右手降低 1.40 米。"),
    )
    body += table(
        ["阶段", "左手", "右手", "物理约束"],
        [
            ["弹出", "0.00 s", "0.00 s", "每手 16 kN·s，母机承受反冲"],
            ["矢量推进", "6.20 s", "6.20 s", "完成退销并拉开距离后开阀"],
            ["到达驻留点", "20.20 s", "18.20 s", "在旋转的母机坐标中驻留"],
            ["开始收缆", "22.60 s", "22.20 s", "此时母机正在改变速度方向"],
            ["手部关阀", "36.60 s", "38.20 s", "只保留低张力，母机继续推进"],
            [
                "进入导向套",
                fixed(E["l_capture"]["t_s"]) + " s",
                fixed(E["r_capture"]["t_s"]) + " s",
                "满足位置、速度和姿态条件才接合",
            ],
            ["整体锁合", "62.68 s", "62.68 s", "两边残差同时达标"],
        ],
        "align compact",
    )
    body += chart(
        [
            (name, c, False, t, Z["axial_" + s])
            for name, c, s in [("左手", PINE, "l"), ("右手", RUST, "r")]
        ],
        XT,
        [0, 5, 10, 15, 20, 25],
        "s",
        "沿各自接口轴的距离 / m",
        "图 2　两条轨迹的驻留、关机和捕获时刻不同。横轴为从弹出开始的仿真时间。",
        marks=[(22.2, "开始收缆"), (38.2, "双侧滑入"), (56.36, "双侧捕获")],
        height=170,
    )
    body += info(
        "两个目标如何定义",
        f"以各自装配时的手部质心为原点，沿接口轴、向外和局部上方构造正交坐标。左手目标为 {vec([g['l']['distance'], g['l']['outboard'], g['l']['lift']], 1)} 米，右手为 {vec([g['r']['distance'], g['r']['outboard'], g['r']['lift']], 1)} 米。实测两条伸出方向夹角为 {T['hand_separation_deg']:.2f}°，驻留最大位置误差分别为 {1000 * R['hands']['l']['station_error_m']:.2f} 与 {1000 * R['hands']['r']['station_error_m']:.2f} 毫米。",
    )
    stage(
        "02　各自的飞行计划",
        "双手异向飞行，错时关机",
        "两侧手部组件各有独立的位姿、速度、四个矩形喷口和卷扬器。两侧肩臂都制动在 51°、21°、−6° 的关节姿势，接口随机身运动。",
        body,
        "turn/turn/input.json    •    turn/turn/result.json    •    turn/split",
    )


def control():
    body = chart(
        [
            ("母机速率", PINE, False, t, norm(Z["velocity"])),
            ("角速率", BLUE, True, t, np.rad2deg(norm(Z["qvel"][:, 3:6]))),
        ],
        XT,
        [0, 0.4, 0.8, 1.2, 1.6],
        "s",
        "m/s 或 °/s",
        "图 3　两条曲线采用不同物理单位。回收开始后，两项均未降至零。",
        marks=MARK,
        height=170,
    )
    body += chart(
        [
            ("左缆", PINE, False, t, Z["tension_l"] * 0.001),
            ("右缆", RUST, False, t, Z["tension_r"] * 0.001),
        ],
        XT,
        [0, 5, 10, 15, 20],
        "s",
        "张力 / kN",
        "图 4　变向时左、右张力不对称。手部关阀后维持约 20 N 的低张力，在此量程下接近零。",
        marks=MARK,
        height=170,
    )
    body += info(
        "母机需要抵消真实的拉力和力矩",
        f"每 40 毫秒，根据当前缆线方向和张力计算作用在导缆口上的合力与合力矩，并加上已接合导向套的反作用。双缆对母机质心的合力矩峰值为 {R['loads']['peak_combined_line_Nm'] / 1000:.1f} kN·m。控制器分配满足运动指令的喷口推力，各阀有独立上限，辅助阀共用供给。",
    )
    body += table(
        ["基准量", "实测值", "解读"],
        [
            [
                "母机 / 双手等效推进剂",
                f"{R['mother_fuel_kg']:.1f} / {R['hand_fuel_kg']:.1f} kg",
                "取 220 s 比冲，按总标量冲量计算",
            ],
            ["峰值张力 / 设定上限", f"{R['max_tension_N'] / 1000:.2f} / 24 kN", "只受拉，无推压"],
            ["单卷扬器峰值速度", f"{R['max_reel_m_s']:.3f} m/s", "上限 4 m/s，驱动力上限 26 kN"],
            ["单卷扬器峰值机械功率", f"{R['max_reel_W'] / 1000:.2f} kW", "含驱动和制动"],
            [
                "双卷扬正功 / 吸收功",
                f"{R['reel_input_J'] / 1000:.1f} / {R['reel_absorbed_J'] / 1000:.1f} kJ",
                "正功单计，不抵扣制动吸收量",
            ],
            ["机构正功合计", f"{R['positive_drive_J'] / 1000:.1f} kJ", "计入分离、初始放缆和导向套"],
        ],
        "compact align",
    )
    body += small(
        "裙底两前口、五后口的矢量上限分别为 3.9°、8°，胸前两口只能沿一轴偏转 15°。背后方口保持收拢并禁用。辅助喷口为假设补充，质量与惯量在每个飞行阶段固定。"
    )
    stage(
        "03　受力与代价",
        "母机怎样带着两根受力的缆线转弯",
        "双手各重约 11.02 吨，母机剩余约 209.86 吨。缆线和捕获装置的两端施加等大反向的内力，系统对外的持续作用来自喷口。",
        body,
        "turn/turn/flight.npz    •    result.json / loads, gimbal, integrals",
    )


def capture():
    body = pair(
        frame("lentry", "约 48.3 秒，左侧正在滑入。手部喷口已关闭，母机仍在旋转。"),
        frame("lcatch", "53.28 秒，左侧符合软捕获条件。右手还需约 3.08 秒才进入导向套。"),
    )
    body += info(
        "先确定未来的相遇点，再求关机时的状态",
        "以轴向余距 0.326 m 为目标，预测接口届时的世界位置、速度和旋转。按 20 N 名义拉力反向积分手部的平移与转动，得到关机时应达到的状态。实际飞行全程正向积分。到达关机点之前，控制器仍会用实测位置和速度修正推力。",
    )
    body += '<div class="math">a = a₀ + R [ r̈ + 2ω × ṙ + α × r + ω × (ω × r) ]</div>'
    body += small(
        "r 是手部质心相对母机质心的位置，在母机系表示。R 把它转入惯性系。相对速度与机身转速的叉积、角加速度项以及向心项都会改变手部所需的加速度。"
    )
    rows = []
    for label, key, scale, limit, d in [
        ("横向偏差 / mm", "radial_m", 1000, "≤ 45", 3),
        ("轴向余距 / m", "axial_m", 1, "0.25 至 0.34", 4),
        ("接近速度 / (m/s)", "closing_m_s", 1, "0 至 0.75", 4),
        ("横向速度 / (mm/s)", "tangent_m_s", 1000, "≤ 60", 3),
        ("相对转角 / °", "angle_deg", 1, "≤ 2", 4),
        ("相对角速率 / (°/s)", "spin_deg_s", 1, "≤ 1.2", 4),
        ("缆线张力 / N", "tension_N", 1, "≤ 1,500", 2),
    ]:
        rows.append(
            [label, limit, *[fixed(R["hands"][side]["arrival"][key] * scale, d) for side in "lr"]]
        )
    body += table(["进入导向套时", "接合门槛", "左手", "右手"], rows, "compact")
    body += box(
        "捕获与锁合分开判定",
        "导向套只在通过上述检查后施力。力和力偶分别限于 45 kN 与 65 kN·m，补偿母机加速时已接合手部的载荷。若取消这项补偿，双手仍会进套，但 70 秒内未达到机械锁合条件。",
    )
    stage(
        "04　预测交会",
        "为什么不能只对准眼前的接口",
        "左手关机后滑行约 16.68 秒，右手约 18.16 秒。即便母机不再主动变向，这段时间也足以让旋转中的接口离开原位置。",
        body,
        "turn/turn/result.json / hands    •    turn/passive    •    ms_rendezvous.py",
    )


def routing_map():
    swap = case("swap")
    a = np.stack([Z["tip_" + side][0] - Z["com"][0] for side in "lr"])
    targets = np.array(swap["stations_m"])
    added = np.stack([Z["end_" + k][0] - Z["pod_" + k][0, :3] for k in "lr"])
    n = np.mean([Z["end_" + k][0] - Z["tip_" + k][0] for k in "lr"], axis=0)
    n /= norm(n)
    elements = []

    def txt(x, y, value, col=INK):
        return f'<text x="{x:.2f}" y="{y:.2f}" text-anchor="middle" style="fill:{col}">{value}</text>'

    for j, plan in enumerate(swap["plans"]):
        mid = 167 + 339 * j
        b = targets[plan["order"]] + added
        elements.append(f'<rect x="{mid - 162}" y="0" width="324" height="206" fill="#f1f6f7" rx="3"/>')
        elements.append(
            txt(mid, 21, ["原指派　放出前拦截", "交换指派　允许试飞"][j], RUST if j == 0 else PINE)
        )
        elements.append(f'<path d="M{mid},30v145" stroke="#9ab1b9" stroke-dasharray="4 4"/>')
        for i, c in enumerate([PINE, BLUE]):

            def pt(p, mid=mid):
                return mid - 6 * p[1], 164 - (p - a[0]) @ n * 6

            x, y = pt(a[i])
            u, v = pt(b[i])
            elements.append(
                f'<path d="M{x},{y} L{u},{v}" stroke="{c}" stroke-width="2.8"/><circle cx="{x}" cy="{y}" r="5" fill="{c}"/><circle cx="{u}" cy="{v}" r="6.5" fill="white" stroke="{c}" stroke-width="2"/>'
            )
            elements.append(txt(x, y + 22, ["左导缆口", "右导缆口"][i], c))
            elements.append(txt(u + (-23 if u < mid else 23), v + 4, ["甲", "乙"][plan["order"][i]], c))
    return (
        '<figure class="schematic"><svg viewBox="0 0 674 208">'
        + "".join(elements)
        + "</svg><figcaption>图 5　沿平均伸出轴和机体左右轴投影。甲、乙为原定驻留点，圆圈画出相应手部缆眼。两组使用相同的两个目标。</figcaption></figure>"
    )


def routing():
    r = case("swap")
    p0, p1 = r["plans"]
    body = routing_map()
    body += info(
        "放出前先检查目标分配",
        f"若强制左手去甲、右手去乙，两条中心线相交，扣掉两侧 15 毫米半径后净距为 {1000 * p0['gap_m']:.0f} 毫米，导缆偏角 {p0['angles_deg'][0]:.2f}°。允许换手时，仅交换两手负责的目标，偏角降到 {p1['angles_deg'][0]:.2f}°。换手组还需单独验证喷流。",
    )
    body += chart(
        [
            ("左右缆眼连线的相对绕转", BLUE, False, t, Z["pair_deg"]),
            ("左导缆口偏角", PINE, False, t, Z["guide_deg_l"]),
            ("右导缆口偏角", RUST, True, t, Z["guide_deg_r"]),
        ],
        XT,
        [-2, 0, 2, 4],
        "s",
        "角度 / °",
        "图 6　以机身为参照，消除母机整体旋转。相对绕转跨过 ±180° 时会连续展开，避免漏计整圈。",
        height=148,
    )
    body += table(
        ["基准组检查", "判据", "实测"],
        [
            ["线体至中央分界面", "两侧均 ≥ 0.50 m", "≥ 6.04 m"],
            ["两线表面净距", "≥ 1.0 m", f"≥ {C['clearance_m']:.3f} m"],
            ["导缆口 / 手部缆眼偏角", "均 ≤ 20°", "3.480° / 3.485°"],
            ["两手相对绕转 / 单缆端部扭角", "各 ≤ 90°", "3.862° / 0.145°"],
            ["手部捕获前零张力时间", "记录诊断值", "左右均为 0 s"],
        ],
        "compact",
    )
    body += small(
        "每 40 毫秒检查分区、松弛和两端偏角，超限中止该次仿真。事后在两个积分网格上检查有限线段净距、绕转和机体碰撞。导缆销最初 32 毫米位于封口网格内，仅与对应销体检查时跳过。角度和净距阈值均为研究假设。"
    )
    stage(
        "05　防缠绕",
        "先分配左右任务，再检查全过程",
        "屏幕上的航迹相交可能发生在不同时间。真正需要排除的是同一时刻两根缆线靠得过近、绕过彼此或碰到机体。",
        body,
        "turn/cross    •    turn/swap    •    ms_lines.py",
    )


def flexible():
    row = series("flex/turn_24_1000")
    body = chart(
        [
            ("左缆", PINE, False, row["t"], row["bow_l"] * 1000),
            ("右缆", RUST, False, row["t"], row["bow_r"] * 1000),
        ],
        XT,
        [0, 0.3, 0.6, 0.9, 1.2],
        "s",
        "最大偏离 / mm",
        "图 7　基准任务，每米 1 千克、每缆 24 段。曲线表示缆线上偏离两端直线最远的点，图中回放为 10 ms 取样。",
        marks=MARK,
        height=176,
    )
    body += info(
        "主试验怎样覆盖两帧之间",
        "主模型为无质量、只承受拉力的弹簧和阻尼器。若放出长度 L 大于端点间距 d，偏离线段的上界取 ½√(L²−d²)。在线性插值的一步内检查这个二次式的内部极值，再用半步最大端点位移扩大碰撞胶囊。基准 5 ms 复算覆盖 12,536 个时间间隔、175,504 次缆线与外壳检查。",
    )
    body += info(
        "引入分布质量后再检查",
        "以两端位姿、速度和卷扬长度的记录为边界，在随放缆量变化的材料坐标中重采样节点。每段只承受拉力，N 段串联时每段刚度和阻尼取整缆值的 N 倍。用隐式积分求节点平衡，再按节点偏差扩大整根缆线的碰撞范围。",
    )
    rows = []
    for k in ("turn", "wide", "split"):
        sets = [r for r in FLEX if r["id"] == k and r["segments"] == 24]
        rows.append(
            [
                TURN[k],
                *[fixed(max(x["left_mm"], x["right_mm"]), 3) for x in sets],
                fixed(min(x["gap_m"] for x in sets), 3),
                fixed(max(x["max_slope_deg"] for x in sets), 3),
            ]
        )
    body += table(["24 段复核", "0.25 kg/m", "1 kg/m", "4 kg/m", "最小净距 / m", "最大斜角 / °"], rows)
    body += small(
        "中间三列为两根缆线最大横向偏离，单位 mm。共 19 次计算，使用 12 段 / 5 ms 和 24 段 / 2.5 ms 两档。基准 1 kg/m 另算 48 段 / 1.25 ms，最大偏离依次为 1.052、1.053、1.054 毫米。所有计算沿弦投影均保持单调，扩大后无碰撞。"
    )
    body += small(
        "另用匀加速直缆做解析校验。原长 10 m、伸长后 10.02 m、张力 4 kN、线密度 1.5 kg/m、横向加速度 0.2 m/s² 时，小挠度公式给出的中点偏移为 0.939 mm。12 段模型以 5 ms 步长计算 10 秒后为 0.940 mm。"
    )
    body += box(
        "这项检查的边界",
        "有限质量缆线沿主试验记录单向复算，新增反力未回送给母机和手部。主试验已双向施加集中张力。这里未求解缆线的扭转刚度、摩擦缠结、自由打结或断缆。",
        True,
    )
    stage(
        "06　柔性缆线复核",
        "低张力滑入时，线体会弯多少？",
        "在基准动作中，假定线密度为 1 kg/m，最大弯曲出现在变向段。双手各自关机之后最大偏离约 0.89 毫米，仍需考虑缆线形状对碰撞筛查的影响。",
        body,
        "turn/flex/summary.csv    •    turn/flex/turn_24_1000.npz",
    )


def comparison():
    rows = []
    for k in TURN:
        r = RUN[k]
        if r["accepted"]:
            rows.append(
                [
                    TURN[k],
                    fixed(r["turn_deg"], 1),
                    fixed(r["max_mother_deg"], 1),
                    fixed(r["path_m"], 1),
                    fixed(r["duration_s"]),
                    fixed(r["total_fuel_kg"], 1),
                    fixed(r["positive_drive_J"] * 0.001, 1),
                    fixed(r["max_tension_N"] * 0.001),
                ]
            )
    body = table(
        ["工况", "变向 °", "转姿 °", "航程 m", "耗时 s", "耗剂 kg", "正功 kJ", "峰值 kN"],
        rows,
        "compact",
        high=("基准", "低耗", "快速修订"),
    )
    body += small(
        "转姿为机身相对初始朝向的最大转角。正功含分离、初始放缆、卷扬和导向套。峰值为单缆最高张力。各项按 10 ms 轨迹统计，表中工况也通过了 5 ms 复算。"
    )
    body += pair(
        frame("bend", "32 秒，速度方向已改变 91°。此时双手均在收缆，手部喷口仍能工作。"),
        frame("end", "62.68 秒，两边机械锁合。历史航迹在投影中相交，机体仍保持运动。"),
    )
    d, e = RUN["turn"], RUN["economy"]
    body += info(
        "同样的驻留目标，耗剂可以下降",
        f"把两个速度节点改为 18 和 34 秒，张力偏置由 12.1 降至 9.8 kN。相对于基准，耗剂减少 {d['total_fuel_kg'] - e['total_fuel_kg']:.1f} kg（{100 * (1 - e['total_fuel_kg'] / d['total_fuel_kg']):.1f}%），正功降低 {(d['positive_drive_J'] - e['positive_drive_J']) / 1000:.1f} kJ，锁合时间增加 0.08 秒。航程和终点略有变化。",
    )
    body += info(
        "转得更快的代价",
        "快速修订组在锁合前保持 1.218°/s 的复合角速率，比基准高约 45%。它在相近时间内多转约 15°，但耗剂增加约 55 kg。短程组耗剂更低，原因之一是航程只有约 47 米，不能据此断定其效率最高。",
    )
    body += box(
        "选择依据",
        "以这两处驻留点为目标、可接受航迹微调时优先考虑低耗组。需要更大转角时采用快速修订组。若必须到达指定世界坐标，还需要把终点约束加入求解。",
    )
    stage(
        "07　方案比较",
        "耗时接近，推进剂和转角却有差别",
        "18 个标称工况包括故意设置的反例。8 个工况同时通过动力学、驻留、姿态、缆线、网格、尾流和机械锁合检查。这个比例不代表任务成功概率。",
        body,
        "turn/summary.csv    •    turn/*/refined.json",
    )


def rejection():
    body = table(
        ["工况", "观察到的限制"],
        [
            ["交叉指派", "两缆中心线将相交，导缆口偏转 68.24°。锁定左右指派时禁止放出。"],
            ["换手后保持 27°", "交叉已消除，25.45 秒右手 2 号喷口尾流触及母机。"],
            [
                "外移关机点",
                "快速原案左手末段距离参数由 9.4 改为 10.0 m，36.51 秒左手 3 号尾流触及母机。",
            ],
            ["减小偏置", "基准张力偏置改为 10.8 kN，24.30 秒右手 2 号尾流触及机体。"],
            ["过度侧移", "右手驻留误差达到 134 mm，超过 100 mm。随后虽进套，任务仍失败。"],
            ["缩窄角度余量", "左手进销偏差 86.7 mm，出现手部与销体接触，拒绝捕获。"],
            ["瞄准当前接口", "出现尾流遮挡，52.40 秒因导缆偏角中止。"],
            ["取消末段加速", "辅助口尾流触及右手，43.12 秒手部缆眼偏角超限。"],
            ["被动导向套", "两边进入导向套，70 秒时仍不满足锁合阈值。"],
            ["仅反馈修正", "未前馈缆线等负载，终点姿态误差 0.00187°，超过 0.001°。"],
        ],
        "align tight",
    )
    body += info(
        "改变缆线特性，保留原控制器",
        "每种动作做六组扰动。软缆取刚度的 80%、阻尼的 90%，硬缆取 120%、110%。最后两组在左右软硬不同时，再使两侧弹出作用线分别偏离理想中心 1 或 3 毫米。每格须通过两种积分步长。",
    )
    rows = []
    for k in ("turn", "economy", "split", "swap", "fast", "fast_clear", "wide"):
        data = [v for v in STRESS if v["id"] == k]
        rows.append(
            [
                TURN[k],
                *[
                    '<span class="ok">通过</span>' if v["accepted"] else '<span class="fail">尾流</span>'
                    for v in data
                ],
                fixed(max(v["peak_entry_mm"] for v in data), 1),
            ]
        )
    body += table(
        ["指派 / 动作", "双软", "双硬", "左软", "右软", "左软 +1", "右软 +3", "偏差 mm"],
        rows,
        "grid",
        high=("快速修订",),
    )
    body += small(
        "末列为双方全部扰动、两个时间步长中最大的进销偏差。42 组中 33 组通过。3 组外移关机点试验在扰动下通过，但其标称工况未通过，不能将该方案列入候选。"
    )
    body += box(
        "快速转体的修正",
        "保持末段角速度指令不变。四口预偏角由 27° 增至 28.5°，张力回落时间由 1.9 秒减至 1.8 秒。原案 6 组都发生尾流遮挡，修订后 6 组均通过。此处复用了调参时的扰动集。",
    )
    stage(
        "08　反例与敏感性",
        "能进套，还要能通过整段检查",
        "试验采用严格避让标准。即使尾流只在一个采样时刻碰到机体，也会从本轮合格名单移除。这里没有推断短时擦流会造成实际损伤。",
        body,
        "turn/summary.csv    •    turn/stress/summary.csv",
    )


def redirect():
    first = pick("turn/redirect/summary", "id")
    second = pick("turn/retune/summary", "id")
    assert sum(v["achieved"] for v in first.values()) == 15
    assert len(second) == sum(v["achieved"] for v in second.values()) == 18
    assert all(v["earlier_error"] == 0 for v in [*first.values(), *second.values()])
    body = place(
        "turn_redirect",
        "图 8　速度方向改变约 152° 后回收。白色为母机质心航迹，青、黄为两手航迹。",
        info(
            "改向指令生效前的记录一致",
            "将基准母机、双手的位姿与速度，以及卷扬长度和速度逐帧相减。10 ms 记录在 20.80 秒前后衔接处及以前差值全为零。新轨迹从原参考的当前状态平滑接入。",
        ),
    )
    lines = []
    for i in range(1, 7):
        k = f"v{i}_w1"
        order = case("redirect/" + k)["change"]["order"]
        marks = []
        for j in range(1, 4):
            r = first[f"v{i}_w{j}"]
            marks.append(
                '<span class="ok">通过</span>' if r["achieved"] else '<span class="fail">遮挡</span>'
            )
        lines.append([vec(order["second_v"]), fixed(first[k]["turn_deg"], 1) + "°", *marks, "3 / 3"])
    body += table(["新速度分量 / (m/s)", "变向", "转速甲", "转速乙", "转速丙", "修订后"], lines, "grid")
    body += small(
        "甲、乙、丙分别指（−0.16，−0.35，0.56）、（0.20，−0.45，0.68）、（0.24，−0.40，0.70）°/s 的机身角速度分量。三列为原有 27° 预偏角。每组都要求 10 ms 与 5 ms 两次通过。"
    )
    body += info(
        "让喷口只在急转段多偏 1°",
        "固定预偏方案通过 15 组。有三次手部尾流在 25.54 至 28.60 秒之间扫到母机。将所有组合的预偏角从 20.80 秒起用 1.2 秒升至 28°，再从 31 秒起用 2 秒降回 27°。18 组均通过，锁合时刻不变，等效耗剂各增加 0.66 至 0.89 kg。喷口真实角度仍受转速和偏角限制。",
    )
    stress = P / "retune/stress/summary.json"
    if stress.is_file():
        tests = read("turn/retune/stress/summary")
        body += small(
            f"在原先未通过的三组上再做刚度、阻尼和弹出位置扰动，{sum(v['accepted'] for v in tests)} / {len(tests)} 组通过。调参和验证使用了相同的目标网格，尚不能推断任意指令都可接受。"
        )
    body += box(
        "在什么时间还能改变计划",
        "第一行甲组需要移动左右关机目标约 0.36 和 0.56 米。若不重算两手，52.60 秒左导缆口超限。另在第 39 秒发令，两手已关阀，控制器将新指令标为推迟，按原计划回收，新任务计为未执行。",
    )
    stage(
        "09　放出后的临时改向",
        "等双手到位，再决定接下来的航向",
        "20.24 秒才给出新指令，20.80 秒开始执行。保持两个驻留点和收缆时刻，重算母机轨迹、两手的返程路径以及各自的关机状态。",
        body,
        "turn/redirect    •    turn/retune    •    ms_redirect.py",
    )


def velocity_map(fixed_rows):
    """Lambert azimuthal equal-area projection of the two velocity hemispheres."""
    g = []
    for cx, sign, title in [(168, 1, "向上分量   Z > 0"), (506, -1, "向下分量   Z < 0")]:
        cy, radius = 147, 99
        g.append(f'<text x="{cx}" y="17" text-anchor="middle">{title}</text>')
        for r in (radius, radius / np.sqrt(2)):
            g.append(f'<circle cx="{cx}" cy="{cy}" r="{r}" stroke="#9db0b5" fill="none"/>')
        g.append(
            f'<path d="M{cx - radius} {cy}h{2 * radius}M{cx} {cy - radius}v{2 * radius}" stroke="#b8c9cc"/>'
        )
        for label, x, y in [("+X", 0, -108), ("−X", 0, 118), ("+Y", -120, 4), ("−Y", 120, 4)]:
            g.append(f'<text x="{cx + x}" y="{cy + y}" text-anchor="middle">{label}</text>')
        for a in fixed_rows.values():
            if a["vz"] * sign < 0:
                continue
            v = np.array([a["vx"], a["vy"], a["vz"]])
            X, Y, Z = v / np.linalg.norm(v)
            x = cx - radius * Y / np.sqrt(1 + abs(Z))
            y = cy - radius * X / np.sqrt(1 + abs(Z))
            color = PINE if a["achieved"] else RUST
            g.append(
                f'<circle cx="{x}" cy="{y}" r="5.2" fill="{color}" stroke="#fff" stroke-width="1.4"/>'
            )
            if not a["achieved"]:
                g.append(f'<circle cx="{x}" cy="{y}" r="9.5" fill="none" stroke="{color}"/>')
                g.append(f'<text x="{x + 15}" y="{y + 4}" style="fill:{color}">06</text>')
    return (
        '<figure class="schematic"><svg viewBox="0 0 674 276">'
        + "".join(g)
        + "</svg><figcaption>图 9　32 个新速度方向在上下半球的等面积投影。圆心指向极点，外圈为水平面，内圈的竖直分量占速率一半。青点为两方案均通过，橙圈为只在临时偏转后通过。</figcaption></figure>"
    )


def heading():
    trials = read("turn/heading/summary")
    a, b = [{r["id"]: r for r in trials if r["mode"] == key} for key in ("fixed", "temporary")]
    assert a.keys() == b.keys() and len(b) == 32 and all(u["achieved"] for u in b.values())
    assert [k for k in a if not a[k]["achieved"]] == ["h06"]
    assert all(r["cables_both"] for r in trials)
    body = velocity_map(a)
    rows = []
    for sign, title in [(1, "向上"), (-1, "向下")]:
        group = [k for k, r in a.items() if r["vz"] * sign > 0]
        angles = [b[k]["turn_deg"] for k in group]
        slow = min(b[k]["min_return_speed_m_s"] for k in group)
        err = max(max(b[k]["l_entry_mm"], b[k]["r_entry_mm"]) for k in group)
        rows.append(
            [
                title,
                f"{min(angles):.1f} – {max(angles):.1f}°",
                *(f"{sum(r[k]['achieved'] for k in group)} / 16" for r in (a, b)),
                fixed(slow, 3),
                fixed(err, 2),
            ]
        )
    body += table(["速度", "转角范围", "固定 27°", "临时 28°", "最低 m/s", "最大偏差 mm"], rows)
    body += small(
        "最后两列列出临时预偏方案中，回收期间的最低速率和两手的最大进销偏差。表内数值取 10 ms 步长，通过数要求 10 ms 与 5 ms 两轮同时满足全部条件。"
    )
    body += info(
        "唯一不同的方向",
        "第 06 组目标速度为（0.700，−0.445，0.722）m/s。固定预偏时，右手 1 号喷口的排气外缘在 25.48 至 25.90 秒扫过母机。两轮积分都得到 0.42 秒的暴露和 28.42% 的峰值开度，均超出短时擦流标准。临时偏转后全程无遮挡。",
    )
    cost = np.array([b[k]["total_fuel_kg"] - a[k]["total_fuel_kg"] for k in a])
    body += info(
        "这一度偏角的代价",
        f"两种控制的飞行记录按相同目标成对比较。临时偏转多用 {min(cost):.2f} 至 {max(cost):.2f} kg 等效推进剂，平均 {np.mean(cost):.2f} kg。两套方案的 64 次工况均通过缆线检查。临时偏转的 32 组均于 62.68 秒锁合。",
    )
    body += box(
        "试验边界",
        "这些方向由斐波那契球面取样生成，未用于调参。固定了指令时刻、转速、驻留和返航条件。第 18 组回收期间速率一度降至 0.086 m/s，因此这些结果不能当成高速下的全向机动包线。",
    )
    stage(
        "10　独立航向复核",
        "相同控制能否覆盖向上和向下的变向？",
        "冻结上一页的两套喷口策略。将第二段目标速率统一为 1.10 m/s，机身末段角速度统一为（0.12，−0.38，0.62）°/s，只改变速度方向。",
        body,
        "turn/heading/summary.csv    •    turn/heading/h06    •    ms_heading.py",
    )


def edge_cases():
    rows = read("turn/edge/summary")
    assert sum(r["strict"] for r in rows) == 41 and sum(r["brief"] for r in rows) == 51
    assert len(rows) == 60 and sum(r["rerun"] for r in rows) == 10
    data = [
        ("18 个标称工况", [r for r in rows if r["case"] == "nominal"]),
        *(
            (TURN[k] + " · 扰动", [r for r in rows if r["case"] != "nominal" and r["id"] == k])
            for k in ("fast", "fast_clear", "wide")
        ),
        (
            "其余四种动作 · 扰动",
            [
                r
                for r in rows
                if r["case"] != "nominal" and r["id"] not in ("fast", "fast_clear", "wide")
            ],
        ),
    ]
    table_rows = []
    for name, records in data:
        new = [r for r in records if r["rerun"]]
        table_rows.append(
            [
                name,
                *(f"{sum(r[k] for r in records)} / {len(records)}" for k in ("strict", "brief")),
                (fixed(1e3 * max(r["max_jet_s"] for r in new), 1) if new else "—"),
                (fixed(100 * max(r["max_fraction"] for r in new), 3) + "%" if new else "—"),
            ]
        )
    body = info(
        "保留三条限制",
        "只接受 5° 外缘擦过机体，3° 核心和缆线始终禁止接触。整个动作累计不超过 120 喷口毫秒，按开度折算为满推力时不超过 20 毫秒。单口瞬时开度不得超过 25%。这些数值沿用第二轮假设，未根据本轮结果修改。",
    )
    body += table(
        ["同一批试验", "严格避让", "允许擦流", "最长累计 ms", "最大开度"], table_rows, "compact"
    )
    body += small(
        "末两列只统计新增通过的组别，取两种步长中较大值。任何一步的起点或终点出现相交，均按整步计入。多个喷口同时擦流将分别累加，同一喷口同时接触多个部位只计一次。"
    )
    body += info(
        "左手第 3 号喷口怎样扫过机体",
        "快速回收时，把左手的末段距离参数从 9.4 调到 10.0 米。关阀时刻仍为 36.60 秒，反推得到的轴向关机位置从 8.95 移至 9.45 米。36.50 至 36.52 秒内，尾流边缘扫过母机。开度峰值约 0.146%，满推力等效时间为 0.029 毫秒。",
    )
    body += table(
        ["外移关机点 · 标称", "10 ms", "5 ms"],
        [
            [
                label,
                *[
                    fixed(f(d), n)
                    for d in [read("turn/edge/fast_clear/nominal/" + k) for k in ("result", "refined")]
                ],
            ]
            for label, f, n in (
                ("左侧进销偏差 / mm", lambda d: d["hands"]["l"]["arrival"]["radial_m"] * 1000, 3),
                ("锁合 / s", lambda d: d["duration_s"], 2),
                ("接续关机 / s", lambda d: d["continuation"]["cutoff_s"], 2),
                ("接续转姿误差 / °", lambda d: d["continuation"]["target_error_deg"], 6),
            )
        ],
        "compact",
    )
    body += info(
        "擦流预算随状态保留",
        "原先仅因轻微擦流被排除的 10 组均重新积分至机械锁合。标称试验还把已用时长写入解锁状态，继续做一次严格避让的转姿。原先通过的 41 组沿用同一轨迹，无额外擦流。",
    )
    body += box(
        "放宽后仍拒绝的情况",
        "第 06 航向的固定预偏方案累计 420 毫秒，已经超出预算。实体碰撞、缆线扫过外壳、进销偏差或状态不达标仍会中止验收。这里没有求解热传导、反射力或复合材料损伤。",
        True,
    )
    stage(
        "11　有限擦流",
        "允许轻微擦流能多收回几次？",
        "把第 8、9 页的标称与扰动试验按同一条件重评。42 组扰动从 33 组通过增至 42 组，18 组标称从 8 组通过增至 9 组。",
        body,
        "turn/edge/summary.csv    •    turn/edge/fast_clear/nominal    •    plume.py",
    )


def inbound():
    modes = ["inbound", "extended", "bridge", "reserve"]
    groups = [{r["id"]: r for r in read(f"turn/{m}/summary") if r["updated"]} for m in modes]
    counts = [sum(v["achieved"] for v in g.values()) for g in groups]
    assert counts == [4, 3, 9, 15]
    assert all(v["earlier_error"] == 0 and v["step10"] == v["step5"] for g in groups for v in g.values())
    names = ["小", "中", "大"]
    cases = ["small", "medium", "large"]
    lines = []
    for label, k in zip(names, cases, strict=True):
        r = case("inbound/" + k + "_224")
        order = r["change"]["order"]
        lines.append(
            [
                label,
                vec(order["second_v"]),
                vec(order["final_rate"]),
                vec(order["trim_deg"]),
                f"{r['tracking']['turn_deg']:.1f}°",
            ]
        )
    body = table(
        ["指令", "目标速度 / (m/s)", "末段角速度 / (°/s)", "附加转姿 / °", "变向"], lines, "tight"
    )
    body += small(
        "变向角从第一段速度算起。三类指令同时改变平移与转动，名称只区分相对原计划的改动幅度。每次均提前 0.56 秒发令。22.40 秒只有右侧进入返航，其余四个时刻两侧均已收缆。"
    )
    rows = []
    for label, g in zip(["原时限", "只延母机", "分段返航", "联合改期"], groups, strict=True):

        def marks(n, g=g):
            return (
                '<span class="cells">'
                + "".join(
                    f'<b class="{"yes" if g[k + "_" + str(n)]["achieved"] else "no"}">{c}</b>'
                    for k, c in zip(cases, names, strict=True)
                )
                + "</span>"
            )

        rows.append(
            [
                label,
                *[marks(n) for n in (224, 248, 268, 288, 308)],
                f"{sum(r['achieved'] for r in g.values())} / 15",
            ]
        )
    body += table(
        ["接入时刻", "22.40 s", "24.80 s", "26.80 s", "28.80 s", "30.80 s", "通过"], rows, "grid"
    )
    body += small(
        "青底为通过，橙底加删除线为未通过。每格三种指令都做 10 ms 与 5 ms 复算，要求无擦流。四组均保持临时预偏和 31 至 33 秒的回落时刻。通过数无法代表未知指令的成功率。"
    )
    body += info(
        "母机放慢，手部也要留出跟踪时间",
        "直接修改母机的速度与姿态，按新接口在机身系重算两手，32 秒完成变向。只把变向时限延至 36 秒，原来三次超张力都消失了，却有八次在滑入过程中触发导缆口或缆眼偏角保护。左手距关机只剩 0.6 秒。",
    )
    a, b = groups[0]["medium_268"], groups[2]["medium_268"]
    body += place(
        "turn_inbound",
        "中等指令，26.80 秒接入。两侧均在收缆。",
        info(
            "分段返航减小对接口的偏差",
            f"先用惯性系五次曲线衔接位姿、速度和加速度，关机前 2.8 秒再跟踪旋转接口。左手进销偏差从 {a['l_entry_mm']:.1f} 降到 {b['l_entry_mm']:.1f} mm，右手为 {b['r_entry_mm']:.1f} mm。母机于 32 秒达标，{b['duration_s']:.2f} 秒双侧锁合。",
        ),
    )
    body += box(
        "联合改期",
        "分段返航基础上，从指令接入算起，母机至少保留 6 秒完成变向，左手至少保留 15.6 秒到关机。两手关机时刻一起后移，仍相隔 1.6 秒。这两个时间由本组动作试调得到。",
    )
    stage(
        "12　收缆途中再改向",
        "两手已经返航，还能改变航向吗？",
        "越接近关机，越难同时改姿和对接。四种控制均从同一段实测运动接续，切换前的位姿、速度、缆长、卷扬速度与喷口方向逐帧一致。",
        body,
        "turn/inbound   •   turn/extended   •   turn/bridge   •   turn/reserve",
    )


def payout():
    r = case("reserve/large_308")
    z = series("reserve/large_308/flight")
    t = z["t"]
    sub = (t >= 29.999) & (t <= 48.001)
    i, j = 3680, 4263
    a = z["line_l"]
    assert z["speed_l"][i:j].min() > 0 and z["speed_r"][i:j].max() < 0
    direction = np.array([z["velocity"][k] / norm(z["velocity"][k]) for k in [3080, 3680]])
    bend = np.rad2deg(np.arccos(direction[0] @ direction[1]))
    body = chart(
        [
            ("左侧", PINE, False, t[sub], -z["speed_l"][sub]),
            ("右侧", RUST, False, t[sub], -z["speed_r"][sub]),
        ],
        [30, 32, 34, 36, 38, 40, 42, 44, 46, 48],
        [-0.5, 0, 0.5, 1, 1.5, 2],
        "s",
        "收缆速度 / (m/s)",
        "图 10　正值表示收缆。36.80 至 42.63 秒，左侧放缆，右侧继续收缆。此区间两侧张力均高于 12 kN。",
        marks=[(36.8, "变向完成"), (39.52, "左侧放缆最快"), (42.63, "恢复收缆")],
        height=181,
    )
    body += place(
        "turn_reserve",
        "39.52 秒，左放右收。机体继续旋转。",
        info(
            "卷扬反转时仍保持张力",
            f"左侧由 {a[i]:.2f} 放至 {a[j]:.2f} 米，峰值放缆速度 {z['speed_l'][3952]:.3f} m/s。两侧在自由飞行阶段都没有完全失张。全程两缆相对绕转最大 {r['cables']['max_turn_deg']:.2f}°，导缆口最大偏角 12.22°。",
        ),
    )
    body += info(
        "同一接入时刻，三种方向的代价不同",
        f"大幅指令从 30.80 秒接入到 36.80 秒完成，实测速度方向改变 {bend:.2f}°。与 19.20 秒的第一段速度相比，首尾夹角为 {r['tracking']['turn_deg']:.2f}°。机身从弹出到锁合的净转角是 {r['final_angle_deg']:.2f}°。",
    )
    results = pick("turn/reserve/summary", "id")
    lines = []
    for k, name in zip(("small", "medium", "large"), ("小", "中", "大"), strict=True):
        v = results[k + "_308"]
        lines.append(
            [
                name,
                fixed(v["left_added_m"]),
                fixed(v["l_entry_mm"]),
                fixed(v["r_entry_mm"]),
                fixed(v["duration_s"]),
                fixed(v["total_fuel_kg"], 1),
                fixed(v["speed_end_m_s"], 3),
            ]
        )
    body += table(
        ["指令", "左再放 m", "左进销 mm", "右进销 mm", "锁合 s", "等效用剂 kg", "末速 m/s"],
        lines,
        "compact",
        high=("大",),
    )
    body += small(
        "三组均在 46.40 和 48.00 秒关手部喷口。再放长度取接入后原长从低点到后续高点的最大增量。大幅组在 63.20、66.24 秒捕获，锁合前角速率为 0.679°/s。"
    )
    st = read("turn/reserve/stress/summary")
    flex = read("turn/reserve/flex/summary")
    assert len(st) == sum(v["accepted"] for v in st) == 18
    assert len(flex) == sum(v["geometry_clear"] for v in flex) == 13
    body += box(
        "额外复核",
        f"中等指令 26.8 秒分段返航，加上中、大指令 30.8 秒联合改期，18 组缆线与弹出扰动均通过，最大进销偏差 {max(v['peak_entry_mm'] for v in st):.2f} mm。前者与大幅组另作 13 次分布质量复核，缆线最大横向偏离 {max(max(v['left_mm'], v['right_mm']) for v in flex):.2f} mm，扩大包络后外壳检查均通过。",
    )
    stage(
        "13　卷扬反转",
        "为什么回收途中还要放缆？",
        "改变运动方向后，两只手到各自接口的距离并不总是同时缩短。卷扬允许暂时反转，给手部留出修正速度和对准接口的空间。",
        body,
        "turn/reserve/large_308   •   reserve/stress   •   reserve/flex",
    )


def via():
    r = case("via/h01/via")
    raw = case("via/h01/timed")
    assert r["strict_pass"] and raw["status"] == "eye angle"
    lines = []
    for directory, dash in (("via", False), ("timed", True)):
        z = series("via/h01/" + directory + "/flight")
        subset = (z["t"] >= 29.999) & (z["t"] <= 54.001)
        for side, label, color in (("l", "左", PINE), ("r", "右", RUST)):
            lines.append(
                (
                    label + (" · 直接收回" if dash else " · 二次展开"),
                    color,
                    dash,
                    z["t"][subset],
                    z["line_" + side][subset],
                )
            )
    body = chart(
        lines,
        [30, 34, 38, 42, 46, 50, 54],
        [7, 10, 13, 16, 19],
        "s",
        "放出原长 / m",
        "图 11　同一母机参考和关阀时刻。38.80 秒时，是否经过中途点让左缆的放出原长相差约 9 米。",
        marks=[(38.8, "二次展开"), (43.6, "变向完成"), (52.8, "左侧关阀")],
        height=174,
    )
    e = [1000 * v for v in r["change"]["via_error_m"]]
    body += place(
        "turn_via",
        "38.80 秒，母机仍在变向，两手分别向外展开。",
        info(
            "中途点随母机一起运动",
            f"两手向各自的外侧退让。以各手装配时的质心为原点，沿导轨、向外、向上，左手目标为（17，0.5，0.5）米，右手为（16.5，0.35，−0.5）米。相对速度和加速度目标为零。实测偏差为 {e[0]:.2f} 和 {e[1]:.2f} mm。",
        ),
    )
    body += info(
        "拉开距离能改善末段进销姿态",
        f"试验 H01 在 30.80 秒接入，目标速度为 {vec(r['change']['order']['second_v'], 3)} m/s。直接收回在 {raw['duration_s']:.2f} 秒触发缆眼偏角保护。增加中途点后，双手在 {r['hands']['l']['capture_s']:.2f} 和 {r['hands']['r']['capture_s']:.2f} 秒捕获，{r['duration_s']:.2f} 秒锁合。",
    )
    flex = read("turn/via/flex/summary")
    assert len(flex) == 13 and all(s["geometry_clear"] and s["monotone"] for s in flex)
    body += small(
        f"沿 H01 与下一页 U01 的记录做 13 次柔性缆线复核。接入至中途点的横向偏离最大 {max(a['to_waypoint_mm'] for a in flex):.2f} mm。把两端切线偏离计入后，采样时刻的偏角上界为 {max(a['sampled_bend_bound_deg'] for a in flex):.2f}°。扩大包络后仍无碰撞。"
    )
    check = pick("turn/via/guard/summary", "id")
    x, b, l = [check[k] for k in ("cross", "bend", "reach")]
    assert all(s["declined"] and s["previous_pass"] for s in check.values())
    body += table(
        ["被拒指令", "按拟议路径计算的风险", "原任务锁合"],
        [
            [
                "两缆交叉",
                f"中途点处两缆轴线间距 {x['target_gap_axis_m']:.3f} m",
                fixed(x["lock_s"]) + " s",
            ],
            [
                "途中超角",
                f"目标 {b['target_guide_deg']:.2f}°，途中 {b['peak_s']:.2f} s 达 {b['max_guide_deg']:.2f}°",
                fixed(b["lock_s"]) + " s",
            ],
            [
                "超出卷扬行程",
                f"到达中途点需 {l['target_length_m']:.2f} m，上限 36 m",
                fixed(l["lock_s"]) + " s",
            ],
        ],
        "compact",
    )
    body += small(
        f"拒绝后，10 ms 轨迹与未发令的基准共 {x['identical_arrays']} 组数组完全一致。5 ms 下也沿原计划锁合。表中为左导缆口偏角。"
    )
    body += box(
        "切换前先检查整段参考曲线",
        "用贝塞尔曲线的控制点约束质心位置和转角。计入缆眼转动、线径与松弛，检查分区、长度和偏角。边界处再细分，无法确认安全就维持原计划。跟踪误差与关机后飞行须另验。",
    )
    stage(
        "14　二次展开与防缠绕",
        "能否在转向时把两手再送出去？",
        "两手各加一个中途点，再分别对准移动接口。母机目标与关机时刻保持不变。两手到达中途点时，位置误差都应在 0.10 米以内。",
        body,
        "turn/via/h01   •   via/flex   •   via/guard   •   ms_lines.py",
    )


def fuel_change(values):
    """Paired differences by descending vertical component of goal velocity."""
    assert max(abs(values)) <= 30
    parts = [
        '<figure class="deltas"><svg viewBox="0 0 674 83" role="img" aria-label="H 组二次展开相对直接收回的等效推进剂变化，单位千克">'
    ]
    for y, caption in [(5, "+30"), (35, "0 kg"), (65, "−30")]:
        parts.append(
            f'<path d="M44,{y}H673" stroke="{GRID if y != 35 else INK}" stroke-width="1"/><text x="36" y="{y + 4}" text-anchor="end">{caption}</text>'
        )
    for i, v in enumerate(values):
        x = 44 + (i + 0.5) * 629 / 32
        h = abs(v)
        y = 35 - h if v > 0 else 35
        color = RUST if v > 0 else PINE
        parts.append(
            f'<rect x="{x - 6:.1f}" y="{y:.1f}" width="12" height="{h:.1f}" fill="{color}"><title>H{i + 1:02d}　{v:+.2f} kg</title></rect>'
        )
        if i == 0 or (i + 1) % 4 == 0:
            parts.append(f'<text x="{x:.1f}" y="80" text-anchor="middle">H{i + 1:02d}</text>')
    parts.append("</svg></figure>")
    return "".join(parts)


def repeat():
    early = [v for v in read("turn/heading/summary") if v["mode"] == "temporary"]
    late = read("turn/reserve/heading/summary")
    comparison = read("turn/via/summary")
    direct, via = [[v for v in comparison if v["mode"] == mode] for mode in ("timed", "via")]
    test = read("turn/via/check/summary")
    last = read("turn/via/margin/summary")
    slow = read("turn/via/direct/summary")
    grids = [[v for v in last if v["id"][0] == letter] for letter in "hru"]
    assert all(len(s) == 32 for s in (early, late, direct, via, test, slow, *grids))
    assert len({tuple(v[k] for k in ("vx", "vy", "vz")) for v in last}) == 96

    def n(g, k="achieved"):
        return sum(r[k] for r in g)

    assert [n(s) for s in (early, late, direct, via, test)] == [32, 1, 2, 16, 17]
    assert all(
        a["cables_both"]
        and not a["plume_or_contact"]
        and a["captured_both"]
        and a["ready_both"]
        and (a["via_error_m"] <= 0.1) == a["achieved"]
        for a in via + test + last
    )
    rows = []
    for label, collection, duration, cut in [
        ("H　分段返航", late, "6.0", "46.4"),
        ("H　直接收回", direct, "12.8", "52.8"),
        ("H　二次展开", via, "12.8", "52.8"),
        ("R　二次展开", test, "12.8", "52.8"),
        ("H　直接收回", slow, "20.0", "56.8"),
        *((k + "　二次展开", g, "20.0", "56.8") for k, g in zip("HRU", grids, strict=True)),
    ]:
        good = [x for x in collection if x["achieved"]]
        rows.append(
            [
                label,
                duration,
                cut,
                str(n(collection, "captured_both")),
                str(len(good)),
                fixed(max(x["duration_s"] for x in good)) if good else "—",
                fixed(np.mean([x["total_fuel_kg"] for x in good]), 1) if good else "—",
            ]
        )
    body = table(
        ["每行 32 个方向", "变向 s", "左关阀 s", "双捕获", "通过", "最迟锁合 s", "平均耗剂 kg"],
        rows,
        "tight",
        high=("U　二次展开",),
    )
    body += small(
        "30.80 秒接入，右手晚于左手 1.60 秒关阀。捕获与通过都须两档步长一致。末两列为各行通过任务的 10 ms 结果。耗剂按 220 秒比冲折算。"
    )
    body += info(
        "同一批方向，开始收缆后再改向更困难",
        "H 组在 20.80 秒改向时全部通过。收缆中按第 13 页联合改期，只有 1 组通过。18 组导缆口偏角超限、7 组松弛超限、3 组缆眼偏角超限、3 组进销失败。",
    )
    body += info(
        "固定母机参考和关阀时刻，改变两手的路径",
        f"H 组用 12.8 秒变向时，直接收回有 10 组双侧捕获，其中 8 组存在手部排气遮挡。加中途点后，H、R 共 64 组全部双侧捕获，缆线和喷流均通过。还有 31 组中途点误差超标，最大 {max(x['via_error_m'] for x in via + test):.3f} m。",
    )
    exposures = [r["max_jet_s"] for r in slow if r["plume_or_contact"]]
    by_id = {v["id"]: v for v in slow}
    assert all(
        by_id[v["id"]]["duration_s"] == v["duration_s"] and by_id[v["id"]]["ready_both"]
        for v in grids[0]
    )
    assert [v["id"] for v in grids[0]] == [f"h{i + 1:02d}" for i in range(32)]
    diff = np.array([v["total_fuel_kg"] - by_id[v["id"]]["total_fuel_kg"] for v in grids[0]])
    delta_cost = np.mean(diff)
    delta_work = (
        np.mean([v["positive_drive_J"] - by_id[v["id"]]["positive_drive_J"] for v in grids[0]]) / 1000
    )
    assert all(r["brief_eligible_both"] == r["achieved"] for r in slow + direct)
    body += info(
        "再给母机 7.2 秒，给双手 4 秒",
        f"H 组直接收回时，{len(exposures)} 组左手排气扫到母机，按喷口累计 {min(exposures):.2f} 至 {max(exposures):.2f} 秒，超过短时擦流限值。在 38.80 秒再次展开后，三组最大中途误差为 {max(x['via_error_m'] for x in last) * 1000:.2f} mm，最大进销偏差为 {max(x['worst_entry_mm'] for x in last):.2f} mm。",
    )
    body += fuel_change(diff)
    body += small(
        f"图 12　H 组 20 秒变向，二次展开减去直接收回。均算至 {slow[0]['duration_s']:.2f} 秒。橙色为多耗，青色为节省。平均多用 {delta_cost:.2f} kg，机构多做 {delta_work:.2f} kJ 正功。H 取自第 11 页，将（x，y，z）换为（y，z，x）与（z，x，y）得到 R、U。"
    )
    body += box(
        "适用范围",
        f"20 秒变向并二次展开的 96 条轨迹，两缆净距下界最小 {min(v['clearance_both'] for v in last):.2f} m，最大相对绕转 {max(v['peak_braid_deg'] for v in last):.2f}°，两端最大偏角 {max(v['peak_bend_deg'] for v in last):.2f}°。有些轨迹在回收中减至 {min(v['min_return_speed_m_s'] for v in last):.3f} m/s。本轮没有规定最低速率，不能据此断定高速下也能完成。",
    )
    stage(
        "15　收缆中的全向改向",
        "放慢变向和再次展开，各有什么用？",
        f"同样用 20 秒变向，直接收回有 {n(slow)} / 32 项通过，增加中途点后有 {n(grids[0])} / 32 项通过。再换两批方向，三组合计通过 {n(last)} / 96 项。仅 U 组未参与调参。",
        body,
        "turn/reserve/heading  •  turn/via  •  via/check  •  via/direct  •  via/margin",
    )


def closure():
    lock = R["lock"]
    body = pair(
        frame("rentry", "右接口近景。导缆点和手部缆眼之间传递真实拉力。"),
        frame("rcatch", "56.36 秒右侧进入导向套。此时先捕获的左侧还在消除相对速度。"),
    )
    body += info(
        "从三个自由刚体变回一个整体",
        f"各侧捕获后，要求相对位置小于 5 μm、相对速度小于 10 μm/s、相对角误差小于 5 μrad，且缆线张力低于 1 N。锁合使用合并质心和惯量恢复整体速度，守恒总线动量与角动量。基准锁合时最大的几何投影量为 {1e6 * lock['projection_m']:.2f} μm。锁合投影功 {lock['projection_work_J'] * 1e6:.2f} μJ，速度合并损失 {lock['unrecovered_J'] * 1e6:.2f} μJ。",
    )
    rows = []
    names = TURN | {
        "redirect/v3_w1": "临时改向",
        "bridge/medium_268": "分段返航",
        "reserve/large_308": "左放右收",
    }
    for key in (
        "turn",
        "wide",
        "economy",
        "failure",
        "redirect/v3_w1",
        "bridge/medium_268",
        "reserve/large_308",
    ):
        r = case(key)
        k = r["lock"]
        c = r["continuation"]
        rows.append(
            [
                names[key],
                fixed(k["post_coast_speed_m_s"], 3),
                fixed(k["post_coast_omega_deg_s"], 3),
                fixed(c["cutoff_s"]),
                fixed(c["fuel_kg"]),
                fixed(c["target_error_deg"], 6),
            ]
        )
    body += table(
        ["起始工况", "滑行 m/s", "滑行 °/s", "接续 s", "另耗 kg", "目标残差 °"],
        rows,
        "compact",
        high=("基准",),
    )
    body += small(
        "前两列速度取锁合整体无动力滑行 2 秒的终点。解除六处关节制动后，要求保持该质心速度，按机体系旋转向量（2，−4，3）° 变更相对姿态并消除自旋。末三列为接续任务的关机时间、耗剂和姿态残差。"
    )
    body += info(
        "故障会随状态交给下一次求解",
        "关闭左右胸口和 10 号辅助阀后，基准机动仍能完成，等效耗剂增加 86.59 kg。再次转姿时仍关闭这三个阀，又比完好机体多用约 4.51 kg。故障组不能借重新初始化来恢复推力。",
    )
    body += box(
        "数值核对",
        f"基准飞行中，扣除喷流的外冲量与外角冲量后，最大线动量和角动量残差分别为 {R['peak_P_error_Ns']:.2e} N·s、{R['peak_H_error_Nms']:.2e} N·m·s。机械能收支最大残差 {R['peak_energy_error_J']:.3f} J。",
    )
    stage(
        "16　锁合与接续",
        "回收完成后还能立刻调整姿态吗？",
        "锁合消除的是组件之间的相对运动。机体整体仍有角动量，下一次转姿需要以锁合后的实测状态作为初值。",
        body,
        "turn/turn/coast.npz    •    after_unlock.json    •    next/feedback.json",
    )


def equipment():
    body = ""
    for key in ("rx78", "zaku"):
        body += triple(
            [
                frame(key + "_" + r["item"], f"{grip(r)}　{r['span_m']:.2f} m")
                for r in LOADS
                if r["machine"] == key
            ]
        )
    body += info(
        "把几何挂点转换到力学坐标",
        "高达右肘、手腕、掌心挂点对应骨骼 27、28、30，扎古为 34、35、37。用机体标尺和局部骨骼比例校正装备尺度，把每件装备的根骨与持握点对齐。每件使用固定的手腕和握把角度。长筒装备允许置于前臂外侧或下方。",
    )
    body += place(
        "turn_rx78_chain",
        "高达链锤，原网格展开时最大跨度 64.37 m。",
        info(
            "链锤只做测绘",
            "展开的链条具有大量内部自由度。将它视作六十余米的刚杆会人为放大转动惯量。回放可以查看原始展开外观和两端标尺，配平对照只使用其余六件。",
        ),
    )
    body += small(
        "上方六幅为同一抬臂任务，链锤单独在初始姿态测量。数字为装备在原始局部坐标中的最大轴向跨度。握把和手掌接触不计，前臂硬壳、其余机体与实际装备表面的交叠仍逐帧复核。此前的矩形盾牌另算，本组未叠加载盾。"
    )
    stage(
        "17　右手装备",
        "实际网格提供了七件装备的几何",
        "新版压缩包中的五台机体与首轮测绘的机体逐一校验一致，新增两个装备集合。本轮保留原喷口布局，单独研究手持负载对配平的影响。",
        body,
        "gear/rx78/registration.json    •    gear/zaku/registration.json",
    )


def weighing():
    body = table(
        ["装备", "质心距肘 m", "沿用偏转 °", "重算偏转 μ°", "正功 kJ", "净距 mm"],
        [
            [
                grip(r),
                fixed(r["arm_m"]),
                fixed(r["reuse_deg"], 3),
                fixed(r["corrected_deg"] * 1.0e6, 3),
                fixed(r["positive_kJ"]),
                fixed(r["gap_m"] * 1000, 1),
            ]
            for r in LOADS
        ],
        "compact",
    )
    body += small(
        "偏转是全动作及漂移期相对初始姿态的峰值。μ° 表示百万分之一度，仅用于展示积分误差。正功为重算方案的全身关节正功。净距取两类策略、两种步长中装备对非握持表面的最小值。"
    )
    with np.load(BASE / "gear/rx78/empty.npz") as f:
        times = f["t"]
    curves = []
    for r, c in zip(LOADS, [PINE, BLUE, GOLD, ROSE, RUST, INK], strict=True):
        with np.load(BASE / "gear" / r["machine"] / r["item"] / "reuse.npz") as f:
            a = Rotation.from_quat(f["qpos"][:, 3:7], scalar_first=True)
            curves.append(
                (grip(r).replace(" · ", ""), c, r["machine"] == "zaku", times, np.rad2deg(a.magnitude()))
            )
    body += chart(
        curves,
        [0, 1, 2, 3, 4, 5, 5.4],
        [0, 1, 2, 3, 4, 5],
        "s",
        "偏转 / °",
        "图 13　沿用空手轨迹。关节停止后机身不再持续转动，但已经积累的朝向变化会保留下来。",
        marks=[(3, "到位"), (3.4, "断力")],
        height=172,
    )
    body += info(
        "长装备不一定更难配平",
        "将每件装备沿最长方向分成六段，按包围盒体积分配 1.5 吨假定质量，合并进右前臂惯量。高达火箭筒比步枪长。按当前握姿估算，两者质心到右肘关节原点的距离分别为 2.07 和 5.68 米。重算正功分别为 12.90 和 17.34 kJ。持握方向、转动惯量和全身补偿动作都会影响结果。",
    )
    groups = {names(r): [m for m in MASS if names(m) == names(r)] for r in LOADS}
    body += table(
        ["实际质量", *[grip(r).replace(" · ", "") for r in LOADS]],
        [
            [
                f"{kg / 1000:.1f} t",
                *[
                    fixed(next(m["stale_deg"] for m in groups[names(r)] if m["mass_kg"] == kg), 3) + "°"
                    for r in LOADS
                ],
            ]
            for kg in (1200, 1800)
        ],
        "tight",
    )
    body += box(
        "质量估错 20%",
        "表中继续使用按 1.5 吨生成的轨迹，实际质量改成 1.2 或 1.8 吨。12 组偏转均超过 0.4°，输入正确质量再求解均通过。数值结果依赖理想电机控制、精确惯量和零外扰条件。",
    )
    stage(
        "18　载荷与角动量",
        "沿用空手动作会留下多少偏转？",
        "右肩三轴和肘关节在 3 秒内到达 23°、25°、0°、65°。左臂与双腿配平，3.4 秒后关节驱动归零，再自由漂移 2 秒。全程不点火。",
        body,
        "gear/summary.csv    •    gear/mass/summary.csv    •    loaded.npz, reuse.npz",
    )


def recovery():
    base = read("gear/recovery/summary")
    weak = [r for r in base if r["pulse"] == "low"]
    strong = [r for r in base if r["pulse"] == "high"]
    full = read("gear/saturation/summary")
    fixed_ports = read("gear/mitigation/summary")
    quicker = read("gear/mitigation20/summary")
    assert len(weak) == len(strong) == len(full) == 18
    assert all(r["brief_pass"] for r in weak) and sum(r["accepted"] for r in weak) == 17
    assert not any(r["solved"] or r["half_solved"] for r in strong)
    assert sum(r["accepted"] for r in full) == 12 and all(r["solved"] and r["half_solved"] for r in full)
    assert len(fixed_ports) == sum(r["accepted"] for r in fixed_ports) == 6
    assert len(quicker) == 6 and sum(r["accepted"] for r in quicker) == 4
    table_rows = []
    for key in ("rx78", "zaku"):
        for name, desc in [("free", "关节正常"), ("lock", "右肘锁止"), ("loss", "右臂脱离")]:
            low, high = [
                [r for r in group if r["machine"] == key and r["fault"] == name]
                for group in (weak, full)
            ]
            table_rows.append(
                [
                    CRAFT[key] + " · " + desc,
                    f"{sum(r['accepted'] for r in low)} / 3",
                    f"{sum(r['accepted'] for r in high)} / 3",
                    f"{min(r['cutoff_s'] for r in high):.2f} – {max(r['cutoff_s'] for r in high):.2f}",
                    f"{min(r['fuel_kg'] for r in high):.1f} – {max(r['fuel_kg'] for r in high):.1f}",
                ]
            )
    body = table(
        ["逐件换装", "小冲击", "强冲击", "强冲击关机 / s", "等效耗剂 / kg"], table_rows, "compact"
    )
    body += small(
        "每格三组装备，均以无擦流和两步长通过计数。末两列包含已稳定但有遮挡的轨迹。小冲击 18 组都稳定，扎古持火箭筒后失臂一例出现单帧外缘擦流，峰值 0.56 N，按轻微擦流规则可以通过。"
    )
    body += info(
        "先限制实际力矩，保留关节的真实速度",
        "强冲击后初始角速率为 47.15 至 54.59°/s。若要求指令力矩始终可实现，18 组都因瞬时超载中止。将实际力矩限制在额定值，按仿真测量的关节状态继续反馈，18 组均恢复稳定，其中 12 组无遮挡。超速检查比较已完成的积分子步，允许物理碰撞传递冲量。",
    )
    demands = [x[prefix + "requested_fraction"] for x in full for prefix in ("", "half_")]
    active = [x[prefix + "active_s"] * 1e3 for x in full for prefix in ("", "half_")]
    assert all(x[prefix + "applied_fraction"] == 1.0 for x in full for prefix in ("", "half_"))
    body += small(
        f"两档步长下的需求峰值为额定力矩的 {min(demands):.2f} 至 {max(demands):.2f} 倍，实际值最高为额定值。每次动作中，按积分权重折算的限幅时间为 {min(active):.2f} 至 {max(active):.2f} ms。"
    )
    body += info(
        "失臂后封锁受阻喷口",
        "右臂和装备一起带走质量、动量与能量。高达的骨盆辅助口随后扫到右脚，扎古的右主喷口扫到右脚与小腿。针对这六组记录分别禁用相应阀门，40 ms 控制周期下全部通过。表中时间从冲击起算，另有 2 秒无动力复核。",
    )
    table_rows = []
    for key in ("rx78", "zaku"):
        group = [r for r in fixed_ports if r["machine"] == key]
        table_rows.append(
            [
                CRAFT[key],
                "骨盆辅助口" if key == "rx78" else "右背包主口",
                *(fixed(r["cutoff_s"]) for r in group),
                f"{min(r['fuel_kg'] for r in group):.1f} – {max(r['fuel_kg'] for r in group):.1f}",
            ]
        )
    body += table(
        ["失臂复测", "禁用喷口", "枪 / s", "筒 / s", "柄或斧 / s", "等效耗剂 / kg"],
        table_rows,
        "compact",
    )
    body += small(
        "同样封阀，控制周期缩短到 20 ms 后仅 4 / 6 组通过。扎古机枪组出现另一处尾流遮挡，火箭筒组未在 45 秒内收敛。控制律按每次更新规定减速比例，改变周期会改变动作。"
    )
    body += box(
        "冲击设定",
        "在机身局部（0.4，−0.9，0.5）m 处沿惯性系施加冲量。强冲量除以事前整机质量为（0.8，−1.0，0.6）m/s，小冲量为其 20%。失臂瞬间计算动量转移，后续只跟踪幸存机体。",
        True,
    )
    stage(
        "19　带载冲击与失臂",
        "抬臂途中受冲击，怎样恢复稳定？",
        "从第 19 页已配平抬臂动作的 1.50 秒读入全部关节角与角速度。分别保持右臂可动、锁住右肘或让右臂脱离，要求恢复原朝向、停止自旋和漂移。",
        body,
        "gear/recovery   •   gear/saturation   •   gear/mitigation   •   gear/mitigation20",
    )


def evidence():
    q = read("turn/turn/refined")
    body = table(
        ["基准结果", "10 ms", "5 ms"],
        [
            ["锁合时刻 / s", fixed(R["duration_s"]), fixed(q["duration_s"])],
            [
                "左侧进销偏差 / mm",
                *[fixed(d["hands"]["l"]["arrival"]["radial_m"] * 1000, 5) for d in (R, q)],
            ],
            [
                "右侧进销偏差 / mm",
                *[fixed(d["hands"]["r"]["arrival"]["radial_m"] * 1000, 5) for d in (R, q)],
            ],
            ["等效耗剂 / kg", fixed(R["total_fuel_kg"], 6), fixed(q["total_fuel_kg"], 6)],
            [
                "两缆净距下界 / m",
                fixed(R["cables"]["clearance_m"], 5),
                fixed(q["cables"]["clearance_m"], 5),
            ],
            [
                "母机最大姿态误差 / °",
                fixed(T["max_tracking_deg"], 6),
                fixed(q["tracking"]["max_tracking_deg"], 6),
            ],
        ],
        "compact",
    )
    body += info(
        "通过的含义",
        "必须到达两个驻留点，位置误差不超过 0.10 m。母机相对移动参考的全程位置和姿态偏差不超过 0.05 m、0.25°，终点的位姿、速度和角速度误差各不超过 0.001，单位依次为 m、°、m/s、°/s。另核查制动、喷口、卷扬、接触、缆线和合并状态。",
    )
    body += info(
        "怎样复核这些图",
        "浏览器打开五机实验室，在吉翁号下选择「机动中回收」，用「20 秒变向」查看 U15，切换「左接口」或「右接口」检查进销。在高达或扎古下选择「右手装备」，可在同一时刻切换两种配平策略。外观文件来自用户的本地 ZIP。",
    )
    public, local = [read("turn/skin_" + x) for x in ("checks", "private")]
    assert len(public) == len(local) >= 150
    assert all(r["ok"] == "true" for r in public + local)
    peak = max(float(r["gearPeak"]) for r in public + local) * 1000
    body += small(
        f"在外观预载和手动载入压缩包两种模式下，各检查了 {len(public)} 个场景与时刻组合。抽样装备顶点相对骨骼解算位置的最大偏差约 {peak:.5f} mm。这只校验坐标转换的一致性，未测定实际装备的安装公差。"
    )
    body += table(
        ["相对路径", "内容"],
        [
            ["turn/README.md", "运行命令、输入字段、单位与判据"],
            ["turn/turn/flight.npz", "10 ms 轨迹、阀力、绕转角、能量与跟踪误差"],
            ["turn/turn/refined.json", "5 ms 独立复算与原始网格检查"],
            ["turn/redirect/　turn/retune/", "两轮改向试验，另附推迟与旧方案对照"],
            ["turn/reserve/　turn/via/", "收缆时改向、再次展开、指令预检与球面复验"],
            ["gear/　gear/mass/", "装载后的 URDF、MuJoCo 模型和两种配平轨迹"],
        ],
        "compact align path",
    )
    body += box(
        "适用范围",
        "这些结果说明给定执行器与约束下存在可行机动。质量分布、辅助喷口、卷扬器与捕获能力均含假设。没有模拟燃料耗减、结构挠曲、热损伤、传感器误差或任意缆结。缆线保护触发后停止试验，并未验证自动脱困。",
        True,
    )
    stage(
        "20　复核与局限",
        "如何判断结果是否可信",
        "飞行使用 MuJoCo 自由基座模型和四阶积分，吉翁号阀控周期为 40 毫秒。步长减半时保持控制周期与任务输入不变。外观用于独立检查和回放。",
        body,
        "results/twin/profiles/ms    •    scripts/ms_turn_report.py",
    )


def main():
    for fn in (
        cover,
        motion,
        schedule,
        control,
        capture,
        routing,
        flexible,
        comparison,
        rejection,
        redirect,
        heading,
        edge_cases,
        inbound,
        payout,
        via,
        repeat,
        closure,
        equipment,
        weighing,
        recovery,
        evidence,
    ):
        fn()
    print_supplement(
        PAGES,
        P,
        cover="AMBAC 机动中的双手回收与装载配平",
        heading="AMBAC    /    DYNAMICS    03",
        extra_css="ms_turn_report.css",
    )


if __name__ == "__main__":
    main()
