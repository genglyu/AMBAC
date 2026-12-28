"""Build the illustrated RX report from three studies of payload and control."""

import numpy as np
from ms_print import print_supplement
from ms_report import BASE, BLUE, GOLD, PINE, ROSE, RUST, box, chart, pair, photo, read, table

ROOT = BASE / "armed"
DATA = ROOT / "rush"
PAGES = []
NAMES = {
    "oblique": "斜后甩盾",
    "keep": "保盾",
    "back": "偏背侧甩",
    "gentle": "轻侧甩",
    "side": "强侧甩",
    "drop": "举臂松扣",
}
COLORS = dict(oblique=PINE, keep=RUST, back=GOLD, gentle=BLUE, side=ROSE, drop="#52697a")
ITEMS = {"rifle": "步枪", "launcher": "火箭筒", "hilt": "军刀柄"}
URL = "https://bandainamco-bcpombucket1.s3.amazonaws.com/docs/answers/url/4573102557971.pdf#page=5"


def page(topic, title, lead, body, source):
    if PAGES:
        topic = f"{len(PAGES) + 1:02d}　{topic}"
    PAGES.append((topic, title, lead, body, source))


def get(path):
    return read("armed/" + path)


def record(key, file="refined"):
    return get(f"rush/{key}/{file}")


def track(path, *fields):
    with np.load(ROOT / path / "flight.npz") as z:
        return tuple(z[f] for f in ("t", *fields))


def tiles(*items):
    return (
        '<div class="findings">'
        + "".join(f"<div><strong>{a}</strong><p>{b}</p></div>" for a, b in items)
        + "</div>"
    )


def nav():
    links = [
        (2, "安装与质量"),
        (3, "护胸姿态"),
        (4, "分离与动量"),
        (5, "解锁误差"),
        (6, "碰撞与制动"),
        (7, "冲刺时序"),
        (8, "转姿控制"),
        (9, "推进配平"),
        (10, "装载误差"),
        (11, "武器切换"),
        (12, "未通过方案"),
        (13, "同距离比较"),
        (14, "时长敏感性"),
        (15, "任务代价"),
        (16, "取刀可达性"),
        (17, "握柄与抽刀"),
        (18, "推进中抽刀"),
        (19, "取刀对照"),
        (20, "近距配平"),
        (21, "复算与边界"),
    ]
    return (
        '<div class="nav">'
        + "".join(f'<a href="#p{i}"><b>{i:02d}</b>{word}</a>' for i, word in links)
        + "</div>"
    )


def curve(key, field):
    t, y = track("rush/" + key, field)
    return NAMES[key], COLORS[key], key in ("keep", "side"), t, y


S = read("gear/rx78/shield")
ARM = get("summary")
G = get("rifle/throw/refined")
A = get("standard/rifle/refined")
R = {k: record(k) for k in NAMES}
TRIM = {k: record(k, "trim") for k in ("keep", "oblique")}
CROSS = get("rush/crossings")
RACK = read("gear/rx78/rack")
DRAW = get("draw/refined")
POWER = get("powered/refined")
QUICK = get("quick/refined")
FAST = get("rush/retimed/oblique_1600ms/refined")
O, K = R["oblique"], R["keep"]
W = TRIM["oblique"]
F = {x["name"]: x for x in CROSS if x["distance_m"] == 60}
DT = F["keep"]["time_s"] - F["oblique"]["time_s"]
DM = F["keep"]["fuel_kg"] - F["oblique"]["fuel_kg"]
DW = F["oblique"]["work_kJ"] - F["keep"]["work_kJ"]
assert all(a["both_pass"] for a in ARM) and len(ARM) == 15
assert all(v["strict_pass"] for v in R.values())


def cover():
    page(
        "第四轮　·　RX-78-2　零重力机动研究",
        "甩盾之后，能更快冲出去吗？",
        "左前臂挂三吨盾牌，右手保留步枪。提前甩盾能否缩短 60 米冲刺时间？左手还没握刀时，能否一边推进一边抽刀？",
        photo(
            "rush_powered_gate",
            "图 01　边抽边冲方案通过 60 米。蓝焰示意工作的主喷口，粉色光束沿航向指向前方。",
        )
        + tiles(
            (f"{FAST['t60_s']:.3f} s", "预握刀柄，斜后甩盾。19 条预握轨迹中最快。"),
            (f"{POWER['t60_s']:.3f} s", "背包取刀。握柄时点火，在加速途中抽刀。"),
            (f"{DRAW['t60_s']:.3f} s", "同样从背包取刀。先抽出，转姿完成再点火。"),
        )
        + f"<p>预握组最快的甩盾动作只比最快保盾动作早 <em>{(K['t60_s'] - FAST['t60_s']) * 1000:.0f} 毫秒</em>。背包取刀组把转姿、抽刀与加速交叠，节省 <em>{DRAW['t60_s'] - POWER['t60_s']:.2f} 秒</em>。两组从预摆前计时，过线后继续飞行。要求 30 米前刀臂已配平时，见第 20 页。</p>"
        + nav(),
        "AMBAC   /   RX-78-2   •   ARMED FLIGHT     /     MJCF + URDF     /     SI",
    )


def mount():
    x, y, z = S["size_m"]
    page(
        "装配与惯量",
        "让盾跟随前臂，给左手留出选择",
        "盾牌和手掌分别绑定。屈肘、转前臂时，盾面随前臂运动。开锁时，盾牌继承当时的位置、姿态和速度，随后单独积分。",
        pair(
            photo("armed_overlay", "图 02　原始外观与简化惯性体叠放。"),
            photo("armed_latch", "图 03　左前臂支座与盾背圆形连接部。"),
        )
        + f"""<p>以提供的 RX-78-2 外观模型定位。左肘、掌心和盾牌挂点分别对应 Bone_{S["elbow"]}、Bone_{S["palm"]}、Bone_{S["socket"]}。挂点在肘下约 {abs(S["socket_m"][2]):.3f} m，支座沿前臂局部外侧延伸 {S["offset_m"]:.2f} m，锁止时两侧几何面留 {S["gap_m"] * 1000:.0f} mm。支座随臂保留。</p>
         <p>机高标定为 18 m。盾牌由 {S["vertices"]} 个顶点、{S["triangles"]} 个三角面组成。按肘部坐标轴测得包围盒约 {x:.2f} × {y:.2f} × {z:.2f} m，含连接部。该包围盒给出惯量近似，原三角面用于复核遮挡和净距。</p>"""
        + table(
            ["独立试验", "右手 / t", "左侧刀柄 / t", "带盾 / t", "脱盾 / t"],
            [
                [
                    "护胸与侧甩",
                    "任选一件 1.50",
                    "无",
                    f"{G['gross_kg'] / 1000:.2f}",
                    f"{G['retained_kg'] / 1000:.2f}",
                ],
                [
                    "预握冲刺",
                    "步枪 1.50",
                    "左手 0.25",
                    f"{O['gross_kg'] / 1000:.2f}",
                    f"{O['retained_kg'] / 1000:.2f}",
                ],
                [
                    "取刀冲刺",
                    "步枪 1.50",
                    "背包 0.25",
                    f"{POWER['gross_kg'] / 1000:.2f}",
                    f"{POWER['retained_kg'] / 1000:.2f}",
                ],
            ],
        )
        + "<h2>哪些数值来自设定，哪些来自试验</h2><p>裸机基准 60 t。盾 3 t，第一组的三种手持物统一为 1.50 t，便于比较形状与握持位置。冲刺组给刀柄单独分配 0.25 t。装备质量、惯量分布、支座长度和关节限位均是试验参数。</p>"
        + "<p>18 m 是比例标尺。关节转轴来自骨架，质量、力矩和接触由简化模型承担。一次脱盾后左前臂仍有支座，但失去整面盾的遮蔽。三组从各自初态出发，护胸阶段的用时不计入后两组。</p>"
        + box(
            "装配依据",
            f'<a class="cite" href="{URL}">万代 G.F.F. Metal Composite RX-78-02 说明书，第 5 页</a>示意左臂挂接和可选的手握方式。这里只据此选择挂载位置，关节活动范围独立设定。',
        ),
        "gear/rx78/shield.json   ·   equipment/RX-78-2-shield.glb   ·   ms_shield.py",
    )


def guard():
    h = [A, G]
    items = [a for a in ARM if a["mode"] == "throw"]

    def row(key):
        base, wide = sorted([x for x in items if x["item"] == key], key=lambda x: x["extended"])
        return [
            ITEMS[key],
            f"{base['guard_work_kJ']:.1f}",
            f"{wide['guard_work_kJ']:.1f}",
            f"{wide['stroke_work_kJ']:.1f}",
            f"{wide['peak_angle_deg']:.2f}",
        ]

    page(
        "护胸试验",
        "弯肘把盾收到胸前，能挡住多少？",
        "在躯干前固定一个宽 2.70 m、高 4.50 m 的矩形窗口，沿胸口法向投射平行射线。两幅图的取景、窗口和右手装备一致，读数来自盾牌三角面。",
        pair(
            *(
                photo(img, f"图 0{i + 4}　{label}，覆盖 {v['surface']['mesh_cover']:.1%}。")
                for i, (img, label, v) in enumerate(
                    zip(
                        ("armed_front_standard", "armed_front_throw"),
                        ("常规限位", "扩大左肩扭转范围"),
                        h,
                        strict=True,
                    )
                )
            )
        )
        + table(
            ["步枪组", "肩扭转", "屈肘", "前臂旋转", "盒体覆盖", "网格覆盖", "肩口畅通"],
            [
                [
                    label,
                    *[f"{v['guard_deg'][i]:.1f}°" for i in (2, 3, 4)],
                    f"{v['cover']:.1%}",
                    f"{v['surface']['mesh_cover']:.1%}",
                    f"{sum(v['surface']['clear_at_guard'])}/4",
                ]
                for label, v in zip(("常规", "扩展"), h, strict=True)
            ],
        )
        + "<p>常规与扩展的左肩负向扭转极限分别设为 −53° 与 −100°。两条轨迹还改变了肘角、前臂转角和右臂位置。扩大活动范围为举盾留出空间，两行的差值同时包含整套动作的影响。</p>"
        + "<h2>护胸再回到预备位需要多少正功</h2>"
        + table(
            ["右手持物", "常规护胸 / kJ", "扩展护胸 / kJ", "随后强甩 / kJ", "峰值转姿"],
            [row(k) for k in ITEMS],
            "compact",
        )
        + f"<p>3.20 s 举盾，保持 0.64 s 后原路退回，7.04 s 才开始甩盾。扩展步枪组护胸正功约为常规组的 {G['guard_work_kJ'] / A['guard_work_kJ']:.1f} 倍。两种限位下，举盾到位时四个肩口均未被盾牌遮住。</p>"
        + box(
            "测量边界",
            "窗口距躯干原点沿 +X 方向 1.18 m。把采样间距从 10 mm 减半，覆盖率变化不足 0.01 个百分点。该指标只评估正面投影，未计装甲强度、入射角和头部防护。",
            True,
        ),
        "armed/standard/rifle   ·   armed/rifle/throw   ·   ms_armed_mesh.py",
    )


def impulse():
    legend = (
        ("throw", "强甩", PINE),
        ("gentle", "轻甩", BLUE),
        ("keep", "同样摆臂但锁住", RUST),
        ("open", "静止松扣", ROSE),
    )
    curves = []
    rows = []
    for key, name, color in legend:
        t, v, u = track("rifle/" + key, "core_velocity", "twist")
        mask = (t >= 7.04) & (t <= 8.4)
        curves.append((name, color, key in ("keep", "open"), t[mask], -v[mask, 1]))
        r = get("rifle/" + key + "/refined")
        rows.append(
            [
                name,
                f"{r['stroke_work_kJ']:.1f}",
                f"{np.linalg.norm(u[-1, :3]):.2f}",
                f"{abs(v[-1, 1]):.3f}",
                f"{r['fuel_kg']:.1f}",
            ]
        )
    page(
        "分离动力学",
        "松开卡扣的那个瞬间，速度从哪里来？",
        "用右手步枪组做四次对照。摆臂时，机身和盾牌已经相对运动。开锁只解除约束，不额外施加弹射冲量。四次均关闭所有喷口。",
        chart(
            curves,
            [7, 7.2, 7.4, 7.6, 7.8, 8, 8.2, 8.4],
            [-0.2, -0.1, 0, 0.1, 0.2, 0.3],
            "s",
            "m/s",
            "图 06　剔除盾牌后同一组质量点的质心速度。向右为正。锁住盾牌，回摆会抵消此前的横移速度。",
            marks=[(7.6, "开锁"), (8.16, "停臂")],
        )
        + table(
            ["动作", "摆臂正功 / kJ", "盾末速 / m·s⁻¹", "机身右移 / m·s⁻¹", "耗剂 / kg"],
            rows,
            "compact",
            high=["强甩"],
        )
        + '<p class="math">M<sub>机</sub> v<sub>机</sub> + m<sub>盾</sub> v<sub>盾</sub> = 0　　 61.5 × 0.20 = 3 × 4.10</p>'
        + f"<p>强甩时，盾向左飞出并以 {G['shield_spin_deg_s']:.1f}°/s 自旋，机身向右漂移。机身转姿峰值 {G['peak_angle_deg']:.2f}°，随后靠四肢配合收回角速度。4 s 无控滑行后的姿态误差小于 0.001°。盾牌带走线动量，整套系统的总质心保持静止。</p>"
        + pair(
            photo("armed_cut", "图 07　8.16 s，回摆结束，盾已经脱离。"),
            photo("armed_end", f"图 08　12.16 s，盾中心离原挂位 {G['final_latch_gap_m']:.2f} m。"),
        ),
        "armed/rifle/{throw,gentle,keep,open}   ·   ms_armed.py   ·   payload.py",
    )


def timing():
    s = {r["offset_ms"]: r for r in get("timing/summary")[:15]}
    offsets = [-80, -40, -20, -2, 0, 2, 20, 40, 80]
    x = np.array(list(s))
    y = np.array([v["max_final_deg"] for v in s.values()])
    z = np.array([v["max_drift_deg"] for v in s.values()])
    page(
        "开锁时刻",
        "关节仍在动，提前两毫秒也会改变结果",
        "固定所有关节指令，仅把强甩的开锁时刻前后移动。目标是机身向右 0.20 m/s，四秒自由滑行后姿态误差小于 0.01°。这里没有喷口补救。",
        chart(
            [("末态误差", PINE, False, x, y), ("自由段漂移", RUST, True, x, z)],
            [-80, -60, -40, -20, 0, 20, 40, 60, 80],
            [0, 1, 2, 3, 4],
            "ms",
            "°",
            "图 09　15 个独立开锁时刻，折线连接离散试验。−80 ms 出现几何相交，该点是假设无接触的对照值，回撞结果见下一页。",
            height=183,
        )
        + table(
            ["偏差 / ms", "分离后机身角动量 / N·m·s", "速度误差 / mm·s⁻¹", "末态误差", "支座间隙 / mm"],
            [
                [
                    f"{k:+d}" if k else "0",
                    f"{s[k]['spin_Nms']:.1f}",
                    f"{1000 * s[k]['max_velocity_error_m_s']:.2f}",
                    f"{s[k]['max_final_deg']:.3f}°",
                    f"{s[k]['min_adapter_gap_m'] * 1000:.2f}" if s[k]["all_clear"] else "相交",
                ]
                for k in offsets
            ],
            "compact",
            high=["0"],
        )
        + "<p>在计划时刻，盾牌的公转与自旋几乎抵消其关于母机质心的总角动量。偏离这个时刻，机身会留下转动。即使四肢回到预备姿态，余下角动量仍需用外力矩排掉。</p>"
        + box(
            "使用限制",
            "±2 ms 时的末态偏差约 0.114°。这说明当前开环轨迹对时序敏感。它不能给出硬件所需的普遍开锁精度，也不能直接套用到下一组有姿态喷口反馈的冲刺。",
            True,
        ),
        "armed/timing/summary.csv   ·   armed/stop/summary.csv   ·   ms_armed_timing.py",
    )


def contact():
    results = get("recontact/summary")
    contact_rows = [r for r in results if r["shape"] == "boss" and r["offset_ms"] == -80]
    final = contact_rows[-1]
    brake = {r["action"]: r for r in get("recontact/feedback/summary") if r["shape"] == "boss"}
    stop = get("stop/summary")
    unmasked = [r for r in get("unprotected/summary") if r["action"] != "all"]
    page(
        "接触传力与恢复",
        "提前 80 毫秒，盾背会撞回支座",
        "在 7.520 s 开锁。先用三角面定位接触，再把机体和盾牌放在同一个 MuJoCo 世界中。保留关节控制，让接触力同时改变两个自由体的速度。",
        pair(
            photo("armed_contact", "图 10　盾背凸台在解锁后约 63 ms 回撞。"),
            photo("armed_brake", "图 11　反馈制动期间仍跟踪独立飞行的盾。"),
        )
        + table(
            ["接触步长", "首触 / s", "合冲量 / N·s", "峰值压入 / mm", "末角速率 / °·s⁻¹"],
            [
                [
                    f"{100 / r['refinement']:.0f} µs",
                    f"{r['first_contact_s']:.6f}",
                    f"{r['contact_Ns']:.2f}",
                    f"{r['depth_mm']:.3f}",
                    f"{r['final_deg_s']:.4f}",
                ]
                for r in contact_rows
            ],
            "compact",
        )
        + f"<p>凸台模型在最细步长下给母机约 {final['carrier_delta_m_s']:.4f} m/s 的速度变化，末速为 {final['final_speed_m_s']:.3f} m/s，姿态误差 {final['final_deg']:.2f}°。用整个盾盒作接触体时合冲量约 {results[2]['contact_Ns']:.0f} N·s。压入量是柔顺接触模型的数值，不能由此推断结构损伤。</p>"
        + "<h2>从实际末态接着制动，还是恢复原定侧移</h2>"
        + table(
            ["起点与目标", "控制时长 / s", "等效耗剂 / kg", "末速 / m·s⁻¹"],
            [
                [name, f"{r['cutoff_s']:.2f}", f"{r['fuel_kg']:.2f}", f"{r['final_speed_m_s']:.4f}"]
                for name, r in (
                    ("准时脱盾，停止", stop[0]),
                    ("回撞后，停止", brake["stop"]),
                    ("回撞后，恢复右移", brake["correct"]),
                )
            ],
            "compact",
        )
        + "<p>反馈从 12.16 s 的实测状态开始。回撞组采用 50 µs 接触步长轨迹。表中只计新增控制时间，另观察 2 s 自由滑行。恢复右移还要改变速度方向并消除旋转。</p>"
        + box(
            "分离之后仍要避开盾",
            f"常规制动与纠偏共 {len(stop)} 条。未加额外禁喷时，有 {sum(not x['refined_pass'] for x in unmasked)} 条出现喷流交叠。再禁用左肩两口和左外侧姿控口后，{sum(x['refined_pass'] for x in stop)} 条全部通过。",
        ),
        "armed/recontact/{summary,feedback/summary}.csv   ·   ms_armed_contact.py",
    )


def sequence():
    t, v, y, omega = track("rush/oblique", "speed", "along", "omega")
    page(
        "从甩盾到冲刺",
        "先把盾送出航路，再把推力对准前方",
        "第二组独立起步，全程带步枪和左手刀柄。机体已前倾 75°，初速和总角动量为零。要做的是小幅修正朝向，不计从直立转到前倾姿态的时间。",
        pair(
            photo("rush_release", "图 12　0.56 s，沿起始航向的后方偏左甩盾。"),
            photo("rush_slew", "图 13　1.60 s，收臂屈膝，喷口开始转向。"),
        )
        + table(
            ["时刻 / s", "动作", "速度 / m·s⁻¹", "沿航向 / m", "角速率 / °·s⁻¹"],
            [
                [f"{a:.2f}", label, f"{v[i]:.3f}", f"{max(0, y[i]):.3f}", f"{omega[i]:.3f}"]
                for a, label in (
                    (O["release_s"], "解锁"),
                    (O["turn_start_s"], "接入姿控"),
                    (O["blade_s"], "亮刃"),
                    (O["ignition_s"], "六口点火"),
                    (O["cut_s"], "切断推力"),
                    (O["total_s"], "滑行结束"),
                )
                for i in [np.argmin(abs(t - a))]
            ],
            "compact",
            high=["2.84"],
        )
        + chart(
            [curve(k, "speed") for k in ("oblique", "keep", "side")],
            [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11],
            [0, 10, 20, 30, 40],
            "s",
            "m/s",
            "图 14　起点相同。竖线只标斜后甩盾。关机后的一秒也关闭关节电机，检查有无残余转动。",
            marks=[(2.84, "点火"), (7.64, "断推")],
            height=168,
        )
        + f"<p>斜后甩盾让母机沿目标方向先得到 {O['delta_along_m_s']:.3f} m/s。回转中姿控喷口继续改变速度，点火前沿航向约 0.210 m/s。六个大喷口接着贡献 {O['acceleration_m_s2'] * 4.8:.2f} m/s。短程收益主要来自脱盾后更高的加速度，甩盾本身提供的速度很小。</p>",
        "armed/rush/oblique/flight.npz   ·   ms_rush.py   ·   world heading −4°",
    )


def control():
    t, e, w = track("rush/oblique", "error", "omega")
    mask = t <= 3
    x, y, z = O["requested_rotvec_deg"]
    page(
        "三轴转姿",
        "肢体改变朝向，喷口收掉剩余角动量",
        f"起点到目标的相对旋转向量为 ({x:.2f}°, {y:.2f}°, {z:.2f}°)，合角 {O['requested_deg']:.2f}°。甩臂结束时机身已偏转，控制器直接读取那一帧的姿态、角动量和关节状态。",
        '<div class="math">I(q) ω + B(q) q̇ = Rᵀ H　　 H(s) = (1 − s) H₀ + 4s(1 − s) H*</div>'
        + "<p>R 把机体坐标转到惯性系。I 是当前构型的整体惯量，B q̇ 是关节运动带来的角动量，s 为回转进度。求解中间向量 H*，使三维旋转积分到达目标，同时令末端角动量归零。每隔 40 ms 用实测角动量修正下一段的力矩请求。</p>"
        + chart(
            [
                ("姿态误差 / °", PINE, False, t[mask], e[mask]),
                ("角速率 / °·s⁻¹", ROSE, True, t[mask], w[mask]),
            ],
            [0, 0.5, 1, 1.5, 2, 2.5, 3],
            [0, 15, 30, 45, 60],
            "s",
            "",
            "图 15　斜后甩盾的角速率峰值出现在解锁附近。即使最终转角很小，执行器仍需跟上快速反摆。",
            marks=[(0.56, "松盾"), (1.12, "姿控"), (2.2, "亮刃"), (2.84, "点火")],
            height=171,
        )
        + "<h2>从相同交接状态开始，关掉姿控喷口会怎样</h2>"
        + table(
            ["动作", "固定四肢误差", "仅 AMBAC 误差", "仅 AMBAC 角速率", "混合误差", "姿控耗剂"],
            [
                [
                    NAMES[k],
                    f"{v['ablation']['fixed']['error_deg']:.2f}°",
                    f"{v['ablation']['ambac']['error_deg']:.2f}°",
                    f"{v['ablation']['ambac']['final_rate_deg_s']:.2f}°/s",
                    f"{v['error_deg']:.4f}°",
                    f"{v['turn_fuel_kg']:.2f} kg",
                ]
                for k, v in R.items()
            ],
            "compact",
            high=[NAMES["oblique"]],
        )
        + box(
            "对照的含义",
            "前两列都禁用喷口，分别保持关节或照做同一套变姿动作。只算到原定点火时刻，未达标便不点火。纯 AMBAC 可以改变指向，但不能把已有的非零总角动量消掉。这里没有单独优化纯 AMBAC 路径。",
        ),
        "armed/rush/*/refined.json   ·   ablation   ·   ms_rush_plan.shoot",
    )


def trim():
    rows = []
    for name in ("oblique", "keep"):
        a = TRIM[name]

        def both(lst):
            return " / ".join(f"{v:.1f}°" for v in lst)

        rows.append(
            [
                NAMES[name],
                both(a["gimbal_deg"]),
                both([a["q_deg"][12], a["q_deg"][18]]),
                f"{a['effective_N'] / 1000:.2f}",
                f"{a['acceleration_m_s2']:.3f}",
                f"{a['effort_ratio']:.1%}",
            ]
        )
    page(
        "背包与足底",
        "六口满推，合力要穿过当前质心",
        "前方按飞行目标定义。相对躯干，航向从头顶轴向胸前偏 27°。背包喷口主动偏转，足底喷口跟随髋、膝和踝改变方向。",
        pair(
            photo("rush_tail", "图 16　从尾部看，背包两口与双脚四口同时工作。"),
            photo("rush_overlay", "图 17　斜后甩盾后，外观与刚体近似叠放。"),
        )
        + '<div class="math">Σ fᵢ nᵢ = m a d　　 Σ (rᵢ − r<sub>质心</sub>) × fᵢ nᵢ = 0</div>'
        + "<p>先规定左手刀柄轴线，解算两臂角度。再联合求解双腿 12 个关节、背包两个喷口的四个方向参数和六个推力比例。SLSQP 在限位与力矩约束下尽量增大沿航向推力，并对偏离参考腿姿等情况加罚。所得结果是局部配平解。</p>"
        + table(
            ["方案", "背包偏角 左 / 右", "屈膝 左 / 右", "合力 / kN", "加速度 / m·s⁻²", "关节占用"],
            rows,
            "compact",
        )
        + f"<p>两台背包主喷口各 {W['thrust_N'][0] / 1000:.2f} kN，四台足底喷口各 {W['thrust_N'][1] / 1000:.2f} kN。背包在回转段先用 1.04 s 无推力转向，角速率峰值 {O['steer_deg_s']:.2f}°/s，低于 30°/s 限值。点火前保留两个控制周期收敛，随后保持开度和关节目标。</p>"
        + f"<p>以脱盾组为例，六口满推持续 4.8 s，沿航向贡献约 {W['acceleration_m_s2'] * 4.8:.2f} m/s。斜后甩盾开锁时的反冲沿航向只有 {O['delta_along_m_s']:.3f} m/s。甩盾的收益主要取决于减重、转姿时间和后续配平，不能把全部速度增益都归给甩臂。</p>"
        + box(
            "为什么没有完全平行",
            f"足底推力作用线离质心远，需要抵消背包产生的力矩。脱盾后，足底推力轴与头顶轴约成 {np.degrees(np.arccos(W['sole_axes'][0][2])):.1f}°。合力仍有六口标量推力之和的 {W['force_fraction']:.1%}。表中关节占用是保持姿态时最大力矩与限值的比。",
        ),
        "armed/rush/{oblique,keep}/trim.json   ·   ms_rush_plan.solve_trim",
    )


def mismatch():
    all_rows = [a for a in get("rush/response") if a["step_s"] == 0.001]
    matched = [a for a in all_rows if a["attached"] == a["trim_attached"]]
    label = ["脱盾", "保盾"]
    page(
        "装载突变",
        "如果盾没脱开，照原计划点火会怎样？",
        "把转姿过程单独拿掉。实际载荷和配平表各有两种，组成四组静止起步试验。关节保持指定角度，禁用姿态喷口，只让六个大喷口工作一秒。",
        pair(
            photo("rush_nose", "图 18　脱盾配平，前方视角。"),
            photo("rush_retained", "图 19　带盾重新配平，机体左侧仍有偏载。"),
        )
        + table(
            [
                "实际载荷",
                "配平表",
                "初始力矩 / kN·m",
                "0.2 s 偏角",
                "0.5 s 偏角",
                "1 s 偏角",
                "末角速率",
            ],
            [
                [
                    label[r["attached"]],
                    label[r["trim_attached"]],
                    f"{r['moment_Nm'] / 1000:.2f}",
                    *[f"{r['angle_' + t + '_deg']:.3f}°" for t in ("200ms", "500ms", "1s")],
                    f"{r['rate_1s_deg_s']:.2f}°/s",
                ]
                for r in all_rows
            ],
            "compact",
        )
        + "<p>盾牌留在左臂时继续用脱盾指令，会留下约 122 kN·m 的力矩。反过来，脱盾却沿用保盾指令，机体同样会偏转。状态交接应以锁扣和当前载荷读数为准，两套腿姿和主喷口偏角都要保留。</p>"
        + "<h2>足底喷口在这个姿态下有多重要</h2>"
        + table(
            ["载荷", "仅六大口", "大口与姿控口", "关闭足底，保留姿控", "朝胸前加速"],
            [
                [
                    label[r["attached"]],
                    *[
                        f"{r[k + '_m_s2']:.3f}"
                        for k in ("dash_boost_only", "dash_all", "dash_no_sole", "chest_all")
                    ],
                ]
                for r in matched
            ],
        )
        + '<p class="small">单位 m/s²。前三列沿冲刺方向，最后一列改为沿躯干 +X。锁定腿姿和主喷口偏角后，在每个方向上要求合力矩为零，允许有余量的喷口独立节流。</p>'
        + box(
            "读表限制",
            "这是当前姿态下的瞬时能力。脱盾组已将盾移远。使用更多姿控口的上限没有沿整段航路复验，不能把它当作已通过喷流检查的持续加速度。",
            True,
        ),
        "armed/rush/response.csv   ·   ms_rush_response.py",
    )


def blade():
    t, e, d = track("rush/oblique", "pointing_deg", "error")
    m = t <= 3.2
    gaps = [r["surface"] for r in R.values()]
    page(
        "双手持物",
        "右手压低步枪，左手转向并亮刃",
        "这次切换的是正在使用的武器。刀柄从起点起就在左手，步枪也始终由右手握持。手掌提供固定握位。第 16 至 20 页另测从背包取刀的过程。两组均不换手或丢枪。",
        pair(
            photo("rush_lift", "图 20　举臂松扣方案。左手与盾牌独立。"),
            photo("rush_keep", "图 21　保盾方案也能让左手军刀指向前方。"),
        )
        + chart(
            [("刀柄轴线与航向夹角", PINE, False, t[m], e[m]), ("机身姿态误差", BLUE, True, t[m], d[m])],
            [0, 0.4, 0.8, 1.2, 1.6, 2, 2.4, 2.8, 3.2],
            [0, 15, 30, 45, 60],
            "s",
            "°",
            "图 22　斜后甩盾基准。亮刃时刀柄仍在转向，点火前才对准目标航向。",
            marks=[(0.56, "脱盾"), (2.2, "亮刃"), (2.84, "点火")],
            height=161,
        )
        + f"<p>左肘弯曲 {W['q_deg'][3]:.0f}°，左前臂转动 {W['q_deg'][4]:.1f}°，右肘弯曲 {W['q_deg'][8]:.0f}°。军刀按长 10 m、半径 0.11 m 的无质量圆柱检查，从亮刃第一帧就用全长。握把和步枪各有质量及惯量。</p>"
        + table(
            ["六个动作的最小净距", "步枪", "左手刀柄", "刀刃至盾", "刀刃至左前臂"],
            [
                [
                    "表面距离 / mm",
                    *[
                        f"{min(a[k] for a in gaps) * 1000:.1f}"
                        for k in (
                            "min_weapon_gap_m",
                            "min_hilt_gap_m",
                            "beam_to_shield_m",
                            "min_beam_gap_m",
                        )
                    ],
                ]
            ],
            "compact",
        )
        + box(
            "握位的余量很小",
            "握持物检查排除了手掌的预期接触面。刀刃仍检查完整左前臂与手，标称最窄处约 3 mm。模型误差或手指变形就可能吃掉这点余量。亮刃没有计入能源、热流或接触反力。",
            True,
        )
        + f"<p>第 16 至 20 页改用背包里实际取出的刀柄和可动手腕。三条取刀轨迹中，亮刃后的最近部位都是左手掌，最小净距 {min(r['surface']['min_beam_gap_m'] for r in (POWER, DRAW, QUICK)) * 1000:.0f} mm。两组的柄形与握位不同，不能将净距的变化都归因于腕关节。</p>",
        "armed/rush/*/refined.json   ·   left_hilt   ·   ms_armed_mesh.py",
    )


def rejection():
    labels = {
        "aft": "沿初始航路正后方",
        "straight": "沿躯干正后方",
        "open": "原位静止松扣",
        "ungated": "侧甩，不加禁喷",
    }
    obstacles = {
        "aft": "躯干与盾",
        "straight": "左足底喷流与盾",
        "open": "左前臂与盾",
        "ungated": "左后肩喷流与盾",
    }
    reasons = ["左小腿", "左足底 2 号口", "左小腿", "左外侧姿控口"]
    rows = []
    for (key, name), reason in zip(labels.items(), reasons, strict=True):
        b = record(key)
        h = b["first_intersection"]
        s = b["surface"]
        second = min(
            list(s["contacts"].values()) + [v["first_s"] for v in s["exhaust"]["hits"].values()]
        )
        assert not b["strict_pass"] and h["time_s"] <= second
        rows.append([name, f"{h['time_s']:.3f}", obstacles[key], f"{second:.3f}", reason])
    variants = {a["gate"]: a for a in get("rush/window") if a["name"] == "side"}
    page(
        "路径与喷流排除",
        "看似直接的后抛，可能把盾送入尾流",
        "机体前倾后，航路的后方与机背方向相距很大。试验分别沿这两条轴抛出盾牌，另检查原地松开和侧抛后立即转向的动作。",
        pair(
            photo("rush_back", "图 23　可行修订之一，向机背方向再向左偏 25°。"),
            photo("rush_side", "图 24　强侧甩修订，延长回转并限制三口。"),
        )
        + table(
            ["未通过方案", "首次 / s", "简化模型先报", "复核 / s", "表面或喷口复核"],
            rows,
            "compact align",
        )
        + '<p class="small">首次为简化碰撞体或喷流体积的预警。复核列在同一条无接触预测路径上独立计算，采用机体表面与实测或补充喷口。先后触及的部位可能不同。首次相交即淘汰，不引用其后的飞行成绩。</p>'
        + "<h2>把强侧甩的回转固定在 3.20 秒，只改变禁喷列表</h2>"
        + table(
            ["额外禁喷组合", "最早预警", "受阻对象"],
            [
                [label, f"{variants[k]['time_s']:.3f} s" if k != "both" else "未发现", what]
                for k, label, what in (
                    ("none", "无", "左肩前口与盾"),
                    ("outside", "左外侧", "左肩前口与盾"),
                    ("shoulder", "左肩两口", "左外侧姿控口与盾"),
                    ("both", "左肩两口和左外侧", "通过两档积分与网格检查"),
                )
            ],
            "compact align",
            high=["左肩两口和左外侧"],
        )
        + box(
            "判据",
            "本组对喷流采用 34 m 长、半角 5° 的几何包络，任何交叠都列为失败。短时外缘擦流可另立容限研究。这里没有模拟热损伤，也没有让喷流推动自由盾。",
        ),
        "armed/rush/{aft,straight,open,ungated}   ·   window.csv   ·   ms_aperture.py",
    )


def distance():
    labels = {
        "oblique": "航路后方偏左 42°",
        "back": "机背偏左 25°",
        "gentle": "正左",
        "side": "正左",
        "drop": "抬臂静止解锁",
        "keep": "保持连接",
    }

    def order():
        return sorted(NAMES, key=lambda k: F[k]["time_s"])

    def delay(acc):
        t, d, v = track("rush/keep", "along", "velocity_along")
        i = np.argmin(abs(t - K["ignition_s"]))
        return (np.sqrt(v[i] ** 2 + 2 * acc * (60 - d[i])) - v[i]) / acc

    accel = delay(K["acceleration_m_s2"]) - delay(O["acceleration_m_s2"])
    start = O["ignition_s"] - K["ignition_s"]
    page(
        "机动性比较",
        "同样前进 60 米，快在哪里？",
        "所有方案从同一组材料点的初始质心开始计量，包含步枪、刀柄，始终剔除盾牌。沿目标方向的投影首次达到 60 m 时插值，防止开锁造成的质心跳变被计为位移。",
        table(
            ["动作", "盾的去向", "反向速度", "沿航向分量", "六口点火", "通过 60 m"],
            [
                [
                    NAMES[k],
                    labels[k],
                    f"{R[k]['reaction_m_s']:.3f}",
                    f"{abs(R[k]['delta_along_m_s']):.3f}",
                    f"{R[k]['ignition_s']:.2f} s",
                    f"{F[k]['time_s']:.3f} s",
                ]
                for k in order()
            ],
            "compact",
            high=[NAMES["oblique"], NAMES["keep"]],
        )
        + '<p class="small">速度单位 m/s，指开锁时机身已有的反向速度和它在目标方向上的投影。保盾没有开锁事件，表中记零。正侧甩的沿航向分量来自目标航向相对初始轴偏转了 4°。</p>'
        + chart(
            [curve(k, "along") for k in ("oblique", "keep", "gentle", "drop")],
            [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11],
            [-1, 30, 60, 90, 120],
            "s",
            "m",
            "图 25　沿航向的位移。两条最快曲线十分接近。60 m 处仍在加速，100 m 处已经进入自由滑行。",
            height=175,
        )
        + "<h2>把斜后甩盾节省的时间拆开</h2>"
        + f"<p>保盾先点火，领先 {start * 1000:.0f} ms。保持它的点火位置和速度，单独把加速度换为脱盾值，解一维匀加速方程，到 60 m 约节省 {accel * 1000:.0f} ms。再换用斜后甩盾的点火位置和速度，约再省 {(DT + start - accel) * 1000:.0f} ms。合计领先 {DT * 1000:.0f} ms。这是按上述顺序分解的估算。</p>"
        + box(
            "先看横向偏差",
            "60 米面上，斜后甩盾偏离中心线 0.23 m，保盾 0.56 m，举臂松扣 2.18 m。各条轨迹只要求过面。对准狭小目标、在目标处停止或准备折返，需要增加末端约束。",
            True,
        ),
        "armed/rush/crossings.csv   ·   reference mass 61 750 kg   ·   first passage",
    )


def window():
    runs = get("rush/window")
    h = {(r["name"], r["ticks"]): r for r in runs if r["name"] != "side"}

    def fields(name, tick):
        r = h[name, tick]
        assert r["coarse"] == r["status"]
        if r["status"] == "infeasible":
            return [f"{r['turn_s']:.2f}", "受限", "—"]
        return [f"{r['turn_s']:.2f}", f"{r['t60_s']:.3f}", f"{r['fuel_kg']:.2f}"]

    curves = []
    for k in ("oblique", "keep"):
        valid = [r for r in runs if r["name"] == k and r["status"] == "clear"]
        curves.append(
            (
                NAMES[k],
                COLORS[k],
                k == "keep",
                np.array([r["ticks"] * 40 for r in valid]),
                np.array([r["t60_s"] for r in valid]),
            )
        )
    page(
        "时间敏感性",
        "回转多用三个控制周期，先后次序就变了",
        "分别以 1.64 s 斜后甩盾和 2.72 s 保盾为基准。改变回转时长后，重新解算三轴角动量、喷口分配和亮刃时刻。开锁动作、配平目标和满推时长保持原样。",
        chart(
            curves,
            [-40, 0, 40, 80, 120, 160, 240, 320, 400],
            [6.8, 7, 7.2, 7.4, 7.6],
            "ms",
            "s",
            "图 26　横轴为相对各自基准的回转时长变化。纵轴为首次通过 60 米面的总时间。连线仅辅助阅读。",
            height=164,
        )
        + table(
            [
                "改动 / ms",
                "甩盾回转 / s",
                "过面 / s",
                "耗剂 / kg",
                "保盾回转 / s",
                "过面 / s",
                "耗剂 / kg",
            ],
            [
                ["0" if not j else f"{40 * j:+d}", *fields("oblique", j), *fields("keep", j)]
                for j in sorted(j for k, j in h if k == "keep")
            ],
            "compact",
            high=["0"],
        )
        + "<p>受限表示当前姿控喷口分配无法满足所需力矩。斜后甩盾在本次扫描中最快为 6.864 s，代价为 933.82 kg。保盾最快为 6.990 s。两条最短可行回转都只比已检查的受限点长 40 ms。</p>"
        + box(
            "怎样理解 88 毫秒",
            "若保盾保持基准时长，斜后甩盾多用 80 ms 仍领先约 7 ms，多用 120 ms 则落后约 33 ms。若两者都放慢，表内共同通过的各档仍是斜后甩盾先到。这里考察重新规划的动作时长，未注入随机指令延迟。",
        ),
        "armed/rush/window.csv   ·   20 retimings + 4 valve combinations   ·   2 ms / 1 ms",
    )


def costs():
    planes = sorted({r["distance_m"] for r in CROSS})

    def winner(d, k):
        return NAMES[min((a for a in CROSS if a["distance_m"] == d), key=lambda a: a[k])["name"]]

    page(
        "任务代价",
        "要抢时间、节省推进剂，还是减少关节正功？",
        "先淘汰越限、失稳、机体或喷流相交的轨迹，再在六个基准动作里选择。用时 T、等效耗剂 m 和关节正功 W 都只算到第一次通过该距离。",
        '<div class="math">J = ( w<sub>T</sub> ΔT / 1 s + w<sub>m</sub> Δm / 20 kg + w<sub>W</sub> ΔW / 100 kJ ) / ( w<sub>T</sub> + w<sub>m</sub> + w<sub>W</sub> )</div>'
        + "<p>每个差值都减去同一目标面、同一候选集合中该项的最小值。权重非负且至少一项为正。三个尺度是可调整的任务偏好。等权相当于愿意用 20 kg 推进剂或 100 kJ 正功交换一秒。</p>"
        + table(
            ["60 m 基准", "时间 / s", "耗剂 / kg", "正功 / kJ", "速度 / m·s⁻¹", "偏移 / m", "等权 J"],
            [
                [
                    NAMES[k],
                    f"{v['time_s']:.3f}",
                    f"{v['fuel_kg']:.2f}",
                    f"{v['work_kJ']:.1f}",
                    f"{v['speed_m_s']:.2f}",
                    f"{v['cross_m']:.3f}",
                    f"{v['score']:.3f}",
                ]
                for k, v in F.items()
            ],
            "compact",
            high=[NAMES["gentle"]],
        )
        + table(
            ["目标面", "只比时间", "只比推进剂", "只比正功", "三项等权"],
            [
                [f"{d} m", *[winner(d, k) for k in ("time_s", "fuel_kg", "work_kJ", "score")]]
                for d in planes
            ],
            "compact",
        )
        + f"<p>30 m 和 60 m 都在六口加速段内。到 100 m 时六台喷口均已按计划工作满 4.8 s，每条轨迹的加速段都计入 {O['burst_fuel_kg']:.1f} kg。耗剂差距缩小，保盾的低正功使它在等权时胜出。若要求脱盾，可以在查看器中先移除保盾选项。</p>"
        + "<p>将另外 13 条通过检查的变时长轨迹加入后，三种距离的等权选择不变。若在 60 米处要求偏移不超过 0.20 m，19 条中只剩强侧甩。交互页可调整任务权重、目标面和偏移上限，点选得分行可直接跳到过线状态。</p>"
        + box(
            "选择时还缺什么",
            "没有给失去盾牌、盾的后续漂移和防护价值定价。举臂松扣不需要主动甩出盾，仍要主动让开航路。若任务要求限制弃置物速度或横向偏移，可以先设硬约束再评分。",
        ),
        "armed/rush/crossings.json   ·   ms_rush_scores.py   ·   viewer/twin/ms/rush.js",
    )


def reach_geometry():
    p = RACK["wrist_locked"]
    a = get("draw/approach")
    d = DRAW["pickup"]
    assert a["witness_forearm_cap"] and a["around"]["first_wrist_contact_s"] is None
    page(
        "左肩刀架与可达性",
        "左手够得到，为什么还得弯腕？",
        "第三组从左手空着开始。左肩后方的刀柄轴线相对竖直方向向外倾约 10°。要握住刀柄，掌心必须到达杆轴，握持方向也要与杆轴一致。",
        pair(
            photo("rush_draw_reach", "图 27　左臂抬起，先让腕壳绕开刀柄。"),
            photo("rush_draw_grip", "图 28　4.24 s 握柄。固定座仍连在背包上。"),
        )
        + f"<p>沿用原骨架的左腕枢轴 Bone_{RACK['wrist']}，以 Bone_{RACK['anchor']} 为握点。拟合杆身两端的十四边形截面，得到轴长 {RACK['length_m']:.3f} m、半径 {RACK['radius_m']:.3f} m。把刀柄与端盖共 {len(RACK['indices'])} 个顶点从底座分离。握点选在从座端起 70% 处，出刃端朝向固定座。</p>"
        + "<h2>锁腕时存在几何下界</h2>"
        + '<div class="math">ρ ≥ h + L cos θ　　 θ ≥ arccos [ (ρ − h) / L ]</div>'
        + f"<p>ρ 是左肩到刀柄轴线的垂距，实测 {p['radius_m']:.3f} m。屈肘角 θ 从伸直起算，上臂长 L = {RACK['upper_m']:.3f} m。锁腕后，肘到掌心沿前臂的投影 h = {-RACK['palm_m'][2]:.3f} m。将肩到握点的向量投影到垂直杆轴的前臂方向，得到上式。转肩或沿刀柄滑动握点都不能突破这个下界。</p>"
        + table(
            ["握持条件", "屈肘", "弯腕", "结果"],
            [
                ["锁腕，原肘限位", "127.0°", "0°", f"最短还差 {p['shortfall_m']:.3f} m"],
                ["锁腕，下界构型", f"{p['elbow_min_deg']:.2f}°", "0°", "超限，且前臂碰肩甲"],
                [
                    "增加左腕俯仰",
                    f"{d['grip_pose_deg'][3]:.2f}°",
                    f"{d['grip_pose_deg'][5]:.2f}°",
                    "握持轴对正",
                ],
            ],
            "compact",
            high=["增加左腕俯仰"],
        )
        + box(
            "握得到还要走得通",
            f"从收臂姿态直接插值到握位，腕部外壳在 {a['direct']['first_wrist_contact_s']:.3f} s 先撞到刀柄。让上臂在路径中段相对直达轨迹多扭转 {a['around']['swing_deg']:.0f}°，再回到同一终点。{a['samples']} 个几何样本中的腕柄最小间隙为 {a['around']['wrist_gap_m'] * 1000:.1f} mm。",
        ),
        "gear/rx78/rack.json   ·   draw/approach.json   ·   ms_saber.py",
    )


def grip_event():
    a = DRAW["pickup"]
    r = a["change"]
    t, q = track("draw", "qpos")
    keep = (t >= 1.0) & (t <= 8.4)
    assert not get("draw/result")["surface"]["contacts"]
    page(
        "握持交接与串行动作",
        "怎样把 250 千克刀柄从背包转到手上",
        "三条取刀轨迹都在 0.56 秒向左后方开锁。母机反冲 0.08 m/s，盾速 1.65 m/s。先让左腕贴合，再沿轴线抽出刀柄。全程保留右手步枪。",
        pair(
            photo("rush_draw_pull", "图 29　5.24 s 抽出。白色刀柄已离开固定座。"),
            photo("rush_draw_proxy", "图 30　同一时刻的腕部与刀柄惯性模型。"),
        )
        + chart(
            [
                (label, color, dash, t[keep], np.degrees(q[keep, 7 + ix]))
                for label, color, dash, ix in [
                    ("左肩前抬", PINE, False, 0),
                    ("屈肘", BLUE, True, 3),
                    ("左腕俯仰", RUST, False, 5),
                ]
            ],
            [1, 2, 3, 4, 5, 6, 7, 8, 8.5],
            [-40, 0, 40, 80, 120, 160],
            "s",
            "°",
            "图 31　左臂的实测关节角。抽刀时肩、肘、腕一起运动，肩前抬角保持 128°。",
            marks=[(1.12, "伸手"), (4.24, "握柄"), (5.24, "抽出"), (7.2, "亮刃")],
            height=167,
        )
        + "<p>左腕增设 ±40° 俯仰自由度，扭矩上限 60 kN·m，限速 120°/s。从前臂原有质量中划出 600 kg 给手部。用八个等质量立方体近似刀柄。握紧瞬间各块的中心在两种描述中重合，局部转动惯量各向相同。只改变刀柄与哪一节刚体固连，保留所有位置和速度。</p>"
        + table(
            ["1 ms 复算", "交接线动量差", "交接角动量差", "动能差", "沿轴抽出"],
            [
                [
                    "串行",
                    f"{r['linear_Ns']:.2e} N·s",
                    f"{r['angular_Nms']:.2e} N·m·s",
                    f"{r['energy_J']:.2e} J",
                    f"{a['slide_m']:.3f} m",
                ]
            ],
            "compact",
        )
        + f"<p>串行时，前 {a['clear_s']:.2f} s 所有喷口关闭。刀柄脱座后再用 3 s 转姿，7.20 s 亮刃，{DRAW['ignition_s']:.2f} s 主推进点火。若直接改用预握组的强甩速度 0.18 m/s，延长的无喷口阶段会带来不同的初始角动量与转角，两档求解均找不到满足当前转姿指令的喷口分配。</p>"
        + box(
            "接触假设",
            "将握紧与解锁视为同步理想事件。略去手指接触、夹紧功和固定座摩擦。刀柄离座前仅豁免与自身插座的接触，仍检查腕壳、前臂、肩甲及其余躯体。",
        ),
        "draw/{result,refined}.json   ·   draw/rigs   ·   ms_draw.py",
    )


def powered():
    s = POWER["overlap"]
    g = POWER["pickup"]
    l = s["legs_deg"]
    t, u = track("powered", "u")
    start = (t > 3.80) & (t < 9.41)
    controls = get("powered/controls")
    assert not controls["final_legs_only"][1]["strict_pass"]
    page(
        "抽刀与加速并行",
        "手握住刀柄时，主推进就可以点火",
        "从 1.12 秒起，左手伸向背包，腿部预先调整，机体同时用肢体和姿态喷口做小回转。4.24 秒握柄点火，先沿轴抽出，再把刀臂向前送。8.32 秒进入固定开度。",
        pair(
            photo("rush_powered_grip", "图 32　4.24 s。左手握柄，六个大喷口开始加速。"),
            photo("rush_powered_foot", "图 33　5.56 s。左脚与盾接近，盾仍独立飞行。"),
        )
        + chart(
            [
                ("背包双口", PINE, False, t[start], u[start][:, [0, 3]].sum(1) * 0.001),
                ("足底四口", BLUE, True, t[start], u[start][:, [1, 2, 4, 5]].sum(1) * 0.001),
                ("姿控喷口", RUST, False, t[start], u[start, 6:].sum(1) * 0.001),
            ],
            [3.8, 4.5, 5, 5.5, 6, 6.5, 7, 7.5, 8, 8.5, 9, 9.5],
            [0, 100, 200, 300, 400],
            "s",
            "kN",
            "图 34　各组推力大小之和。腿姿和背包偏角会变化，计算前向加速度时需逐口投影。",
            marks=[(4.24, "点火"), (5.24, "抽出"), (7.20, "亮刃"), (8.32, "配平"), (9.04, "关机")],
            height=182,
        )
        + f"<p>握柄时左髋外展 {l[1]:.0f}°，右髋 {l[7]:.1f}°。左右膝分别屈曲 {l[3]:.1f}°、{l[9]:.1f}°。左脚内收避开盾，右脚外移提供配平力矩。背包喷管先在无推力时转到工作角。伸手阶段让肢体运动参与转姿，握柄后，控制器根据运动关节的动量预测维持目标朝向所需的外力矩。</p>"
        + "<h2>把整段推力分配与实时修正分开</h2>"
        + f"<p>先在 {s['control_intervals']} 个 40 ms 控制周期内规划各喷口出力。每个周期约束合力矩和供给上限，末端同时约束两个横向的位置和速度。目标偏向尽早获得沿航向冲量，同时给推进剂用量加罚。每次更新，再用当前角动量修正阀门开度，使修正量的绝对值之和尽可能小。</p>"
        + box(
            "在推力下能否抽出",
            f"姿控喷口总推力峰值 {s['peak_RCS_N'] / 1000:.2f} kN。握柄后机身姿态偏差峰值 {s['peak_after_grip_deg']:.5f}°，抽刀期间握点偏离轴线最多 {g['slide_error_m'] * 1000:.5f} mm。后者只反映理想导向和伺服跟踪的数值误差，不能用作实体机构公差。",
        ),
        "powered/refined.json   ·   ms_powered.py   ·   25 Hz valve updates",
    )


def choices_draw():
    tests = get("powered/controls")
    hip = tests["hip12"][1]
    single = tests["local"][1]
    a, b = DRAW["crossings"][1], POWER["crossings"][1]
    c = POWER["overlap"]
    hit = tests["final_legs_only"][1]["first_intersection"]
    rows = []
    for n in range(3):
        for label, r in [("先取刀", DRAW), ("边抽边冲", POWER)]:
            z = r["crossings"][n]
            ready = r.get("overlap", {}).get("trim_s", r["ignition_s"])
            rows.append(
                [
                    f"{z['distance_m']} m · {label}",
                    f"{z['time_s']:.3f}",
                    f"{z['speed_m_s']:.2f}",
                    f"{z['fuel_kg']:.2f}",
                    f"{z['work_kJ']:.1f}",
                    f"{z['cross_m']:.4f}",
                    "已配平" if z["time_s"] >= ready else "未亮刃",
                ]
            )
    page(
        "同一起姿的取刀对照",
        f"少用 {a['time_s'] - b['time_s']:.2f} 秒，多花多少？",
        f"在 60 米面，并行动作比先抽刀再冲刺早到 {(a['time_s'] - b['time_s']) / a['time_s']:.1%}，多用 {b['fuel_kg'] - a['fuel_kg']:.2f} kg 等效推进剂和 {b['work_kJ'] - a['work_kJ']:.1f} kJ 关节正功，过线速度反而低 {a['speed_m_s'] - b['speed_m_s']:.2f} m/s。时间优势来自动作重叠。",
        pair(
            photo("rush_powered_swing", "图 35　6.68 s。机体已加速，刀臂仍向前摆。"),
            photo("rush_powered_gate", "图 36　8.40 s。通过 60 米面，姿态已稳定。"),
        )
        + table(
            ["门线 · 动作", "用时 / s", "速度 / m·s⁻¹", "耗剂 / kg", "正功 / kJ", "偏移 / m", "刀臂"],
            rows,
            "compact",
            high=["60 m · 边抽边冲"],
        )
        + f"<p>并行方案通过 30 米比亮刃早 {(POWER['blade_s'] - POWER['t30_s']) * 1000:.0f} ms，不足一个控制周期。此时距配平还有 {c['trim_s'] - POWER['t30_s']:.2f} s。下一页再检验提前配平的方案。表中偏移取过线值，并行全程最多偏离 {POWER['max_cross_m']:.3f} m。</p>"
        + "<h2>三个对照，分别只改变一项</h2>"
        + table(
            ["条件", "左脚至盾最小净距", "通过 60 米", "滑行末横向速度"],
            [
                [
                    "并行，左髋 11°",
                    f"{c['foot_gap_m']:.3f} m",
                    f"{POWER['t60_s']:.3f} s",
                    f"{c['final_cross_speed_m_s']:.5f} m/s",
                ],
                [
                    "左髋改为 12°",
                    f"{hip['overlap']['foot_gap_m']:.3f} m",
                    f"{hip['t60_s']:.3f} s",
                    f"{hip['overlap']['final_cross_speed_m_s']:.5f} m/s",
                ],
                [
                    "只修正当前误差",
                    f"{single['overlap']['foot_gap_m']:.3f} m",
                    f"{single['t60_s']:.3f} s",
                    f"{single['overlap']['final_cross_speed_m_s']:.5f} m/s",
                ],
                ["提前采用最终腿姿", f"{hit['time_s']:.3f} s 相交", "中止评价", "中止评价"],
            ],
            "compact",
            high=["并行，左髋 11°"],
        )
        + box(
            "为什么保留 11°",
            f"12° 仅快 {(POWER['t60_s'] - hip['t60_s']) * 1000:.1f} ms，左脚余量却少了 {(c['foot_gap_m'] - hip['overlap']['foot_gap_m']) * 100:.1f} cm。净距来自独立运动的盾和脚部力学包围盒。末行是包围盒相交，外观网格未碰撞，不能据此断言真实机体必然碰盾。",
        ),
        "draw/refined.json   ·   powered/{refined,controls}.json   ·   1 ms",
    )


def quick_draw():
    gate = QUICK["crossings"][0]
    detail = QUICK["overlap"]
    margin = gate["time_s"] - detail["trim_s"]
    assert margin > 0.08 and QUICK["strict_pass"] and get("quick/result")["strict_pass"]
    check = get("quick/hip10_5")["attempts"][-1]
    hit = check["surface"]["exhaust"]["hits"]["measured/main_l/foot_l"]
    rows = []
    labels = {
        "original": "原并行方案",
        "pull_only": "只加快抽刀",
        "compressed": "再压缩五次曲线",
        "quick": "改为匀速前摆",
    }
    for r in get("quick/rates"):
        if r["dt_s"] != QUICK["dt_s"]:
            continue
        assert r["joint"] == "shoulder_pitch_l"
        rows.append(
            [
                labels[r["name"]],
                f"{r['pull_s']:.2f}",
                f"{r['turn_s']:.2f}",
                f"{r['speed_deg_s']:.2f}",
                f"{r['swing_ratio']:.1%}",
                f"{r['ready_margin_s']:+.3f}" if r["numerical_pass"] else "超速排除",
            ]
        )
    traces = []
    for label, key, color, dashed in [
        ("近距配平", "quick", PINE, False),
        ("原并行方案", "powered", RUST, True),
    ]:
        t, qv = track(key, "qvel")
        active = (t >= 4.8) & (t <= 8.4)
        traces.append((label, color, dashed, t[active], np.abs(np.degrees(qv[active, 6]))))
    page(
        "近距离取刀",
        "能在 30 米之前把刀臂稳住吗？",
        f"同样在 4.24 秒握柄点火。近距方案在 {QUICK['blade_s']:.2f} 秒亮刃，{detail['trim_s']:.2f} 秒完成配平，{gate['time_s']:.3f} 秒通过 30 米。比原并行方案晚到 {(gate['time_s'] - POWER['t30_s']) * 1000:.0f} 毫秒，过线前已有 {margin * 1000:.0f} 毫秒的配平余量。",
        pair(
            photo("rush_quick_lit", "图 37　6.32 s 亮刃，刀臂仍在向前摆。"),
            photo("rush_quick_gate", "图 38　通过 30 米时，刀轴已与航向一致。"),
        )
        + chart(
            traces,
            [4.8, 5.4, 6, 6.6, 7.2, 7.8, 8.4],
            [0, 25, 50, 75, 100],
            "s",
            "°/s",
            "图 39　左肩俯仰速率。两条轨迹峰值相同，近距方案在峰值附近保持更长时间。",
            marks=[(5.0, "出架"), (6.32, "亮刃"), (7.12, "配平")],
            height=157,
        )
        + "<p>维持原来的甩盾、伸手和取刀路线。左臂六个关节沿同一条关节空间直线前摆，前后各用 0.44 秒平滑变速，中间匀速 1.16 秒。腿部仍用五次曲线，喷口按新的关节动量重新配平。</p>"
        + table(
            ["数值对照", "抽刀 / s", "前摆 / s", "峰速 / °·s⁻¹", "占限", "余量 / s"],
            rows,
            "compact",
            high=["改为匀速前摆"],
        )
        + f"<p>余量为通过 30 米的时间减配平时间，左肩限速 95°/s。仅首末两行进入并行回放。近距方案过线时速度 {gate['speed_m_s']:.2f} m/s，耗剂 {gate['fuel_kg']:.2f} kg，正功 {gate['work_kJ']:.1f} kJ。相比先取刀再点火，早到 {DRAW['t30_s'] - gate['time_s']:.2f} 秒。</p>"
        + box(
            "左脚要同时避开盾和尾流",
            f"左髋外展 11° 时，左脚与自由盾的力学包围盒最小净距 {detail['foot_gap_m']:.3f} m。改成 10.5° 后，包围盒仍通过，但原网格显示左背包喷流在 {hit['first_s']:.2f} 至 {hit['last_s']:.3f} 秒扫到左脚，持续约 {hit['last_s'] - hit['first_s']:.2f} 秒。",
        ),
        "quick/{refined,hip10_5}.json   ·   quick/rates.csv   ·   ms_quick.py",
    )


def audit():
    runs = get("rush/summary")
    accepted = [r for r in runs if r["both_pass"]]
    assert len(accepted) == 6 and len(runs) == 10
    tests = [record(k, f) for k in R for f in ("result", "refined")]

    def high(key):
        return max(r[key] for r in tests)

    page(
        "验证与复算",
        "这些结论适用到哪里",
        "零重力、无气动力、无外部接触的单次冲刺。MuJoCo 自由基座采用四阶 Runge–Kutta 积分。力学模型负责惯量、关节与接触，原始外观用来复核装备、喷口和几何路径。",
        pair(
            photo("rush_mechanics", "图 40　预握组冲刺的简化力学模型。"),
            photo("rush_end", "图 41　关机一秒后，机身和自由盾仍在分离。"),
        )
        + table(
            ["六条基准轨迹", "两档中最不利读数", "验收量"],
            [
                [
                    "点火姿态 / 刀轴误差",
                    f"{high('error_deg'):.5f}° / {high('blade_error_deg'):.5f}°",
                    "各小于 0.01°",
                ],
                [
                    "关节力矩 / 速率占限",
                    f"{high('peak_torque_ratio'):.2%} / {high('peak_joint_rate_ratio'):.2%}",
                    "各不超过 100%",
                ],
                ["全程线动量残差", f"{high('balance_Ns'):.2e} N·s", "小于 0.1 N·s"],
                ["全程角动量残差", f"{high('balance_Nms'):.2e} N·m·s", "小于 0.1 N·m·s"],
                ["能量收支残差", f"{high('balance_J'):.2e} J", "小于 0.1 J"],
                [
                    "关机速度两档差",
                    f"{max(v['speed_diff_m_s'] for v in accepted):.2e} m/s",
                    "2 ms 对 1 ms",
                ],
            ],
            "compact",
        )
        + "<p>按实际阀门推力积分，除以 220 s × 9.80665 m/s² 得等效耗剂。机体质量及惯量在一次燃烧内固定。关节正功逐电机积分 max(τ q̇, 0)，不回收负功，不包括静态保持、计算、散热和军刀功率。</p>"
        + "<p>检查按时间采样，未证明两帧之间完全无交叠。喷口能力、额外姿控口、惯量和接触刚度均为建模假设。控制器知道当前载荷和完整状态，没加入传感器噪声、阀门延迟、推进剂晃动或结构弹性。</p>"
        + f"<p>另核对 13 条变时长轨迹与三种取刀过程。并行动作在 2 ms 和 1 ms 步长下的 60 米用时相差 {abs(get('powered/result')['t60_s'] - POWER['t60_s']) * 1e6:.3f} 微秒。这是固定参数下的数值收敛检查。真实机体即使能实现这套动作，时间的不确定性也会大得多。</p>"
        + box(
            "复算入口",
            "见同目录 README.md。rush/rigs 存放两组 URDF、带接触的 MJCF 和自由盾。每个动作有输入与粗细两档结果。通过的动作另存配平、轨迹与可续算的末态。报告附图均取自用户提供的模型和相应轨迹。",
        ),
        "armed/README.md   ·   ms_rush.py   ·   ms_rush_window.py   ·   scripts/ms_armed_report.py",
    )


if __name__ == "__main__":
    for part in (
        cover,
        mount,
        guard,
        impulse,
        timing,
        contact,
        sequence,
        control,
        trim,
        mismatch,
        blade,
        rejection,
        distance,
        window,
        costs,
        reach_geometry,
        grip_event,
        powered,
        choices_draw,
        quick_draw,
        audit,
    ):
        part()
    print_supplement(
        PAGES,
        ROOT,
        cover="AMBAC · RX-78-2 甩盾、转姿与冲刺",
        heading="AMBAC  /  RX • 78",
        extra_css="ms_armed_report.css",
    )
