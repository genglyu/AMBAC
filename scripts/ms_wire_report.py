"""Rebuild the AMBAC supplement from measured data, numerical runs and test captures."""

import numpy as np
from ms_report import (
    BASE,
    BLUE,
    GOLD,
    GRID,
    INK,
    PINE,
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
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

DEST = BASE / "tether"
NAMES = dict(rx78="高达", zaku="扎古", ball="铁球", oggo="食人魔", zeong="吉翁号")
TASKS = dict(mixed="复合", axial="轴向", reverse="反向", lateral="侧漂", spin="自旋")
TRIM = pick("trim/summary", "id")
MESH = pick("trim/mesh", "id")
F = pick("trim/authority/summary", "id")
W = pick("tether/summary", "id")
G = read("trim/guard/results")
B = read("trim/guard/branch/results")
D = read("tether/dual/result")
H = read("tether/dual/refined")
PAGES = []


def page(label, title, lead, content, path):
    PAGES.append((label, title, lead, content, path))


def series(key):
    with np.load(BASE / (key + ".npz")) as z:
        return dict(z)


def stat(x, n=2):
    return f"{x:.{n}f}"


def part(name, caption):
    return photo("lab_" + name, caption)


def detail(head, text):
    return f"<h2>{head}</h2><p>{text}</p>"


def sm(text):
    return f'<p class="small">{text}</p>'


def row(key, v):
    return [TRIM[f"{key}_{t}_{v}"] for t in TASKS]


def mean(key, v, n):
    return np.mean([r[n] for r in row(key, v)])


def field_table(cases):
    return table(
        ["构型", "最小", "面积均值", "最大", "≥ 0.5 占比", "向前", "向上"],
        [
            [
                label,
                *[stat(F[k][j], 3) for j in ("min_m_s2", "mean_m_s2", "max_m_s2")],
                stat(F[k]["area_05_pct"], 1) + "%",
                stat(F[k]["forward"], 3),
                stat(F[k]["up"], 3),
            ]
            for k, label in cases
        ],
        "compact",
        high=("全身举盾", "允许摆转", "0.5 s 预摆"),
    )


def cover():
    d = F["rx78_cover"]
    e = F["rx78_sealed"]
    counts = [
        (
            f"{100 * (d['mean_m_s2'] / e['mean_m_s2'] - 1):.1f}%",
            "左肩两口可用时，相同举盾终态的球面平均加速度增幅。",
        ),
        ("0.159%", "扎古一次反向制动中，左足截住的喷流截面峰值估计。"),
        (f"{D['duration_s']:.1f} s", "吉翁号两手各伸出 24 米、横移 1 米，再回收锁合的全程时间。"),
    ]
    nav = [
        (2, "数据与判定"),
        (3, "肩甲与百叶窗"),
        (4, "举盾与配平"),
        (5, "联动方式的影响"),
        (6, "背包与足底"),
        (7, "胸背和裙底"),
        (8, "铁球与食人魔"),
        (9, "全向能力"),
        (10, "五机制动"),
        (11, "外缘擦流"),
        (12, "动量回传"),
        (13, "有线手与卷扬"),
        (14, "控制时序"),
        (15, "母机稳定"),
        (16, "捕获与接续"),
        (17, "时间和消耗"),
        (18, "对接余量"),
        (19, "母机故障"),
        (20, "成功记录"),
        (21, "失败对照"),
        (22, "复算与边界"),
    ]
    page(
        "研究增补  ·  五机换装复验 02",
        "肩甲转动、喷流擦碰与有线回收",
        "五台机体的零重力仿真  /  从实际挂点到可执行的关节和推进器指令",
        pair(
            part("guard", "高达以右臂和双腿配平举盾动作。蓝色半透明体是研究用矩形盾。"),
            part("wire", "吉翁号双手驻留。连线表示两个导缆点之间的弦，显示线宽经过放大。"),
        )
        + '<div class="findings">'
        + "".join(f"<div><strong>{n}</strong><p>{s}</p></div>" for n, s in counts)
        + "</div>"
        + detail(
            "哪一部分是肢体动作的贡献",
            "无外力矩、初始总角动量为零时，右臂与双腿能抵消举盾引起的躯干转动。纯内部动作不能消掉已有的整机角动量，也不能制止系统质心漂移。失稳恢复要分配真实喷口，放出有线手后还要补偿张力。",
        )
        + box(
            "如何读这些数值",
            "外观提供尺寸、骨点和遮挡表面。质量分配、出力、矢量范围和材料容限均按试验假设处理。新增喷口共用原有推力预算。",
        )
        + '<h2>按问题查阅</h2><div class="nav">'
        + "".join(f'<a href="#p{i}"><b>{i:02d}</b>{s}</a>' for i, s in nav)
        + "</div>",
        "AMBAC  /  RESEARCH SUPPLEMENT  02   ·   2026.12",
    )


def protocol():
    active = [r for r in TRIM.values() if "both_pass" in MESH[r["id"]]]
    assert len(active) == 75 and all(MESH[r["id"]]["both_pass"] for r in active)
    assert all(r["passed"] for r in TRIM.values())
    variants = [
        ("RX-78-2", "18.0 m", "60.0", "每肩两口，双背包可摆转", "4"),
        ("MS-06", "17.5 m", "74.5", "双背包可摆转，两足各一口", "7"),
        ("RB-79", "12.8 m", "25.0", "炮座旁四向小口", "2"),
        ("MP-02A", "7.8 m", "57.8", "两端各三口，桶身两口", "1"),
        ("MSN-02", "17.3 m", "231.9", "裙底七口，胸背四口，手部八口", "0"),
    ]
    page(
        "方法  /  建模和验收",
        "把喷口位置、允许点火和出力分开",
        "外观网格决定从哪里量、喷流会碰到什么。独立的简化刚体决定质量、惯量、关节负荷和接触冲量。",
        table(["档案", "标尺", "基准质量 t", "本轮变更", "额外封阀数"], variants, "method")
        + sm(
            "沿用前版尺度与总量假设。高达和扎古用头顶高，铁球及吉翁号用全高，食人魔用包装设定高。质量不含本次另装的 3 吨盾。末列只统计试验前额外屏蔽的辅助口。"
        )
        + detail(
            "每个出口只结算一次",
            "在机体坐标中，X 向前，Y 向左，Z 向上。圆环拟合中心和法线，矩形由顶点或纹理边界定位。回放箭头指向排气，记录的 n 是反作用力方向。用 F = u n、τ = (p − c) × F 计算相对即时质心的力矩。",
        )
        + "<p>喷口随连杆运动。预瞄用一组可行方向预测，再按每个物理阀门的真实朝向和作用点重求开度。舵机受摆角和速率限制。机身辅助口共享原推力预算的 10%，没有按新增口数增加总推力。按固定比冲 220 s 估算耗剂，积分中保持机体质量不变。</p>"
        + detail(
            "分三层验收",
            "第一层用 MuJoCo 零重力自由基座、关节驱动与自接触求运动。控制周期 40 ms，通常以 10 ms 步长做四阶积分，再用 5 ms 重放。第二层在简化外形上检查喷流和动力学余量。第三层将实际开阀记录投到原三角网格上，复查整个喷流截面。",
        )
        + table(
            ["制动试验", "数量", "验收口径"],
            [
                ["参数与布置对照", "100", "动力学均完成，其中 15 组在基础步长无网格喷流相交"],
                ["严格避让及预摆等", "50", "两种步长均满足制动、保持和无喷流相交要求"],
                ["允许短时外缘擦碰", "25", "两种步长均在额度内，22 组无网格相交"],
            ],
            "align compact",
        )
        + box(
            "适用范围",
            "100 组参数对照保留旧的辅助喷口或未筛除的几何冲突。五机主比较采用另外 75 组。制动、持盾和有线手各自有不同的载荷与判据，不把它们合成一个通过率。",
        ),
        "ms_points.json   ·   plants/*/revision.json   ·   trim/mesh.json",
    )


def shoulder():
    m = read("trim/branches")["rx78"]
    z = series("trim/guard/ambac")
    rows = []

    def fmt(v):
        return " / ".join(f"{x:+.3f}" for x in v)

    for i in (0, 117, 200, 400):
        rows.append(
            [
                f"{z['t'][i]:.2f}",
                fmt(z["shoulder_mouth"][i, 0]),
                fmt(z["shoulder_reaction"][i, 0]),
                str(z["left_clear"][i].sum()) + " / 2",
            ]
        )
    page(
        "高达  /  RX-78-2",
        "肩部百叶窗跟着哪一根骨骼走",
        "两侧各两个出口。肩甲跟随肩关节，前臂单独屈伸时，肩口的安装点不会跟着肘部移动。",
        pair(
            part("grille", "左肩同一斜面上的两个深色窗口。箭头沿排气方向，白色标出所选口。"),
            part("rx78", "左右肩口独立开阀。每侧两个窗口平行，因作用点不同而产生不同的力矩。"),
        )
        + detail(
            "核对模型、独立骨架和动作文件",
            "左肩父节点 12 同时连接上臂 13 与装甲 23，右肩对应 25、26 和 35。肩甲分别有 274 和 270 个带权顶点。肩甲在各片段内相对父节点保持定向，片段间存在不同偏置。上臂有额外的局部转动。",
        )
        + table(
            ["片段", "父节点 12", "上臂 13", "肩甲 23", "父节点 25", "上臂 26", "肩甲 35"],
            [
                [k, *[stat(c[str(j)]["from_first_deg"]) + "°" for j in (12, 13, 23, 25, 26, 35)]]
                for k, c in m["clips"].items()
            ],
            "compact",
        )
        + sm(
            "表中数值为片段内各节点局部姿态相对第一帧的最大角差。通用重定向片段只用于辨认骨骼层级，不给求解器提供关节轨迹、角度上限或出力。"
        )
        + detail(
            "用纹理定位，用骨骼传力",
            "两个窗口位于同一网格面。按贴图深色带边界做 UV 插值，估计口面约 0.445 × 0.187 m 和 0.453 × 0.187 m，中心相隔 0.500 m。按斜面法线排气，零位向外下倾 29.4°。每口上限假设为 9.07 kN。",
        )
        + table(
            ["举盾时刻 s", "左肩前口中心  X / Y / Z  (m)", "反力单位向量  X / Y / Z", "无遮挡"],
            rows,
            "compact",
        )
        + sm(
            "位置和方向用机身坐标表示。两口替换原同侧两枚假设辅助口。失去上臂时，对应两个阀门和力臂一起从可用拓扑移除。"
        ),
        "trim/branches.json   ·   trim/guard/ambac.npz   ·   ms_scan.py",
    )


def guard():
    a = series("trim/guard/ambac")
    end = a["t"] <= 4.0
    t = a["t"][end]
    q = np.rad2deg(a["qpos"][end, 7:])
    curves = chart(
        [
            ("左肩外展", PINE, False, t, q[:, 1]),
            ("左肘屈曲", BLUE, False, t, q[:, 3]),
            ("左前臂旋转", RUST, False, t, q[:, 4]),
            ("右肩俯仰", INK, True, t, q[:, 5]),
            ("左膝屈曲", GOLD, True, t, q[:, 12]),
        ],
        [0, 1, 2, 3, 4],
        [-20, 0, 40, 80, 120],
        "s",
        "关节角 / °",
        "从独立积分得到的关节角。分两段做五次时间插值，中间姿势短暂停稳。",
        marks=[(1.17, "两口让开"), (2, "外展到位")],
        height=175,
    )
    rows = []
    for tag, name in [("isolated", "只动左臂"), ("ambac", "全身配平"), ("rcs", "姿态喷口")]:
        d = G[tag]
        rows.append(
            [
                name,
                stat(d["route_s"], 1),
                f"{d['peak_angle_deg']:.6f}",
                stat(d["fuel_kg"]),
                stat(d["work_kJ"]),
                f"{d['initial_direction_cover'] * 100:.1f}%",
            ]
        )
    page(
        "高达  /  载荷路径",
        "先外展再转盾，给左肩留出排气空间",
        "3 吨盾牌固定在左前臂。直接从臂侧抬到胸前，1.86 秒时就会穿入躯干。先向外送，再转前臂，可以绕开躯干与腿。",
        '<div class="trio">'
        + part("side", "0 s　盾在臂侧，双口被挡。")
        + part("lift", "2 s　肩外展 80°，盾离开身体。")
        + part("guard", "4 s　左肘 100.6°，前臂转 114°。")
        + "</div>"
        + curves
        + detail(
            "同一个左臂目标，三种补偿方式",
            "右臂、髋与膝按当前惯量分担角动量。举盾后不要求全身复位。姿态喷口方案保持其余关节不动，4 秒轨迹在第 0.04 秒遇到分配不可行，表中列出成功的 10 秒轨迹。",
        )
        + table(
            ["控制方式", "动作 s", "机身峰值 °", "耗剂 kg", "关节正功 kJ", "正面覆盖"],
            rows,
            "compact",
            high=("全身配平",),
        )
        + sm(
            "覆盖率为沿初始正前方向投影时，位于胸前的 2.7 × 4.5 米测试窗被盾遮住的比例。用 270 × 450 条平行射线计数。它没有描述抗冲击性能。"
        )
        + box(
            "举盾同时还能点火",
            "4 秒全身配平记录从 1.17 秒起两口连续无遮挡，盾与机体网格最小间隙为 194 毫米。10 秒喷口补偿记录中，左肩前、后两口实际输出 3.96 和 2.06 kN·s。",
        ),
        "trim/guard/{results.json,ambac.npz,isolated.npz,rcs.npz}",
    )


def branch():
    a = series("trim/guard/ambac")
    b = series("trim/guard/branch/ambac")
    delta = np.linalg.norm(a["shoulder_mouth"][-1, 0] - b["shoulder_mouth"][-1, 0])
    theta = np.rad2deg(np.arccos(a["shoulder_reaction"][-1, 0] @ b["shoulder_reaction"][-1, 0]))
    p = series("trim/authority/rx78_cover")
    s = series("trim/authority/rx78_sealed")
    grid = series("trim/authority/grid")
    diff = p["a"] - s["a"]
    j = diff.argmax()
    i = p["names"].tolist().index("main_r")
    frac = 100 * grid["weight"][diff > 1.0e-6].sum()
    page(
        "高达  /  反事实对照",
        "肩甲是否跟随上臂扭转，结果相差多少",
        "两种绑定均跟随肩部俯仰和外展。主方案也随上臂绕长轴扭转，对照把肩甲和双口装在扭转轴之前。其余质量和轨迹目标不变。",
        table(
            ["安装方式", "让开时间 s", "左肩前口反力方向 X / Y / Z", "10 s 耗剂 kg"],
            [
                [
                    name,
                    stat(d["ambac"]["first_continuously_clear_s"]),
                    " / ".join(f"{x:+.3f}" for x in z["shoulder_reaction"][-1, 0]),
                    stat(d["rcs"]["fuel_kg"]),
                ]
                for name, d, z in [("三轴跟随", G, a), ("双轴跟随", B, b)]
            ],
            "compact",
        )
        + sm(
            f"时间和方向取 4 秒全身配平轨迹。终点左肩前口位置相差 {delta:.3f} m、方向相差 {theta:.1f}°。最后一列另用 10 秒喷口补偿轨迹。双轴方案也通过两种步长复算。"
        )
        + detail(
            "只关闭左肩两口，判断它们是否有用",
            "固定 63 吨带盾模型的关节形状，在 2,562 个方向上保持零角加速度和零关节加速度。允许矢量喷口从冷态预摆 0.5 秒。表中的加速度单位均为 m/s²。",
        )
        + field_table(
            [
                ("rx78_plate", "臂侧挂盾"),
                ("rx78_cover", "全身举盾"),
                ("rx78_sealed", "同姿封左肩"),
                ("rx78_branch", "双轴举盾"),
                ("rx78_holding", "其余关节不动"),
            ]
        )
        + f"<p>仅恢复左肩两口后，{int(np.sum(diff > 1.0e-6)):,} 个方向有提升，覆盖球面面积的 {frac:.1f}%。改善最大处的方向为 ({', '.join(f'{v:.3f}' for v in grid['direction'][j])})。该处右背包出力由 {s['u'][j, i] * 0.001:.1f} 增至 {p['u'][j, i] * 0.001:.1f} kN，合加速度由 {s['a'][j]:.3f} 增至 {p['a'][j]:.3f} m/s²。肩口提供了配平所需的力矩。</p>"
        + detail(
            "角动量配平的适用条件",
            "初始总角动量为零、无外力矩时，把瞬时角动量矩阵分成左臂和其余关节两组。用加权最小二乘解其余关节速度，保留髋关节余量。独立动力学积分不锁死躯干。",
        )
        + '<div class="math">B<sub>余</sub>(q) q̇<sub>余</sub> = − B<sub>左臂</sub>(q) q̇<sub>左臂</sub></div>'
        + box(
            "校准比小数位更重要",
            "把 3 吨盾改为 2.4 或 3.6 吨，照搬原轨迹会偏转 3.22° 或 2.98°。按新载荷重算，两组在 5 ms 步长下的峰值均小于 0.000002°。惯量模型保持理想化。",
        ),
        "trim/guard/branch/   ·   trim/authority/rx78_{cover,branch,sealed}.npz",
    )


def mainjets():
    curves = []

    def sole_impulse(key, mode):
        impulse = 0.0
        for trial in row(key, mode):
            name = "trim/" + trial["id"]
            names = read(name + "/feedback")["port_names"]
            ids = [i for i, n in enumerate(names) if n.startswith("sole")]
            with np.load(BASE / (name + "/flight.npz")) as flight:
                impulse += np.diff(flight["t"]) @ flight["u"][:-1, ids].sum(axis=1)
        return impulse * 0.001

    for k, col in [("rx78", PINE), ("zaku", RUST)]:
        data = series("trim/" + k + "_reverse_screen/flight")
        t = data["t"]
        w = t <= 1.2
        angle = np.rad2deg(np.arccos(np.clip(data["gimbal"][w, 0, 2], -1.0, 1.0)))
        curves.append((NAMES[k] + "左背包", col, False, t[w], angle))
    modes = [("frozen", "背包封阀"), ("screen", "冷态摆转"), ("ready", "预摆起步")]
    result = [
        [
            NAMES[k] + " · " + label,
            *[stat(mean(k, v, n)) for n in ("cutoff_s", "fuel_kg", "work_kJ")],
            stat(sum(z["main_Ns"] for z in row(k, v)) * 0.001, 1),
            stat(sole_impulse(k, v), 1),
        ]
        for k in ("rx78", "zaku")
        for v, label in modes
    ]
    page(
        "高达与扎古  /  连续矢量控制",
        "背包从冷态摆出，足底先接手制动",
        "主喷管绕各自的模型枢轴转动，喷口位置和力臂随之变化。反向制动从零位开始时，两机在第一拍都用了左足喷口。",
        place(
            "lab_zaku",
            "扎古两台背包喷管与左右足底喷口。青色表示当前点火。",
            detail(
                "总偏转角不叠加",
                "两机均设最大偏转 15°、最大速率 30°/s。背包预摆的 14° 和 12° 已占用其中的行程。高达有四个足底口，扎古有两个，随腿和脚转动。",
            )
            + "<p>冷态允许先空摆。高达前向斜率达到 13° 对应值、扎古达到 12° 对应值后，仍须满足侧偏和遮挡约束。</p>",
        )
        + chart(
            curves,
            [0, 0.2, 0.4, 0.6, 0.8, 1, 1.2],
            [0, 5, 10, 15],
            "s",
            "相对零位偏转 / °",
            "实际阀门首次开主喷的时刻为高达 0.48 秒、扎古 0.44 秒。反向制动中左喷口中心最大移动 0.260 和 0.149 米。",
            height=146,
        )
        + table(
            ["机体与模式", "关机 s", "耗剂 kg", "正功 kJ", "背包 kN·s", "足底 kN·s"],
            result,
            "compact",
            high=("高达 · 冷态摆转", "扎古 · 冷态摆转"),
        )
        + sm(
            "末两列对五次飞行的各口冲量标量求和，前面三列取均值。背包封阀组仍可用足底和辅助口。预摆组把准备动作置于计时前。"
        )
        + "<p>每机在预备姿势分别扫描左右喷管的俯仰和侧偏，共 3,398 个单管样本。保守角域保留高达 438 和扎古 778 个样本，均通过外形检查。扎古的两类补充辅助口另沿原轴线向外移了 0.22 m，属于安装假设。</p>",
        "trim/{rx78,zaku}_fan.csv   ·   trim/*_reverse_screen/   ·   ms_vector.py",
    )


def torso():
    deployed = row("zeong", "deployed")
    variants = [("fixed", "固定方向"), ("trim", "常规微调"), ("deployed", "展开后舱")]
    rows = [
        [
            tag,
            stat(mean("zeong", v, "cutoff_s"), 3),
            stat(mean("zeong", v, "fuel_kg")),
            *[
                stat(sum(d[k] for d in row("zeong", v)) * 0.001, 1)
                for k in ("main_Ns", "chest_Ns", "back_Ns")
            ],
        ]
        for v, tag in variants
    ]
    page(
        "吉翁号  /  MSN-02",
        "七个裙底主喷口，四个胸背单轴方口",
        "腰部圆形结构作为武器标记，推力始终为零。胸前与背后各两个矩形出口按斜面法线向下排气，控制量只有前后俯仰。",
        pair(
            part("deploy", "背部方口与裙底七口分开控制。裙底采用固定唇缘、内部偏流的假设。"),
            part("rear", "背后方口局部。后舱可绕模型骨骼转动，青色箭头表示排气。"),
        )
        + detail(
            "收拢状态与展开假设",
            "裙底前两口允许 3.9°、后五口允许 8° 的两轴微调。胸前基准向前偏离铅直约 15°，后口向后偏约 12.12°，口面约 0.643 × 1.196 m。以 0.25° 扫描网格，检查出口与裙甲之间的视线。",
        )
        + table(
            ["方口", "相对基准的运动范围", "首次无相交样本", "控制器开阀区间"],
            [
                ["胸前", "前后各 15°", "向前再偏 5.75°", "向前再偏 12.5° 至 15°"],
                ["后背收拢", "前后各 12°", "范围内没有", "封阀"],
                ["后背展开", "转舱 48° 再微调 ±12°", "向后再偏 26°", "向后再偏 36° 至 60°"],
            ],
            "compact",
        )
        + sm(
            "背部 33、34 号骨骼在配套片段中转动约 57° 至 60°。据此另测可展开后舱。该动作的载荷能力、舱体内部空间及结构强度还未验证。"
        )
        + table(
            ["五项制动", "均时 s", "均耗 kg", "裙底合计", "胸口合计", "背口合计"],
            rows,
            "compact",
            high=("常规微调",),
        )
        + sm(
            "后三列为五项飞行的累计冲量，单位 kN·s。这里三组都通过基础网格审查，常规微调与第 10 页吉翁号严格组是同一设定。"
        )
        + box(
            "收益依任务方向变化",
            f"展开后舱后，背口合计约 158.0 kN·s，其中侧漂一项就用了 {deployed[3]['back_Ns'] * 0.001:.1f} kN·s。常规模式不靠后口也能完成这五项制动。",
        ),
        "trim/torso.csv   ·   plants/zeong_ms_wire/revision.json   ·   trim/zeong_*",
    )


def pods():
    rows = []
    for k, lab in (("ball", "upper_ring_Ns"), ("oggo", "barrel_end_Ns")):
        rows.append(
            [
                NAMES[k],
                *[stat(z[lab] * 0.001, 3) for z in row(k, "screen")],
                stat(sum(z[lab] for z in row(k, "screen")) * 0.001, 3),
            ]
        )
    page(
        "铁球与食人魔  /  RB-79、MP-02A",
        "可见的圆口，哪些能在当前装配下使用",
        "把圆心、口径、排气轴和开阀许可分开登记。标记保留在原几何位置，喷流穿过附件的出口默认关闭。",
        place(
            "lab_ball",
            "炮座附近四个方向口。侧下方蓝色标记是旧测绘中的候选口。",
            detail(
                "铁球的炮座上方存在遮挡",
                "由 44 至 47 号定位骨和环形顶点确定四个小圆口，半径约 0.246 m。前、左、右三口可用。后向排气会扫到上方组件，按炮座固定的当前姿势封阀。",
            )
            + "<p>四个方向口取代四枚补充辅助口。保持测试炮管角度不变，未尝试抬炮解锁后口。</p>",
        )
        + place(
            "lab_oggo",
            "两端各三口，另记桶身中部两口。图中大型多孔附件不计作喷口。",
            detail(
                "食人魔的八个补充测点",
                "两端各三口约相隔 120°，半径约 0.122 m。左端前后两口被侧面负载挡住。中部两个圆口的半径约 0.178 m，起始喷流与桶壁重叠。基准模型只开放四个端口。",
            )
            + "<p>另设中部口面外延 0.20 m 的导流管对照。两口合计只用约 30 N·s，五次制动平均耗剂少约 0.004 kg。</p>",
        )
        + "<h2>新增定位的小口实际用了多少</h2>"
        + table(["部位", *TASKS.values(), "合计"], rows, "compact")
        + sm("单位 kN·s。铁球取四个炮座口之和，食人魔取六个端口之和。相交禁用的阀门计零。")
        + box(
            "不能从单一视角推出全向性",
            "两机的球面平均加速度分别为 0.502 和 0.555 m/s²。这些结果包含研究模型补充的辅助口，单靠外观能直接定位的出口，覆盖面明显收缩。",
        ),
        "trim/openings.csv   ·   plants/{ball_ms_crown,oggo_ms_rcs,oggo_ms_duct}/",
    )


def map_panel():
    # Equal area bins in (azimuth, sin(elevation)). Nearest sample only.
    width, height = 160, 58
    u, z = np.meshgrid(
        (np.arange(width) + 0.5) * np.pi * 2 / width - np.pi,
        1.0 - (np.arange(height) + 0.5) * 2.0 / height,
    )
    xy = np.sqrt(1.0 - z * z)
    points = np.stack((xy * np.cos(u), xy * np.sin(u), z), -1)
    ids = cKDTree(series("trim/authority/grid")["direction"]).query(points)[1]
    bins = [0, 0.15, 0.25, 0.35, 0.5, 0.75, 1, 2, 4, 8]
    colors = [
        "#192e51",
        "#244777",
        "#1f6493",
        "#128b9c",
        "#35a89d",
        "#85c795",
        "#e9d16d",
        "#ef9246",
        "#bb512a",
    ]
    legend = (
        '<svg viewBox="0 0 674 34">'
        + "".join(
            f'<rect x="{22 + 70 * i}" y="1" width="70.25" height="12" fill="{c}"/>'
            for i, c in enumerate(colors)
        )
        + "".join(
            f'<text x="{22 + 70 * i}" y="30" text-anchor="middle">{k:g}</text>'
            for i, k in enumerate(bins)
        )
        + "</svg>"
    )
    figures = []
    for key, label in [
        ("rx78_swing", "高达"),
        ("zaku_swing", "扎古"),
        ("ball_swing", "铁球"),
        ("oggo_swing", "食人魔"),
        ("zeong_swing", "吉翁号"),
        ("rx78_cover", "高达 · 全身举盾"),
    ]:
        a = series("trim/authority/" + key)["a"]
        b = np.searchsorted(bins, a[ids], side="right") - 1
        assert b.min() >= 0 and b.max() < len(colors)
        paths = [[] for _ in colors]
        for j, y in enumerate(b):
            edges = np.r_[0, np.where(np.diff(y) != 0)[0] + 1, width]
            for start, end in zip(edges[:-1], edges[1:], strict=True):
                paths[y[start]].append(f"M{start},{j}H{end}v1H{start}Z")
        ink = "".join(
            f'<path d="{"".join(seq)}" fill="{col}"/>'
            for seq, col in zip(paths, colors, strict=True)
            if seq
        )
        axes = "".join(
            f'<text x="{24 + 72 * i}" y="125" text-anchor="middle">{v}</text>'
            for i, v in enumerate(["后", "右", "前", "左", "后"])
        )
        figures.append(f"""<figure><div class="place"><b>{label}</b><span>≥ 0.5　{F[key]["area_05_pct"]:.1f}%</span></div>
        <svg viewBox="0 0 328 128" role="img" aria-label="{label} 的全向加速度">
        <g transform="translate(24 2) scale(1.8)" shape-rendering="crispEdges">{ink}</g>
        <path d="M24 54h288 M96 2v104 M168 2v104 M240 2v104" stroke="white" stroke-opacity=".54" stroke-dasharray="3 3" fill="none"/>
        <text x="2" y="13">上</text><text x="2" y="59">平</text><text x="2" y="106">下</text>{axes}</svg></figure>""")
    return f'<div class="atlas">{legend}<div class="tiles">{"".join(figures)}</div></div>'


def authority():
    rows = []
    for k, name in NAMES.items():
        a, b, v = [F[k + "_" + tag] for tag in ("instant", "swing", "visible")]
        rows.append(
            [
                name,
                stat(a["mean_m_s2"], 3),
                stat(b["mean_m_s2"], 3),
                stat(b["min_m_s2"], 3),
                stat(b["max_m_s2"], 3),
                str(v["nonzero"]) + " / 2,562",
            ]
        )
    page(
        "机动性  /  固定姿势的方向采样",
        "预摆能提高均值，薄弱方向仍然存在",
        "每个方向独立从同一姿势出发。颜色表示保持机身和关节角加速度为零时，已求得并正向复核的平动加速度，单位 m/s²。",
        map_panel()
        + sm(
            "横轴为方位，纵轴为仰角正弦。等面积网格取最近方向的数值。标注百分比由球面网格面积加权。上图均允许 0.5 秒预摆。"
        )
        + table(
            ["预备姿势", "立即均值", "预摆均值", "预摆最小", "预摆最大", "只留测绘口有解"],
            rows,
            "compact",
        )
        + "<p>每组 2,562 个方向，共 22 个构型。先找可达朝向，重新按真实阀门求解，再向 MuJoCo 输入同一组力与关节力矩。给出的值是实际找到的可行值，未证明全局最优。末列关闭未测绘的辅助口，保留模型上的候选口。零表示这些采样和控制条件下未找到非零解。</p>",
        "trim/authority/{grid.npz,summary.csv}   ·   ms_authority.py",
    )


def braking():
    rows = []
    for key, label in NAMES.items():
        for n, task in TASKS.items():
            s, b = [TRIM[f"{key}_{n}_{v}"] for v in ("screen", "brief")]
            rows.append(
                [
                    label + " · " + task,
                    stat(s["cutoff_s"]),
                    stat(s["fuel_kg"]),
                    stat(s["work_kJ"], 3),
                    stat(b["cutoff_s"]),
                    stat(b["fuel_kg"]),
                    f"{b['fuel_kg'] - s['fuel_kg']:+.3f}"
                    if abs(b["fuel_kg"] - s["fuel_kg"]) >= 0.0005
                    else "≈ 0",
                ]
            )
    page(
        "动力学  /  25 对制动任务",
        "消除漂移和自旋，关机后再放手两秒",
        "同一行使用相同初始速度与角速度。目标为回到初始朝向、速度和角速度归零。允许停在不同位置与不同的关节角度。",
        table(
            ["机体 · 扰动", "严格 s", "严格 kg", "正功 kJ", "宽容 s", "宽容 kg", "耗剂差 kg"],
            rows,
            "tiny groups",
            high=("扎古 · 轴向", "扎古 · 反向"),
        )
        + sm(
            "正功列属于严格组。宽容组只放宽外缘擦流，差值为宽容减严格，绝对值小于 0.0005 kg 标为约零。关机时间不含后续 2 秒无动力验收。反向指初始前向速度从复合组的 −0.46 变为 +0.86 m/s，其他分量也有变化。"
        )
        + detail(
            "如何理解通过",
            "表中 50 条轨迹加上 25 条预摆、封阀与导流管对照，均通过两种步长验收。10 ms 记录的保持转角误差不超过 0.000252°，角速率不超过 0.000140°/s，速度不超过 0.000003 m/s。各阀出力峰值不超过上限的 94%。",
        ),
        "trim/summary.csv   ·   trim/*_{screen,brief}/{input,feedback,refined}.json",
    )


def edge():
    log = MESH["zaku_reverse_brief"]
    rows = []
    for title, d in [("10 ms 网格复核", log), ("5 ms 网格复核", log["refined"])]:
        e = d["exposure"]
        p = e["pairs"]["main_l/foot_l"]
        rows.append(
            [
                title,
                stat(p["first_s"], 3),
                stat(p["last_s"], 3),
                stat(1000 * e["jet_s"], 1),
                stat(1000 * e["full_s"], 2),
                stat(p["valve_impulse_Ns"], 1),
            ]
        )
    allrows = [r for r in MESH.values() if r["id"].endswith("_brief")]
    assert len([d for d in allrows if not d["exposure"]["clear"]]) == 3
    page(
        "短时擦流  /  暴露额度",
        "可以让尾流擦过一点，怎样定义这一点",
        "严格避让仍为默认策略。可选的宽容模式要求短时、低开度，且只有喷流外缘接触机体。额度按一次连续任务累计。",
        place(
            "lab_edge",
            "扎古反向制动约 0.56 秒。红色标出左背包口，外缘掠过左脚。",
            detail(
                "先分核心和外缘",
                "从口面下游 32 mm 起查到 34 m。整个口面外扩 3° 的核心禁止碰撞。5° 外包络与核心之间才允许有限擦碰。线缆、刚体互穿不适用该放宽规则。",
            )
            + "<p>在线分配用简化碰撞体预判当前时刻、半拍和拍末。两套独立网格复核再按实飞位置、角度、出力判断。</p>",
        )
        + table(
            ["整段共享上限", "定义", "限额"],
            [
                ["阀门开启时间", "同阀并发擦过多个部件只计一次，不同阀叠加", "120 ms"],
                ["满推等效时间", "逐段累加 Δt × 当前推力 / 该阀上限", "20 ms"],
                ["瞬时开度", "任何发生外缘接触的阀门", "25%"],
            ],
            "middle compact",
        )
        + detail(
            "25 条宽容记录，只有一条有明显出力",
            "高达反向与扎古侧漂的网格记录也出现外缘相交，但对应阀力峰值低于 0.002 N，接近分配器的数值残量。扎古反向那次，左背包阀力峰值为 16.56 kN，约为单口额定上限的 9.25%。",
        )
        + table(
            ["左背包 → 左足", "开始 s", "结束 s", "时长 ms", "等效 ms", "阀冲量 N·s"], rows, "compact"
        )
        + sm(
            "两端任一采样点相交即计入整个时间步。按在线简化体的保守记录，该段已预留 120 ms、等效 11.24 ms，恢复状态时不清零。阀门总冲量没有全部作用在脚上。"
        )
        + box(
            "允许擦流不必然更省",
            "扎古轴向制动缩短 4.16 秒。其简化体预判在 4.52 至 4.60 秒擦流，但网格未见相交，说明收益也可来自解除保守遮挡。反向组只省 0.412 kg，混合组反而多用 0.556 kg。",
        ),
        "plume.py   ·   trim/zaku_reverse_brief/{mesh,next_state}.json",
    )


def transfer():
    records = read("trim/edge/response")
    finest = read("trim/edge/coverage")[-1]
    t = np.array([r["t_s"] * 1000 for r in finest["frames"]])
    plot = chart(
        [
            (s, c, d, t, np.array([r[k] * 100 for r in finest["frames"]]))
            for s, c, d, k in [
                ("均匀轴向动量", PINE, False, "uniform"),
                ("轴心集中", RUST, True, "centre"),
            ]
        ],
        [550, 560, 570, 580, 590, 600],
        [0, 0.04, 0.08, 0.12, 0.16],
        "ms",
        "遮住的轴向动量份额 / %",
        "阀门在 600 ms 关断。曲线画到关断前的几何极限，关断后即使位置仍接近，入射载荷也为零。",
        height=178,
    )
    rows = []
    for r in records:
        rows.append(
            [
                "均匀" if r["id"].startswith("uniform") else "轴心集中",
                stat(1000 * r["step_s"], 0),
                stat(r["axial_impulse_Ns"], 5),
                stat(r["peak_force_N"], 3),
                stat(r["secondary_H_Nms"], 4),
                stat(r["fuel_kg"], 4),
                stat(r["cutoff_s"]),
            ]
        )
    page(
        "短时擦流  /  脚部动量回传",
        "整阀冲量约 796 牛秒，脚上收到多少",
        "这次擦流很短，也只覆盖喷流边缘。把脚部三角面投到膨胀的圆截面上，按遮挡的并集积分，再把对应动量作为外载荷加回左足。",
        plot
        + detail(
            "两种分布假设",
            "假设每一条流线直线展开，在轴向距离 z 处的半径为 r₀ + z tan 5°。左背包口半径 r₀ 为 0.378 m。按归一化半径 ρ，比较截面密度恒定与 2(1 − ρ²) 两种分布，总轴向动量相同。",
        )
        + "<p>在单位圆内沿每个方位合并被三角面遮住的径向区间。1,024、4,096 和 16,384 条径向线的峰值覆盖率都约为 0.159%。把外扩角收紧至 3°，未发现核心相交。假设入射动量完全被吸收，不计算反射或热量。</p>"
        + table(
            ["假设", "步长 ms", "轴向 N·s", "峰力 N", "角冲量 N·m·s", "耗剂 kg", "关机 s"],
            rows,
            "compact",
        )
        + sm(
            "表中数据来自四次独立闭环复算，每个积分子阶段重新求相交。角冲量取回传载荷绕即时总质心的积分模。原始记录的整阀冲量在 10 / 5 ms 复核下分别为 795.60 / 712.81 N·s。"
        )
        + detail(
            "为什么可以有相交，机体仍能停稳",
            "按均匀分布和 5 ms 步长，回传冲量对应整机速度变化约 0.0000063 m/s。0.60 秒时，较不施加回传力的同一记录，机身角差约 0.00000094°，最大关节角差约 0.00015°。关节受力、偏心力矩和推进剂消耗分别记账。",
        )
        + box(
            "这项结果只适用于这一次擦碰",
            "四次复算均通过关机和保持验收。喷流温度、表面材料、近场流动和重复热负荷未知。不能把这组开阀限额当成材料安全值。",
            True,
        ),
        "trim/edge/{coverage,response}.json   ·   ms_edge.py   ·   feedback_flight.py",
    )


def cable():
    page(
        "有线手  /  系统边界",
        "退销后，手、卷扬与母机仍然耦合",
        "吉翁号的每只手携带前臂、手指和四个矩形口。线缆只能拉，喷口提供向外推力、横向修正和姿态力矩。母机同时承受反作用力。",
        pair(
            part("braced", "先把两臂固定在 51°、21°、−6°。退销前后都检查几何。"),
            part("pod", "四个可独立节流的手部矩形口。导缆点位于中心销孔内。"),
        )
        + detail(
            "从同一组质量与速度开始",
            "每个分离组件 11,019.888 kg。双手都放出后母机剩余 209,860.224 kg。两臂只锁住关节，母机仍有六个自由度。再加两只六自由度手与两只卷扬，总计 20 个速度自由度。",
        )
        + "<p>每侧在销孔内施加一对大小相等、方向相反的 16 kN·s 冲量。作用线移至通过手部质心，减小释放自旋。运动积分从分离后的真实速度开始，卷扬起转能量单独记账。</p>"
        + '<div class="math">e = D − L　　T = max(0, k e + c β ė)　　m<sub>卷</sub> L̈ = T − u</div>'
        + sm(
            "D 是两个导缆点距离，L 是已放出的无应变长度。e ≤ 0 时张力严格为零。β 在最初 2 mm 伸长内从 0 线性升至 1。u 为收缆方向的电机等效力。"
        )
        + table(
            ["参数", "基准假设", "参数", "基准假设"],
            [
                ["线缆半径", "15 mm", "可放长度", "36 m"],
                ["轴向刚度", "200 kN/m", "阻尼", "6.5 kN·s/m"],
                ["等效卷扬惯量", "260 kg", "电机限力", "±26 kN"],
                ["张力上限", "24 kN", "收放速度上限", "4 m/s"],
                ["手部单口最大推力", "20 kN", "偏转角与速率", "32°、45°/s"],
            ],
            "compact matrix",
        )
        + sm(
            "卷扬以平衡式等效惯量建模。线缆不计分布质量和弯曲模态。检测时以有半径的胶囊体包围绳段，松弛时按给定绳长能达到的最大侧偏加粗。"
        ),
        "tether/dual/{input.json,flight.xml,release.json}   ·   ms_reel.py",
    )


def schedule():
    z = series("tether/dual/flight")
    t = z["t"]
    marks = [(6.2, "点火"), (17.2, "驻留"), (30.8, "关阀"), (49.96, "捕获")]
    p = chart(
        [("手部轴向距离", PINE, False, t, z["axial_l"]), ("卷扬放出长度", INK, True, t, z["line_l"])],
        [0, 10, 20, 30, 40, 50, 60],
        [0, 5, 10, 15, 20, 25],
        "s",
        "长度 / m",
        "两条曲线接近重合。峰值放缆 24.076 m，最大弹性伸长 45.47 mm。目标距离从初始装配位置起算。",
        marks=marks,
        height=163,
    )
    jet = z["forces_l"].sum(axis=1) * 0.001
    p += chart(
        [
            ("左缆张力", RUST, False, t, z["tension_l"] * 0.001),
            ("左手四阀推力标量和", BLUE, False, t, jet),
        ],
        [0, 10, 20, 30, 40, 50, 60],
        [0, 3, 6, 9, 12],
        "s",
        "力 / kN",
        "四口的标量和不等于合力大小。张力在回收加速段达到峰值。30.8 秒后手部完全关阀，母机和卷扬继续控制。",
        height=150,
    )
    seq = [
        ("0 至 6.20", "退销和放缆", "0.16 秒脱离销口，初始冲量带手离开母机。"),
        ("6.20 至 17.20", "外推和横移", "离母机约 9 米后开阀，先露出排气空间再侧移。"),
        ("17.20 至 18.80", "驻留", "轴向 24 米、横向 1 米，驻留位置峰差约 0.65 mm。"),
        ("18.80 至 28.80", "收缆和回正", "电机拉回双手，四口抑制偏摆，提前消除横移。"),
        ("28.80 至 30.80", "对轴关阀", "约 8.6 米时关手部喷口，指令回程速度 0.42 m/s。"),
        ("30.80 至 49.96", "低张力靠近", "保留 20 N 张力偏置，手部不再向母机方向排气。"),
        ("49.96 至 56.40", "柔性捕获", "导向套吸收相对动量，残差合格后才能机械锁合。"),
    ]
    page(
        "有线手  /  双手基准记录",
        "外推时让出排气空间，回收时提前对轴",
        "参考轨迹只规定目标，不向手部注入理想外力。执行器是单向阀门、有限速率的导流装置、卷扬和接近末段才工作的导向套。",
        p
        + table(["时段 s", "动作", "控制与测量"], seq, "align compact")
        + detail(
            "为什么四个平行喷口仍要偏转",
            "固定方向时，四口的力和力矩矩阵秩为 3。允许独立改变喷流方向后，分量矩阵秩为 6，但仍受单向推力、偏角和遮挡限制。先让成对排气绕开母机，随距离扩大可用方向，再按实际偏转角重求四个非负开度。",
        ),
        "tether/dual/flight.npz   ·   ms_reel.py   ·   ms_wire_mesh.py",
    )


def attitude():
    z = series("tether/dual/flight")
    t = z["t"]
    torque = np.linalg.norm(z["load_moment"], axis=1) * 0.001
    plot = chart(
        [("双缆合成载荷力矩", RUST, False, t, torque)],
        [0, 10, 20, 30, 40, 50, 60],
        [0, 20, 40, 60, 80],
        "s",
        "母机质心处 / kN·m",
        "对称放出能抵消一部分载荷，仍有同向叠加的力矩。曲线包含末段导向套的反作用。",
        height=154,
    )
    cases = []
    for name, label, color, dash in (
        ("left", "位置姿态反馈＋载荷前馈", PINE, False),
        ("pd", "只做位置姿态反馈", RUST, True),
    ):
        z = series("tether/" + name + "/flight")
        t = z["t"]
        mask = (t >= 6.2) & (t <= 30.8)
        angle = Rotation.from_quat(z["qpos"][mask, 3:7], scalar_first=True).magnitude()
        cases.append((label, color, dash, t[mask], np.rad2deg(angle) * 1000))
    plot += chart(
        cases,
        [6, 10, 15, 20, 25, 31],
        [0, 20, 40, 60, 80],
        "s",
        "单侧放出 · 母机角误差 / 毫度",
        "比较同一只左手在主动点火阶段的母机偏转。两条曲线不含退销初始反冲，1 毫度为 0.001°。",
        height=163,
    )
    rows = []
    for k, n in [
        ("left", "左手 · 前馈"),
        ("pd", "左手 · 仅反馈"),
        ("dual", "双手 · 前馈"),
        ("fixed", "双手 · 固定喷向"),
    ]:
        d = W[k]
        rows.append(
            [
                n,
                stat(d["max_mother_deg"], 5),
                stat(d["manoeuvre_peak_deg"], 6),
                stat(1000 * d["max_displacement_m"]),
                stat(d["mother_fuel_kg"]),
                stat(d["duration_s"]),
            ]
        )
    page(
        "有线手  /  母机稳定",
        "对称放出仍有力矩，母机要同时控位置和朝向",
        "在每个阀门周期，根据两条缆绳和导向套的力与力臂估计母机所受载荷。先抵消这部分，再根据位置、速度、姿态和角速度的偏差修正。",
        plot
        + table(
            ["控制方式", "全程峰值 °", "点火段峰值 °", "最大偏移 mm", "母机耗剂 kg", "锁合 s"],
            rows,
            "compact",
        )
        + detail(
            "不把前馈对初始反冲的效果夸大",
            "左手单独放出时，加入前馈后点火段峰值由 0.0660° 降到 0.000533°，全程峰值仍约 0.13°。双手各自承担相近的张力，合成力矩最高达 75.56 kN·m。母机起步有 4 拍需求超过分配能力，实际按可实现的比例输出。",
        )
        + box(
            "位置同样重要",
            "只控制姿态而放任母机漂移的单手对照，在 29.03 秒首先出现手部喷流扫到母机的情况。关闭母机控制时更早，约在 10.29 秒出现。后续数值轨迹不计作有效回收。",
            True,
        ),
        "tether/{dual,left,pd,attitude,off,fixed}/   ·   ms_tether.py",
    )


def lock():
    a = D["hands"]["l"]["arrival"]
    z = series("tether/dual/flight")
    t = z["t"]
    w = (t >= 49.6) & (t <= 56.4)
    p = chart(
        [
            ("轴向余距", PINE, False, t[w], z["axial_l"][w] * 1000),
            ("横向偏差 × 10", RUST, True, t[w], z["radial_l"][w] * 10000),
        ],
        [49.5, 50, 51, 52, 53, 54, 55, 56.5],
        [-100, 0, 100, 200, 300, 400, 500],
        "s",
        "左手座面距离 / mm",
        "先让导向套吸收相对动量。横向偏差放大十倍。锁合时再投影剩余的微小相对误差。",
        height=170,
    )
    lock = D["lock"]
    rows = [
        [
            "径向误差",
            "≤ 45 mm",
            stat(a["radial_m"] * 1000) + " mm",
            "姿态角差",
            "≤ 2°",
            stat(a["angle_deg"], 3) + "°",
        ],
        [
            "接近速度",
            "≤ 0.75 m/s",
            stat(a["closing_m_s"], 3) + " m/s",
            "相对角速率",
            "≤ 1.2°/s",
            stat(a["spin_deg_s"], 3) + "°/s",
        ],
        [
            "切向速度",
            "≤ 0.06 m/s",
            stat(a["tangent_m_s"], 5) + " m/s",
            "线缆张力",
            "≤ 1.5 kN",
            stat(a["tension_N"], 1) + " N",
        ],
    ]
    page(
        "有线手  /  捕获、锁合与重启",
        "不把手吸回原位，满足门限才闭锁",
        "销半径 0.291 m，孔半径 0.375 m，名义插深 0.250 m。只有先完成退销，再从外侧进入约 0.25 至 0.34 米的捕获区，才检查导向套接合条件。",
        table(["项目", "上限", "左手实测", "项目", "上限", "左手实测"], rows, "micro matrix")
        + sm(
            "左手在 49.96 秒进入，轴向余距 327.9 mm。导向套的力限制为 45 kN、力矩限制为 65 kN·m。双手记录的峰值分别约 5.72 kN 与 2.10 kN·m。"
        )
        + p
        + detail(
            "第一步，先把相对运动降下来",
            "相对位移小于 5 µm，相对速度低于 10 µm/s，角差小于 5 µrad，角速率低于 10 µrad/s，卷扬速度小于 20 µm/s，张力低于 1 N 才允许锁合。基准双手在 56.40 秒满足条件。",
        )
        + detail(
            "第二步，按总动量重组刚体",
            f"以固定世界原点计算总角动量，按新总质心 C 和装回后的惯量 I 解 Iω = H − C × P。装回总质量 {lock['mass_kg'] / 1000:.1f} t，最大投影修正 {lock['projection_m'] * 1.0e6:.2f} µm，未恢复的机械能约 {lock['unrecovered_J'] * 1.0e6:.2f} µJ。",
        )
        + detail(
            "第三步，先滑行，再解锁六个关节",
            f"两秒无动力滑行后，质心速度约 {lock['post_coast_speed_m_s'] * 1.0e6:.2f} µm/s，角速度约 4.08 × 10⁻⁸ °/s。保留这些非零量，以相对旋转向量 (2, −4, 3)° 继续控制。基准组下一段用时 {D['continuation']['cutoff_s']:.2f} 秒，另耗 {D['continuation']['fuel_kg']:.2f} kg，目标角误差 {D['continuation']['target_error_deg']:.6f}°。",
        )
        + box(
            "接续记录",
            "双手、左手、右手、低耗、快速、32 米及原三阀失效七种情形均测试了下一条指令，两种步长的喷流复核均通过。",
        ),
        "tether/dual/{coast.npz,after_unlock.json,next/}   ·   ms_latch.py",
    )


def front():
    return sorted(
        (r for r in read("tether/trade/summary") if r["pareto"]), key=lambda x: x["duration_s"]
    )


def cost_figure():
    def xy(r):
        return (50.0 + (r["duration_s"] - 44.0) * 28.0, 196.0 - (r["total_fuel_kg"] - 160.0) * 1.57)

    data = read("tether/trade/summary")
    text = ['<svg viewBox="0 0 674 226" class="plot" role="img" aria-label="回收时间与推进剂质量">']
    for m in (160, 180, 200, 220, 240, 260):
        y = 196.0 - (m - 160) * 1.57
        text.append(
            f'<path d="M50 {y}h560" stroke="{GRID}"/><text x="42" y="{y + 4}" text-anchor="end">{m}</text>'
        )
    for t in range(44, 65, 4):
        x = 50.0 + 28 * (t - 44)
        text.append(f'<text x="{x}" y="216" text-anchor="middle">{t}</text>')
    text.append(
        '<text x="1" y="16">耗剂 / kg</text><text x="672" y="216" text-anchor="end">时间 / s</text>'
    )
    for r in data:
        if not r["accepted"]:
            continue
        x, y = xy(r)
        text.append(f'<circle cx="{x}" cy="{y}" r="4" fill="#acbcc5"/>')
    for i, r in enumerate(front(), 1):
        x, y = xy(r)
        col = RUST if i == 6 else PINE
        dx = [0, -6, 2, 0, -8, 10, 0, -7][i - 1]
        dy = [-11, -11, 20, -11, -11, 18, -12, 19][i - 1]
        text.append(
            f'<circle cx="{x}" cy="{y}" r="5" fill="{col}" stroke="white" stroke-width="1.2"/><text x="{x + dx}" y="{y + dy}" text-anchor="middle" class="tag">P{i}</text>'
        )
    return "".join(text) + "</svg>"


def prices():
    ranking = front()
    d = read("tether/trade/selection")
    assert d["best"] == d["half_best"] and len(ranking) == 8
    rows = []
    for j, r in enumerate(ranking, 1):
        rows.append(
            [
                "P" + str(j),
                stat(r["duration_s"]),
                stat(r["total_fuel_kg"]),
                stat(r["positive_drive_J"] * 0.001),
                stat(r["gate_error_mm"]),
                stat(r["balanced"], 3),
                stat(r["rapid"], 3),
                stat(r["economical"], 3),
            ]
        )
    page(
        "策略选择  /  24 米同任务比较",
        "先把手收回来，再比较时间和消耗",
        "改变主动段起止距离、时间曲线与张力偏置，做 4 × 3 × 3 组双手试验。目标、横移、驻留、硬件和初始冲量相同。只有两种步长都通过的方案才能计分。",
        cost_figure()
        + sm(
            "22 个点通过全部约束。P1 至 P8 为三项代价下的非支配方案，横纵轴只画出其中两项。橙色 P6 是等权最低代价。其余可行方案为灰点，接近的数据会重合。"
        )
        + table(
            ["方案", "锁合 s", "耗剂 kg", "正功 kJ", "偏差 mm", "均衡", "抢时间", "省耗剂"],
            rows,
            "micro",
            high=("P6",),
        )
        + '<div class="math">J = (wₘ m / 240 + wₜ t / 56 + wₑ E⁺ / 175) / (wₘ + wₜ + wₑ)</div>'
        + "<p>三组权重依次为 (1, 1, 1)、(1, 6, 1)、(4, 1, 1)。最小值分别落在 P6、P1、P8。两种步长的选择一致。P1 用时 46.28 秒，P8 耗剂 172.73 kg。偏差列取两手首次进入捕获区时较大的横向偏差，下一页单独考察。</p>"
        + sm(
            "m 是母机与两手耗剂之和，t 为放出至锁合的秒数。E⁺ 包括分离、卷扬预起动、收放和导向套正功。基准记录约为 26.89 + 0.73 + 147.61 + 0 kJ。不抵扣吸收功，不含阀门和导流器电耗。"
        )
        + box(
            "等权方案",
            "P6 在 10 米附近开始主动段，10 秒外推、11 秒回收，张力偏置 1.7 kN。和基准双手方案相比，耗剂约少 25.8%，还缩短了 1.6 秒。代价函数未给对接余量定价。",
        ),
        "tether/trade/{summary.csv,selection.json}   ·   ms_trade.py",
    )


def faults():
    rows = []
    labels = dict(
        chest_left="左胸",
        chest_pair="双胸",
        control_aux="辅助 10",
        aux_pair="辅助 10、7",
        high_use="双胸＋辅助 10",
        asymmetric="左胸＋辅助 17",
    )
    for r in read("tether/faults/summary"):
        key = r["id"]
        d = read("tether/faults/" + key + "/result")
        q = read("tether/faults/" + key + "/refined")
        orig = D if r["sides"] == "lr" else read("tether/left/result")
        assert all(v["strict_pass"] and not v["continuation"]["skin"]["hits"] for v in (d, q))
        lost = sum(orig["per_valve_Ns"][j] for j in d["config"]["disabled"])
        rows.append(
            [
                labels[key],
                "双手" if r["sides"] == "lr" else "左手",
                stat(lost / 1000, 1),
                stat(d["mother_fuel_kg"]),
                stat(d["total_fuel_kg"]),
                f"+{d['total_fuel_kg'] - orig['total_fuel_kg']:.2f}",
                stat(d["continuation"]["target_error_deg"] * 1000, 3),
            ]
        )
    page(
        "失效复验  /  禁用正在使用的阀门",
        "损失高负荷喷口，其他阀门能接手吗",
        "先从完好记录中找出出力最多的回路，再把它们从起点起关闭。每次分配都保留故障，重新装回两手也不恢复失效阀门。",
        place(
            "lab_capture",
            "回收中的双手。载荷和指令以真实剩余母机的质心为基准。",
            detail(
                "为什么补做这组故障",
                "原对照同时关闭裙前左口、后排第 3 口和辅助 15。这三口在双手基准中总冲量恰好为零，所以相同耗剂不能说明容错能力。",
            )
            + "<p>双手基准中，左右胸口各提供约 92.15 kN·s，辅助 10 约为 31.66 kN·s。最后一行改用单只左手的完好记录配对。</p>",
        )
        + table(
            ["禁用回路", "任务", "原冲量", "母机 kg", "合计 kg", "多用 kg", "后续误差"],
            rows,
            "micro",
            high=("双胸＋辅助 10",),
        )
        + sm(
            "原冲量是完好轨迹中被禁用阀门原本承担的累计冲量，单位 kN·s。后续误差单位为毫度，取锁合、滑行、解锁后新转姿的角误差。该次转姿耗剂另计。"
        )
        + detail(
            "能完成，代价更高",
            "六组失效任务在两种步长下都完成 56.4 秒回收，并通过后续转姿和网格复核。双手任务中，母机失去两个胸口及辅助 10 时，其他喷口改用不同力臂组合，母机单独耗剂从 143.31 增至 195.84 kg。手部控制目标没有改变。",
        )
        + detail(
            "下一次转姿沿用故障状态",
            "锁合滑行后，从实际位置、速度、关节和喷口角度继续。双胸和辅助 10 在后续轨迹中出力始终为零。同样的三轴转姿耗时从 8.32 增至 8.36 秒，耗剂从 58.66 增至 67.02 kg。",
        )
        + box(
            "故障边界",
            "六组是已知、完全失效的阀门。未覆盖传感器误报、阀门常开、线缆断裂和全部姿态辅助口丧失。假设多个可用辅助口共享供给，结论依赖这些补充安装点。",
            True,
        ),
        "tether/faults/*/{result,refined,after_unlock}.json   ·   ms_wire_study.py",
    )


def margin():
    stress = read("tether/trade/sensitivity/summary")
    labels = ["soft", "stiff", "off1", "off3", "soft3", "stiff3"]
    rows = []
    for i, r in enumerate(front(), 1):
        data = {s["case"]: s for s in stress if s["id"] == r["id"]}
        assert len(data) == 6 and all(s["accepted"] for s in data.values())
        peaks = [data[d]["peak_entry_mm"] for d in labels]
        rows.append(
            ["P" + str(i), stat(r["gate_error_mm"]), *[stat(v) for v in peaks], stat(45 - max(peaks))]
        )
    page(
        "策略复核  /  48 组参数扰动",
        "给进销误差留多少余量",
        "同一个控制器、相同任务和相同开阀规则。调节实际线缆刚度、阻尼与弹出作用线，不为每一轮重新选择轨迹参数。",
        table(
            ["方案", "基准", "柔缆", "硬缆", "偏 1", "偏 3", "柔＋3", "硬＋3", "最小余量"],
            rows,
            "micro",
            high=("P6", "P8"),
        )
        + sm(
            "数值均为毫米，越靠近 45 越接近捕获边界。扰动列取双手、两种步长中较大的入套横向偏差。最小余量是 45 减去该行最大值。"
        )
        + detail(
            "扰动如何施加",
            "柔缆取 160 kN/m 和 5.85 kN·s/m，硬缆取 240 kN/m 和 7.15 kN·s/m。偏 1、偏 3 指把两侧弹出作用线从手部质心朝原安装位置偏移 1 或 3 mm。最后两种组合同时改变线缆和 3 mm 偏移。",
        )
        + "<p>八组候选全部通过六种扰动，并且 10 和 5 ms 两种步长判定一致。等权代价最低的 P6 进销偏差从 42.43 上升到 42.70 mm，仅余约 2.30 mm。即使其他测量很精确，这组解对未建模的安装误差也没有太大余量。</p>"
        + table(
            ["怎样选", "方案", "时间 s", "耗剂 kg", "最小余量 mm"],
            [
                [name, r[0], stat(x["duration_s"]), stat(x["total_fuel_kg"]), r[-1]]
                for name, j in [
                    ("优先缩短时间", 0),
                    ("三项等权", 5),
                    ("等权且余量 ≥ 10 mm", 7),
                    ("等权且余量 ≥ 30 mm", 6),
                ]
                for r, x in [(rows[j], front()[j])]
            ],
            "compact",
        )
        + box(
            "实际操作",
            "回放页选择吉翁号和有线手部回收，展开策略比较。调节三项权重与最小余量，点选一行即回放对应的实际记录。默认不加余量门槛，10 mm 和 30 mm 只是筛选示例。",
        )
        + sm(
            "筛选只在八组已复算的非支配方案间进行。这是有限情形的敏感性复核，不能外推为失效概率，也未排除其他控制律或被初筛舍弃的轨迹在额外约束下更优。"
        ),
        "tether/trade/sensitivity/summary.csv   ·   ms_margin.py",
    )


def accept():
    legend = {
        "dual": "双手基准",
        "left": "只放左手",
        "right": "只放右手",
        "pd": "左手，仅反馈",
        "no_lead": "不提前回正",
        "reach": "双手 32 米",
        "light": "偏置 2.2 kN",
        "economy": "偏置 1.7 kN，10 m",
        "quick": "去 9 s，回 10 s",
        "strong": "偏置 5 kN",
        "damped": "较硬的缆",
        "soft": "较软的缆",
        "limited": "手口限 28°",
        "slow": "限速 15°/s",
        "fixed": "母机喷向固定",
        "deploy": "允许展开后舱",
        "failed": "三枚闲置阀失效",
    }
    rows = []
    for name, row in W.items():
        if not row["strict_pass"]:
            continue
        assert row["half_pass"]
        rows.append(
            [
                name,
                legend[name],
                stat(row["duration_s"]),
                stat(row["total_fuel_kg"]),
                stat(row["positive_drive_J"] / 1000, 1),
                stat(row["max_tension_N"] * 0.001),
                stat(row["gate_error_mm"]),
                stat(row["projection_um"]),
            ]
        )
    assert len(rows) == 17
    page(
        "记录索引  /  34 组中的 17 组通过",
        "能稳定回收的工况",
        "所有行均完成驻留、回到接口、母机稳定、几何复核和机械锁合。每行取 10 ms 记录，5 ms 重算有相同的验收结论。",
        table(
            ["试验编号", "改动", "时间 s", "耗剂 kg", "正功 kJ", "张力 kN", "入套 mm", "闭锁 µm"],
            rows,
            "micro ids",
            high=("dual", "economy", "quick"),
        )
        + sm(
            "张力为单线峰值，入套为较大横向偏差，闭锁为投影位置修正量。只放一手的两项消耗不与双手方案直接排名。时间不含锁后 2 秒滑行。"
        )
        + detail(
            "验收规则",
            "驻留全程位置误差不超过 0.10 m，母机最大偏角不超过 0.25°、最大位移不超过 0.05 m。锁合前最终角差和角速度分别不超过 0.001°、0.001°/s，速度不超过 0.00001 m/s。全程检查真实执行器、关节制动、缆绳与网格净空。",
        )
        + box(
            "保持任务一致",
            "这 34 组是基准、破坏性对照和敏感性试验，含单手、双手与不同距离。另做的 36 组代价比较包含相同基准与部分重复条件，不将两表相加作为独立样本数。",
        ),
        "tether/summary.csv   ·   tether/*/{input,result,refined}.json",
    )


def rejection():
    why = {
        "attitude": ("只控母机朝向", "左手 3 号出口扫到机身"),
        "off": ("母机不控制", "左手 4 号出口扫到机身"),
        "passive": ("手部不开阀", "回程约 2.02 m/s，超过捕获限速"),
        "parallel": ("四口平行", "初次开阀时排气扫到母机"),
        "diagonal": ("始终固定斜向", "缆绳包络与右侧前臂相交"),
        "unrestricted": ("去除排气方向限制", "右手 1 号排气扫到母机"),
        "no_reel": ("卷扬自由转动", "松缆包络侵入导引接口附近"),
        "constant": ("改用定值收缆力", "松缆包络侵入导引接口附近"),
        "no_guide": ("不启用导向套", "回到销口前没有建立柔性捕获"),
        "uncentred": ("按原座面中心弹出", "手部排气扫到母机"),
        "wider": ("横移 1.6 m", "入套最大偏差 58.2 mm"),
        "minimum": ("张力偏置 1.3 kN", "入套最大偏差 54.9 mm"),
        "rush": ("去 8 s，回 9 s", "先超出捕获区，随后与接口相交"),
        "moderate": ("限 25°，预偏 24°", "手部排气扫到母机"),
        "small": ("限 20°，预偏 19°", "手部排气扫到母机"),
        "shallow": ("限 15°，预偏 14°", "手部排气扫到母机"),
        "half_slew": ("限速 5°/s", "返航时左手排气扫到母机"),
    }
    rows = []
    for name, d in W.items():
        if d["strict_pass"]:
            continue
        a, b = why[name]
        assert not d["half_pass"] and not d["brief_pass"]
        rows.append([name, a, stat(d["first_hit_s"]) if d["first_hit_s"] is not None else "—", b])
    assert len(rows) == 17
    page(
        "记录索引  /  34 组中的 17 组未通过",
        "回到接口，也可能不合格",
        "记录首个外形或喷流相交时刻。横线表示在停止前没有检测到这类相交，拒绝由其他门限触发。失败后不执行机械锁合。",
        table(
            ["试验编号", "改变的条件", "首交 s", "判定依据"],
            rows,
            "matrow fail",
            high=("parallel", "unrestricted", "no_guide"),
        )
        + detail(
            "数值终点与物理可用性要分开",
            "平行喷口、取消排气方向限制、弹出偏心及三个较小偏角方案在未处理相交的动力学中仍能回到接口。它们在途中已不满足排气净空，不能把相交之后的轨迹当作成功。允许短时外缘擦碰也未挽救这些记录。",
        )
        + box(
            "不把离散试验说成设计极限",
            "28° 方案通过，25° 及以下的三组没有通过。这几组的预偏角也不同，只能说明相应方案在当前路径上表现不同。松缆包络相交表示无法确认净空，未证明真实柔索必然碰撞。",
            True,
        ),
        "tether/*/result.json   ·   skin.hits   ·   hands.*.arrival   ·   ms_wire_mesh.py",
    )


def limits():
    rows = [
        [title, fmt(D[k]), fmt(H[k])]
        for title, k, fmt in [
            ("单缆峰值张力 N", "max_tension_N", lambda v: stat(v, 3)),
            ("母机最大偏转 °", "max_mother_deg", lambda v: stat(v, 6)),
            ("推进剂 kg", "total_fuel_kg", lambda v: stat(v, 6)),
            ("线动量余额 N·s", "peak_P_error_Ns", lambda v: f"{v:.2e}"),
            ("角动量余额 N·m·s", "peak_H_error_Nms", lambda v: f"{v:.2e}"),
            ("能量余额 J", "peak_energy_error_J", lambda v: f"{v:.2e}"),
        ]
    ]
    convergence = G["convergence"]
    page(
        "复算  /  方法的边界",
        "哪些结论可以带到下一轮模型",
        "在理想刚体、已知状态和给定的推力与负荷上限下，肩甲联动、受控外缘擦碰与有线双手回收都找到了可执行轨迹。机械设计与材料校核仍需单独完成。",
        "<h2>数值收敛与动量账本</h2>"
        + table(["吉翁号双手基准", "10 ms", "5 ms"], rows, "compact")
        + sm(
            "动量余额指减去外部冲量后的全程最大残差。能量核算包含喷口做功、正反向卷扬功、导向功和缆绳耗散。这里没有模拟发动机的化学能转换。"
        )
        + table(
            ["高达举盾", "角偏差峰值 °", "线动量漂移 N·s", "角动量漂移 N·m·s", "正功 kJ"],
            [
                [
                    f"{s['dt_s'] * 1000:g} ms",
                    f"{s['peak_deg']:.2e}",
                    f"{s['peak_P_Ns']:.2e}",
                    f"{s['peak_H_Nms']:.2e}",
                    stat(s["positive_kJ"], 3),
                ]
                for s in convergence
            ],
            "compact",
        )
        + sm(
            "高达举盾只用内部驱动。后两档细步长只验积分收敛。10 ms 和 5 ms 另做原网格复核。10 秒动作同条件下，纯配平为 54.92 kJ 和零耗剂，姿态喷口为 41.92 kJ 及 71.64 kg。"
        )
        + detail(
            "结果依赖的三个边界",
            "一，外观有装饰件与接缝，邻接关节外壳允许接触，另检非相邻件、盾牌、手部和线缆的干涉。二，有限长度喷流按几何包络和离散时刻验收，左足动量回传只在专门复算中启用。三，有线手按锁臂等效惯量、无质量线缆和理想量测运行，未覆盖卷筒偏心、绳波、扭缠、执行延迟及柔性结构振动。",
        )
        + detail(
            "数据入口",
            "打开 ms/index.html 切换外观、力学模型与叠加。实际轨迹、动力学参数与复算命令见 ms/tether/README.md。五机形态与设定标尺沿用本地 catalog.json 和首份换装报告。机体文件名不能单独确认具体子型号。",
        )
        + sm(
            "几何来源为用户提供的 test-MS-models.zip，核对 models、skeletons、animations 三组 GLB。两个存档的五个机体文件逐字节相同。后加的武器合集未加载，举盾试验只使用独立矩形载荷。"
        ),
        "profiles/ms/tether/README.md   ·   profiles/catalog.json   ·   ambac/twin/",
    )


def print_report():
    from ms_print import print_supplement

    print_supplement(
        PAGES,
        DEST,
        cover="AMBAC 研究增补 · 肩甲转动、喷流擦碰与有线回收",
        heading="AMBAC    /    DYNAMICS    02",
        extra_css="ms_wire_report.css",
    )


def main():
    for chapter in (
        cover,
        protocol,
        shoulder,
        guard,
        branch,
        mainjets,
        torso,
        pods,
        authority,
        braking,
        edge,
        transfer,
        cable,
        schedule,
        attitude,
        lock,
        prices,
        margin,
        faults,
        accept,
        rejection,
        limits,
    ):
        chapter()
    print_report()


if __name__ == "__main__":
    main()
