"""Print-ready comparisons made from the measured five-body runs and local metrology."""

import numpy as np
from scipy.spatial import ConvexHull

if __package__:
    from .twin_forms import BAND, caption, pose, read
else:
    from twin_forms import BAND, caption, pose, read

LABELS = dict(
    rx78="RX-78-02",
    zaku="MS-06S",
    ball="铁球",
    zeong="吉翁号",
    oggo="食人魔",
    oggo_deployed="食人魔展臂",
)
KEYS = list(LABELS)[:5]


def outline(path):
    """Draw orthographic projections of the actual link boxes at encoder zero."""
    scale, base = 7.38, 160
    svg = ['<svg viewBox="0 0 690 198" role="img" aria-label="五种零位刚体共用同一高度标尺">']
    for t in range(0, 21, 5):
        y = base - scale * t
        svg.append(f'<path d="M34,{y}H688" stroke="#b8cdd6" stroke-dasharray="3 2"/>')
        svg.append(caption(29, y + 4, f"{t} m", anchor="end", size=11))
    for k, x in zip(KEYS, (94, 208, 319, 457, 612), strict=True):
        rig = read(path / k / "rig.json")
        shapes, _, _ = pose(rig, np.zeros(len(rig["joints"])), np.eye(3))
        points = np.concatenate([a for _, a in shapes])
        z = points[:, 2].min()
        y = (points[:, 1].min() + points[:, 1].max()) / 2
        for link, corners in sorted(shapes, key=lambda e: e[1][:, 0].mean()):
            xy = np.column_stack([x + scale * (corners[:, 1] - y), base - scale * (corners[:, 2] - z)])
            pts = " ".join(f"{a:.2f},{b:.2f}" for a, b in xy[ConvexHull(xy).vertices])
            fill = (
                "#cadde6"
                if link == "hull"
                else "#e7aa69"
                if link.startswith("drum")
                else "#51aaa7"
                if link.startswith(("fore", "shin", "foot"))
                else "#a9d9ce"
            )
            svg.append(f'<polygon points="{pts}" fill="{fill}" stroke="#396375" stroke-width="1.06"/>')
        h = rig["spec"]["height_m"]
        svg.append(caption(x, 178, LABELS[k], anchor="middle", bold=True))
        svg.append(caption(x, 194, f"{h:.1f} m", anchor="middle", color="#017783"))
    return "".join(svg) + "</svg>"


def link(url, title):
    return f'<a href="{url}">{title}</a>'


def designs(out, table, lineplot):
    path = out / "profiles"
    meta = read(path / "catalog.json")
    data = read(path / "fields.json")
    fields = {(e["key"], e["pose"]): e for e in data["cases"]}
    tabs = []
    for k in KEYS:
        r = meta[k]
        tag = r["datum"] + " " + (f"{r['height_m']:.1f}" if k != "oggo" else "11.6 × 14.7 × 7.8")
        tabs.append(
            [
                r["title"],
                link(r["height_source"], tag),
                link(r["mass_source"], f"{r['dry_kg'] / 1000:.1f} / {r['gross_kg'] / 1000:.1f}"),
                link(r["thrust_source"], f"{r['thrust_kgf']:,.0f}"),
                link(r["drawing"], "投影图 ↗"),
            ]
        )
    links = [
        link(BAND + "657.pdf#page=6", "扎古手臂与腿部"),
        link(BAND + "406.pdf#page=5", "小腿喷口"),
        link(BAND + "517.pdf#page=5", "裙底推进器"),
        link(BAND + "682.pdf#page=9", "吉翁号姿控"),
    ]
    pages = [
        (
            "design",
            "五机尺寸标定",
            f"""
      <h2>五套独立刚体，共用一把米尺</h2>
      <p class="lead">两台人形机从足底量到头盔顶，不计天线和竖起的武器。铁球与吉翁号采用全高。食人魔同时约束长、宽、高。先在关节零位核对标尺，再切换到各自的准备姿势试飞。</p>
      {outline(path)}
      <p class="capt">正交投影。这是计算质量和惯量的简化刚体。浅蓝为主体，绿色为活动肢体，橙色为转鼓。两台人形机各有 20 个活动轴，其余各 6 轴。图中省略喷管和天线。</p>
      <h3>尺寸取自万代说明书和包装，点击表内数据可查来源</h3>
      {table(["研究对象", "基准尺寸 m", "本体 / 全备 t", "总推力 kgf", "比例依据"], tabs)}
      <p class="capt">RX-78-02 采用 THE ORIGIN 的头顶高，质量与总推力借用经典 RX-78-2。红扎古采用经典 MS-06S。扎古与吉翁号的总推力、食人魔的质量和推力采用规格汇编。全备与本体之差不能直接算作推进剂。</p>
      <h3>标明尺寸之外的形状怎样获得</h3>
      <p><b>人形机</b>　按万代线稿，从足底换算肩、肘、髋、膝、踝的高度。高达依次为 14.99、12.67、10.85、6.88、1.69 m，扎古为 14.92、12.41、10.50、7.11、2.15 m。读图小数便于复算，取点受遮挡、透视和姿态影响。关节行程由动力学试验设定。</p>
      <p><b>铁球和吉翁号</b>　单炮铁球的全高含顶部载荷和下方钳端。球舱直径约 5.94 m，比例借用 Ver.Ka 侧视图。吉翁号按含顶角对齐，裙甲估宽 12.5 m、长 13.4 m，肩甲外宽约 14.1 m。</p>
      <p><b>食人魔</b>　EX MODEL 35 包装没有给出量取姿势。这里把三项标称尺寸解释为收拢包络。按两侧间距换算展臂图，另建约 20.9 × 14.7 × 14.2 m 的展开构型。后一组是图估值，长高误差约为数个百分点。</p>
      <div class="note">结构说明可查{"、".join(links)}。一切分段质量、转轴、阀门与扭矩限制均为研究假设。此前共用 18 m、60 t 的人形对照保留，用来单独研究喷口布局。</div>
    """,
        )
    ]
    rows = []
    for k in KEYS:
        r = fields[k, "nominal"]
        rows.append(
            [
                LABELS[k],
                f"{r['ceiling_m_s2']:.2f}",
                *[
                    f"{r[t + '_m_s2']:.3f}"
                    for t in ("forward", "back", "left", "up", "min", "mean", "max")
                ],
                f"{r['area_1_pct']:.1f}%",
            ]
        )
    per = []
    for k in KEYS:
        r = fields[k, "nominal"]
        per.append(
            [
                LABELS[k],
                *[f"{fields[k, s]['min_m_s2']:.3f}" for s in ("feed05", "nominal", "feed15")],
                *[f"{r[t + '_deg_s2']:.2f}" for t in ("roll", "pitch", "yaw")],
                r["disabled_rcs"],
            ]
        )
    more = []
    for k, p, label in (
        ("zaku", "alternate", "扎古 · 48,500 kgf"),
        ("ball", "slanted", "铁球 · 斜置 46.3°"),
        ("oggo", "deployed", "食人魔 · 展臂"),
    ):
        v = fields[k, p]
        more.append(
            [
                label,
                *[f"{v[t + '_m_s2']:.3f}" for t in ("forward", "up", "min", "mean", "max")],
                f"{v['area_1_pct']:.1f}%",
            ]
        )
    err = max(r["max_plateau_error_m_s"] for r in data["cases"])
    pages.append(
        (
            "thrust",
            "标定后的全向机动",
            f"""
      <h2>推力有多少能用来直线平移</h2>
      <p class="lead">每一条射线都要求合力通过质心，横向力和净力矩为零。喷口从安装中立轴预转 0.5 秒，保持关节不动。五台机体各用自己的全备质量和推力预算，基准拿出 10% 供姿控。</p>
      <h3>同一准备条件下的加速度　m/s²</h3>
      {table(["机体", "推质比", "前", "后", "左", "上", "最弱", "均值", "最强", "≥ 1"], rows)}
      <p class="capt">推质比为总推力除以全备质量，忽略方向与力矩。均值和末列的球面覆盖率按 {data["directions"]:,} 个方向的立体角加权。极值另作求解。固定姿势下的正前方与最强方向可以不同。</p>
      <p>高达背喷较强，但在当前站姿要平衡俯仰力矩，正前平移只用到约 {100 * fields["rx78", "nominal"]["forward_m_s2"] / fields["rx78", "nominal"]["ceiling_m_s2"]:.0f}% 的总推力上限。食人魔双鼓中立时推力线接近质心，正前可用约 {100 * fields["oggo", "nominal"]["forward_m_s2"] / fields["oggo", "nominal"]["ceiling_m_s2"]:.0f}%。两者的最弱方向却只差约 0.013 m/s²。</p>
      <h3>调整姿控供给时的最弱加速度，及基准角加速度</h3>
      {table(["机体", "5%", "10%", "15%", "滚转", "俯仰", "偏航", "禁用阀"], per)}
      <p class="capt">前三列为 m/s²。角加速度取中立喷口、质心静止时正向上限，单位 °/s²。固定整机总预算，增加姿控份额时等量削减主推进组。禁用阀数按基准构型的尾流净空检查统计。每个方向都要满足关节保持力矩限值。</p>
      <h3>三项额外试验　m/s²</h3>
      {table(["改动", "前", "上", "最弱", "均值", "最强", "≥ 1"], more)}
      <p>仅将铁球两只背喷的反力轴前倾，正向加速度提高，最弱方向反而减小。吉翁号用两大五小的裙底布置，向上很强，侧向或反向运动更依赖姿控。展臂对食人魔正向平移影响很小，转身用时却会明显改变。</p>
      <p class="capt">18 套构型各复算 8 个方向。MuJoCo 匀推段的最大速度偏差为 {err:.2e} m/s。该量只检验力分配和积分是否一致，未覆盖模型假设误差。</p>
      <div class="note">全向图可在 <a href="mobility.html#rx78_design_nominal_500">机动性能页</a> 切换构型、选方向和导出 CSV。主喷偏转上限取 15°，腿喷取 10°。各组使用独立的喷口布局。姿控份额、额定出力与转速没有统一的原设实测值。</div>
    """,
        )
    )
    turns = read(path / "turns/summary.json")
    trials = read(path / "turns/rows.json")
    small = [r for r in trials if r["resolution"] == 6]
    per = []
    modes = []
    for k, label in LABELS.items():
        a, b = turns[k]["ambac"], turns[k]["rcs"]
        r = [v for v in small if v["key"] == k and v["mode"] == "ambac"]
        per.append(
            [
                label if k != "oggo" else "食人魔收臂",
                f"{a['median_time_s']:.2f}",
                f"{max(v['total_s'] for v in r):.2f}",
                f"{a['median_work_kJ']:.2f}",
                f"{b['median_time_s']:.2f}",
                f"{b['median_fuel_kg']:.2f}",
                f"{a['passed']} + {b['passed']}",
            ]
        )
        modes.append(
            [
                label if k != "oggo" else "食人魔收臂",
                *[a["paths"][mode] for mode in ("direct", "bounded", "closed", "loop_tail")],
                f"{100 * a['min_reserve']:.1f}%",
                f"{max(v['peak_power_kW'] for v in r):,.1f}",
            ]
        )
    if not all(r["passed"] for r in trials) or len(small) != 312:
        raise ArithmeticError("Review stopping study")
    pages.append(
        (
            "profile-turns",
            "三轴转向与停稳",
            f"""
      <h2>同样转 1°，伸出机械臂有多大作用</h2>
      <p class="lead">在给定的关节能力下，食人魔展臂后的纯关节转向中位时间从 1.52 秒降到 0.40 秒，最慢方向从 7.00 秒降到 0.48 秒。两组起点已经就位，实际选择动作还应考虑展开或收回的时间。</p>
      <h3>26 个方向，从静止转到目标后停稳</h3>
      {table(["构型", "关节 s", "最慢 s", "正功 kJ", "姿控 s", "耗剂 kg", "通过次数"], per, [4, 5])}
      <p class="capt">每行分两组。仅用关节时关闭全部喷口，锁臂时用姿控喷口。时间、正功与等效耗剂取各自中位数，最慢列只统计纯关节动作。所有时间均不含随后的 2 秒断控漂浮。等效比冲取 220 s。</p>
      <p>转轴取 XYZ 三分量为 −1、0、1 的非零组合并归一化，包含 6 个坐标轴方向、12 个双轴和 8 个三轴方向。绕合成轴总共转 1°。姿态由四元数演化，不按欧拉角逐轴完成。</p>
      <h3>纯关节组用哪些路径到达目标</h3>
      {table(["构型", "单程", "限幅单程", "闭环复位", "回环接单程", "最小余量", "峰值 kW"], modes, [3, 4])}
      <p class="capt">单程允许关节停在新角度。若逆解或几何检查失败，再试限幅和回环路径。闭环复位把关节恢复到初始角度，机身仍能积累净转角。余量取距最近限位的最小行程比例。峰值为各关节正功率之和的最大值。</p>
      <p>收臂时食人魔的活动范围受舱底限制，有 14 个方向需要回环。吉翁号有 9 个方向用了闭环。原设吉翁号以推进器调姿，这里专门检验额外允许主动摆臂的情形。关节力矩、供电与散热取值会改变时间和代价。</p>
      <h3>断控以后仍然停在目标吗</h3>
      <p>312 次主试验与 12 次半步长复算都通过。断控两秒内，最大角度偏差 {max(r["hold_error_deg"] for r in trials):.2e}°，最大残余角速度 {max(r["hold_rate_deg_s"] for r in trials):.2e}°/s。位置和速度也须达标，检查整个窗口。仅靠有限个方向的小角度试验不能证明任意大角度都可达。</p>
      <div class="note">使用 <a href="profiles.html#play/oggo/ambac/blocks/oggo_ambac_08_100_100_6">五机逐轴回放</a> 选择同一方向，切换收臂、展臂或锁臂。姿态角很小时，可观察关节读数和角速度。几何外壳为工程示意，不参与求解。</div>
    """,
        )
    )
    pages.append(departures(path, table, lineplot))
    pages.append(attitude(path, table))
    return pages


def mounts(out, table):
    source = out / "references"
    visuals = read(source / "reduction.json")
    errors = read(source / "geometry-check.json")
    visuals["ball_aligned"] = read(source / "ball-aligned.json")
    errors["ball_aligned"] = read(source / "ball-aligned-check.json")
    versions = {**LABELS, "ball": "铁球收钳", "ball_aligned": "铁球展钳"}
    study = read(out / "mobility/morphologies/mounts/summary.json")
    names = dict(
        ready="原基准",
        angle="仅改角度",
        position="仅改位置",
        observed="位置与方向",
        projected="只取平面位置",
        uniform="按宽等比缩放",
    )
    sizes = []
    trials = []
    for k in ("ball", "ball_aligned", "zeong", "oggo"):
        d = visuals[k]
        if d["glb_sha256"] != errors[k]["sha256"]:
            raise ValueError("Unverified local mesh")
        sizes.append(
            [
                link(d["source"]["archive"], versions[k]),
                " × ".join(f"{a:.2f}" for a in d["extent_m"]),
                f"{d['input_visible_triangles']:,}",
                f"{d['triangles']:,}",
                f"{d['glb_bytes'] / 1000:.1f}",
                f"{errors[k]['max_sample_error_m'] * 1000:.1f}",
            ]
        )
    for d in study["cases"]:
        k, p = d["key"], d["pose"]
        label = "三向标定" if p == "observed" and k == "oggo" else names[p]
        trials.append(
            [
                LABELS[k] + " · " + label,
                *[f"{d[t + '_m_s2']:.3f}" for t in ("forward", "up", "min", "mean", "max")],
            ]
        )
    if len(study["zeong_unadjusted"]["blocked_main"]) != 7:
        raise ValueError("Review mask")
    return (
        "mounts",
        "从外观量取喷口",
        f"""
      <h2>喷口位置改了，配平也会改变</h2>
      <p class="lead">从三套静态外观量得 11 个主喷口中心。沿用早期六轴对照的质量和惯量，分别替换喷口的位置与方向。这样能看清推力线的影响。五机标定组另外修改了肢段比例，两组结果需分开读。</p>
      <h3>静态外观的外包尺寸与减面结果</h3>
      {table(["来源", "外包长 × 宽 × 高 m", "可见原面", "轻量面", "GLB kB", "采样差 mm"], sizes)}
      <p class="capt">同一装配减面前后，逐件双向采样顶点、边中点和面心。采样差只反映减面误差。铁球原收钳姿势按全高对齐后球径 8.26 m。另按万代线稿将球径估为 5.94 m，调整炮管和两对夹爪，仍保持 12.8 m 全高。</p>
      <h3>零合力矩平移　m/s²</h3>
      {table(["六轴对照 · 改动", "前", "上", "最弱", "均值", "最强"], trials, [3, 5, 8])}
      <p class="capt">主喷预转 0.5 s。维持关节角度，保留遮挡和阀门上限。橙色标记的喷管开口只提供几何线索，实际推力轴与位置由各试验独立设置。</p>
      <p><b>单炮铁球</b>　收钳版背部两个口沿各取 24 点，拟合的反力轴从竖直向前偏 46.3°。只改角度已能提高前向加速度，同时换位置后又上升到 1.459 m/s²，向上能力则下降。腹侧四喷保留对照布局。</p>
      <p><b>无腿吉翁号</b>　直接代入实测高度时，七个开口都落在简化裙甲盒体内。这里只采纳平面位置，沿用 −8.85 m 的安装高度。两大五小仍朝下排气。最强方向变化很小，球面均值略有提高。</p>
      <p><b>食人魔</b>　仅按宽度等比缩放时，外包长 11.49 m、高 7.22 m。按三项尺寸调整后，长向增加约 0.96%，高度增加约 8.0%。圆形截面会略有变形。两种标定下的平均加速度只差约 0.001 m/s²。</p>
      <div class="note">作者依次为 Fab Delalune、Melvyn ROLLAND 与上游作者、ハイドボンブ（ミ・クベP）。本地研究件经过分件、绑定、材质重设和标尺核对。可移植实验包只含测量记录与独立力学模型，未附三份外部网格。</div>
    """,
    )


def departures(path, table, lineplot):
    folder = path / "departures"
    d = read(folder / "summary.json")
    cases = d["cases"]
    fine = d["half_step"]
    curves = []
    rows = []
    for k, title in {**LABELS, "ball_slanted": "铁球斜喷"}.items():
        r = cases[k]
        x = r["exit_course"]
        if not r["passed"] or not fine[k]["passed"] or abs(x["pulse_deg"] - 51) > 1.0e-5:
            raise AssertionError("Check flight")
        if k in ("rx78", "zaku", "ball", "ball_slanted"):
            with np.load(folder / (k + ".npz")) as z:
                curves.append((title, z["t"][::8], np.linalg.norm(z["velocity"][::8], axis=1)))
        rows.append(
            [
                title if k != "oggo" else "食人魔收臂",
                f"{r['tilt_deg']:.1f}°",
                f"{r['main_pct']:.1f}%",
                f"{r['axial_accel_m_s2']:.2f}",
                f"{x['final_speed_m_s']:.2f}",
                f"{x['min_radius_m']:.1f}",
                f"{x['radius_speed_m_s']:.2f}",
                f"{r['fuel_kg']:,.1f}",
                f"{r['work_kJ']:.1f}",
            ]
        )
    diff = max(
        abs(a["exit_course"]["final_speed_m_s"] - fine[k]["exit_course"]["final_speed_m_s"])
        for k, a in cases.items()
    )
    fuel = max(abs(a["fuel_kg"] - fine[k]["fuel_kg"]) for k, a in cases.items())
    return (
        "profile-exit",
        "同一后撤点的连续变向",
        f"""
    <h2>先后退 60 米，再边转身边加速</h2>
    <p class="lead">五台机体从静止起步，在第 11.2 秒同时到达后方 60 m，速度均为向后 24 m/s。随后用 12 秒滚转变向，速度方向偏离原后方 33.23°。最后按各自配平出力推进 2 秒，关机后自由滑行 2 秒。</p>
    {lineplot("速率 m/s　横轴为秒", curves, [0, 4, 8, 11.2, 15, 19, 23.2, 25.2, 27.2], [0, 25, 50, 75, 100, 125], h=146)}
    <p class="capt">变向时以同一曲线滚转 180°。机身沿转弯平面先越过目标方向再回正，附加角脉冲峰值取 51°。轨迹连续，后撤点没有重设姿态、位置或速度。此前六轴对照的角脉冲为 46°。</p>
    <h3>同一时间表下的实测结果</h3>
    {table(["构型", "后仰", "主推", "轴向 a", "末速", "最小半径", "弯中速", "耗剂 kg", "正功 kJ"], rows, [2, 6])}
    <p class="capt">主推为末段主喷阀门出力占额定值的比例，腿部另计。轴向加速度用 m/s²，速度用 m/s。最小曲率半径用 m，在变向段按 40 ms 的平均速度与横向加速度计算。弯中速取该时刻，速度不同会影响半径。</p>
    <p><b>背包与腿部</b>　高达通过髋膝与踝关节调整足底反力轴，背包及足底可同时满推。红扎古小腿喷口全开时，背包取约 76.5% 来平衡力矩。两者的关节正功含后仰时的收腿动作。</p>
    <p><b>铁球的喷口角度</b>　垂直安装组若要求全部主喷平行满推，配平需要偏转 30.14°，超出了 15° 的限位。保留限位并降低背喷出力，仍可完成机动。斜装组能同时满推，末速提高约 {cases["ball_slanted"]["speed_m_s"] - cases["ball"]["speed_m_s"]:.1f} m/s，也多用约 {cases["ball_slanted"]["fuel_kg"] - cases["ball"]["fuel_kg"]:.0f} kg 推进剂。</p>
    <p class="capt">七组 100 Hz 与 200 Hz 积分均通过，末速差最大 {diff:.2e} m/s，耗剂差最大 {fuel:.2e} kg。无腿机体此处保持关节角度，转身靠推进器。正功接近零不计喷口偏转耗电。</p>
    <div class="note">在 <a href="profiles.html#play/rx78/depart/blocks">连续机动回放</a> 中可对准同一时刻切换机体。各机体使用固定全备质量。等效耗剂以 220 s 比冲换算。时间表相同，飞行距离不同，这组结果不代表同距竞速排名或全局最优。</div>
    """,
    )


def attitude(path, table):
    values = read(path / "attitude/summary.json")
    bounds = {r["key"]: r["sufficient_s"] for r in read(path / "attitude/certificates.json")}
    trials = values["rows"] + values["refined"]
    if len(trials) != 120 or not all(r["passed"] for r in trials):
        raise ArithmeticError("Unverified arbitrary attitude trials")
    actions, turns = [], []
    for k, title in LABELS.items():
        label = "食人魔收臂" if k == "oggo" else title
        r = {(x["mode"], x["tag"]): x for x in values["rows"] if x["key"] == k}
        a, b, c = [r[(method, "combined")] for method in ("closed", "open", "rcs")]
        actions.append(
            [
                label,
                str(a["cycles"]),
                f"{a['total_s']:.2f}",
                f"{b['total_s']:.2f}",
                f"{b['work_kJ']:,.1f}",
                f"{c['total_s']:.2f}",
                f"{c['fuel_kg']:.1f}",
            ]
        )
        y, h, m = [r[("rcs", tag)] for tag in ("yaw", "half", "mixed")]
        turns.append(
            [
                label,
                f"{y['total_s']:.2f}",
                f"{h['total_s']:.2f}",
                f"{h['fuel_kg']:.1f}",
                f"{m['total_s']:.2f}",
                f"{np.ceil(bounds[k] * 100) / 100:.2f}",
            ]
        )
    return (
        "profile-attitude",
        "任意姿态与大角度停稳",
        f"""
    <h2>转 30° 后，手脚一定要回到原位吗</h2>
    <p class="lead">绕机体初始轴 (−1, 1, 1) 合成的单位向量一次转动 30°。RX 保留终姿只用 1.04 秒，复位需要 8.64 秒。铁球两种关节动作都要约 24 秒。它的姿控喷口能在 4.12 秒内完成同一转动。</p>
    <h3>纯关节动作与锁臂喷口完成同一目标</h3>
    {table(["构型", "闭环数", "复位 s", "留姿 s", "留姿 kJ", "喷口 s", "耗剂 kg"], actions, [3, 4])}
    <p class="capt">复位组将相同闭环连续积分。留姿组允许最后一段停在新的关节角，可在末段前重复闭环，保留约 10% 以上的行程。两组喷口消耗均为零。正功按关节分别累计。结果依赖给定的动作族和驱动上限。</p>
    <h3>更换初始朝向和目标，姿控喷口能否停稳</h3>
    {table(["构型", "偏航 90° s", "三轴 180° s", "180° 耗剂 kg", "异向三轴 s", "理论充分时长 s"], turns, [2, 3])}
    <p class="capt">180° 转轴为 (2, −3, 1) 归一化。异向三轴从 (20°, 10°, −45°) 转到 (137°, −52°, 71°)，按内禀 ZYX 输入，沿最短四元数路径规划。另测跨越 ±180°、俯仰 90° 等目标。计时到断控，不含随后的漂浮。</p>
    <p>每个构型有 8 个喷口目标和 2 个纯关节试验。60 次主试验和 60 次半步长复算都通过。断控两秒内，最大姿态误差 {max(r["target_error_deg"] for r in trials):.2e}°，残余角速度不超过 {max(r["hold_rate_deg_s"] for r in trials):.2e}°/s。</p>
    <h3>最后一列对什么情况成立</h3>
    <p>保持指定准备姿势，固定质量，允许连续调阀。分别解出角加速度三项和角速度二次型六项的正负出力。按非负权重叠加，计入陀螺力矩、阀门、总供给与关节力矩限制。取任意最短转角不超过 π，按五次曲线保留 20% 余量。</p>
    <div class="note">理论列给出上述理想条件下任意起止朝向够用的保守时长。25 Hz 离散控制仅验证表内及配套样本。纯关节没有全姿态保证。可在 <a href="profiles.html#play/rx78/slew/blocks/rx78_slew_combined_open">大角度回放</a> 查看剩余转角与自由漂浮。</div>
    """,
    )
