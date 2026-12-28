"""Print the five-craft study directly from the saved numerical evidence and local captures."""

import base64
import json
import shutil
from html import escape
from pathlib import Path

import numpy as np
from playwright.sync_api import sync_playwright
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / "results/twin/profiles/ms"
NAMES = {"rx78": "RX-78-2", "zaku": "MS-06", "ball": "铁球", "zeong": "吉翁号", "oggo": "食人魔"}
K = list(NAMES)
INK = "#15384c"
PINE = "#007870"
RUST = "#b4562b"
GOLD = "#a37308"
BLUE = "#3061a5"
ROSE = "#90436e"
GRID = "#cedadd"


def read(key):
    return json.loads((BASE / (key + ".json")).read_text())


def pick(key, index):
    return {r[index]: r for r in read(key)}


def table(cols, rows, cls="", high=()):
    heads = "".join(f"<th>{h}</th>" for h in cols)
    body = []
    for row in rows:
        assert len(row) == len(cols)
        tr = '<tr class="focus">' if row[0] in high else "<tr>"
        body.append(tr + "".join(f"<td>{t}</td>" for t in row) + "</tr>")
    return f'<table class="{cls}"><thead><tr>{heads}</tr></thead><tbody>{"".join(body)}</tbody></table>'


def photo(name, caption=""):
    src = base64.b64encode((BASE / "figures" / (name + ".png")).read_bytes()).decode()
    text = f"<figcaption>{caption}</figcaption>" if caption else ""
    return f'<figure class="photo"><img src="data:image/png;base64,{src}" alt="{escape(caption)}">{text}</figure>'


def pair(a, b):
    return f'<div class="pair">{a}{b}</div>'


def box(label, text, warn=False):
    return f'<div class="box {"warn" if warn else ""}"><b>{label}</b>{text}</div>'


def place(name, caption, text):
    return f'<div class="place">{photo(name, caption)}<div>{text}</div></div>'


def legend(items):
    return (
        '<div class="legend">'
        + "".join(
            f'<span class="{"dash" if dash else ""}" style="--c:{c}">{label}</span>'
            for label, c, dash in items
        )
        + "</div>"
    )


def chart(series, xt, yt, xunit, yunit, caption, *, marks=(), height=198):
    """Curves come from sampled states. Thin only at screen subpixel density."""

    def X(a):
        return 47 + (a - xt[0]) / (xt[-1] - xt[0]) * 603

    def Y(a):
        return height - 29 - (a - yt[0]) / (yt[-1] - yt[0]) * (height - 61)

    s = [
        f'<svg viewBox="0 0 674 {height}" xmlns="http://www.w3.org/2000/svg" role="img" aria-label="{escape(caption)}">'
    ]

    def label(x, y, title, anchor="middle"):
        s.append(f'<text x="{x}" y="{y}" text-anchor="{anchor}">{title}</text>')

    def line(x, y, u, v, color=GRID, extra=""):
        s.append(f'<path d="M{x},{y} L{u},{v}" stroke="{color}" stroke-width="1" {extra}/>')

    label(0, 17, yunit, "start")
    for d in yt:
        line(47, Y(d), 650, Y(d))
        label(38, Y(d) + 4, f"{d:g}", "end")
    for d in xt:
        line(X(d), height - 30, X(d), height - 25)
        label(X(d), height - 9, f"{d:g}")
    label(673, height - 9, xunit, "end")
    for d, desc in marks:
        line(X(d), 27, X(d), height - 29, "#748b91", 'stroke-dasharray="3 4"')
        label(X(d), 17, desc)
    for _, color, dash, x, y in series:
        assert min(y) >= yt[0] - 0.001 and max(y) <= yt[-1] + 0.001, (min(y), max(y), yt)
        assert min(x) >= xt[0] - 0.001 and max(x) <= xt[-1] + 0.001
        # Keep the local extrema of every bucket so that short peaks survive.
        if len(x) > 950:
            ids = {0, len(x) - 1}
            for bucket in np.array_split(np.arange(len(y)), 460):
                ids.update([bucket[y[bucket].argmin()], bucket[y[bucket].argmax()]])
            ix = sorted(ids)
            x, y = x[ix], y[ix]
        poly = " ".join(f"{X(a):.2f},{Y(b):.2f}" for a, b in zip(x, y, strict=True))
        style = 'stroke-dasharray="6 4"' if dash else ""
        s.append(
            f'<polyline points="{poly}" fill="none" stroke="{color}" stroke-width="2.35" stroke-linejoin="round" {style}/>'
        )
    s.append("</svg>")
    return (
        '<figure class="chart">'
        + legend([a[:3] for a in series])
        + "".join(s)
        + f"<figcaption>{caption}</figcaption></figure>"
    )


def sphere_atlas(env):
    """Equirectangular bins, nearest measured ray. No inference near the peaks."""
    from scipy.spatial import cKDTree

    plots = [
        ("rx78_ms", "RX-78-2　中位"),
        ("rx78_ms_cant", "RX-78-2　背包预摆 14°"),
        ("zaku_ms", "MS-06　中位"),
        ("zaku_ms_cant", "MS-06　背包预摆 12°"),
        ("ball_ms", "RB-79　铁球"),
        ("oggo_ms", "MP-02A　食人魔"),
        ("zeong_ms", "MSN-02　双手装配"),
        ("zeong_ms_free_lr", "MSN-02　卸双手"),
    ]
    limits = np.array([0, 0.4, 0.5, 0.65, 0.85, 1.2, 2, 4, 6, 8.5])
    colors = [
        "#172b54",
        "#214a79",
        "#1b6f94",
        "#128f9c",
        "#37ac9d",
        "#84c88d",
        "#e5d674",
        "#ef9a4a",
        "#c95425",
    ]
    scale = "".join(
        f'<rect x="{22 + j * 70}" y="2" width="70.2" height="13" fill="{c}"/>'
        for j, c in enumerate(colors)
    )
    scale += "".join(
        f'<text x="{22 + j * 70}" y="31" text-anchor="middle">{d:g}</text>' for j, d in enumerate(limits)
    )
    legend = f'<svg viewBox="0 0 674 36">{scale}</svg>'
    W, H = 160, 72
    az, el = np.meshgrid(np.linspace(-np.pi, np.pi, W), np.linspace(np.pi / 2, -np.pi / 2, H))
    directions = np.stack((np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)), axis=-1)
    with np.load(BASE / "envelope/grid.npz") as z:
        index = cKDTree(z["direction"]).query(directions)[1]
    tiles = []
    for key, name in plots:
        with np.load(BASE / f"envelope/solutions/{key}.npz") as z:
            raw = z["accelerations"]
            assert raw.min() >= 0 and raw.max() < limits[-1]
            values = np.searchsorted(limits, raw[index], side="right") - 1
        bands = [[] for _ in colors]
        for j, scan in enumerate(values):
            edges = np.r_[0, np.flatnonzero(np.diff(scan)) + 1, W]
            for start, stop in zip(edges[:-1], edges[1:], strict=True):
                bands[scan[start]].append(f"M{start},{j}H{stop}v1H{start}Z")
        image = "".join(
            f'<path fill="{colors[i]}" d="{"".join(points)}"/>'
            for i, points in enumerate(bands)
            if points
        )
        h = env[key]["area_1_pct"]
        axes = "".join(
            f'<text x="{27 + 72 * j}" y="158" text-anchor="middle">{s}</text>'
            for j, s in enumerate(["后", "右", "前", "左", "后"])
        )
        tiles.append(f"""<figure><div class="place"><b>{name}</b><span>≥ 1　{h:.1f}%</span></div>
        <svg viewBox="0 0 328 162" role="img" aria-label="{name} 加速度分布">
        <g transform="translate(27 5) scale(1.8 1.85)" shape-rendering="crispEdges">{image}</g>
        <path d="M27 71.6h288 M99 5v133 M171 5v133 M243 5v133" stroke="white" stroke-opacity=".53" stroke-dasharray="3,3" fill="none"/>
        <text x="2" y="15">上</text><text x="2" y="76">0°</text><text x="2" y="136">下</text>{axes}
        </svg></figure>""")
    return f'<div class="atlas">{legend}<div class="tiles">{"".join(tiles)}</div></div>'


def blocks(parts):
    out = []
    for label, title, lead, body, path in parts:
        i = len(out) + 1
        intro = f'<p class="intro">{lead}</p>' if lead else ""
        out.append(f"""<section id="p{i}" class="{"title" if i == 1 else ""}">
        <header><b>AMBAC  /  MS • 05</b><span>{label}</span></header>
        <main><h1>{title}</h1>{intro}{body}</main>
        <footer><span>{path}</span><b>{i:02d} / {len(parts):02d}</b></footer></section>""")
    return "".join(out)


def report():
    info = json.loads((ROOT / "ambac/twin/ms_points.json").read_text())
    points = info["models"]
    shape = {(s["family"], s["mode"]): s for s in read("shape")}
    env = pick("envelope/summary", "name")
    exit = pick("departures/summary", "case")
    recover = {(r["family"], r["variant"]): r for r in read("outcomes")}

    def total(label):
        return recover["all", label]

    def count(label):
        r = total(label)
        return f"{r['passed']}/{r['total']}"

    def success(mode):
        return sum(shape[k, mode]["passed"] for k in K)

    assert success("resolved") == 135 and success("replay") == 0 and count("corrected") == "142/142"
    pages = []

    def add(*args):
        pages.append(args)

    nav = [
        (2, "五机数据与方法"),
        (3, "吉翁号双手装配"),
        (4, "主喷口与安装座"),
        (5, "纯 AMBAC 迁移"),
        (6, "失稳恢复与迁移"),
        (7, "全向加速度"),
        (8, "后退与三维变向"),
        (9, "铁球的机械臂"),
        (10, "冲量传递"),
        (11, "受损与被动关节"),
        (12, "脱开接口的条件"),
        (13, "手部点火与减旋"),
        (14, "在线观测与重解"),
        (15, "全向加速度分布图"),
        (16, "验收与复算索引"),
    ]

    def metric(n, text):
        return f"<div><strong>{n}</strong><p>{text}</p></div>"

    add(
        "无重力多体动力学研究　／　模型换装复验",
        "换了机体，转姿动作还能用吗？",
        "用五台机体的实测喷口与转轴，检验旧解算器、纯肢体动作以及吉翁号双手的分离条件。",
        photo("zeong", "图 1　MSN-02 吉翁号。两侧手部总成已重新连接至肘销，黄色矩形口与前臂一起运动。")
        + '<div class="findings">'
        + metric(
            f"{success('resolved')} / 135",
            "按新惯量与关节约束重算后，纯肢体转姿全部达标。直接搬用旧动作没有一条达标。",
        )
        + metric(
            count("corrected").replace("/", " / "),
            "开放全部可用阀，修正后的反馈恢复通过全部旧初态。保留原供给时为 130/147。",
        )
        + metric(
            "0 → 6 / 6",
            "六种带弹出冲量的运动中拆手任务，直接拆均撞销，先回到已验证的开臂姿势则全部通过。",
        )
        + '</div><nav class="nav">'
        + "".join(f'<a href="#p{i}"><b>{i:02d}</b> {t}</a>' for i, t in nav)
        + "</nav>",
        "2026.12  /  MuJoCo 4.2  /  5 vehicles  /  zero gravity",
    )

    rows = []
    for k in K:
        m = points[k]
        e = env[k + "_ms"]
        rows.append(
            [
                m["model"],
                f"{m['scale']:.6f}",
                dict(
                    rx78="头顶 18.0",
                    zaku="头顶 17.5",
                    ball="总高 12.8",
                    zeong="总高 17.3",
                    oggo="总高 7.8",
                )[k],
                f"{e['mass_kg'] / 1000:.1f}",
                f"{e['budget_N'] / 1000:,.2f}",
                20 if k in K[:2] else 6,
            ]
        )
    add(
        "01 / 数据与方法",
        "几何测量、力学假设与传递路径",
        "外观提供安装位置，刚体模型决定运动。保持同一组质量与推力预算，才能把位置变化和控制器变化分开比较。",
        table(["文件机型", "尺度倍率", "标尺 m", "质量 t", "总推力 kN", "活动轴"], rows)
        + '<p class="small">质量取全备预算。两台人形文件按原名记录，未对机型细分版本另作推定。高度标尺和预算出处见原机设目录 catalog.json。方向约定为 X 前、Y 左、Z 上。</p>'
        + place(
            "zeong_overlay",
            "图 2　外观与简化多刚体叠加。细线为代理盒。",
            """<h2>测量哪些量</h2><p>读取绑定矩阵和静态骨骼，使用人工选取的口沿顶点拟合平面和圆心。矩形口保留四角。坐标统一到米制，排气方向与反力相反。未从动画轨道抄录动作。</p><p>五机共识别 22 个主要或足底口、8 个铁球候选口和 8 个手部矩形口。分布姿控阵列其余部分沿用参数化假设。</p>""",
        )
        + """<h2>如何把网格变成受控对照</h2>
        <p>① 保留旧刚体与控制器。② 只替换主喷口位置、方向、数量和所属连杆。③ 更新关节轴心、惯性盒、活动边界附近的碰撞几何及小喷口。④ 在相同新刚体上更换推力分配与转姿搜索方法。每一步都用相同的传感器记录和世界系目标。</p>
        <p>各段质量按旧预算分配，用箱体合并惯量和质心。喷口通过各自安装点施力，关节电机只施加内力矩。单阀保持非负，姿控组共享总预算的 10%。没有位姿强制约束或隐藏的六轴基座驱动。</p>
        <h2>何时拒绝初始姿势</h2>
        <p>初版 RX 的小腿盒与踝部有 5 条记录压入超过 20 mm，最深 40.65 mm。依据网格把小腿下缘相对踝轴的距离从约 0.324 m 改为 0.523 m，保持连杆质量。147 个旧初态全部能加载。独立新样本中真实穿裙的吉翁号仍会被拒绝。</p>"""
        + box(
            "尺度限制",
            "食人魔网格按全高 7.8 m 统一定尺，含外设约长 11.30、宽 10.95 m。原资料宽 14.7 m 的具体姿势未确定。保留这个差异，避免人为改变力臂。",
            True,
        ),
        "ms_points.json  ·  sites.csv  ·  valves.csv  ·  preflight.csv",
    )

    mounted = read("mount")
    gap = [r["skin_gap_m"] for r in read("hand_clearance") if r["id"] == "ready"]
    motion = read("hand_motion") + read("staged_motion")
    mounts = points["zeong"]["mounts"]
    rows = [
        [
            label,
            f"{m['elbow_bone']} → {m['bone']}",
            f"{m['raw_seat_tip_distance_m']:.3f}",
            f"{m['pin_radius_m']:.3f}",
            f"{m['bore_radius_m']:.3f}",
            f"{m['insertion_m']:.3f}",
            f"{gap[i]:.3f}",
        ]
        for i, (label, m) in enumerate([("左", mounts["l"]), ("右", mounts["r"])])
    ]
    add(
        "02 / MSN-02　接口配准",
        "先把手装回肘部，再确定喷口力臂",
        "压缩包里每侧手指、前臂和四个黄色矩形口同属一个释放单元。原始绑定姿势把整件放到了裙甲里。只移动标记会留下错误的质量分布。",
        pair(
            photo("original", "图 3a　原文件。手指从裙甲伸出，销孔不相接。"),
            photo("docked", "图 3b　重装后。沿销轴放置，保持原绕轴角。"),
        )
        + pair(
            photo("joint", "图 3c　左肘。轮廓标明口沿，箭头沿排气方向。"),
            photo("joint_r", "图 3d　右肘。每侧四口，背面开口会被前景遮住。"),
        )
        + table(["侧别", "肘骨 → 手骨", "原孔销距离", "销半径", "孔半径", "插入量", "对裙间隙"], rows)
        + '<p class="small">表内长度为 m。插入 0.25 m 是工程假定。每侧准备角为俯仰 6°、外展 19°、肘屈 36°。零角基准会使前臂与裙甲重叠。</p>'
        + f"""<h2>同时校验蒙皮、力作用点和运动间隙</h2>
        <p>导出时重写节点和逆绑定变换，保留 {mounted["texture_count"]} 张纹理。回读 {mounted["vertices"]:,} 个顶点，世界坐标最大偏差 {mounted["vertex_error_max_m"] * 1000:.5f} mm。浏览器另查 32 个开口角点。</p>
        <p>第一次整程复核有 8 行出现网格接触。补充拇指和外扩裙甲的碰撞几何后重算，累计 {sum(a["port_samples"] for a in motion):,} 个喷口采样，手部中心与相应力学测点差小于 10⁻¹² m。手对裙最小采样间隙为 {min(a["min_hull_gap_m"] for a in motion) * 1000:.1f} mm，未检出手部与对臂交叠。坐标残差只衡量实现的一致性。</p>""",
        "mount.json  ·  hand_clearance.csv  ·  hand_motion.csv  ·  staged_motion.csv",
    )

    add(
        "03 / 喷口位置与指向",
        "喷口数量相近，实际可用推力差别很大",
        "橙色圆环对应测得的主口或足底口，蓝色为候选辅助口。图中箭头标排气方向。下面给出的三维向量则按机体受到的反力书写。",
        pair(
            photo("rx78_ports", "图 4a　RX-78-2 背包两口，每脚两口。"),
            photo("zaku_ports", "图 4b　MS-06 背包两口，每脚一口。"),
        )
        + """<p>背包左口坐标分别约为 (−1.714, 0.667, 2.400) 和 (−1.958, 0.577, 2.656) m。两机零位反力均沿 +Z，准备姿势下排气会打到腿。以 5° 半角和 0.25° 角度步进复核，首次畅通为 12.25° 和 10°。预摆试验选 14° 和 12°，绕安装枢轴转动，随后不再叠加额外摆角。</p>
        <p>足底作用点沿口沿轴线向下延长 187 和 158 mm，确保落在力学代理盒外。直喷力矩保持不变，摆动后的有效力臂仍属近似。</p>"""
        + pair(
            photo("ball_ports", "图 4c　RB-79 两斜口、一腹口和辅助候选。"),
            photo("oggo_ports", "图 4d　MP-02A 尾部两口。"),
        )
        + """<p><em>铁球</em>　后方两个出口朝 (0.5, 0, 0.866) 施力，腹下沿 +Z。三口上限各约 70.61 kN。两臂和轴承座能遮住向上的辅助阀。全长约 21.93 m 的外接范围包含炮管。</p>
        <p><em>食人魔</em>　双口位于 (−2.813, ±3.421, 0) m，沿 +X 施力。依据权重挂在主壳。另测随转鼓的安装方式，28 条恢复都成功，配对中位耗剂少 0.31 kg，正功多 0.31 kJ。</p>
        <p><em>吉翁号</em>　裙底前两大、后五小均沿 +Z 推。大口各约 528 kN，小口各约 119 kN。手部单元连接时关闭矩形口，分离后的独立供给见第 13 页。</p>""",
        "plants/*/rig.json  ·  skin.csv  ·  paired.csv",
    )
    data = []
    for k in K:
        old, now = shape[k, "legacy"], shape[k, "resolved"]
        data.append(
            [
                NAMES[k],
                f"{old['large_s']:.2f}",
                f"{now['median_1deg_s']:.2f}",
                f"{now['large_s']:.2f}",
                now["loops"],
                f"{now['large_work_kJ']:,.1f}",
                f"{now['large_margin']:.1%}",
            ]
        )
    turns = []
    for k, col, dash in [("zeong", RUST, False), ("rx78", PINE, True)]:
        with np.load(BASE / f"ambac/guarded/{k}_30_08_resolved.npz") as z:
            stop = shape[k, "resolved"]["large_s"]
            m = z["t"] <= stop + 1.0e-8
            d = Rotation.from_quat(z["qpos"][m, 3:7], scalar_first=True)
            angle = (d[0].inv() * d).magnitude() * 180 / np.pi
            turns.append((f"{NAMES[k]}  ·  {stop:g} s", col, dash, z["t"][m] / stop * 100, angle))
    add(
        "04 / 肢体转姿",
        "换惯量后，旧曲线需要重新求解",
        "只改喷口而不开阀，转姿结果不变。换掉关节轴心、惯量和碰撞外形，旧曲线 135 条全部未达标。重新规划后，同一批目标全部达标。",
        """<p>先把每台机体从静止转向 26 个正负主轴及斜轴，各转 1°。再绕 (−1, 1, 1)/√3 的复合轴转 30°。重放时仍由新机体的关节伺服跟踪旧曲线，输出姿态由浮动根动力学决定。所有喷口关闭，末端再撤去电机力矩两秒。</p>"""
        + table(
            ["机体", "旧 30° / s", "新 1° 中位 / s", "新 30° / s", "回环", "正功 kJ", "末端余量"],
            data,
            high=["吉翁号"],
        )
        + '<p class="small">回环、正机械功和末端余量取新构型 30° 任务。零回环表示单次摆动后留姿。余量为所有关节到较近限位的剩余行程占比中的最小值。未计末端验证时间。</p>'
        + chart(
            turns,
            [0, 20, 40, 60, 80, 100],
            [0, 10, 20, 30, 35],
            "%",
            "相对起点的姿态偏角 / °",
            "图 5　横轴按各自完成时间归一化。吉翁号在一次次回环中累积姿态变化，最大偏角 32.56°，最后停在 30°。两条曲线的时间尺度相差近 69 倍。",
            height=212,
        )
        + """<h2>动作失败发生在哪里</h2><p>换装后的重放有 65 条未通过前向检查，另 70 条超出末端容差或动量残差。两台人形的 30° 动作虽能执行，末态分别偏了 2.528° 和 2.620°。三台特殊机在此任务上均需要处理几何冲突。</p>
        <p>普通搜索找到 114/135 条。加入接触点雅可比形成的局部避碰约束，并对整条路径重新做几何和动力学核验，找到 135/135 条。两档步长均核对目标、残余角速、行程与动量。</p>"""
        + box(
            "可行不等于划算",
            "吉翁号的 88 s 和 23.51 MJ 说明该回环代价高。它是本次搜索找到的一条解，未证明必须做 20 次或存在同样的最短用时。",
        ),
        "shape.csv  ·  ambac/guarded_summary.csv  ·  ambac/guarded/*_resolved.npz",
    )

    rows = []
    for lab, label, reason in [
        ("archive", "旧归档，原供给", "保留两种漂移供给记录"),
        ("corrected_matched", "新构型，原供给", "17 次纯姿控铁球超时"),
        ("legacy", "旧构型，全阀", "铁球 015 超时"),
        ("ports", "仅换主口，全阀", "同一初态未通过"),
        ("full", "新构型，旧算法", "两次容量估计异常，一次局部不可行"),
        ("corrected", "新构型，新分配", "原已通过的 139 条都保留"),
        ("holdout", "新样本 A", "一条初始穿透，一条超时"),
        ("validation", "新样本 B", "保持同样的阀降额与截止条件"),
    ]:
        t = total(lab)
        rows.append(
            [label, count(lab), f"{t['median_cutoff_s']:.2f}", f"{t['median_fuel_kg']:.1f}", reason]
        )
    tests = []
    for k in K:
        r = recover[k, "corrected"]
        tests.append(
            [
                NAMES[k],
                f"{r['passed']}/{r['total']}",
                f"{r['median_cutoff_s']:.2f}",
                f"{r['median_fuel_kg']:.1f}",
                f"{r['median_work_kJ']:.2f}",
                f"{r['median_peak_offset_m']:.2f}",
            ]
        )
    add(
        "05 / 状态反馈",
        "相同的故障，能否在 45 秒内停稳？",
        "每次都读入肢体角度、速率、关节健康、姿态和质心速度。保留原供给会有 147 条。统一改为全阀后，同一初态的重复漂移任务合并为 142 条。",
        table(
            ["分组", "通过", "关机 s", "耗剂 kg", "记录说明"],
            rows,
            "align compact",
            high=["新构型，新分配"],
        )
        + '<p class="small">时间和等效耗剂为成功样本中位数。原供给含 142 条仅有姿控供给和 5 条全阀记录。各列的成功集合不同，不能直接用两行中位数之差代替逐条配对差。</p>'
        + """<h2>修复的是分配失败，供给问题仍要独立处理</h2>
        <p>铁球的极弱方向使旧容量线性规划缩放失稳。新方法在阀上限、共享供给和电机约束内直接求最大可用量。仅当局部问题不可行，才放宽额外的行程储备并重试。硬限位和关机判据保持不变。</p>
        <p>用相同的新分配对比新旧构型，141 条共同成功轨迹的逐条差值中位数为用时 +0.12 s、耗剂 +3.83 kg、关节正功 +0.33 kJ。原供给中失败的 17 条即使延长到 90 s 仍未通过。</p>
        <h2>全阀新分配的逐机中位数</h2>"""
        + table(["机体", "通过", "关机 s", "耗剂 kg", "正功 kJ", "最大偏移 m"], tests, "compact")
        + box(
            "另外 200 个初态",
            "各阀独立降至 70% 至 100%，部分在 1.6 s 失阀。A 组扎古 035 延至 47.48 s 才稳，吉翁号 032 左手与裙部交叠，拒绝导入。B 组 100 条都通过。未重抽或删除失败样本。",
        ),
        "outcomes.csv  ·  paired.csv  ·  followup/summary.csv  ·  validation/summary.csv",
    )

    labels = {k + "_ms": NAMES[k] for k in K}
    labels.update(rx78_ms_cant="RX 预摆", zaku_ms_cant="MS 预摆", zeong_ms_free_lr="吉翁号卸双手")
    rows = []
    for n, title in labels.items():
        d = env[n]
        rows.append(
            [
                title,
                *[f"{d[t + '_m_s2']:.3f}" for t in ["min", "mean", "peak", "forward", "up"]],
                f"{d['area_1_pct']:.1f}%",
            ]
        )
    add(
        "06 / 机动能力",
        "峰值推力能否代表全向加速度？",
        "背包避开腿部后，RX 的峰值从 1.45 提高到 8.27 m/s²，最弱方向的保证值仍为 0.44 m/s²。强方向更快，弱方向仍受姿控阵列限制。",
        table(
            ["准备构型", "全向保证", "球面均值", "峰值", "向前", "向上", "≥ 1 的球面占比"],
            rows,
            high=["RX 预摆", "MS 预摆"],
        )
        + '<p class="small">加速度单位为 m/s²。除特别标明外使用完整安装状态。机体保持当前角度，推力合矩为零。预摆行把背包固定在工作角，足底仍有摆角余量。卸双手行假定母机保留原供给。</p>'
        + place(
            "field",
            "图 6　铁球的方向分布截面视角。亮区表示加速度较高。第 15 页给出统一色标。",
            """<h2>三个指标各回答一个问题</h2><p><em>全向保证</em>来自可行力集合内接球半径，弱方向也能达到。<em>球面均值</em>按 2,562 个方向所代表的球面面积加权。<em>峰值</em>是在最有利方向取得的可行解，另有支撑面上界。</p><p>球面的形状用作方向索引，颜色代表数值。区域占比取方向均匀分布。</p>""",
        )
        + """<h2>保留单向推力与动态准备时间</h2>
        <p>主口摆角上限 15°、速率 30°/s，足底为 10°、45°/s。比较指向准备时间 0.50 s 和无准备两种情形。对 22 个布局，各取 8 个解推进一秒，共做 352 次正向复核。球面估算适用于固定准备姿势，不包含先转身再加速的收益。</p>
        <p>保留补充姿控阀，五机均能在准备姿势配出所查 26 个方向的纯平移及纯转动。只允许从外观识别的喷口时，许多方向不可达。比如吉翁号七个裙底主口中位都朝上推，不能单独提供反向制动。</p>"""
        + box(
            "解释范围",
            "0.50 s 是允许调节指向的准备时间。人形预摆的单独动态试验还让背包在开机前等待 0.48 s 和 0.40 s，两种人形共 58 条恢复均通过。",
        ),
        "envelope/summary.csv  ·  envelope/signed.csv  ·  envelope/solutions/",
    )

    rows = []
    lines = []
    for k, color, style in zip(
        K, [PINE, INK, ROSE, RUST, BLUE], [False, True, False, True, False], strict=True
    ):
        r = exit[k]
        rows.append(
            [
                NAMES[k],
                *[
                    f"{r[f]:,.2f}"
                    for f in (
                        "exit_m_s",
                        "radius_m",
                        "speed_at_radius_m_s",
                        "lateral_at_radius_m_s2",
                        "lateral_m_s2",
                    )
                ],
                f"{r['fuel_kg']:,.0f}",
                f"{r['work_kJ']:.2f}",
            ]
        )
        with np.load(BASE / f"departures/{k}.npz") as z:
            lines.append((NAMES[k], color, style, z["t"], np.linalg.norm(z["velocity"], axis=1)))
    add(
        "07 / 连续变向",
        "退到 60 米门点后，继续加速转向",
        "同一门点、同一航向目标和同一截止时刻，比较整机能实现的速度。速度矢量转了 33.23°，机体同时滚转 180°。两者的角度不能互换。",
        chart(
            lines,
            [0, 5, 10, 15, 20, 25, 28],
            [0, 30, 60, 90, 120],
            "s",
            "质心速率 / (m/s)",
            "图 7　门点时刻五机都沿 −X 以 24 m/s 后退。12 s 变向、2 s 配平加速，25.2 s 关机后再记录 2 s。食人魔和 RX 的末速度非常接近。",
            marks=[(11.2, "60 m"), (25.2, "关机")],
            height=190,
        )
        + table(
            ["机体", "末速", "最小半径", "该时速度", "该时 a⊥", "峰值 a⊥", "耗剂 kg", "正功 kJ"], rows
        )
        + '<p class="small">速度为 m/s，半径为 m，加速度为 m/s²。ρ = |v|² / a⊥ 按 40 ms 区间计算。该时速度和法向加速度都取自最小半径处。峰值另取变向段最大值。各轨迹用两档步长复算。</p>'
        + place(
            "retreat",
            "图 8　RX 后退至门点，绿箭头为正在排气。",
            """<h2>肢体变姿带来的差别</h2><p>人形预摆背包，同时调节腿和足底。若固定关节，RX 和扎古分别达到 109.71 和 70.77 m/s，也消耗更少的推进剂。</p><p>铁球展臂至 70°，推进中调向。铁球、扎古选用与其余三机相反的滚转方向。吉翁号和食人魔本次保持关节角度。</p>""",
        )
        + """<h2>怎样解读失败的变向计划</h2><p>去掉铁球的动态指向引导、改为直臂或令扎古沿另一侧滚转，三种指定的离散推力计划均不可行。独立对偶证据只排除这三套时序。把铁球变向段延至 16 s，另一套计划可在总时长 29.2 s 达到 93.23 m/s。</p>""",
        "departures/summary.csv  ·  departures/*.npz  ·  departures/certificates/",
    )

    prior = read("placement/outcomes")
    more = read("guidance/outcomes")

    def cells(series, variant, section="all"):
        r = next(v for v in series if v["variant"] == variant and v["family"] == section)
        return f"{r['passed_and_clear']}/{r['total']}"

    tr = []
    for label, v in zip(
        ["原安装", "只改安装座", "再选单侧肩角", "保留排气空间", "失阀后重选", "允许双臂配合"],
        ["baseline", "bracket", "unmask_one", "unmask", "replan", "balanced"],
        strict=True,
    ):
        advanced = v in ("unmask", "replan", "balanced")
        base = cells(prior, v) if v not in ("replan", "balanced") else cells(more, v, "known")
        tr.append(
            [
                label,
                base,
                cells(more, v, "independent") if advanced else "—",
                cells(more, v) if advanced else "—",
            ]
        )
    add(
        "08 / RB-79　控制姿势",
        "机械臂让开以后，铁球才能向某些方向推",
        "只供姿控阀时，现有推力与力矩矩阵的秩已达 6，但只能配出 14/26 种纯平移、13/26 种纯转动。喷口只能推，线性独立不足以保证双向可控。",
        place(
            "ball_overlay",
            "图 9　铁球双臂和转轴座附近的代理几何。",
            """<h2>先核对阀能否排气</h2><p>把原来靠近轴承座的 28、29 号辅助阀移到固定边沿下方约 70 mm，坐标 (2.602, ±2.919, −5.111) m。上限、阀数与总预算不变。</p><p>这是建议的安装方案。原布局 36 条通过动力学，7 条在核查两口排气时被剔除。</p>""",
        )
        + table(["逐步修改", "已用任务", "新增留出任务", "扩展组合计"], tr, high=["允许双臂配合"])
        + '<p class="small">计数要求动力学与两口排气同时通过。108 个已用任务包括 28 条旧归档和 80 条新初态。后 60 条在选择策略后才使用。扩展组含前 108 条。破折号表示该组未测试。</p>'
        + """<h2>丢失 9 号阀时，先看 7 号阀</h2><p>第 093 条左臂锁死，右臂遮住 7 号。1.60 s 时，9 号突然失效。原策略等到 90 s 也不能稳定。重选保持肩俯仰 35.45°，将右肩外展从 6° 调到 20°。7 号恢复可用，22.16 s 关机。第 071 条的旧解需 46.12 s，双臂方案只需 30.08 s。</p>
        <p>搜索先检查有效力螺旋是否满秩且有严格正的零空间组合，再检查角度扰动和插值路径。实际由关节电机完成移动，失阀后才重新评估。双臂组有 82 条选用配对肩姿，82 次复核，3 次重选。</p>"""
        + box(
            "首要收益是可恢复性",
            "两处改装阀共核对 464,152 个排气样本，未见相交。共同成功的配对任务中，完成时间与耗剂的中位差接近零。",
        ),
        "placement/outcomes.csv  ·  guidance/outcomes.csv  ·  guidance/paired.csv",
    )

    tr = []
    for r in read("contacts/summary"):
        if r["rate_deg_s"] != 28:
            continue
        name = NAMES[r["key"].removesuffix("_ms")] + (
            " 双脚" if r["part"] == "leg" else " 鼓" if r["key"] == "oggo_ms" else " 臂"
        )
        tr.append(
            [
                name,
                f"{r['passive_normal_Ns'] / 1000:.2f}",
                f"{r['passive_hull_effect_deg_s']:.3f}",
                f"{r['passive_hinge_effect_deg_s']:.2f}",
                f"{r['normal_Ns'] / 1000:.2f}",
                f"{r['cutoff_s']:.2f}",
            ]
        )
    add(
        "09 / 内部碰撞",
        "冲量经过关节传到躯干",
        "分别关闭与打开自碰撞，比较同一初态的自由演化。被动接触造成的躯干角速度变化和铰链角速突变可以同时观察到。再从同一起点运行主动恢复。",
        place(
            "contact",
            "图 10　吉翁号前臂与阶梯形裙甲代理接触。",
            """<h2>碰撞参与动力学</h2><p>显式列出可碰撞的代理几何对。刚性连接内部和固定接口重合处不参加接触。法向反力与摩擦通过多体惯量耦合传到其余连杆。</p><p>对每个积分子阶段累计接触功和冲量，再核对子树动量。初态分别取 12°/s 和 28°/s 接近接触面。</p>""",
        )
        + table(
            ["28°/s 组", "被动冲量", "躯干变化", "铰链变化", "主动冲量", "关机 s"],
            tr,
            high=["吉翁号 臂"],
        )
        + '<p class="small">冲量为法向积分 kN·s。变化量为被动接触相对无接触对照的角速差，单位 °/s。铰链变化可以比躯干变化大得多。主动冲量是在控制器参与下的另一条轨迹上测得。</p>'
        + """<h2>外力矩为零时，内碰撞做不到什么</h2>
        <p>单个部件可以因碰撞获得或失去角动量。全机总角动量仍要守恒。只靠内部耗散不能消除已有的整体漂移，或使非零角动量凭空消失。</p><p>开放可用喷口时，14/14 条恢复。预先给躯干反向角速度，让全机初始总角动量为零，再关掉全部喷口做另一组，14/14 条也能停稳。两组的初始动量不同。</p>"""
        + box(
            "载荷边界",
            "扎古双脚 28°/s 对撞时，局部铰链瞬时速度达到额定值的 1.07 倍。紧急模式记下超速，未放大电机上限。软接触结果不能解释为结构无损。",
            True,
        ),
        "contacts/summary.csv  ·  contacts/ambac/summary.csv  ·  transmission.py",
    )

    tr = []
    rows = read("events/summary")
    for k in K:
        r = {x["mode"]: x for x in rows if x["key"] == k + "_ms"}
        tr.append(
            [
                NAMES[k],
                *[
                    f"{r[m]['cutoff_s']:.2f}" if m in r else "—"
                    for m in ("locked", "lost", "hit", "both", "leg")
                ],
                f"{r['hit']['fuel_kg']:.1f}",
            ]
        )
    p = read("passive/summary")

    def ok(mode):
        return sum(a["passed"] and a["half_passed"] for a in p if a["mode"] == mode)

    passive = [
        [lab, f"{ok(m)}/8", note]
        for m, lab, note in [
            ("free", "无额外阻尼", "保留失驱自由度，常有长时间残摆"),
            ("damped", "假设轴承阻尼", "额外耗散有效，转鼓仍未通过"),
            ("coast", "摆到限位", "允许自然摆动，靠限位接触耗能"),
            ("momentum", "动量控制", "其余驱动协同降低失驱关节的相对运动"),
        ]
    ]
    add(
        "10 / 失稳恢复",
        "锁死、脱落和失驱需要分别建模",
        "在 30° 转姿的运动途中施加瞬时事件，继续使用当时的全部关节角和速率。恢复目标为回到世界零姿态并消除漂移，不要求所有关节恢复原角度。",
        """<h2>22 个运动中事件</h2><p>选离动作时长 45% 最近、关节速率至少达到峰值 30% 的时刻。偏心冲量施于躯干局部点 (0.4, −0.9, 0.5) m，世界冲量等于原全备质量乘 (0.8, −1, 0.6) m/s。失去一侧后再施加同一冲量，剩余机体的响应随质量和惯量变化。</p>"""
        + table(["机体", "锁死", "脱落", "受撞", "脱落再撞", "失腿", "单独受撞 kg"], tr)
        + """<p class="small">前五个试验列为各自事件后的关机时间，单位 s。最后一列为单独受撞时等效推进剂。食人魔左侧为整套鼓与臂。三台无腿机未做失腿事件。</p>
        <p>原有角动量和失去部件带走的动量分开核算。锁止按质量矩阵投影求冲量，损失的动能作为非弹性损失。22 条都通过恢复检查。两台人形共有四条在受撞后超过额定关节速度，最高约 1.36 倍。</p>
        <h2>关节还在，但电机不工作</h2><p>五个左肘、两个人形左膝和一个食人魔转鼓各做四种试验。失效电机力矩全程为零。只计 48 s 内两档步长均通过的情形。</p>"""
        + table(["策略", "通过", "现象"], passive, "align")
        + box(
            "未解故障",
            "吉翁号肘部使用动量控制时，粗步长失败、细步长成功，仍按失败计。食人魔的失驱转鼓四种策略均未通过。整体锁止试验无法替代这一类失效。",
            True,
        ),
        "events/summary.csv  ·  passive/summary.csv  ·  impact.py",
    )

    sep = []
    for key, title, why in [
        ("recorded", "运动中直接脱开", "无弹出和有弹出都撞到肘销"),
        ("braced", "静止锁臂后弹出", "左右单手与双手均能退出"),
        ("paired", "运动中锁臂，等 1 s", "锁臂不能消除已有的全机自旋"),
        ("delayed", "运动中锁臂，等 4 s", "延长等待仍有 2 条失败"),
        ("settled", "先稳躯干，允许留姿", "摆臂后双手拆出仍会碰裙部"),
        ("restored", "先恢复发射姿势", "各试验首次通过，无需关闭冲突阀"),
    ]:
        r = read(f"separation/{key}")
        valid = sum(v["clear"] and v["half_clear"] for v in r)
        sep.append([title, f"{valid}/{len(r)}", why])
    example = pick("release/summary", "id")["stroke_l_0"]
    add(
        "11 / MSN-02　脱离接口",
        "只看母机，十二次危险脱离都会被漏掉",
        "先做瞬时动量核算，然后把左右手分别当作自由刚体，检查离销、排气和三角网格间隙。两项检查得出的结论不同。",
        pair(
            photo("interface", "图 11a　接口分解示意。销留在肘部。"),
            photo("separated", "图 11b　解锁后两手自由滑行，母机已恢复。"),
        )
        + f"""<p>假定每侧释放单元占前臂质量的 90%，约 11.020 t。拆左手、双手后母机质量分别为 220.880、209.860 t。新刚体继承原质心速度和自转，接口冲量对两侧等大反向。第 {example["record_s"]:.2f} 秒摆臂中即使不弹射，拆掉左手也使剩余质心移位 {example["com_shift_m"]:.3f} m，母机绕新质心的角动量从近零变为 {example["post_H_Nms"] / 1000:.1f} kN·m·s。</p>
        <p>只考核母机时，12 条分离和 2 条不拆对照全部恢复。进一步追踪脱离件，12 条直接拆手在 0.05 至 0.57 s 内全部与肘销重叠。触碰时终止几何检验，不推断碰撞后的去向。</p>"""
        + table(["动作顺序", "通过", "失败或通过原因"], sep, "align", high=["先恢复发射姿势"])
        + '<p class="small">运动中比较包括摆臂、自旋两种初态，左手、右手、双手三种选择。最后四行均每侧弹出 8,000 N·s。在最末两行，先完成相应恢复并放手验证两秒，再锁臂弹出、滑行 1 s。若姿控喷流冲突，允许离线禁用受影响的阀再试。</p>'
        + box(
            "一次安全的静止分离",
            "双手约 0.31 s 脱销，滑行到 1 s 解锁肘部，母机 7.16 s 停喷。分离功约 6.51 kJ，母机耗剂 10.95 kg。该试验没有线缆张力或再捕获。",
        ),
        "release/summary.csv  ·  separation/{recorded,braced,settled,restored}.csv",
    )

    u = read("module/coordinated_lr/result")["primary"]
    turn = u["units"]["l"]["turn_deg"]
    speed = u["units"]["l"]["end_speed_m_s"]
    spin = []
    for key, title, color, dash in [
        ("coordinated_lr", "三段减旋", PINE, False),
        ("linear", "单次反向力矩", RUST, True),
        ("drift", "不点火", BLUE, True),
    ]:
        with np.load(BASE / f"module/{key}/combined.npz") as z:
            spin.append(
                (title, color, dash, z["t"], np.linalg.norm(z["vel_l"][:, 3:], axis=1) * 180 / np.pi)
            )
    add(
        "12 / MSN-02　脱离后的运动",
        "四个平行口可以减旋，不能任意平移",
        "每手有四个约 0.297 × 0.731 m 的矩形口。按口沿法向施力，四列力螺旋的秩为 3，只能直接产生一个方向的推力与两个方向的力矩。",
        place(
            "powered",
            "图 12　末段减旋。亮绿色为正在排气的口。",
            """<h2>先检查排气是否畅通</h2><p>用四角外扩的 34 m 长喷流，同时检查自身、母机和另一只手。每口假设独立限推 20 kN。第 1 秒仅 4 号畅通，四口按无力矩比例点火会喷向母机。</p><p>过早点燃 4 号也有代价。2,000 和 4,000 N·s 会穿过母机喷流。8,000 N·s 在 2.08 s 碰壳。</p>""",
        )
        + """<p>标称轨迹让母机禁用 16、20 号辅助阀。两手在 2 s 时各开 4 号，12.5 kN 持续 0.4 s。母机 7.16 s 停喷，7.52 s 四个口都已让开。第 8 秒开始分三段制动，每段 1.2 s。</p>"""
        + chart(
            spin,
            [0, 2, 4, 6, 8, 10, 12, 14],
            [0, 2, 4, 6, 8, 10],
            "s",
            "左手自转速率 / (°/s)",
            "图 13　两种制动轨迹在第 8 秒以前重合。单次制动残余约 0.056°/s。为消除轴向分量，三段动作曾短时增旋，随后在 11.60 s 停喷。各曲线只画至记录末端。",
            marks=[(2, "4 号点火"), (8, "制动"), (11.6, "停喷")],
            height=195,
        )
        + f"""<p>在手部坐标系积分角动量方程，利用姿态变化带来的耦合。联合优化各段非负阀值，使末端角动量归零并减少总冲量。独立复算时两手各转过约 {turn:.2f}°，合计耗剂 13.31 kg，母机另需 10.95 kg。两秒放手期角速始终小于 3 × 10⁻⁹ °/s。</p>"""
        + box(
            "仍有平移",
            f"每手末速约 {speed:.2f} m/s。减旋只要求角速度归零，未指定末姿或飞回母机。16 组含故意失败的对照中，12 组通过几何检查，8 组同时停旋。",
            True,
        ),
        "module/summary.csv  ·  module/coordinated_lr/combined.npz  ·  ms_pod_control.py",
    )

    rotated = pick("module/transfer", "id")
    observed = pick("module/observed/summary", "id")
    tests = []
    for tag in ["080", "090", "110", "120", "mixed"]:
        a, b, c = [rotated[f"{prefix}_{tag}"] for prefix in ("replay", "solve", "wait")]
        d = observed["known_" + tag]
        tests.append(
            [
                "0.8 / 1.2" if tag == "mixed" else f"{int(tag) / 100:.1f}",
                f"{a['end_rate_deg_s']:.3f}" if a["passed"] else "喷向母机",
                "通过" if b["stopped"] else "喷向母机",
                f"{c['brake_s']:.2f}",
                f"{d['brake_s']:.2f}",
                f"{d['end_s']:.2f}",
            ]
        )
    samples = [r for r in observed.values() if r["sample"] == "new"]
    add(
        "13 / 参数变化",
        "制动要等到喷口让开",
        "改变每侧手部惯量，保持总质量、质心、外形和弹出冲量不变。沿用同一初始角冲量，因此较大惯量的手在分离后转得更慢。",
        """<h2>先把参数告诉求解器</h2><p>一组实验直接重放标称阀值，另一组固定 8 s 开始但按新惯量重算，还有一组按较慢一侧的惯量倍率延后再重算。要求同时消除自旋并避开实体与排气，结果依次为 0/5、3/5、5/5。</p>"""
        + table(
            ["左右倍率", "重放残速", "固定 8 s 重解", "延后至 s", "观测触发 s", "观测停喷 s"],
            tests,
            high=["1.2"],
        )
        + '<p class="small">残速取两手中较大角速，单位 °/s。只有一个倍率时左右相同。标称工况固定 8 s 制动、11.6 s 停喷。最后两列来自另一轮未给出实际倍率的试验。</p>'
        + """<h2>再隐藏真实倍率</h2>
        <p>每手的实际惯量设为 k I₀。已知标称惯量 I₀、质心、喷口力臂和推力。以 25 Hz 采集 2.0 到 2.4 s 共 11 个姿态及角速度样本。将角动量增量与喷口力矩积分都变换到世界轴，以最小二乘估计 k。</p>
        <div class="math">k Δ(R I₀ ω) = ∫ R τ dt</div>
        <p>母机停喷后，每 40 ms 检查两手全部开口。连续 6 个样本畅通即触发，首末相距 0.20 s。读取当前角速度后才计算三段阀指令。缩短记录到这一时刻，仍可得到相同决定。独立地用 10 ms 和 5 ms 步长复核整段动作。</p>"""
        + f"""<p><em>双侧惯量增加 20% 时</em>，第 8 秒制动会喷到母机，延后方案等到 9.20 s。按观测，8.28 s 开始畅通，8.48 s 即可制动，12.08 s 停喷。</p>
        <h2>交叉检查</h2><p>原五种变化、标称构型和 {len(samples)} 条随机新样本均通过，共 {sum(r["passed"] for r in observed.values())}/{len(observed)}。新样本分别抽取左右惯量倍率 0.8 至 1.2、每侧冲量 4,500 至 5,500 N·s、喷流半角 3° 至 7°。两档积分触发时刻一致。</p>"""
        + box(
            "限制",
            "传感器无噪声，已知力矩和轴比。只估计一个标量，不能由这一次脉冲识别一般惯量张量、质心和推力误差。全程最窄的实测离件间隙约 27 mm，未计形变。",
            True,
        ),
        "module/transfer.csv  ·  module/observed/summary.csv  ·  ms_pod_observer.py",
    )

    t = read("timing")
    add(
        "14 / 方向图",
        "同一色标下的全向加速度分布",
        "横轴为机体方位，中央向前，左右边界都向后。纵轴为仰角，从向上经水平到向下。色标为可保持零合矩的平移加速度，单位 m/s²。每图右上列出至少达到 1 m/s² 的球面占比。",
        sphere_atlas(env)
        + """<p class="small">图 14　每个像素采用最近的球面试探值，不在峰值附近外推。展开图会放大上下两极，右上百分比使用原球面面积权重。背包预摆主要拓宽朝上的强区，食人魔的主推力则集中在前方。该图只比较第 7 页的准备姿势。</p>""",
        "envelope/grid.npz  ·  envelope/solutions/*.npz  ·  envelope/summary.csv",
    )
    add(
        "15 / 复算附录",
        "怎样判定一次动作通过",
        "轨迹的终端检验、几何复核和机械安全是三个层次。这里能复核前两层的指定条件。下列记录均以 results/twin/profiles/ms 为起点。",
        """<h2>时间、耗剂、功与偏移</h2>
        <div class="math">J = t / 10 + m<sub>p</sub> / (0.001 M) + 0.25 W<sub>+</sub> / 1000 + 0.25 D / 50</div>
        <p>t 为关机秒数，M 和 m<sub>p</sub> 分别为原机质量与等效耗剂，单位 kg。正机械功 W<sub>+</sub> 为所有电机正功率的积分，单位 kJ。D 为相对目标巡航系的最大质心偏移，单位 m。默认分数用于比较候选或评价运行结果。指定几何、末态和上限始终优先。</p>
        <p>动力学采用恒质量，耗剂按总冲量与 220 s 比冲折算。未计关节效率、负功回收、热负荷、液体晃动、供能或燃料用尽后的质量分布改变。关节力矩和额定速度为工程假设。</p>
        <h2>恢复判据与接触参数</h2>
        <p>反馈器以 40 ms 周期更新，RK4 常规步长 10 ms，复查 5 ms。靠近接触或限位时再细分。摩擦系数 0.35，时间常数 0.012 s。普通初态压入超过 20 mm 拒绝导入。紧急模式允许接触中重启并记录超速。</p>
        <p>母机停喷撤力两秒，姿态误差和铰链漂移均不超过 0.001°，角速不超过 0.001°/s。与目标巡航速度之差不超过 10⁻⁵ m/s，相对漂移不超过 10⁻⁴ m。线、角冲量账残差不超过 0.002 N·s、0.002 N·m·s。脱离单元另按第 13 页的漂移条件检查。</p>"""
        + f"""<p>本次 17 个恢复案例重复两轮，共 {t["calls"]:,} 个控制更新。中位 {t["percentiles_ms"]["50"]:.2f} ms，P95 为 {t["percentiles_ms"]["95"]:.2f} ms，最大 {t["percentiles_ms"]["100"]:.2f} ms。不含离线路径规划、网格核验和手部的分段优化，也不保证其他机器的实时性能。</p>"""
        + table(
            ["文件或入口", "可核对的内容"],
            [
                ("README.md · ../recovery/README.md", "研究方法、命令、状态和故障输入"),
                ("index.html · plants/", "离线回放、力学模型和安装坐标"),
                ("module/plants/unit_l.xml", "独立左手，加载 released 关键帧"),
                ("departures/exhaust.csv", "口沿与作用点两种截面的排气核验"),
                ("../catalog.json · ms_points.json¹", "标尺、预算来源、顶点选取及标定变换"),
            ],
            "align compact path",
        )
        + """<p class="small">¹ 测量源文件位于项目的 ambac/twin/。外观图取自用户提供的五份 GLB，由本地查看器渲染，未采用素材动画。独立资料不含模型和纹理文件。几何排气核验于实际口沿下游 32 mm 裁切，43,590 个活动采样未检出交叠。直接从作用点开始有 21,570 个样本切到安装件自身，均未切到其他骨骼。</p>""",
        "test-MS-models.zip  /  SHA-256  " + info["sha256"][:24] + "…",
    )
    return blocks(pages), len(pages)


def main():
    body, n = report()
    css = Path(__file__).with_suffix(".css").read_text()
    target = BASE / "report.html"
    target.write_text(f"""<!doctype html><html lang="zh-CN"><head><meta charset="utf-8">
        <title>AMBAC 五机换装复验 · 转姿、碰撞与手部分离</title>
        <meta name="viewport" content="width=820"><style>{css}</style></head>
        <body>{body}</body></html>""")
    with sync_playwright() as pw:
        engine = pw.chromium.launch(
            executable_path=shutil.which("google-chrome") or shutil.which("chromium"),
            args=["--disable-dev-shm-usage"],
        )
        page = engine.new_page(viewport={"width": 860, "height": 1150}, offline=True)
        page.emulate_media(media="print")
        page.goto(target.as_uri())
        page.evaluate("document.fonts.ready")
        metrics = page.evaluate("""() => {
          if (!Array.from(document.images).every(x=>x.complete && x.naturalWidth)) throw Error("missing image");
          return Array.from(document.querySelectorAll("section")).map(s=>{
            const [h,m,f]=s.children,box=x=>x.getBoundingClientRect()
            const space=box(s).bottom - box(m).bottom - box(f).height - 11*96/25.4
            const wide=Array.from(s.querySelectorAll("table,svg,h1")).some(t=>box(t).width>box(m).width+1)
            return {id:s.id,spare:Math.floor(space),wide}
          })
        }""")
        print(
            "Remaining vertical pixels including bottom margin",
            " ".join(f"{r['id']}={r['spare']}" for r in metrics),
        )
        assert len(metrics) == n
        if any(r["wide"] or r["spare"] < 4 for r in metrics):
            raise ValueError("Page too full. Adjust before printing")
        page.pdf(
            path=BASE / "report.pdf",
            print_background=True,
            prefer_css_page_size=True,
            tagged=True,
            outline=True,
        )
        engine.close()
    print("Report printed", n, "pages")


if __name__ == "__main__":
    main()
