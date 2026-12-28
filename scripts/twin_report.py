"""Build the Chinese HTML and A4 PDF report from the measured flight records."""

import argparse
import base64
import csv
import json
import tempfile
from pathlib import Path

import numpy as np
from playwright.sync_api import sync_playwright

if __package__:
    from .twin_forms import chapters
    from .twin_playback import player
    from .twin_spec_pages import designs
else:
    from twin_forms import chapters
    from twin_playback import player
    from twin_spec_pages import designs

BASE = Path(__file__).resolve().parents[1]
OUT = BASE / "results" / "twin"
FLIGHTS = OUT / "flights"
BLUE = "#087889"
ORANGE = "#bb591c"
PURPLE = "#6957ac"
INK = "#132d40"
PALETTE = [BLUE, ORANGE, PURPLE, INK]
NAMES = {"rx78": "RX-78-02", "zaku": "红扎古 II", "kit": "扎古足底改装"}
TITLES = list(NAMES.values())
PAGES = 39


def read(name):
    return json.loads((OUT / name).read_text(encoding="utf-8"))


def stills(browser, folder):
    p = browser.new_page(viewport=dict(width=1366, height=768))
    p.goto((OUT / "index.html").as_uri())
    p.wait_for_function("window.ready === true")
    shots = {
        "rx_axis": ("rx78_vector_short", 3.47, 2.27, -0.42, 0.91, "port", "paint", 800, 460),
        "z_axis": ("zaku_vector_short", 3.47, 2.27, -0.42, 0.91, "port", "paint", 800, 460),
        "white": ("rx78_short", 3.64, -0.82, 0.13, 0.97, "body", "paint", 840, 676),
        "red": ("zaku_short", 3.12, 0.67, 0.12, 0.91, "body", "paint", 840, 676),
        "sole": ("rx78_short", 7.12, -2.63, -0.45, 0.92, "body", "paint", 740, 580),
        "calf": ("zaku_short", 5.24, 2.59, -0.34, 0.86, "body", "paint", 740, 580),
        "blocks": ("rx78_short", 7.12, -2.63, -0.45, 0.92, "body", "blocks", 740, 580),
        "route": ("rx78_range", 29.4, -1.27, 0.48, 1.09, "wide", "paint", 1560, 590),
        "base": ("rx78_omni_ready", 0, -0.73, 0.06, 0.99, "body", "blocks", 600, 470),
        "wide": ("rx78_omni", 0, -0.73, 0.06, 1.04, "body", "blocks", 600, 470),
        "equipped": ("zaku_omni", 0, -0.73, 0.06, 0.92, "body", "paint", 600, 470),
        **{
            f"turn{i}": ("rx78_flip", t, 0.44, 0.16, 1.06, "follow", "paint", 470, 456)
            for i, t in enumerate([0, 0.9, 7.68, 15.36])
        },
        **{
            f"stop{i}": ("zaku_sequence", t, -0.65, 0.15, 0.91, "follow", "paint", 470, 415)
            for i, t in enumerate([3.64, 6.28, 9.24, 11.92])
        },
    }
    for label, values in shots.items():
        file = folder / (label + ".jpg")
        if file.exists():
            continue
        raw = p.evaluate(
            """async ([id,t,az,alt,zoom,mode,look,w,h])=>{
           await lab.select(id,t);
           const st=lab.stage;
           st.renderer.setPixelRatio(1);
           st.renderer.setSize(w,h,false);
           st.camera.aspect=w/h; st.camera.updateProjectionMatrix();
           Object.assign(st,{az,alt,zoom,mode,look,plumes:true,vectors:false});
           st.track.group.visible=(mode==='wide');st.render(lab.at(t));
           return st.renderer.domElement.toDataURL('image/jpeg',.957).split(',')[1];
        }""",
            values,
        )
        file.write_bytes(base64.b64decode(raw))
    extra = {}
    for page, namespace, frames in [
        (
            "equipment",
            "payloadLab",
            [
                ("hand", "balanced", "left", 0.8, 1.06, None, None),
                ("gun", "balanced", "right", 0.8, 1.06, None, None),
                ("release", "balanced", "wide", 1.8, 1.12, None, None),
                ("drift", "balanced", "wide", 6.8, 1.14, None, None),
                ("side", "guard", "wide", 0.8, 1.0, 0.0, 0.08),
                ("guard", "guard", "front", 2.8, 1.0, 0.0, 0.04),
                ("escort", "escort", "front", 2.8, 1.0, 0.0, 0.04),
                ("highplate", "high", "front", 2.8, 1.0, 0.0, 0.04),
                ("prethrow", "retreat", "wide", 0.8, 0.96, -1.35, 0.17),
                ("postthrow", "retreat", "wide", 1.84, 0.96, -1.35, 0.17),
                ("recoil", "retreat", "wide", 5.8, 0.91, -1.35, 0.17),
                ("boosted", "boosted", "wide", 3.1, 0.87, 0.09, 0.20),
            ],
        ),
        (
            "operations",
            "opLab",
            [
                ("knees", "arc", "follow", 3.7, 1.0, 1.3, 0.12),
                ("pull", "arc", "follow", 7.68, 1.0, 1.3, 0.12),
                ("bank", "arc", "follow", 13.95, 1.0, 1.3, 0.12),
                ("burn", "arc", "follow", 21.4, 1.0, 1.3, 0.12),
                ("gate_rx", "rx_gate", "follow", 11.2, 0.96, 1.38, 0.12),
                ("gate_red", "zaku_gate", "follow", 11.2, 0.96, 1.38, 0.12),
                ("gate_kit", "kit_gate", "follow", 11.2, 0.96, 1.38, 0.12),
                ("dry_waist", "waist_replay", "follow", 24.8, 1.03, 1.30, 0.12),
                ("dry_chest", "chest_replay", "follow", 24.8, 1.03, 1.30, 0.12),
                ("dry_pack", "pack_replay", "follow", 24.8, 1.03, 1.30, 0.12),
                ("dry_trim", "pack_adapt", "follow", 24.8, 1.03, 1.30, 0.12),
                ("drive", "flip_60", "follow", 6.1, 1.0, 1.38, 0.19),
                ("counter", "flip_60", "follow", 13.1, 1.0, 1.38, 0.19),
                ("stop", "flip_60", "follow", 19.9, 1.0, 1.38, 0.19),
                ("shift1", "shift", "follow", 3.5, 1.05, 0.04, 0.12),
                ("shift2", "shift", "follow", 11.1, 1.05, 0.04, 0.12),
                ("torso", "left", "follow", 3.16, 1.03, 0.67, 0.12),
                ("takeoff", "left", "follow", 3.82, 1.03, 0.67, 0.12),
                ("apex", "left", "follow", 5.2, 1.03, 0.67, 0.12),
                ("settled", "left", "follow", 11.4, 1.03, 0.67, 0.12),
            ],
        ),
    ]:
        p.goto((OUT / (page + ".html")).as_uri())
        p.wait_for_function("!!window." + namespace)
        for name, key, camera, t, zoom, az, alt in frames:
            file = folder / (name + ".jpg")
            extra[name] = file
            if file.exists():
                continue
            raw = p.evaluate(
                """([namespace,key,camera,t,zoom,az,alt])=>{
               const l=window[namespace],s=l.stage;
               l.select(key,t);(l.cam||l.setCamera)(camera);s.zoom=zoom;
               if (az!==null){s.az=az;s.alt=alt;}
               s.vectors=key==='shift';s.plumes=true;
               s.renderer.setPixelRatio(1);s.renderer.setSize(620,560,false);
               s.camera.aspect=620/560;s.camera.updateProjectionMatrix();
               l.go(t);return s.renderer.domElement.toDataURL('image/jpeg',.955).split(',')[1]
            }""",
                [namespace, key, camera, t, zoom, az, alt],
            )
            file.write_bytes(base64.b64decode(raw))
    p.set_viewport_size({"width": 1220, "height": 880})
    p.goto((OUT / "mobility.html").as_uri())
    p.wait_for_function("!!window.atlas")
    for name, key, pose in [
        ("rx_sphere", "rx78", "ready"),
        ("rx_stance", "rx78", "steered"),
        ("zeong", "zeong", "ready"),
        ("ball", "ball", "ready"),
        ("oggo", "oggo", "ready"),
    ]:
        file = folder / (name + ".jpg")
        extra[name] = file
        if file.exists():
            continue
        p.evaluate(
            """([k,s])=>{atlas.change(k,s);atlas.globe.home();atlas.globe.dot.style.display='none'}""",
            [key, pose],
        )
        p.wait_for_timeout(95)
        rect = p.locator("#viewport").bounding_box()
        width = rect["height"] * 1.22
        rect.update(x=rect["x"] + 0.5 * (rect["width"] - width), width=width)
        p.screenshot(path=file, clip=rect, type="jpeg", quality=97)
    p.close()
    return {
        s: "data:image/jpeg;base64," + base64.b64encode((folder / (s + ".jpg")).read_bytes()).decode()
        for s in [*shots, *extra]
    }


def photos(pics, *items):
    return (
        '<div class="figset">'
        + "".join(
            f'<figure><img alt="{cap}" src="{pics[file]}"><figcaption>{cap}</figcaption></figure>'
            for file, cap in items
        )
        + "</div>"
    )


def table(headers, rows, highlight=()):
    def tr(items, tag="td", hl=False):
        cl = ' class="hl"' if hl else ""
        return f"<tr{cl}>" + "".join(f"<{tag}>{c}</{tag}>" for c in items) + "</tr>"

    return (
        "<table><thead>"
        + tr(headers, "th")
        + "</thead><tbody>"
        + "".join(tr(row, hl=i in highlight) for i, row in enumerate(rows))
        + "</tbody></table>"
    )


def stats(items):
    return (
        '<div class="stats">'
        + "".join(f"<section><b>{a}</b><span>{b}</span></section>" for a, b in items)
        + "</div>"
    )


def lineplot(title, series, xaxis, yaxis, *, h=160, dots=False, step=False):
    """Linear axes, shared scale and no interpolation across valve updates."""
    x0, x1 = xaxis[0], xaxis[-1]
    y0, y1 = yaxis[0], yaxis[-1]

    def X(x):
        return 40 + (x - x0) / (x1 - x0) * 628

    def Y(y):
        return 9 + (y1 - y) / (y1 - y0) * (h - 35)

    s = (
        '<div class="legend"><b>'
        + title
        + "</b>"
        + "".join(
            f'<span><i style="background:{c}"></i>{row[0]}</span>'
            for row, c in zip(series, PALETTE, strict=False)
        )
    )
    s += f'</div><svg viewBox="0 0 686 {h}" role="img" aria-label="{title}" font-size="11.5" font-family="Liberation Mono" fill="#475e6b">'
    for y in yaxis:
        s += f'<path stroke="{"#95a9b0" if y == 0 else "#e1e9ec"}" d="M40,{Y(y):.1f}H668"/><text x="33" y="{Y(y) + 4:.1f}" text-anchor="end">{y}</text>'
    for x in xaxis:
        s += f'<path stroke="#c8d7dc" d="M{X(x):.2f},{h - 26}v4"/><text x="{X(x):.2f}" y="{h - 6}" text-anchor="middle">{x}</text>'
    for (_, xs, ys), color in zip(series, PALETTE, strict=False):
        pts = list(zip(xs, ys, strict=True))
        path = f"M{X(pts[0][0]):.2f},{Y(pts[0][1]):.2f}"
        for x, y in pts[1:]:
            path += f"H{X(x):.2f}V{Y(y):.2f}" if step else f"L{X(x):.2f},{Y(y):.2f}"
        s += (
            f'<path fill="none" stroke="{color}" stroke-width="1.8" stroke-linejoin="round" d="{path}"/>'
        )
        if dots:
            s += "".join(f'<circle fill="{color}" cx="{X(x)}" cy="{Y(y)}" r="3.2"/>' for x, y in pts)
    return s + "</svg>"


def add(pages, title, content, cls="", *, anchor=None, total=PAGES):
    i = len(pages) + 1
    pages.append(f"""<article id="{anchor or f"page-{i}"}" class="{cls}">
    <header><div><strong>AMBAC</strong><small>空间与低重力机动</small></div><span>{title}</span></header>
    <div class="body">{content}</div>
    <footer><span>自由基座多刚体仿真　/　MuJoCo</span><b>{i:02d} / {total:02d}</b></footer>
    </article>""")


def mobility_pages(pages, pics):
    """The same saved trials feed both the atlas and the print report."""
    study = read("mobility/missions.json")
    env = read("mobility/envelopes.json")
    pods = read("mobility/morphologies/envelopes.json")
    cases = {r["id"]: r for r in study["cases"]}
    field = {r["id"]: r for r in [*env["cases"], *pods["cases"]]}
    rings = read("mobility/circles.json")
    circles = {r["id"]: r for r in rings if r["step_s"] == 0.01}
    extra = {"zeong": "吉翁号", "ball": "铁球", "oggo": "食人魔"}
    all_names = {**NAMES, **extra}

    def jets(k, name):
        return cases[k + "_" + name]

    def show(r, *items, d=2):
        return [f"{r[i]:.{d}f}" for i in items]

    toggles = []
    timing = []
    for k, name in NAMES.items():
        f, v, u = [jets(k, a) for a in ("range", "vector", "vector_fast")]
        toggles.append(
            [
                name,
                f"{v['total_s']:.2f}",
                *[
                    f"{jets(k, a)['fuel_kg']:.1f}"
                    for a in ("range", "vector_pack", "vector_limb", "vector")
                ],
                f"{100 * (1 - v['fuel_kg'] / f['fuel_kg']):.1f}%",
            ]
        )
        timing.append(
            [
                name,
                *show(u, "total_s", "speed_m_s", "fuel_kg", "work_kJ"),
                f"{v['total_s'] - u['total_s']:.2f}",
            ]
        )
    common = [
        [
            n,
            *[f"{jets(k, x)['fuel_kg']:.2f}" for x in ("common", "vector_common")],
            f"{jets(k, 'vector_common')['work_kJ']:.2f}",
        ]
        for k, n in NAMES.items()
    ]
    add(
        pages,
        "09　矢量喷口",
        f"""
    <h2>偏转喷口可以省推进剂，也可以抢时间</h2>
    <p class="lead">允许背包主喷从中立轴向任意方位偏 15°，腿部大喷口偏 10°，最大转速分别为 30°/s、45°/s。肢体继续带动安装座运动。两种动作都在推进过程中发生。</p>
    {photos(pics, ("rx_axis", "RX 左主喷　·　安装座随躯干转动"), ("z_axis", "扎古左主喷　·　亮点标出实时排气方向"))}
    <h3>一　每种布局先固定原有动作和时间，只改变偏转能力</h3>
    {table(["布局", "用时 s", "固定 kg", "仅背推偏转", "仅腿部偏转", "两组偏转", "节省"], toggles)}
    <p>每一行比较同一条关节和躯干轨迹。其余喷口仍可调节开度。转向轨迹使用平滑曲线，超过喷流安全范围时缩小受影响喷口的偏转量，再重新分配。</p>
    <h3>二　允许重排速度，仍走同一条 84 m 航线</h3>
    {table(["布局", "用时 s", "峰速 m/s", "耗剂 kg", "正功 kJ", "节省时间 s"], timing)}
    <p>三种竞速方案都更快，也都比第一张表的双组偏转方案更费推进剂。喷口转向机构的惯量和能耗未计入，下文的功只计关节正机械功。</p>
    <h3>三　所有机体共用同一套动作、速度与 38.24 s 时钟</h3>
    {table(["布局", "固定耗剂 kg", "偏转耗剂 kg", "偏转时正功 kJ"], common)}
    <div class="note">在共同轨迹上，允许偏转后 RX 与扎古的耗剂顺序发生反转。仅改变推力分配策略就可能改变排序。</div>""",
        "tight compact",
    )
    field_rows = []
    for k, n in NAMES.items():
        for pose, label in [("ready", "准备"), ("omni", "全向"), ("steered", "矢量")]:
            c = field[k + "_" + pose + "_500"]
            field_rows.append(
                [
                    n + " · " + label,
                    *show(c, "min_m_s2", "median_m_s2", "mean_m_s2", "max_m_s2", d=3),
                    f"{c['area_05_pct']:.1f}%",
                    f"{c['area_1_pct']:.1f}%",
                ]
            )
    add(
        pages,
        "10　全方向平移能力",
        f"""
    <h2>最强方向和最弱方向相差多少</h2>
    <p>固定躯干朝向和关节角。要求推力完全沿指定方向，关于全系统质心的力矩为零，电机要能承担姿势保持力矩。每个方向都从中立轴开始，允许喷口在点火前转动 0.5 秒。</p>
    {photos(pics, ("rx_sphere", "RX 准备姿势　·　上方偏前有狭窄的高推区"), ("rx_stance", "RX 矢量待机　·　提升最弱方向，牺牲峰值"))}
    <div class="fieldbar"></div><div class="fieldticks"><span>0.12</span><span>0.25</span><span>0.5</span><span>1</span><span>2</span><span>4</span><span>9.5 m/s²</span></div>
    <p class="capt">球面只表示方向，颜色为对数标尺。+X 朝前，+Y 朝左，+Z 朝上。两图采用同一色阶与视点。</p>
    {table(["布局与姿势", "最弱", "中位", "均值", "最强", "≥ 0.5", "≥ 1"], field_rows, [2, 5, 8])}
    <p>前四列为 m/s²，末两列为达到该阈值的立体角占比。“全向”按固定喷口搜索，“矢量”按允许偏转后的最弱方向共同搜索。相同姿势用于三种人形布局，未计入摆肢就位时间。</p>
    <p>固定喷口是一段非负线段，矢量推力向量受圆锥和球约束。每个方向用二阶锥规划求解。用可达点的内凸包与支撑平面夹住极值，方向均值和分位数按球面面积积分。</p>
    <div class="note">{len(field)} 组工况，每组 {env["directions"]:,} 个方向，共 {env["samples"] + pods["samples"]:,} 条射线。与 2,562 点粗网格相比，方向均值最大相对变化小于 0.13%。独立验证 352 次定姿点火，1 秒末速度误差小于 2 × 10⁻⁸ m/s。</div>""",
        "tight compact",
    )
    turn_rows = []
    traces = []
    with np.load(OUT / "mobility/profiles.npz") as z:
        for k, n in NAMES.items():
            a = z[k + "_vector_fast"]
            traces.append((n, a[:, 0], a[:, 1]))
            r = jets(k, "vector_fast")
            turn_rows.append(
                [
                    n,
                    *show(
                        r,
                        "mean_transfer_m_s",
                        "speed_m_s",
                        "radius_min_m",
                        "speed_at_min_m_s",
                        "radius_p05_m",
                        "peak_normal_m_s2",
                    ),
                ]
            )
    circle_rows = []
    for k, n in all_names.items():
        a = circles[k + "_ready_0"]
        b = circles[k + "_ready_500"]
        h = circles.get(k + "_steered_500")
        circle_rows.append(
            [
                n,
                f"{a['radius_m']:.2f}",
                *show(b, "radius_m", "turn90_s", "turn180_s"),
                f"{h['radius_m']:.2f}" if h else "—",
            ]
        )
    add(
        pages,
        "11　速度与回转半径",
        f"""
    <h2>沿曲线转弯和原地转身需要分开测</h2>
    <p class="lead">以下是速度方向的变化。真空中没有阻力决定的最高航速，表中峰速受到航程、给定路线和末端刹停要求约束。三种人形布局都可在约 8 米的弯道通过，但通过时速度不同。</p>
    {lineplot("84 m 竞速 · 质心速度 m/s　横轴为秒", traces, [0, 4, 8, 12, 16, 20, 24, 28, 32], [0, 2, 4, 6, 8], h=174)}
    {table(["布局", "均速", "峰速", "最小 R", "此时速度", "R 的 P05", "峰值法向加速度"], turn_rows)}
    <p class="capt">速度用 m/s，R 用 m，加速度用 m/s²。均速只计转移阶段。用实测质心速度前后各 0.10 秒的差分求加速度，速度低于 2 m/s 不报半径。P05 为符合条件时刻的第 5 百分位。</p>
    <div class="eq"><b>R = |v|³ / |v × a|</b>　　取同一时刻的速度和加速度。<br>轨迹接近直线时，法向加速度趋近零，回转半径趋于无穷。</div>
    <h3>以 3 m/s 的已有速度入场，机身不转，水平绕行整圈</h3>
    {table(["准备姿势", "固定 R", "偏转 R", "转 90° / s", "转 180° / s", "矢量待机 R"], circle_rows)}
    <p>前四列都从准备姿势出发，时间取允许偏转的完整试飞。最后一列仅改变待机姿势。规划取水平面最弱方向加速度约九成，按偏转速率和单阀承载进一步放宽半径。保持机身朝向意味着无法总把背推对准圆心。</p>
    <div class="note">完成 {len(circles)} 次绕圈与 {len(rings) - len(circles)} 次减半步长复算，整圈闭合位置误差均小于 0.01 mm。无腿结构的姿控预算假设更高，见第 13 页。半径是已飞通的数值，未证明最小。</div>""",
        "tight compact",
    )
    event = read("payload/study.json")
    release = read("mobility/shoulder.json")
    plate = []
    for name, label in [
        ("passive", "静止松手"),
        ("keep", "扣紧后收回"),
        ("swing", "单臂甩盾"),
        ("brake", "单臂加制动"),
        ("radial", "径向抛盾"),
        ("balanced", "配合抛盾"),
    ]:
        r = event["cases"][name]
        wait = release[name]["clear_after_release_s"]
        plate.append(
            [
                label,
                *show(r, "work_kJ", "fuel_kg", "shield_spin_deg_s"),
                f"{r['free_drift_deg']:.3f}" if abs(r["free_drift_deg"]) > 0.001 else "<0.001",
                f"{wait:.3f}" if wait else "持续遮挡",
            ]
        )
    cargo = []
    for k, l in [
        ("loaded", "持枪与盾"),
        ("separating", "已分离，仍遮挡"),
        ("retained", "仅枪，盾已飞离"),
        ("bare", "相同握姿，无载荷"),
    ]:
        tag = "rx78_" + k + "_500"
        r = field[tag]
        cargo.append(
            [
                l,
                f"{r['mass_kg'] / 1000.0:.1f}",
                *show(r, "min_m_s2", "max_m_s2", d=3),
                f"{circles[tag]['radius_m']:.2f}" if tag in circles else "—",
            ]
        )
    add(
        pages,
        "12　一次性抛弃盾牌",
        f"""
    <h2>抛盾能卸下质量，也会把动量带走</h2>
    <p class="lead">左手 3 t 盾、右手 1.5 t 步枪。手指和手腕只做持握显示。力学模型将刚体载荷连接在前臂上。解除约束时，盾继承原有的空间位置、线速度与角速度，不额外施加弹射冲量。</p>
    {photos(pics, ("hand", "左手握盾"), ("gun", "右手持枪"), ("release", "1.80 s　离手"), ("drift", "6.80 s　漂浮结束"))}
    <h3>相同的初始零动量，六种处理方式</h3>
    {table(["操作", "正功 kJ", "耗剂 kg", "盾自转 °/s", "漂转 °", "左肩净空 s"], plate, [5])}
    <p>白色机体在 0.8 秒时开始动作，1.8 秒时分离，2.8 秒时收臂。制动组另用 2 秒姿态喷口。漂转取随后 4 秒，左肩净空取离手后的等待时间。四种主动抛出方案的盾速均为 1.6 m/s。</p>
    <p>配合抛盾时，盾的轨道角动量约为 (−722, 1452, −2709) N·m·s，自转角动量与它相反。机体不再持续自转，但仍以 0.078 m/s 反冲。单臂甩盾会留下角动量，4 秒内漂转 6.68°。</p>
    <h3>质量变化和喷流净空分别贡献多少</h3>
    {table(["RX 持握基准", "质量 t", "最弱 m/s²", "峰值 m/s²", "定向绕圈 R / m"], cargo)}
    <p>全部采用同一关节姿势，喷口可预转 0.5 秒。分离后第 1 秒的瞬时构型中，盾仍挡住左肩侧喷口，因此不做整圈试飞。其余三组从给定载荷状态开始独立试验。</p>
    <div class="note">松手本身不能制造相对速度。配合抛盾需要约 38 kJ 关节正功，离手后约 2.02 秒才恢复左肩侧喷口。这里以机械盒体与长度 34 米、半角 5° 的喷流锥相交为判据。</div>""",
        "tight compact",
    )
    refs = [
        ["吉翁号", "17.3 m", "231.9", "187,000", "裙底 2 大 + 5 小", "每臂 10.5%"],
        ["铁球", "12.8 m", "25.0", "24,000", "后侧 2 + 底部 4", "每臂 3.5%"],
        ["食人魔", "11.6 × 14.7 × 7.8 m", "57.8", "48,400", "双侧转鼓", "每鼓 16.5%"],
    ]
    base = []
    for k, n in extra.items():
        r = field[k + "_ready_500"]
        a = field[k + "_matched_500"]
        base.append(
            [
                n,
                *show(r, "min_m_s2", "max_m_s2", d=3),
                *[f"{r['tests'][j]['a']:.3f}" for j in ("forward", "up")],
                *show(a, "min_m_s2", "max_m_s2", d=3),
            ]
        )
    add(
        pages,
        "13　无腿结构与喷口布局",
        f"""
    <h2>铁球、吉翁号与食人魔的平移能力</h2>
    <p class="lead">先把手臂保持在准备姿势，比较只靠喷口能做到的定向平移。三个模型都保留了六个活动轴，手臂与附属部件的质量、关节范围、推力分配及转轴均为实验假设。</p>
    {photos(pics, *[(k, n + "　·　基准姿控 10%") for k, n in extra.items()])}
    <div class="fieldbar"></div><div class="fieldticks"><span>0.12</span><span>0.25</span><span>0.5</span><span>1</span><span>2</span><span>4</span><span>9.5 m/s²</span></div>
    <h3>原型参数和简化方式</h3>
    {table(["原型", "高度或长×宽×高", "质量 t", "推力 kgf", "主推布置", "假设质量占比"], refs)}
    <p>吉翁号与铁球采用标称高度基准。铁球的 12.8 m 包括附属结构，舱体用宽 7 m 的盒体近似。食人魔的机械臂、鼓架质量和主喷一起转动。详图见 <a href="#ball">铁球</a>、<a href="#zeong">吉翁号</a>、<a href="#oggo">食人魔</a> 专章。</p>
    <h3>固定总推力，只改变姿控的共享供给上限</h3>
    {table(["布局", "10% 最弱", "10% 最强", "正前方", "正上方", "4.11% 最弱", "4.11% 最强"], base)}
    <p class="capt">单位 m/s²。正前方与正上方采用 10% 基准。共同占比按人形的 24 / 584 计算，减少的姿控供给转至主推。所有模型均允许主喷预转 0.5 秒，仍须满足喷流净空与力矩平衡。</p>
    <p>相同的总推重比可以对应完全不同的加速方向。食人魔的强推力朝前，铁球和吉翁号的基准主推偏向机体上方。改变相对于速度矢量的姿态，比单独比较最大推力更有用。</p>
    <div class="note">姿控占比统一后，最弱方向从约 0.46–0.54 降到 0.19–0.22 m/s²，和人形准备姿势接近。原型的外形本身不足以判定谁更灵活。机设资料与模型候选见第 24 页。</div>""",
        "tight",
    )
    turns = read("mobility/morphologies/turns/summary.json")
    large = read("mobility/morphologies/turns/large/summary.json")
    loops = read("mobility/morphologies/turns/loops.json")
    short = []
    far = []
    multi = []
    for k, n in {**extra, "rx78": "RX-78-02"}.items():
        r = turns[k]
        a = r["ambac"]
        b = r["rcs"]
        short.append(
            [
                n,
                *show(a, "median_time_s", "max_time_s", "median_work_kJ"),
                *show(b, "median_time_s", "median_fuel_kg"),
                str(r["open_2deg_pass"]) + "/26",
            ]
        )
        if k not in extra:
            continue
        sub = [
            v
            for v in loops
            if v["key"] == k and v["mode"] == "closed" and v["resolution"] == 6 and v["passed"]
        ]
        multi.append(
            [
                n,
                len(sub),
                f"{np.median([v['total_s'] for v in sub]):.2f}",
                f"{max(v['total_s'] for v in sub):.2f}",
                max(v["repeats"] for v in sub),
            ]
        )
        for angle in [30, 90]:
            d = {
                v["mode"]: v
                for v in large
                if v["key"] == k and v["resolution"] == 6 and v["goal_deg"] == angle
            }
            a = d["ambac"]
            b = d["rcs"]
            far.append(
                [
                    n,
                    ("组合 30°" if angle == 30 else "偏航 90°"),
                    a["count"],
                    *show(a, "total_s", "work_kJ"),
                    *show(b, "total_s", "fuel_kg"),
                ]
            )
    add(
        pages,
        "14　无腿结构的纯转向",
        f"""
    <h2>小角度能迅速修正，大角度要看回环效率</h2>
    <p class="lead">关闭所有喷口，角动量由本体和活动部件共同承担。先从静止出发，沿立方体的面、棱和角共 26 条有向轴分别转 1°。末端允许留在新姿势，关节必须停稳并保留活动余量。</p>
    {table(["模型", "中位 s", "最慢 s", "中位正功 kJ", "锁臂喷口 s", "喷口 kg", "单次转 2°"], short)}
    <p class="capt">前五个数值列对应 1° 任务。锁臂喷口列取时间与等效耗剂的中位数。末列为同一组 26 条轴上，单段摆肢转 2° 的通过数。只检查这一动作族，求解失败无法证明目标不可达。</p>
    <h3>把关节带回原位，仍能保留净转角</h3>
    <div class="eq"><b>H = I(q)ω + B(q)q̇</b>　　　　零角动量时　<b>ω = −I(q)⁻¹ B(q)q̇</b></div>
    <p>让机械臂伸展时沿一条路径摆动，弯肘后沿另一条路径返回。两段的惯量和转轴不同，按时间顺序累积三维转动后，机身可以留下净转角。每个回环首尾关节位置相同、速度为零。</p>
    {table(["纯回环转 2°", "通过方向", "时间中位 s", "最慢 s", "最多循环次数"], multi)}
    <h3>连续积分到大角度，途中不重设状态</h3>
    {table(["模型", "目标", "循环次数", "纯回环 s", "正功 kJ", "快转 s", "快转 kg"], far, [3])}
    <p>组合转向绕 (−1, 1, 1) 归一化后的轴旋转。铁球偏航 90° 使用 90 次回环，零推进剂消耗换来了 468 秒用时。需要迅速完成时，可用姿态喷口分担大部分角冲量。</p>
    <div class="note">本页的纯回环要求回到起始关节角。若后续动作只需一定行程余量，可把回环和一次无需复位的末段组合，减少循环次数。第 7 页给出了连续换向的例子。</div>""",
        "tight compact",
    )
    choices = read("mobility/morphologies/hybrid/summary.json")
    rows = []
    mix = []
    for k, n in extra.items():
        locked, fuel, balanced, fixed = (
            choices[k][s] for s in ("locked", "fuel", "balanced", "elbows_fixed")
        )
        rows.append(
            [
                n,
                *show(locked, "fuel_kg", d=3),
                *show(fixed, "fuel_kg", d=3),
                *show(fuel, "fuel_kg", d=3),
                f"{100 * (1.0 - fuel['fuel_kg'] / locked['fuel_kg']):.1f}%",
                *show(fuel, "work_kJ"),
            ]
        )
        mix.append(
            [
                n,
                *show(locked, "j_balanced", d=4),
                *show(fuel, "j_balanced", d=4),
                *show(balanced, "j_balanced", d=4),
                *show(balanced, "fuel_kg", "work_kJ", d=3),
            ]
        )
    curve = []
    for sub, caption in [("locked", "关节固定"), ("elbows_fixed", "肘固定"), ("fuel", "关节自由")]:
        with np.load(OUT / "mobility/morphologies/hybrid" / ("oggo_" + sub + ".npz")) as z:
            mask = (z["t"] <= 8.001) & (np.arange(len(z["t"])) % 4 == 0)
            curve.append((caption, z["t"][mask], z["integrals"][mask, 9] / (220.0 * 9.80665)))
    add(
        pages,
        "15　关节与喷口同时工作",
        f"""
    <h2>同样用 8 秒完成，动肘能节省多少推进剂</h2>
    <p class="lead">三个结构都绕同一组合轴转 30°。运动 6 秒，随后反馈修正 2 秒，再断控检查 2 秒。运动时间固定，机械臂参与转向后必须回到原位。每台保留 41 个不同的控制候选。</p>
    {lineplot("食人魔累计耗剂 · kg　横轴为秒", curve, [0, 1, 2, 3, 4, 5, 6, 7, 8], [0, 10, 20, 30, 40, 50], h=180)}
    <h3>以最少推进剂为目标</h3>
    {table(["结构", "固定 kg", "锁肘 kg", "自由 kg", "较固定节省", "自由正功 kJ"], rows)}
    <p>固定组只用姿控喷口。锁肘组仍可用肩或转鼓，自由组也可屈肘。目标先通过关节轨迹产生一部分自然转动，再由姿态喷口补足剩余旋转。投影到当前机体系后，控制器计入转轴变化带来的耦合项。</p>
    <h3>把时间、耗剂与正功放在同一个代价函数中</h3>
    {table(["结构", "固定 J", "最省剂 J", "折中 J", "折中耗剂 kg", "折中正功 kJ"], mix)}
    <p>使用第 8 页的默认权重 (1, 0.40, 0.15)。吉翁号和食人魔在当前候选中选择锁住关节，铁球则选择轻微摆动。若把推进剂看得更重，入选的动作会改变。</p>
    <div class="note">肘部带来的额外收益要与锁肘组比较。例如食人魔从 33.39 kg 降到 32.35 kg，其余节省来自其他关节。123 个候选均接受全动力学验证，选中的策略另以更小步长复算。</div>""",
        "tight",
    )
    force = read("mobility/morphologies/angular.json")
    angle = [v for v in force if v["mode"] == "opposed" and v["hold"] and v["axis"] == "roll"]
    roll = [
        v
        for v in read("mobility/morphologies/roll/summary.json")
        if v["resolution"] == 4 and v["target_deg"] == 90
    ]
    axis = {r["angle_deg"]: r["angular_deg_s2"] for r in angle}
    example = [
        [
            str(v["tilt_deg"]) + "°",
            f"{axis[v['tilt_deg']]:.2f}",
            *show(v, "prepare_s", "accelerate_s", "brake_s", "recover_s", "total_s", "fuel_kg"),
        ]
        for v in roll
    ]
    aft = read("mobility/morphologies/drums.json")
    drum = []
    for mode, name in [("coupled", "同向"), ("opposed", "反向"), ("single", "单侧")]:
        d = [r for r in aft if r["mode"] == mode]
        drum.append((name, [r["angle_deg"] for r in d], [r["forward_m_s2"] for r in d]))
    add(
        pages,
        "16　双侧转鼓的代价",
        f"""
    <h2>瞬时滚转加速度提高近 14 倍，完成动作却更慢</h2>
    <p class="lead">食人魔的左右转鼓各带动一根机械臂和主喷。改变转鼓俯仰角，可以同向改变合力指向，也能反向偏转形成滚转力偶。这里允许两侧独立驱动，转速上限 60°/s。</p>
    {lineplot("保持朝向的前向加速度 · m/s²　横轴为转鼓角度", drum, [0, 15, 30, 45, 60, 75, 90], [0, 2, 4, 6, 8, 10], h=166)}
    <p>三种方式都以躯干正前方作为测量方向。偏转后，主推即使仍能提供很大合力，也要保留一部分喷口能力抵消侧向力与偏心力矩。图中给出的是沿指定方向的纯平移上限。</p>
    <h3>左右反向偏转，从静止开始完成 90° 滚转</h3>
    {table(["偏转角", "正向 °/s²", "准备 s", "加速 s", "制动 s", "复位 s", "合计 s", "耗剂 kg"], example, [0, 6])}
    <p>正向角加速度取鼓架就位后的瞬时值，要求质心不平移。加速和制动时间按单向阀门分别求解。关节先在无推力时展开，保持鼓架角度完成滚转，再断喷收回。全过程计入鼓架对机身的反作用。</p>
    <div class="note">在 ±90° 时，主推形成的力偶非常强，但反向制动需要 5.40 秒。准备与复位各花 3.20 秒。同一参数下，从中立姿势直接滚转更快。若转鼓提前就位或无需复位，应重新计算时间。</div>""",
        "tight",
    )
    arms = read("payload/maneuvers/summary.json")
    test = arms["cases"]
    cover = []
    for k, n, blocked in [
        ("loaded", "侧持", "左肩"),
        ("arm_only", "只动手臂", "胸口两侧"),
        ("guard", "护胸", "胸口两侧"),
        ("escort", "护头兼护胸", "左胸"),
        ("high", "高举", "无"),
    ]:
        tag = "rx78_" + k + "_500"
        r = field[tag]
        if k == "loaded":
            areas = ["—", "—"]
            motion = ["0.00", "0.0"]
        else:
            v = test[k]
            areas = [f"{v['inertial'][a]['percent']:.1f}%" for a in ("chest", "head")]
            motion = [*show(v, "peak_rotation_deg"), *show(v, "work_kJ", d=1)]
        cover.append(
            [n, *areas, *motion, blocked, *show(r, "min_m_s2", d=3), *show(circles[tag], "radius_m")]
        )
    add(
        pages,
        "17　把盾移到身前",
        f"""
    <h2>左肩可以恢复侧推，胸前要留出多少空间</h2>
    <p class="lead">给左肘增加一个前臂轴向旋转自由度，弯肘时就能把盾面转向身前。用同一个握点、同一块盾和同一支枪，从左侧持盾用 2 秒转入三种不同的防御姿势。</p>
    {photos(pics, ("side", "侧持　·　0.8 s"), ("guard", "护胸　·　2.8 s"), ("escort", "兼顾　·　2.8 s"), ("highplate", "高举　·　2.8 s"))}
    <h3>同时检查正面覆盖、躯干偏转和最终喷口净空</h3>
    {table(["动作", "胸", "头", "偏转 °", "正功 kJ", "遮挡喷口", "最弱加速", "绕圈 R"], cover, [2, 3])}
    <p class="capt">沿初始正前方来向投影到胸、头盒体的正面，求盾影与面板的相交面积占比。偏转为全过程最大值。最弱加速度用 m/s²，绕圈半径用 m，入场速度为 3 m/s。末两列取终态机体系。</p>
    <h3>为什么要让髋与膝一起动</h3>
    <p>护胸动作把左肩三轴转到 44°、3°、−41°，肘弯到 100°，前臂旋转 91°。在其余关节不动时，前移的盾带动机身偏转 15.36°。此时即便握姿相同，初始来向上的胸部覆盖也只有 71.4%。</p>
    <p>配合双腿的反向运动后，整个动作的峰值偏转降至 0.62°，结束时回到原朝向，关节留在新姿势。没有点火。若单独把末态前臂旋转角改回 0°，保持其他角度不变，正面胸部覆盖只剩 4.5%。</p>
    <h3>肩部净空和全向加速度并非一一对应</h3>
    <p>护胸时，开始摆臂 0.192 秒后左肩侧喷口清空。继续转向身前会遮住两枚胸喷。稍微斜放盾牌可以留出右胸喷口，并在本组中得到最小的定向绕圈半径。举得更高能让所有小喷口保持净空，但质量中心也随之上移。</p>
    <div class="note">要看侧向来袭时的遮蔽变化，可在持握回放中拖动来向。结果只表示几何遮蔽，未模拟材料强度、弹道穿透、视野或持握结构能否承受冲击。</div>""",
        "tight",
    )
    strength = []
    for a in arms["scaling"]:
        if a["factor"] in (0.5, 1.0, 1.25, 1.6, 2.0):
            strength.append(
                [
                    f"{a['factor']:.2f}×",
                    *show(a, "action_s", "shield_speed_m_s", "retained_speed_m_s"),
                    f"{a['peak_Nm'] * 0.001:.1f}",
                    *show(a, "peak_power_kW", "work_kJ", d=1),
                ]
            )
    cost = []
    for k, n in [("sidestep", "侧移"), ("retreat", "后退与偏航"), ("compound", "后退与三轴转向")]:
        r = test[k]
        cost.append(
            [
                n,
                *show(r, "action_s"),
                *show(r["control"], "fuel_kg"),
                *show(r, "fuel_kg", "work_kJ"),
                *show(r, "control_loss", "loss", d=3),
            ]
        )
    add(
        pages,
        "18　甩盾与反冲",
        f"""
    <h2>把反冲和转身安排在同一时刻</h2>
    <p class="lead">3 吨盾向前飞出 4.1 m/s，余下的 61.5 吨机体向后获得 0.20 m/s。选择出手点、肘和髋的角速度，还能预先决定分离后机体要留下多少自转，再用喷口刹住。</p>
    {photos(pics, ("prethrow", "预备　·　0.80 s"), ("postthrow", "离手后　·　1.84 s"), ("recoil", "制动　·　5.80 s"), ("boosted", "强化侧甩　·　3.10 s"))}
    <h3>同一初始握姿、时间、末态速度、位移和朝向，比较保留与抛出</h3>
    {table(["任务", "动作 s", "持盾 kg", "甩盾 kg", "甩盾正功 kJ", "持盾 J", "甩盾 J"], cost, [1])}
    <p>对照组锁住关节，从 22 条时序中选低耗剂方案。位移对齐留在机上的部分，避免把质心定义变化算进收益。两组从已预备好的姿势开始。J 使用默认权重，未计入丢盾的任务代价。</p>
    <p>偏航组在 1.6 秒离手，机体保留约 55 kN·m·s 的角动量。收臂后等 1.6 秒，再制动 2 秒，定向 30°。省掉制动会在随后 4 秒再转 34.69°。若收臂后立即把电机也关闭，前臂与盾在 3.132 秒相交。</p>
    <h3>同一侧甩轨迹，按比例提高允许的关节转速与力矩</h3>
    {table(["倍率", "动作 s", "盾 m/s", "反冲 m/s", "峰值 kN·m", "峰功率 kW", "正功 kJ"], strength, [1, 4])}
    <div class="note">两倍速度要给四倍力矩额度，峰值正功率从约 857 kW 增至 6.85 MW。强化侧甩仍只换来 0.40 m/s。它可以帮助起转，很难替代持续后退的主推进器。</div>""",
        "tight compact",
    )
    flight = read("operations/retreat/summary.json")
    trip = flight["cases"]
    arc = trip["arc"]
    segments = []
    for n, r in zip(["后仰与屈膝", "拉开距离", "滚转并改向", "全推力离场"], arc["stages"], strict=True):
        segments.append(
            [
                n,
                *show(r, "t_s", "rear_m", "speed_m_s"),
                *show(r, "mean_main_kN", "mean_sole_kN", "mean_rcs_kN", "fuel_kg", d=1),
            ]
        )
    compare = []
    for k, n in [
        ("roll", "沿原后方滚转"),
        ("pitch", "先让胸口朝后"),
        ("flat", "水平转 30°"),
        ("arc", "水平 30°、上仰 15°"),
        ("arc45", "水平转 45°"),
    ]:
        r = trip[k]
        compare.append(
            [
                n,
                *show(r["stages"][1], "rear_m"),
                *show(r, "total_s", "rear_m", "speed_m_s"),
                *show(r, "fuel_kg", "work_kJ", d=1),
            ]
        )
    add(
        pages,
        "19　连续脱离",
        f"""
    <h2>先后仰拉开距离，再转身全速推进</h2>
    <p class="lead">以最初的正后方 −X 为基准。先让背部和足底合力向后，过了分离点再向 −Y 偏 30°、抬升 15°。机身同时滚转半圈。最终速度和推力都指向新航向，关喷后继续匀速飞行。</p>
    {photos(pics, ("knees", "3.70 s　屈膝"), ("pull", "7.68 s　后仰"), ("bank", "13.95 s　滚转"), ("burn", "21.40 s　全推"))}
    {table(["阶段", "时刻 s", "后撤 m", "速度 m/s", "背推", "足底", "姿控", "累计 kg"], segments, [1, 3])}
    <p class="capt">推力为分组开度所对应的推力标量和，按阶段取平均值，单位 kN。后撤是质心在原 −X 上的投影。全程弧长 916.50 m，末速向量为 (−92.26, −53.27, 28.55) m/s。</p>
    <p>为了抵消先前的后退速度，推进方向先越过目标方向，再对准它。实际速度方向转过 33.23°。按每 40 ms 的速度增量计算，转向段最小半径 421.37 m，出现在 42.17 m/s 时。滚转 180° 本身不会把速度反过来。</p>
    <h3>转的是机身，还是速度方向</h3>
    {table(["路线", "8.8 s 后撤 m", "用时 s", "后撤 m", "末速 m/s", "耗剂 kg", "正功 kJ"], compare, [3])}
    <p>第二行在 14.8 秒时让胸口正对原后方，然后转回适合大推力的姿势。其他路线用背推与足底合力定航向，胸口朝向允许偏离速度方向。各路线用时不同，表格展示可行动作，不能直接判定优劣。</p>
    <div class="note">无装备的 60 t 模型。在最后 2 秒，背部 440 kN 和足底 120 kN 都持续满开。两组俯仰力矩约为 ±1,041 kN·m，相互抵消。喷流方向仍有夹角，沿航向的净加速度为 8.63 m/s²。</div>""",
        "tight compact",
    )
    timing = flight["timing"]
    pair = []
    for code, label in [("coast_", "滑行"), ("fire_", "继续加速")]:
        series = [v for v in timing if v["id"].startswith(code) or v["id"] == "turn_now"]
        pair.append((label, [v["separation_m"] for v in series], [v["final_speed_m_s"] for v in series]))
    gates = []
    for minimum in (37, 40, 45, 50, 55, 60, 65, 70, 71):
        a = max((v for v in timing if v["separation_m"] >= minimum), key=lambda b: b["final_speed_m_s"])
        gates.append(
            [
                minimum,
                "加速" if a["level"] else "滑行" if a["delay_s"] else "立即",
                *show(a, "delay_s", "turn_s", "separation_m", "entry_speed_m_s", "final_speed_m_s"),
                *show(a, "fuel_kg", d=1),
            ]
        )
    add(
        pages,
        "20　转向时机",
        f"""
    <h2>多退几十米，离场速度会损失多少</h2>
    <p class="lead">让所有机体在 8.04 秒时都后撤 37.06 米，速度 24.03 m/s。现在可以立即转向，也可以沿原方向再滑行或加速。把离场时刻定在 22.8 秒，让速度和推力最终指向同一个出口。</p>
    {lineplot("末速 · m/s　横轴为开始转向时的后撤距离 m", pair, [35, 40, 45, 50, 55, 60, 65, 70, 75], [102, 106, 110, 114, 118, 122, 126], h=206, dots=True)}
    <p class="capt">继续加速时取定姿轴向加速度的 90%，约 7.77 m/s²。两条曲线共用立即转向的起点。每次将转向时刻推迟 40 ms，最长多等 1.2 秒。共 61 条独立仿真，均用减半步长复核。</p>
    <h3>给定最少后撤距离，选择达标样本中末速最高的一次</h3>
    {table(["下限 m", "选择", "延迟 s", "时刻 s", "实退 m", "转前速度", "末速", "耗剂 kg"], gates, [0, 5, 8])}
    <p>速度单位 m/s。门槛是开始转向时的后撤距离。所有样本都向侧方转 30°、上仰 15°，正向滚转 180°，叠加峰值 58° 的转向脉冲。第 19 页示范采用反向滚转与 46° 脉冲，两页不能仅按转向时刻比较。</p>
    <p>固定同一个推迟量也有区别。多等 1.20 秒时，滑行可以退到 65.89 m，末速 107.26 m/s。保持加速能退到 71.49 m，末速降到 104.46 m/s。初始轴向速度越高，需要重新分配到横向的冲量越大。</p>
    <div class="note">在回放的“动作对照”中拖动距离下限，可定位满足条件的最快样本。试验只优化给定时序的可用推力，关节正功约为 96.09 kJ。若更改后半程的姿势、方向或时长，排序也可能改变。</div>""",
        "tight compact",
    )
    spans = flight["distances_m"]
    curve = [
        (n, spans, [trip[f"{k}_{int(i)}"]["total_s"] for i in spans])
        for k, n in [("direct", "直立"), ("flip", "后仰并翻转")]
    ]
    rows = []
    for i in (10, 28, 29, 40, 60, 120):
        a, b = [trip[f"{k}_{i}"] for k in ("direct", "flip")]
        rows.append(
            [
                i,
                *show(a, "total_s"),
                *show(b, "total_s"),
                *show(a, "fuel_kg", d=1),
                *show(b, "fuel_kg", d=1),
                *show(a, "speed_m_s"),
                *show(b, "speed_m_s"),
            ]
        )
    add(
        pages,
        "21　定距后撤",
        f"""
    <h2>如果还要停下，什么时候值得翻身</h2>
    <p class="lead">从静止出发，后退到目标点。终点恢复起始姿势、朝向和喷口角度，速度与角速度都归零。计入末段 1.6 秒反馈修正，再切断全部驱动 2 秒验收。</p>
    {photos(pics, ("drive", "6.10 s　后撤 60 米"), ("counter", "13.10 s　翻转制动"), ("stop", "19.90 s　恢复准备姿势"))}
    {lineplot("完成时间 · s　横轴为目标距离 m", curve, [0, 20, 40, 60, 80, 100, 120], [0, 10, 20, 30, 40, 50], h=145, dots=True)}
    {table(["距离 m", "直立 s", "翻转 s", "直立 kg", "翻转 kg", "直立峰速", "翻转峰速"], rows, [1, 2, 4])}
    <p class="capt">峰速为 m/s。点为实际试飞，细线只连接已有样本。直立组允许全身喷口改变推力并转动大喷口。翻转组还可以屈膝、后仰 116°，反向翻转 180° 以后用大喷口制动，再恢复站姿。</p>
    <p>在本组离散候选中，28 米时直立快 0.08 秒，29 米时翻转快 0.60 秒。60 米时节约 10.12 秒，多耗费约 451 kg。60 和 120 米采用同一组阶段时长，主要靠改变推力曲线覆盖不同距离。</p>
    <div class="note">翻转组筛选 99 组时长。原方向不允许向前窜动，两个横向坐标在规划节点各限 ±3.95 m。这里的交叉点随姿态限制、推进器和时序网格而变，不能外推为通用最短距离。</div>""",
        "tight compact",
    )
    surface = read("operations/surface/summary.json")
    ground = surface["cases"]
    balance = []
    shift = []
    for k in ("shift", "shift_slow"):
        r = ground[k]
        balance.append(
            [
                f"{r['settings']['swing']:.1f}",
                *show(r, "total_s"),
                *[f"{a * 100:.1f}%" for a in r["share_left"]],
                *show(r, "min_cop_margin_m", "work_kJ", "peak_power_kW"),
            ]
        )
        with np.load(OUT / "operations/surface" / (k + ".npz")) as z:
            a = z["force_l"][:, 2]
            b = z["force_r"][:, 2]
            mask = (z["t"] >= 0.48) & (np.arange(len(a)) % 25 == 0)
            shift.append(
                (f"{r['settings']['swing']:.1f} 秒", z["t"][mask], 100.0 * a[mask] / (a[mask] + b[mask]))
            )
    add(
        pages,
        "22　低重力与支撑",
        f"""
    <h2>双脚着地时，先管理地面反力</h2>
    <p class="lead">平地上采用月面重力 1.624 m/s²，摩擦系数取 0.70。60 吨机体重约 97.4 kN，惯量仍和太空中相同。双脚站立、髋部侧移、回中，再向另一侧重复。全程关喷口。</p>
    {photos(pics, ("shift1", "3.50 s　·　左脚承担约 97% 载荷"), ("shift2", "11.10 s　·　右脚承担约 97% 载荷"))}
    {lineplot("左脚占总法向力的比例 · %　横轴为秒", shift, [0, 4, 8, 12, 16, 20, 21], [0, 25, 50, 75, 100], h=147)}
    {table(["单程 s", "总计 s", "最低占比", "最高占比", "压力中心余量 m", "正功 kJ", "峰值 kW"], balance)}
    <p>髋与踝协同保持鞋底水平，质心横移约 0.31 m。加快动作时，地面要给机体更大的横向加速度。压力中心随之改变，卸载一侧的脚更容易失去支撑。单看质心投影会漏掉这一变化。</p>
    <p>前馈先求足底反力，再换算成关节力矩。接触力由 MuJoCo 足底碰撞求解器给出，地面没有粘住脚。关节电机根据姿势、速度与角动量误差反馈，末端保持通电站稳。</p>
    <div class="note">按 0.1 秒间距检查单程 3.0–4.5 秒的时序。3.6 秒时当前前馈分配会要求滑动，3.7 秒首次可行。3.8 秒实测时双脚一直承重，足底中心在水平面上的累计运动各小于 0.08 mm。</div>""",
        "tight compact",
    )
    jumps = []
    for k, n in [
        ("jump", "只跳跃"),
        ("left", "左转"),
        ("right", "右转"),
        ("wide", "加大摆幅"),
        ("clear", "提高净空"),
        ("low", "半重力"),
        ("high", "双重力"),
        ("slick", "低摩擦"),
    ]:
        r = ground[k]
        jumps.append(
            [
                n,
                *show(r, "air_s", "rise_m"),
                *show(r, "turn_in_air_deg", d=3),
                f"{100 * r['min_stroke_clearance_m']:.1f}",
                *show(r, "peak_weight"),
                f"{100 * r['torque_fraction']:.1f}%",
                *show(r, "work_kJ", d=1),
            ]
        )
    add(
        pages,
        "23　腾空转向",
        f"""
    <h2>在两脚都没有地面反力时转过 10°</h2>
    <p class="lead">只用关节电机起跳，双脚离地后完成一次肘、髋、膝、踝协同的闭合动作，再屈膝落地。用实测两脚法向力之和连续为零的最长区间定义腾空段。没有给基座预设转速或轨迹。</p>
    {photos(pics, ("torso", "3.16 s　下蹲"), ("takeoff", "3.82 s　起跳"), ("apex", "5.20 s　空中转身"), ("settled", "11.40 s　站稳"))}
    <p>左转组在 3.802 秒离地、6.324 秒触地。2.522 秒内，质心比离地点升高 1.379 m，躯干偏航 10.0013°。落地回稳后偏航 10.0061°。腾空正功 829 kJ，比整次直跳的正功还高。</p>
    {table(["工况", "腾空 s", "升高 m", "偏航 °", "净空 cm", "峰值倍重", "力矩占比", "正功 kJ"], jumps, [1, 4])}
    <p class="capt">净空取摆肢回环期间最低足底离地高度，倍重取双脚法向力峰值除以当地重力载荷。按整次试验计算关节正功。半重力和双重力以月面为基准，低摩擦取 0.25。不同工况可改变起跳时序与摆幅。</p>
    <h3>怎样排除借地面扭转的解释</h3>
    <p>左转组离地时俯仰角动量约 1,060 N·m·s，偏航角动量绝对值小于 0.001 N·m·s。空中偏航来自关节之间重新分配角动量。反向摆动转成右转，去掉摆动则偏航为零。重力近似均匀，对质心没有合力矩。</p>
    <p>所有腾空段的质心与抛物线偏差小于 0.11 mm，竖轴角动量变化小于 0.001 N·m·s。接触阶段误差较大。将 0.25 ms 步长减半后，8 组跳跃的峰值反力最大相对变化为 0.42%。</p>
    <div class="note">两种 15° 动作都可行。把净空由 1.0 cm 提高到 6.2 cm 后，峰值地面载荷升至 5.45 倍月面重量。落地后仍需主动平衡。未模拟松散月壤、坑洼、关节弹性或壳体触地。</div>""",
        "tight compact",
    )
    convergence = []
    for a, b in zip(surface["step_sweep"]["left"], surface["step_sweep"]["clear"], strict=True):
        convergence.append(
            [
                f"{a['step_s'] * 1000.0:.3f}",
                *show(a, "turn_in_air_deg", d=4),
                *show(a, "air_s", "peak_weight", d=3),
                *show(b, "turn_in_air_deg", d=4),
                *show(b, "peak_weight", d=3),
            ]
        )

    def link(caption, url):
        return f'<a href="{url}">{caption}</a>'

    def clip(i, identifier):
        return link(
            "官网短片 " + str(i),
            "https://gundam-official.com/media/" + identifier + "/" + identifier + ".mp4",
        )

    add(
        pages,
        "24　资料与假设",
        f"""
    <h2>从镜头提取动作，再交给力学模型检验</h2>
    <p class="lead">公开影像用于提出动作假设。无法从镜头的亮度、视角和剪辑判断推力大小、重心位置或足底载荷。回放采用工作区提供的两套外观和独立计算的运动数据。下列链接可直接查看出处。</p>
    <h3>从三段官方短片观察动作顺序</h3>
    <p>{clip(1, "447a1a2c1d45a0cbb42d15f7775fd271")}　约 9.85–11.25 秒。双腿张开、屈膝，两脚先后看似离地。试验以两足力传感量作判据，将承重、卸载和腾空分开，避免把单脚支撑当成自由漂浮。</p>
    <p>{clip(2, "a4be57160f3f09a75e0e65cda5572243")}　约 9.4–9.8 秒。背部与足底的亮区朝向不同。试验让踝、膝和喷口分别转动，计算每个喷口的指向与力臂，测量合力和净力矩。</p>
    <p>{clip(3, "dc82ef1cedbf23953e3d3eb7002313ff")}　约 5.7–8.95 秒。腿摆过机身，随后出现拖后的肢体、两束亮光和低位姿势。连续脱离实验把屈膝、加速和滚转连起来，途中没有剪接或重置刚体。</p>
    <h3>无腿结构的尺寸、推进布局与模型候选</h3>
    <p><b>吉翁号</b>　{link("万代规格表", "https://manual.bandai-hobby.net/pdf/222.pdf#page=2")}和{link("机体规格汇编", "https://gundamunofficial.com/mslibrary/universalcentury.html")}用于高度、质量与总推力。{link("万代说明书第 10 页", "https://manual.bandai-hobby.net/pdf/517.pdf#page=10")}用于识别裙底喷口位置。外观候选为 {link("Cyrone™ 的 Sketchfab 模型", "https://sketchfab.com/3d-models/msn-02-zeong-9b1163e297bd45bf81dd3bdf4085f473")}。</p>
    <p><b>铁球</b>　参看{link("万代 RB-79 说明书", "https://manual.bandai-hobby.net/pdf/424.pdf#page=1")}。{link("另一版本说明书", "https://manual.bandai-hobby.net/pdf/541.pdf#page=2")}对机械臂的定位有专门说明。本试验额外假设机械臂能够高速摆动。外观候选为 {link("TrashCG 的带骨骼模型", "https://sketchfab.com/3d-models/rb-79-ball-be978496bea24382931db75f6016a8b5")}。</p>
    <p><b>食人魔机动舱</b>　{link("万代 EX MODEL 35 包装", "https://bandai-a.akamaihd.net/bc/img/model/b/1000091948_10.jpg")}提供三向尺寸。静态研究采用 {link("BowlRoll 的 MMD 合集", "https://bowlroll.net/file/7609")}中的独立食人魔。三种外观均只在本地标定，测量与改动见第 33 页和 references 目录。</p>
    <h3>接触积分的步长对比</h3>
    {table(["步长 ms", "左转 °", "腾空 s", "峰值倍重", "提高净空 °", "峰值倍重"], convergence, [2])}
    <p>转角比峰值载荷更早收敛。正文与回放采用 0.25 ms 的地表试验。表中左转和提高净空分别对应第 23 页的 10° 与 15° 组。</p>
    <h3>数值的适用范围</h3>
    <p>月面重力取自 {link("NASA 月球数据", "https://science.nasa.gov/moon/by-the-numbers/")}。其他重力与地面参数仅用于灵敏度试验。说明书线稿只作比例和位置参照。关节轴、限位、分段质量、承载、喷口偏转和出力均由研究模型独立定义。</p>
    <div class="note">机动试验展示给定假设下的可行解。特别是同时满推、高功率摆臂与落地冲击，仍需要结构、热和供电模型才能判定工程上是否可用。</div>""",
        "tight compact",
    )


def fuel_page(pages, pics):
    group = "operations/depletion/"
    data = read(group + "summary.json")
    reg = data["cases"]
    labels = {"waist": "腰部", "chest": "胸部", "pack": "背包"}
    rows = []
    with (OUT / group / "trim.csv").open() as stream:
        samples = list(csv.DictReader(stream))
    series = []
    for tank, name in labels.items():
        for mode, scheme in [("replay", "原时序"), ("adapt", "配平")]:
            d = reg[tank + "_" + mode]
            rows.append(
                [
                    name + " · " + scheme,
                    f"{d['shoulder_deg']:.1f}",
                    f"{d['fuel_kg']:.1f}",
                    f"{d['work_kJ']:.1f}",
                    f"{d['speed_m_s']:.2f}",
                    f"{d['velocity_error_deg']:.2f}" if mode == "replay" else "&lt;0.00001",
                    f"{d['cut_rate_deg_s']:.2f}" if mode == "replay" else "&lt;0.00001",
                    f"{d['end_angle_deg']:.5f}" if mode == "adapt" else f"{d['end_angle_deg']:.2f}",
                ]
            )
        if tank != "waist":
            s = [r for r in samples if r["tank"] == tank]
            x = [float(r["used_kg"]) for r in s]
            series.append((name + " · 固定肩", x, [float(r["original_force_kN"]) for r in s]))
    series.insert(0, ("背包 · 调肩", x, [float(r["balanced_force_kN"]) for r in s]))
    add(
        pages,
        "25　变质量与配平",
        f"""
    <h2>燃料消耗会让推力线偏离质心</h2>
    <p class="lead">沿用第 19 页三轴脱离的姿态和时钟，把 4.5 吨推进剂分别放在腰、胸或背包的原有质量内。三次起步的总质量、质心与惯量完全相同。下面是同一视角下断控两秒后的姿态。</p>
    {photos(pics, ("dry_waist", "腰部 · 原时序"), ("dry_chest", "胸部 · 原时序"), ("dry_pack", "背包 · 原时序"), ("dry_trim", "背包 · 动态配平"))}
    {table(["储箱与控制", "肩俯仰 °", "耗剂 kg", "正功 kJ", "末速 m/s", "航向差 °", "关机 °/s", "末姿误差 °"], rows, [5])}
    <p class="capt">原时序组照搬定质量的开阀、偏转与肢体指令，仅保留关节伺服。配平组重新规划，转向时摆臂，按实耗更新质量、质心和惯量，闭环调推力。航向差按 22.8 秒时的速度计算，末姿误差取 24.8 秒。背包原时序组在 24.71 秒触及膝关节限位。</p>
    <h3>只改变双肩俯仰角，能恢复多少推力</h3>
    {lineplot("沿目标方向的推力上限 · kN", series, [0, 500, 1000, 1500, 2000, 2500, 3000, 3500, 4000, 4500], [410, 440, 470, 500, 530], h=134)}
    <p class="capt">横轴为已消耗的推进剂 kg。逐点求静态配平，背推和足底可独立调向与节流，姿控关闭。固定肩为 −20°。调肩曲线在每一点重新选择角度，飞行中则先把双臂摆到位，再小幅调喷口。</p>
    <p>以背包耗去 3.7 吨为例，沿用起步时的满推指令会留下约 109 kN·m 俯仰力矩。固定双肩时，满足零力矩的轴向推力上限降至 435.1 kN。调到 −56.9° 后，可恢复到 518.0 kN。</p>
    <div class="note">每步按实测冲量扣除燃料，核对随储箱运动的流出质量所携带的动量、角动量与动能。忽略晃动和管路输运。六组试验将步长从 10 减至 5 ms 后，末速变化都小于 0.000001 m/s。</div>
    """,
        "tight",
    )


def layouts_page(pages, pics):
    data = read("operations/layouts/summary.json")
    cases = data["cases"]
    labels = {"rx_gate": "RX · 足底", "zaku_gate": "扎古 · 小腿", "kit_gate": "扎古 · 改装"}
    compare = []
    matrix = []
    for key, label in labels.items():
        a = cases[key]
        compare.append(
            [
                label,
                f"{a['tilt_deg']:g}",
                f"{a['axial_accel_m_s2']:.3f}",
                f"{a['speed_m_s']:.2f}",
                f"{a['exit_course']['min_radius_m']:.1f}",
                f"{a['fuel_kg']:.1f}",
                f"{a['work_kJ']:.1f}",
                f"{100 * a['reserve']:.1f}%",
            ]
        )
        values = {x["pose"]: x["axial_kN"] for x in data["static"] if x["id"] == key}
        matrix.append([label, *[f"{values[k]:.1f}" for k in labels]])
    add(
        pages,
        "26　同距转向与喷口布局",
        f"""
    <h2>换成小腿喷口，后仰要更深</h2>
    <p class="lead">把交接条件固定下来。三台机体从静止出发，11.2 秒时质心都在 (−60, 0, 0) m，速度为 (−24, 0, 0) m/s。此后用 12 秒滚转变向，沿新航向满推 2 秒，25.2 秒关机。</p>
    {photos(pics, ("gate_rx", "RX · 116°"), ("gate_red", "扎古 · 167°"), ("gate_kit", "改装 · 162.5°"))}
    <p class="capt">同一世界视角，11.2 秒。后仰角从最初直立姿态量起。扎古原型和改装型共用同一套关节动作。只在外观上保留右肩和持物偏角，真实力学姿势可切换至“刚体”查看。</p>
    {table(["布局", "后仰 °", "满推 m/s²", "末速 m/s", "半径 m", "耗剂 kg", "正功 kJ", "余量"], compare, [2])}
    <p class="capt">按 40 ms 速度增量计算转弯段最小曲率半径。余量取全程每个关节到最近限位的距离占该轴行程的比例，再取最小值。三组均保持 60 t 定质量，关机后各做 2 秒断控漂移。</p>
    <p>扎古把肩俯仰调到 118°、肘弯到 70°，髋后伸 42°，膝弯 39°。大推力阶段，背推与小腿分别贡献约 +633 和 −633 kN·m 的俯仰力矩。改装型将小腿的 120 kN 分成小腿和足底各 60 kN。两者总额度相同，改装后的末速提高 1.89 m/s。</p>
    <h3>如果直接照搬另一台机体的姿势</h3>
    {table(["实际布局 · 可用轴向推力 kN", "RX 姿势 116°", "扎古姿势 167°", "改装姿势 162.5°"], matrix)}
    <p>每列固定后仰角和四肢构型，关闭小姿控喷口。在允许的安全偏转范围内，各大喷口可以独立调向与节流。零表示同时要求零力矩和纯轴向推力时，解接近零。机身仍可以转动，改变构型后也能再次加速。</p>
    <div class="note">比较控制了转向时的位置、速度、出口方向和总时间。三组机身姿态不同，表中差异包含动作选择的影响。每组逐帧检查 2,721 个力学和外观姿势，另用 5 ms 步长复算。</div>
    """,
        "tight",
    )


def report(pics, forms=None):
    pages = []
    data = read("summary.json")
    s = {r["id"]: r for r in data}

    def cells(key, fields):
        return [format(s[key][col], fmt) for col, fmt in fields]

    standard = [("total_s", ".2f"), ("speed_m_s", ".2f"), ("fuel_kg", ".1f"), ("work_kJ", ".1f")]

    def standard_row(key, name, extra=()):
        return [name, *cells(key, [*standard, *extra])]

    def rows(suffix):
        return [standard_row(k + "_" + suffix, NAMES[k]) for k in NAMES]

    heads = ["推进布局", "用时 / s", "峰速 / m·s⁻¹", "等效耗剂 / kg", "关节正功 / kJ"]
    add(
        pages,
        "01　实验结论",
        f"""
    <h1>从人形机到无腿机体，怎样在太空变向</h1>
    <p class="lead">零角动量下，摆动四肢就能转身。要让质心拐弯，必须施加外力。把推进器装在活动肢体上，两种作用就能同时发生。先用共用刚体对照双机，再按五台机体的各自标尺复测。</p>
    {photos(pics, ("white", "RX-78-02　/　背部主推与足底协同"), ("red", "红扎古 II　/　背部主推与小腿协同"))}
    {stats([("84.00 m", "连续变向航程，净位移 63.15 m"), ("0.92 s", "关喷口后完成 22.16° 组合转向"), ("16.23 kN", "三种布局均能达到的全向推力")])}
    <h3>同一条 84 米航线，先固定喷口偏转角</h3>
    {table(heads, rows("range"))}
    <p>扎古小腿布局比 RX 早 9.04 秒停稳，多消耗约 239 kg 等效推进剂。若强制三种布局按相同的姿态与时刻表飞行，差距会改变。改变腿部质量，耗剂排序也可能反转。</p>
    <div class="note">本表采用 18 m、60 t 共用对照，计入 3 秒反馈修正，另做 2 秒断控检查。09–16 页讨论回转与无腿结构。17–23 页讨论前护、甩盾、后撤与地表动作。25–26 页另测变质量和同距转向。</div>
    <nav class="form-index"><b>六轴对照</b><a href="#ball">27　铁球</a><a href="#zeong">28　吉翁号</a><a href="#oggo">29　食人魔</a><a href="#balance">30　全向性</a><a href="#departure">31　后撤</a><a href="#drums">32　转鼓</a><a href="#mounts">33　喷口</a></nav>
    <nav class="form-index"><b>五机标定</b><a href="#design">34　万代机设标尺</a><a href="#thrust">35　加速度</a><a href="#profile-turns">36　旋转与停稳</a><a href="#profile-exit">37　后撤</a><a href="#profile-attitude">38　任意姿态</a><a href="profiles.html">379 次回放 ↗</a></nav>
    """,
        "hero",
    )
    boost = [r for r in read("boost.json") if r["key"] == "rx78"]
    pose = {"ready": "准备姿势", "parallel": "足底平行于背推", "lift": "平行并抬髋"}
    burn = []
    for r in boost:
        a = r["measured"]
        burn.append(
            [
                pose[r["name"]],
                "全部开满" if r["mode"] == "all_main_and_legs" else "保持朝向",
                f"{r['moment_kNm'][1]:.1f}",
                f"{a['along_m_s']:.3f}",
                f"{a['angle_deg']:.2f}",
            ]
        )
    add(
        pages,
        "02　模型与受力",
        f"""
    <h2>背推、足底与小腿如何分担推力</h2>
    <p class="lead">仿真从独立的 URDF 生成 MuJoCo 自由基座。关节电机施加内力矩，喷口在随关节移动的安装点施加单向外力。姿态控制器同时约束合力、力矩和每一轴的电机负荷。</p>
    {photos(pics, ("sole", "RX 装甲视图　7.12 s"), ("blocks", "相同时刻的力学模型"), ("calf", "扎古小腿喷口　5.24 s"))}
    <div class="cols"><section><h3>统一的力学参数</h3>
    <p>14 个均匀长方体组成 11 个主要刚体，另有 10 个轻量轴承。躯干自由漂浮。每臂有肩三轴和肘一轴，每腿有髋三轴、膝一轴和踝两轴。</p>
    <p>背部主推每侧 220 kN，腿部每侧共 60 kN。姿态喷口每只 4 kN，整组限 24 kN。两只受手臂遮挡的腰喷保持关闭。</p></section>
    <section><h3>由外观启发的布置</h3><p>反力轴从机体上方朝前倾，RX 主推倾角 30°，扎古 51.47°。RX 每脚的四个标记按推进喷口处理，扎古用每侧小腿的三个斜喷口。</p>
    <p>扎古足底改装是单列假设。每腿原有 60 kN 由小腿和足底各分一半。蓝色为背推排气，橙色为腿部排气。</p></section></div>
    <h3>喷口平行时仍会产生俯仰力矩</h3>
    <p>用 RX 预先摆好姿势，点火 1 秒。以初始背推轴为测量方向。全部开满组关闭姿态喷口，保持朝向组可用姿态喷口抵消合力矩。两组都在运动中结束。</p>
    {table(["固定姿势", "分配方式", "初始俯仰力矩 / kN·m", "轴向增速 / m·s⁻¹", "转角 / °"], burn, [3, 5])}
    <p class="capt">抬髋组的髋俯仰为 42°，膝为 29°。改变推力作用线到质心的距离，维持朝向时可用的轴向推力随之改变。这一对照未计入调姿时间。</p>
    """,
        "tight",
    )
    traces = []
    for key in NAMES:
        with np.load(FLIGHTS / (key + "_range.npz")) as z:
            traces.append((NAMES[key], z["t"][::4], np.linalg.norm(z["velocity"][::4], axis=1)))
    with np.load(FLIGHTS / "rx78_range.npz") as z:
        g = np.array([p["group"] for p in read("rx78/rig.json")["ports"]])
        forces = [
            (name, z["t"][::4], z["u"][::4, g == group].sum(1) * 0.001)
            for (name, group) in [("背部主推", "main"), ("足底", "sole"), ("姿态喷口", "rcs")]
        ]
    speed = lineplot("质心速度 / m·s⁻¹", traces, range(0, 41, 5), range(0, 7, 2), h=140)
    jets = lineplot("RX 分组推力 / kN", forces, range(0, 41, 5), range(0, 61, 20), h=140, step=True)
    ablations = [
        [name, *[f"{s[key + '_' + case]['total_s']:.2f}" for key in ("rx78", "zaku")]]
        for case, name in [
            ("range", "全组可用"),
            ("shoulder_off", "关闭肩侧"),
            ("main", "关闭腿部"),
            ("leg", "关闭背推"),
            ("rcs", "只开姿态喷口"),
        ]
    ]
    add(
        pages,
        "03　推进中的变向",
        f"""
    <h2>中途持续运动，终点关掉所有驱动</h2>
    <p>质心航线长 84 m，两端相距 63.15 m。机体沿加速度方向调整航向，配合侧倾和俯仰。中间 90% 航程中，RX 速度始终超过 2.31 m/s，扎古超过 2.85 m/s。</p>
    {photos(pics, ("route", "RX 飞行到 29.40 s。实线为已飞航段，虚线为余下航段。标记沿时间顺序排列。"))}
    {speed}{jets}
    <p class="capt">两图横轴为仿真时间，单位秒。分组推力是各喷口推力大小之和。曲线含最后两秒断控检查。</p>
    <div class="cols"><section><h3>逐组停用喷口后的用时</h3>
    {table(["工作组合", "RX / s", "扎古 / s"], ablations, [0])}</section>
    <section><h3>推进中怎样转动喷口</h3>
    <p>髋、膝带动小腿，踝部进一步转动足底。只在同一喷口达到额定推力 5% 以上时计入，RX 足底相对躯干的最大指向变化为 51.23°，扎古小腿为 37.28°。</p>
    <p>主推和腿部总推力同时超过 1 kN 的时间分别为 30.04 s 和 21.56 s。表中各工况独立规划速度。</p></section></div>
    """,
        "tight course",
    )
    sensitivity = read("sensitivity.json")
    f = [r for r in sensitivity["comparisons"] if r["arms"] == 1]
    leg = [round(r["legs"] * 100) for r in f]
    series = [
        ("扎古 − RX", leg, [r["zaku_minus_rx78_kg"] for r in f]),
        ("改装 − 扎古", leg, [r["kit_minus_zaku_kg"] for r in f]),
    ]
    diff = lineplot(
        "等效耗剂差 / kg", series, range(70, 131, 10), [-40, -30, -20, -10, 0, 10], h=180, dots=True
    )
    paired = []
    for k in ("rx78", "zaku"):
        a = s[k + "_pair"]
        b = s[k + "_pair_locked"]
        paired.append(
            [
                NAMES[k],
                f"{a['total_s']:.2f}",
                f"{b['fuel_kg']:.2f}",
                f"{a['fuel_kg']:.2f}",
                f"{100 * (1 - a['fuel_kg'] / b['fuel_kg']):.2f}%",
                f"{a['work_kJ'] - b['work_kJ']:.2f}",
            ]
        )
    add(
        pages,
        "04　控制变量",
        f"""
    <h2>同一条轨迹，三种不同的比较方法</h2>
    <p class="lead">用时、耗剂和摆肢做功会相互影响。要看喷口位置本身的效果，需要让三种布局跟随同一套质心、机体姿态和关节指令，甚至逐时刻的进度都相同。</p>
    <h3>只换喷口布局</h3>
    {table(heads, rows("common"), [2])}
    <p>腿部总供给保持 120 kN。相同时刻表下，足底改装比普通扎古少用 38.06 kg 等效推进剂，关节正功增加 3.24 kJ。差异来自作用线、力臂和所需的姿态修正。</p>
    <h3>只改变四肢是否摆动</h3>
    {table(["布局", "用时 / s", "固定 / kg", "摆肢 / kg", "耗剂降幅", "额外正功 / kJ"], paired)}
    <p>每行的两次飞行共用机体朝向、轨迹和速度指令。固定姿势的电机承担保持力矩，但关节没有角位移，理想机械功为零。这里没有估计保持电流和热损耗。</p>
    <h3>改变假定的质量分布</h3>
    <p>总质量仍为 60 t，手臂取标称质量的 80%、100%、120%，腿部从 70% 到 130%。由躯干补足质量差，连杆惯量等比例变化。63 次试飞全部使用另一套共用时刻表，均为 41.56 s。</p>
    {diff}
    <p class="capt">横轴为腿部质量占其标称值的百分比。图中手臂取标称质量，负数表示前一种布局耗剂更少。控制器已知每组质量分布。</p>
    <div class="note">腿部标称时，扎古比 RX 少耗 9.42 kg。腿部增重 30% 后，扎古多耗 3.10 kg。三个手臂质量档均发生排序反转。仅凭外观不能判断哪台机体更省推进剂。</div>
    """,
        "tight",
    )
    thrust = read("authority.json")
    force_rows = []
    for key in NAMES:

        def choose(pose, disabled=False, key=key):
            return next(
                x
                for x in thrust["trials"]
                if ("kit" if x["variant"] == "kit" else x["key"]) == key
                and x["pose"] == pose
                and bool(x["blocked"]) == disabled
            )

        r = choose("omni")
        axes = [v["kN"] for v in r["rays"] if np.count_nonzero(v["direction"]) == 1]
        force_rows.append(
            [
                NAMES[key],
                *[
                    f"{x:.2f}"
                    for x in [
                        choose("ready")["radius_kN"],
                        r["radius_kN"],
                        choose("omni", True)["radius_kN"],
                        axes[4],
                        axes[3],
                        axes[2],
                    ]
                ],
            ]
        )
    standby = []
    for k, name in NAMES.items():
        a, b, c = (s[k + "_" + n] for n in ("omni_ready", "omni", "omni_deploy"))
        standby.append(
            [
                name,
                *[f"{x['total_s']:.2f}" for x in (a, b, c)],
                f"{c['fuel_kg'] - a['fuel_kg']:+.1f}",
                f"{c['work_kJ']:.1f}",
            ]
        )
    add(
        pages,
        "05　定向飞行",
        f"""
    <h2>始终面向同一方向，应当怎样待机</h2>
    <p class="lead">把待机能力定义为零合力矩条件下，任何方向都能提供的最大保证推力。预先展开髋部和肩部、调整内外旋与踝角，可以提高最弱方向的推力。</p>
    {photos(pics, ("base", "普通准备姿势"), ("wide", "全向待机姿势"), ("equipped", "扎古外观映射"))}
    <h3>全向下限与部分单向极限　/　kN</h3>
    {table(["布局", "准备", "全向待机", "关肩侧后", "向左", "向上", "向下"], force_rows)}
    <p class="capt">前三个数值列为全向下限。关肩侧和末三列都使用全向待机姿势，末三列开启肩侧喷口。16.23 kN 相当于 60 t 系统沿任一方向可获得约 0.27 m/s² 的加速度。</p>
    <p>搜索 3,521 个左右对称候选，按三种布局中最低的全向推力选择共同姿势。对每个姿势求零合力矩时可用合力的凸集，以可行顶点内凸包和支撑平面夹住原点内切球半径。再用每种布局 26 个方向的单秒点火逐一验证。</p>
    <h3>保持偏航 35°、俯仰 −15°、滚转 12°，飞同一条 84 m 曲线</h3>
    {table(["布局", "准备 / s", "预展开 / s", "展开复位 / s", "耗剂变化 / kg", "正功 / kJ"], standby)}
    <p>预展开组一开始就已摆好姿势。展开复位组从准备姿势起飞，在前 22% 路径相位内完成展开，末段收回。最后两列比较展开复位与全程保持准备姿势。每组都独立优化飞行时间。</p>
    <div class="note">全向待机的目标是增强最弱方向。若下一段加速方向已知，可以重新调整作用线。举例来说，RX 的平行抬髋姿势可提高背推轴向增速，全向下限却只有 9.77 kN。</div>
    """,
        "tight",
    )
    turns = []
    for kind, caption in [
        ("halfturn", "基准回环"),
        ("flip", "优化回环 · 竞速"),
        ("flip_mid", "优化回环 · 均衡"),
        ("flip_eco", "优化回环 · 节能"),
    ]:
        r = read("flights/rx78_" + kind + ".json")
        turns.append(
            [
                caption,
                r["turn"]["closed_cycles"],
                f"{r['total_s']:.2f}",
                f"{r['work_kJ'] / 1000:.3f}",
                f"{100 * r['reserve']:.1f}%",
            ]
        )
    add(
        pages,
        "06　纯 AMBAC",
        f"""
    <h2>关掉喷口，仍能转身并停住</h2>
    <p class="lead">从静止、零总角动量出发，肢体相对转动会带动躯干反向旋转。按不同顺序伸展和收回，三维转动的结果不同。因此关节可以回到原位，同时让机体保留净转角。</p>
    {photos(pics, *[(f"turn{i}", time + " s") for i, time in enumerate(["0.00", "0.90", "7.68", "15.36"])])}
    <p class="capt">同一惯性视角记录 180° 偏航回环。基座没有姿态电机，外力与外力矩均为零。末帧四肢回到准备姿势。</p>
    <h3>短转向可以留在新姿势</h3>
    <p>给定机体系旋转向量 (3°, −11°, 19°)，合成转角 22.16°。一次摆肢用时 0.92 s，关节正功 175.73 kJ，无推进剂消耗。最接近限位的关节仍保留 14.64% 行程。</p>
    <p>也可接在有推力的飞行后。RX 在 36.56 s 关闭喷口，37.48 s 完成转向。扎古对应为 27.76 s 和 28.68 s。整段连续积分，交接时保留实测姿态和速度。</p>
    <h3>大转角可以用闭合回环积累</h3>
    {table(["180° 偏航", "回环次数", "用时 / s", "关节正功 / MJ", "最小行程余量"], turns, [1, 3])}
    <p>最后三行采用同一条关节空间回环，只调整动作快慢。选择节能速度曲线，会比竞速多花 22.08 s，关节正功降低约 87.8%。三组都在结束后切断关节电机。</p>
    <div class="note"><strong>任意朝向的证据边界</strong>　另测 48 个目标，包含各轴正负 90°、180°、三个组合朝向及 36 个随机三维朝向。全部通过，最大姿态误差 0.000115° 以内，最小关节余量 10.09%。该测试不能证明任意初态和限时下都能成功。</div>
    <p class="capt">初始总角动量非零时，令所有连接部件同时停转需要净外角冲量或对外转移动量。纯内部动作也无法改变封闭系统的质心速度。</p>
    """,
        "tight",
    )
    mix = []
    for name, caption in [
        ("base", "基准 · 五次回环加摆肢"),
        ("time", "只计用时"),
        ("fast", "竞速"),
        ("mid", "综合"),
        ("eco", "节能"),
    ]:
        mix.append(
            [
                caption,
                *cells(
                    "rx78_mixed_" + name,
                    [("total_s", ".2f"), ("work_kJ", ".2f"), ("j_fast", ".3f"), ("j_saving", ".3f")],
                ),
            ]
        )
    seq = read("flights/zaku_sequence.json")
    with np.load(FLIGHTS / "zaku_sequence.npz") as z:
        w = np.rad2deg(z["qvel"][::8, 3:6])
        xyz = [(axis, z["t"][::8], w[:, i]) for i, axis in enumerate("XYZ")]
    goals = [seq["goal_zyx"], *seq["next_goals"]]
    captions = [
        (f"stop{i}", f"{c['start_s']:.2f} s　" + " / ".join(map(str, goals[i])))
        for i, c in enumerate(seq["coasts"])
    ]
    add(
        pages,
        "07　后续机动",
        f"""
    <h2>留在新姿势，还能继续转向吗</h2>
    <p class="lead">先转到偏航 17°、俯仰 −21°、滚转 33°，再连续改变三次朝向。每次关闭全部电机和喷口漂浮 2 秒，保留实测状态，再驱动关节。两种布局都通过了四次停稳检查。</p>
    {photos(pics, *captions)}
    <p class="capt">四次停稳时的扎古。图注依次为抵达时刻、目标偏航 / 俯仰 / 滚转，角度单位为度。每次有至少一个关节偏离起始姿势 42° 以上。</p>
    {lineplot("机体系角速度 · °/s　横轴为秒", xyz, [0, 2, 4, 6, 8, 10, 12, 14], [-30, -15, 0, 15, 30], h=134)}
    <p>四段动作共 5.92 s，含四段漂浮的实测总长 13.92 s。全程零耗剂，关节正功 611.21 kJ，最小行程余量 10.7%。断控期间最大姿态误差低于 0.000096°。这组相邻目标可达，其他目标需重新验证。</p>
    <h3>单看第一次转向，怎样选择动作和速度</h3>
    {table(["动作", "用时 / s", "正功 / kJ", "竞速 J", "节能 J"], mix, [2, 4])}
    <p>五组均允许四肢保留末姿。优化器把回环和末姿偏移合成一次摆肢，再优化快慢。后四行使用相同关节路径。两机共用质量和惯量，关喷口后结果一致。</p>
    <div class="note"><strong>再比较 48 个三维朝向。</strong>　同为 600 Hz，竞速权重下，基准和优化方案都通过。平均动作时间从 69.16 s 降到 37.95 s，平均正功从 17.60 MJ 降到 4.36 MJ。额外的形状搜索开销单计。优化方案在 400 Hz 复算时有 3 例关节漂移超限，需保留足够的积分精度。</div>
    """,
        "tight",
    )
    slow = []
    for key in ("rx78", "zaku"):
        for variant, caption in [
            ("short", "竞速"),
            ("short_eco", "节能"),
            ("short_moving", "节能并摆肢"),
        ]:
            slow.append(
                standard_row(key + "_" + variant, NAMES[key] + " · " + caption, [("j_saving", ".3f")])
            )
    transfer = read("learning/transfer_test.json")
    lat = read("learning/latency.json")
    small = lat["slew"]
    tr = lat["transfer"]
    latency = [
        [
            "三轴末段逆解",
            f"{small['sqp_ms']['median']:.2f}",
            f"{small['learned_ms']['median']:.3f}",
            "16.3 倍",
            "256 / 256",
        ],
        [
            "推进动作与速度",
            f"{tr['search_ms']['median']:.1f}",
            f"{tr['network_ms']['median']:.2f}",
            "21.5 倍",
            "192 / 192",
        ],
    ]
    add(
        pages,
        "08　代价函数与学习",
        f"""
    <h2>同样能停稳，哪一种动作更合算</h2>
    <p>先检查硬件、几何与停止条件，再比较无量纲损失 J。耗剂以标量冲量和假设比冲 220 s 换算。机械正功逐轴累计，只对每个关节力矩和角速度乘积的正值积分。</p>
    <div class="eq"><b>J</b>　=　w<sub>t</sub> × 总用时 / 30 s　+　w<sub>m</sub> × 耗剂 / 1000 kg　+　w<sub>E</sub> × 关节正功 / 300 kJ</div>
    <p class="capt">权重依次对应时间、耗剂和做功。竞速取 (1, 0.07, 0.04)，综合取 (1, 0.40, 0.15)，节能取 (1, 0.85, 0.65)。</p>
    <h3>60 米转弯，统一用节能权重重新打分</h3>
    {table([*heads, "节能 J"], slow, [1, 4])}
    <p>沿同一动作把时间拉长 a 倍，理想连续系统的推力和力矩可按 1/a² 缩小，耗剂约变为 1/a，正功约变为 1/a²。节能组按这一关系选择动作时长，再按 40 ms 的控制周期重新分配喷口和仿真。</p>
    <h3>两套本地模型分别做什么</h3>
    <p><strong>纯转向。</strong> 8,192 个训练样本学习线性初值与非线性逆解之差，随后迭代消除旋转残差。256 个留出目标上，校正前的角误差中位数为 0.0334°，校正后约 0.00000028°。表中计时仅包括逆解。</p>
    <p><strong>有推力飞行。</strong> 由 7,392 次数值优化生成标签，网络在七种动作中选姿势并建议速度曲线。规划器在 151 个相位点检查执行器负荷并缩放速度。训练覆盖 50–112 m 的一圈、两圈航线及三种推进布局。</p>
    {table(["任务", "数值搜索 / ms", "模型加复核 / ms", "中位加速", "留出验收"], latency)}
    <p class="capt">预热后单进程计时，不含加载、完整正向仿真、几何检查或文件读写。推进规划计时采用 24 个条件，比较对象为七个候选全部搜索。飞行中喷口另以 25 Hz 分配。</p>
    <div class="note">在 192 条留出航线上，两条规划路径共 384 次仿真全部达标。与七候选搜索相比，网络策略的实际竞速损失平均高 {100 * transfer["relative_loss"]["mean"]:.2f}%，第 95 百分位高 {100 * transfer["relative_loss"]["p95"]:.2f}%，最大高 {100 * transfer["relative_loss"]["max"]:.2f}%。</div>
    """,
        "tight",
    )
    checks = []
    for k, name, factor, limit, unit in [
        ("hold_error_m", "质心位置误差", 1000, "0.1", "mm"),
        ("hold_speed_m_s", "质心速度", 1000, "0.01", "mm/s"),
        ("hold_error_deg", "机体姿态误差", 1, "0.001", "°"),
        ("hold_rate_deg_s", "机体角速度", 1, "0.001", "°/s"),
        ("joint_drift_deg", "单关节最大漂移", 1, "0.001", "°"),
    ]:
        checks.append([name, unit, limit, f"{max(row[k] for row in data) * factor:.7f}", "通过"])
    mobility_pages(pages, pics)
    fuel_page(pages, pics)
    layouts_page(pages, pics)
    append_chapters(pages, forms or chapters(OUT, table, lineplot), PAGES)
    append_chapters(pages, designs(OUT, table, lineplot), PAGES)
    c1 = read("rx78/appearance.json")["author"]
    c2 = read("zaku/appearance.json")["author"]
    add(
        pages,
        "39　验收与复核",
        f"""
    <h2>怎样判断真的停住了</h2>
    <p class="lead">双机主试验推进结束后留出 3 秒反馈修正。需要纯转向时，再关闭喷口执行关节动作。最后同时切断喷口与关节电机，保持自由漂浮 2 秒，取整个窗口内的最大误差。</p>
    {table(["验收量", "单位", "上限", f"{len(data)} 次中最大值", "结果"], checks)}
    <p class="capt">包括 {len(data) - 6} 条主回放和 6 次减半步长复算。所有阈值均为本实验设定的数值验收标准。</p>
    <h3>控制和数值检查</h3>
    <p>推进阶段在 SO(3) 上反馈姿态误差，同时反馈质心位置与速度。每 40 ms 求一次有上限的单向推力分配。电机根据逆动力学和关节误差在每个 RK4 子步更新。推进轨迹通常以 10 ms 积分，纯转向采用更小步长。</p>
    <p>按外力积分检查线动量，按相对于系统质心的力矩积分检查角动量，按电机与喷口做功检查动能。{len(data)} 次中的最大残差分别为 0.031 N·s、0.031 N·m·s 和 1.38 J 以内。84 米基准减半步长后，三种布局的等效耗剂差都低于 0.000005 kg。</p>
    <h3>几何检查和适用范围</h3>
    <p>双机主试验关闭接触响应，事后逐积分帧检查非相邻刚体、工作喷口与实体尾流锥。半角 5°，从喷口外 32 mm 延伸到 34 m。外壳另按每条回放 101 帧抽查，软管采用刚性近似。这些检查不覆盖相邻关节、任意帧间时刻和热损伤。</p>
    <p>双机主试验采用零重力、真空、固定质量，允许连续开度和瞬时阀响应。第 25 页另测质量变化。未模拟阀门延迟、燃烧动态、结构柔性、传感噪声和供电限制。持握与抛盾试验单独增加两件载荷。</p>
    <h3>本地文件和署名</h3>
    <p>双机飞行见 <b>index.html</b>，持握见 <b>equipment.html</b>，机动性见 <b>mobility.html</b>。脱离、停稳及跳跃在 <b>operations.html</b>。三机同步视频见 <b>comparison.mp4</b>。</p>
    <p class="small co"><a href="{c1[2]}">{c1[0]}</a>　{c1[1]}　/　<a href="{c2[2]}">{c2[0]}</a>　{c2[1]}<br>两份工作区素材均标注 <a href="https://creativecommons.org/licenses/by/4.0/">CC BY 4.0</a>，经分件、缩放和重新绑定。扎古预览使用减面网格。仿真用 MuJoCo，力分配用 HiGHS 和 Clarabel，回放用 Three.js 和 Tabler Icons。</p>
    """,
        "tight",
    )
    return document(pages, "空间与低重力机动")


def append_chapters(pages, forms, total):
    for key, title, body in forms:
        add(
            pages, f"{len(pages) + 1:02d}　{title}", body, "tight compact forms", anchor=key, total=total
        )


def document(pages, title):
    css = (BASE / "viewer" / "twin" / "report.css").read_text(encoding="utf-8")
    return (
        '<!doctype html><html lang="zh-CN"><head><meta charset="utf-8">'
        f'<meta name="viewport" content="width=device-width,initial-scale=1"><title>AMBAC · {title}</title>'
        "<style>" + css + "</style></head><body>" + "".join(pages) + "</body></html>"
    )


def publish(browser, content, stem, pdf_name, expected, multimedia):
    with tempfile.TemporaryDirectory(prefix="ambac-print-", dir=OUT) as tmp:
        dest = Path(tmp) / (stem + ".html")
        dest.write_text(content, encoding="utf-8")
        p = browser.new_page(viewport=dict(width=810, height=1152))
        p.emulate_media(media="print")
        p.goto(dest.as_uri())
        p.evaluate("document.fonts.ready.then(()=>0)")
        sizes = p.evaluate("""()=>Array.from(document.querySelectorAll("article"),a=>{
           const body=a.querySelector('.body'),foot=a.querySelector('footer');
           return [Math.floor(foot.getBoundingClientRect().top-body.getBoundingClientRect().bottom),
                  body.scrollWidth-body.clientWidth];
          })""")
        print(stem, "A4 page clearances", sizes, flush=True)
        if any(space < 8 or overflow > 2 for space, overflow in sizes) or len(sizes) != expected:
            raise ArithmeticError("Page overflow")
        if p.evaluate(
            """() => Array.from(document.querySelectorAll("a[href^='#']")).some(a=>!document.getElementById(a.hash.slice(1)))"""
        ):
            raise ValueError("Missing section anchor")
        file = Path(tmp) / pdf_name
        p.pdf(
            path=str(file), prefer_css_page_size=True, print_background=True, tagged=True, outline=True
        )
        p.close()
        dest.write_text(content.replace("</body>", multimedia + "</body>"), encoding="utf-8")
        dest.replace(OUT / dest.name)
        file.replace(OUT / file.name)


def build(cache, *, forms_only=False, earlier=False):
    with sync_playwright() as pw:
        b = pw.chromium.launch(channel="chrome", args=["--no-sandbox", "--enable-unsafe-swiftshader"])
        cache.mkdir(exist_ok=True, parents=True)
        forms = chapters(OUT, table, lineplot)
        multimedia = player()
        pages = []
        append_chapters(pages, forms, len(forms))
        short = document(pages, "铁球、吉翁号与食人魔的姿态控制")
        publish(b, short, "forms", "AMBAC-forms.pdf", len(forms), multimedia)
        measured = designs(OUT, table, lineplot)
        pages = []
        append_chapters(pages, measured, len(measured))
        publish(
            b,
            document(pages, "五机机设与转向复核"),
            "profiles",
            "AMBAC-profiles.pdf",
            len(measured),
            player(True),
        )
        if not forms_only:
            publish(b, report(stills(b, cache), forms), "report", "AMBAC-twin.pdf", PAGES, multimedia)
        if earlier:
            if __package__:
                from .twin_appendix import update
            else:
                from twin_appendix import update
            update(b, BASE, short)
        b.close()


if __name__ == "__main__":
    a = argparse.ArgumentParser(description=__doc__)
    a.add_argument("--cache", type=Path, help="Reuse captured frames during layout editing")
    a.add_argument("--forms-only", action="store_true", help="Only print the non-humanoid study")
    a.add_argument(
        "--include-previous",
        action="store_true",
        help="Include the same appendix in the earlier project reports",
    )
    opts = a.parse_args()
    with tempfile.TemporaryDirectory(prefix="ambac-report-") as d:
        build(opts.cache or Path(d), forms_only=opts.forms_only, earlier=opts.include_previous)
