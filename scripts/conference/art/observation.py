"""Sensor traces, learned proposals and independent collision evidence."""

import numpy as np

from scripts.conference.art.plot import (
    BLUE,
    COL,
    GOLD,
    GRID,
    INK,
    MIST,
    MUTED,
    PALE,
    PALEGOLD,
    RED,
    RUST,
    TEAL,
    TEXT,
    WHITE,
    Axes,
    Figure,
    data,
    fleet,
)


def transplant():
    rows = data("transfer")["results"]
    g = Figure("transplant", 508, COL)
    g.label(12, 23, "同一组 135 个目标", 23, INK, bold=True)
    g.key(12, 70, "通过", TEAL, 0)
    g.key(136, 70, "未达终点", GOLD, 1)
    g.key(314, 70, "前向拒绝", RED, 2)
    g.key(511, 70, "规划无解", MUTED, 3)
    for j, (key, title) in enumerate(
        [
            ("legacy", "原构型"),
            ("ports", "只换喷口"),
            ("replay", "再换轴心和惯量"),
            ("ordinary", "普通重解"),
            ("resolved", "带近接触约束"),
        ]
    ):
        y = 116 + 66 * j
        items = [r for r in rows if r["method"] == key]
        ok = sum(r["ok"] for r in items)
        miss = sum(r["reason"].startswith("Terminal") for r in items)
        fail = sum(r["reason"].startswith("forward") for r in items)
        g.label(12, y, title, 20, TEXT)
        x = 174
        for n, col in zip(
            (ok, miss, fail, 135 - ok - miss - fail), (TEAL, GOLD, RED, MUTED), strict=True
        ):
            if not n:
                continue
            g.rect(x, y - 18, n * 3.22 - 1, 36, col)
            g.label(x + n * 1.61, y, n, 21, WHITE, bold=True, align="center")
            x += n * 3.22
        if key == "replay":
            g.label(663, y, "0", 22, RED, bold=True, align="right")
        else:
            g.label(663, y, ok, 21, TEAL, bold=True, align="right")
    g.line(14, 422, 676, 422, GRID, 1.5)
    g.label(12, 451, "重放时沿用关节参考，每拍按新模型重算力矩。", 19, MUTED)
    g.label(12, 485, "普通重解失败的 21 个中，20 个来自吉翁号。", 19, MUTED)
    g.save()


def survey():
    z = fleet("observed-refit")
    ref = z["evidence"]
    x = np.arange(6)
    jump = 1000 * np.array(ref["jump"])
    angle = 1000 * np.rad2deg(ref["q"])
    g = Figure("survey", 522)
    g.title(4, 24, "a", "换力矩时的加速度差", 452)
    g.title(483, 24, "b", "两肘的空间观测", 444)
    g.title(963, 24, "c", "取回并修正路径", 475)
    for j, (s, c) in enumerate(zip(("前", "左", "上"), (TEAL, BLUE, RUST), strict=True)):
        g.key(97 + j * 107, 75, s, c, 1)
    a = Axes(g, 90, 113, 349, 282, (0.5, 6.5), (-15, 15))
    a.area(5.5, 6.5, PALEGOLD)
    a.grid(
        x + 1,
        [-15, -10, -5, 0, 5, 10, 15],
        xtitle="试探拍次",
        ytitle="加速度差 / mm·s⁻²",
        vertical=False,
    )
    for j, col in enumerate((TEAL, BLUE, RUST)):
        for k, y in enumerate(jump[:, j]):
            g.rect(a.X(k + 1) + 13 * (j - 1) - 5, min(a.Y(0), a.Y(y)), 10, abs(a.Y(0) - a.Y(y)), col)
    a.hline(0, INK, 1.5, ())
    g.key(570, 75, "左肘", TEAL, 0, dash=())
    g.key(730, 75, "右肘", BLUE, 1, dash=(8, 5))
    b = Axes(g, 562, 113, 348, 282, (0, 240), (-1, 60))
    b.area(200, 240, PALEGOLD)
    b.grid(range(0, 241, 40), range(0, 61, 10), xtitle="试探时间 / ms", ytitle="关节角 / 10⁻³ °")
    for col, j, dash in [(TEAL, 2, ()), (BLUE, 5, (8, 5))]:
        t = 1000 * np.array(ref["t"])
        b.plot(t, angle[:, j], col, 3, dash)
        for tt, u in zip(t, angle[:, j], strict=True):
            g.circle(*b.point(tt, u), 2.4, col)
    for i, u in enumerate(("前五次跳变与 41 帧位置用于估计", "末次跳变与随后 8 帧位置留作复核")):
        x = 65 + 460 * i
        g.rect(x, 481, 22, 17, PALEGOLD if i else WHITE, GRID)
        g.label(x + 34, 489, u, 19, TEXT)
    g.plate("refit-0", 958, 54, 232, 220, group="responses")
    g.label(1196, 103, "铁球 · 左前臂", 21, TEXT, bold=True)
    g.label(1196, 151, "隐藏损失  10.00%", 21, MUTED)
    est = z["summary"]["estimate"]["loss_fraction"] * 100
    g.label(1196, 193, f"估计损失  {est:.2f}%", 22, TEAL, bold=True)
    g.line(974, 279, 1435, 279, GRID, 1.5)
    for _i, (label, x) in enumerate((("轮次", 1012), ("预测角差 / °", 1154), ("间距缺口 / mm", 1346))):
        g.label(x, 306, label, 19, MUTED, align="center")
    for j, s in enumerate(z["summary"]["shape"]):
        y = 350 + j * 43
        g.rect(973, y - 20, 460, 40, MIST if j % 2 == 0 else WHITE)
        g.label(1012, y, j, 21, TEXT, align="center")
        g.label(
            1214, y, f"{s['error_deg']:.5f}", 21, TEAL if j == 3 else INK, align="right", bold=j == 3
        )
        mm = s["gap_deficit_m"] * 1000
        g.label(1399, y, f"{mm:.2f}", 21, RED if mm > 1 else INK, align="right", bold=mm > 1)
    g.save()


def intersection():
    g = Figure("intersection", 525)
    g.title(5, 22, "a", "终端修正把前臂带向机身", 572)
    g.title(784, 22, "b", "两次合格读数之间的重叠", 566)
    g.plate("unsafe-1", 0, 45, 188, 198, group="responses")
    g.plate("between-0", 760, 39, 189, 210, group="responses")
    g.label(96, 270, "铁球", 21, INK, bold=True, align="center")
    g.label(855, 270, "吉翁号", 21, INK, bold=True, align="center")
    for x, txt in ((96, ("左前臂", "与机身")), (855, ("右前臂", "与机身"))):
        for j, line in enumerate(txt):
            g.label(x, 311 + 31 * j, line, 20, MUTED, align="center")
    a = Axes(g, 259, 113, 444, 310, (4.0, 5.4), (-14, 36))
    g.rect(a.l, a.Y(0), a.w, a.b - a.Y(0), "#fbebe7")
    a.grid(
        [4.0, 4.2, 4.4, 4.6, 4.8, 5.0, 5.2, 5.4],
        [-10, 0, 10, 20, 30],
        xtitle="从试探开始的时间 / s",
        ytitle="最近间距 / mm",
        fmtx=lambda v: f"{v:.1f}",
    )
    for _i, (key, txt, x, col, dash) in enumerate(
        [
            ("refit", "加位移拟合", 488, BLUE, (9, 4)),
            ("guard", "避碰", 358, TEAL, ()),
            ("unsafe", "无避碰", 205, RED, (4, 3)),
        ]
    ):
        z = fleet("observed-" + key)
        g.key(x, 72, txt, col, dash=dash)
        a.plot(z["t"], z["clearance"], col, 3.5, dash)
    a.hline(0, INK, 1.4, ())
    a.vline(4.52, TEXT, 1.8, (4, 5))
    g.label(a.X(4.53) + 5, a.Y(32), "开始微调", 18, MUTED)
    g.label(96, 394, "−10.48 mm", 22, RED, bold=True, align="center")
    b = Axes(g, 1022, 113, 392, 310, (0, 15), (-4, 14))
    g.rect(b.l, b.Y(0), b.w, b.b - b.Y(0), "#fbebe7")
    b.grid(
        [0, 2.5, 5, 7.5, 10, 12.5, 15],
        [-4, 0, 4, 8, 12],
        xtitle="相对 4.760 s 的时间 / ms",
        ytitle="分离轴间距 / mm",
        fmtx=lambda v: f"{v:g}",
    )
    b.hline(0, INK, 1.5, ())
    z = data("interval")["results"]
    g.key(971, 72, "5 ms", BLUE, 1, fill=WHITE)
    g.key(1108, 72, "2.5 ms", RUST, 2)
    g.key(1260, 72, "25 μs", INK, dash=())
    fine = z[2]
    time = 1000 * (np.array(fine["t_s"]) - 4.76)
    b.plot(time, fine["sat_mm"], INK, 3)
    for i, j in [(1, 0), (2, 3)]:
        for t, v in zip(z[j]["t_s"], z[j]["sat_mm"], strict=True):
            if v > 14 or t > 4.775:
                continue
            g.marker(
                *b.point((t - 4.76) * 1000, v),
                BLUE if i == 1 else RUST,
                8.5 if i == 1 else 5,
                i,
                WHITE if i == 1 else None,
            )
    g.label(856, 394, "−2.82 mm", 22, RED, bold=True, align="center")
    g.label(715, 506, "粉色区为碰撞盒重叠，间距越小表示重叠越深。", 19, MUTED, align="center")
    g.save()


def delegates():
    g = Figure("delegates", 512)
    g.title(5, 21, "a", "从未知身体到一次动作", 597)
    g.label(1424, 21, "蓝色为传感器读数，虚线为推演，实线为执行与复核", 20, MUTED, align="right")
    stages = [
        (8, 264, "任务与授权", "目标姿态、时限", "关节表与力矩上限"),
        (306, 265, "先观察再试探", "六拍低幅动作", "加速度差与光学位姿"),
        (606, 258, "构造候选", "更新质量和惯量", "取回、修正或生成"),
        (900, 226, "独立推演", "检查全程约束", "给出一项建议"),
        (1164, 267, "独立验收", "撤力后滑行两秒", "检查停稳与碰撞"),
    ]
    for i, (x, w, label, a, b) in enumerate(stages):
        g.rect(
            x,
            68,
            w,
            134,
            PALE if i == 4 else MIST,
            TEAL if i == 4 else GRID,
            1.4,
            dash=(6, 4) if i == 3 else (),
        )
        g.label(x + 17, 98, label, 23, TEAL if i == 4 else INK, bold=True)
        for j, s in enumerate((a, b)):
            g.label(x + 17, 143 + j * 31, s, 19, BLUE if i == 1 else TEXT)
        if i < 3:
            g.arrow(
                x + w + 2,
                136,
                stages[i + 1][0] - 4,
                136,
                BLUE if i == 1 else TEAL,
                2.8,
                11,
                (6, 4) if i == 2 else (),
            )
    g.label(10, 280, "闭环跟踪", 22, INK, bold=True)
    g.label(10, 319, "每 40 ms 更新一次", 20, TEXT)
    g.label(10, 358, "每拍仅允许一次写入", 20, TEXT)
    names = [
        ("状态估计", "对齐并校正预测"),
        ("局部技能", "按反馈计算力矩"),
        ("执行平台", "复核授权与限幅"),
        ("仿真机体", "积分并采样"),
    ]
    for j, (label, txt) in enumerate(names):
        x, w = stages[j + 1][:2]
        g.rect(x, 263, w, 111, WHITE, BLUE if j == 0 else TEAL, 2.4)
        g.label(x + 17, 294, label, 22, BLUE if j == 0 else TEAL, bold=True)
        g.label(x + 17, 341, txt, 20, TEXT)
        if j < 3:
            g.arrow(x + w + 2, 319, stages[j + 2][0] - 4, 319, TEAL, 2.8, 11)
    g.arrow(426, 203, 426, 261, BLUE)
    g.path([(1014, 203), (1014, 231), (734, 231)], MUTED, 2.4, (6, 4))
    g.arrow(734, 231, 734, 261, MUTED, 2.4, 11, (6, 4))
    g.arrow(1306, 261, 1306, 204, TEAL, 2.8)
    g.path([(1287, 375), (1287, 427), (428, 427)], BLUE, 2.5)
    g.arrow(428, 427, 428, 376, BLUE, 2.5)
    g.label(869, 404, "本拍结束后的新观测", 20, BLUE, align="center")
    g.line(10, 454, 1430, 454, GRID, 1.5)
    g.label(11, 485, "结果", 21, INK, bold=True)
    for x, t, c in [
        (135, "通过  /  满足全程与停稳条件", TEAL),
        (580, "失败  /  轨迹违反条件", RED),
        (987, "未知  /  无合格候选或证据不足", MUTED),
    ]:
        g.label(x, 486, t, 21, c, bold=True)
    g.save()


def objects():
    g = Figure("objects", 529)
    g.title(5, 22, "a", "缺左臂时的单点推拉", 396)
    g.title(401, 22, "b", "物体初始距离同为 3 m", 502)
    g.title(949, 22, "c", "运动中改判为有阻尼", 487)
    g.plate("tow", 0, 58, 291, 346, group="responses")
    g.label(12, 410, "球形物体", 20, MUTED)
    g.label(12, 451, "6,314 kg", 28, INK, bold=True)
    g.label(12, 498, "载荷质量对控制器隐藏", 20, TEXT)
    for j, (_tag, txt, sub, col) in enumerate(
        [("tow", "绳索", "只传拉力", TEAL), ("push", "推杆", "只传压力", RUST)]
    ):
        x, y = 228, 111 + j * 179
        g.label(x, y, txt, 22, col, bold=True)
        g.label(x, y + 38, sub, 19, TEXT)
        g.circle(x + 12, y + 92, 14, PALEGOLD, col, 2)
        g.rect(x + 101, y + 80, 21, 24, col)
        g.line(x + 26, y + 92, x + 100, y + 92, col, 2.5 if j == 0 else 7)
        g.arrow(x + (12 if j == 0 else 45), y + 120, x + (54 if j == 0 else 1), y + 120, col, 2, 9)
        g.arrow(x + (110 if j == 0 else 78), y + 120, x + (68 if j == 0 else 122), y + 120, col, 2, 9)
    a = Axes(g, 510, 120, 363, 334, (0, 1.42), (2.72, 3.28))
    a.grid(
        [0, 0.2, 0.4, 0.6, 0.8, 1, 1.2, 1.4],
        [2.8, 2.9, 3.0, 3.1, 3.2],
        xtitle="时间 / s",
        ytitle="接触点到球心的距离 / m",
        fmty=lambda v: f"{v:.1f}",
    )
    for tag, c, name, x, dash in [("tow", TEAL, "拖拽", 520, ()), ("push", RUST, "推触", 693, (9, 5))]:
        z = fleet("response-" + tag)
        g.key(x, 75, name, c, dash=dash)
        a.plot(z["t"], z["distance"], c, 4, dash)
    a.vline(0.28, MUTED)
    g.label(a.X(0.28) + 10, a.Y(3.255), "开始跟踪", 18, MUTED)
    g.label(a.X(0.28) + 10, a.Y(2.75), "被动交接结束", 18, MUTED)
    z = fleet("response-weak-damping")
    b = Axes(g, 1042, 120, 360, 334, (0, 2.14), (0.85, 1.27))
    b.area(0.8, 0.96, PALEGOLD)
    b.area(1.88, 2.12, PALE)
    b.grid(
        [0, 0.4, 0.8, 1.2, 1.6, 2.0],
        [0.9, 1, 1.1, 1.2],
        xtitle="时间 / s",
        ytitle="拖绳拉力 / kN",
        fmty=lambda v: f"{v:.1f}",
    )
    b.hline(z["request"]["goal"]["force_N"] / 1000, MUTED, 2, (6, 5))
    g.key(1030, 75, "实测拉力", BLUE, dash=())
    g.key(1210, 75, "目标", MUTED, dash=(6, 5))
    b.plot(z["t"], np.array(z["force"]) / 1000, BLUE, 4)
    b.vline(0.96, GOLD, 1.9)
    g.label(b.X(1.04), b.Y(0.94), "0.96 s", 21, GOLD, bold=True)
    g.label(b.X(1.04), b.Y(0.897), "更换分配策略", 19, TEXT)
    g.save()


def learner():
    from scripts.conference.media import ROOT, read

    z = read(ROOT / "models/ambac-adviser/evaluation.json")["replication"]
    paired = z["paired"]["generate"]
    g = Figure("learner", 504)
    g.title(5, 24, "a", "生成器与六选一的配对差异", 661)
    g.title(746, 24, "b", "同一生成器在不同负载下的表现", 674)
    g.label(8, 69, "998 对任务  ·  线段为配对重采样的 95% 区间", 20, MUTED)
    g.label(748, 69, "各项相对六选一的变化 / %", 20, MUTED)
    a = Axes(g, 178, 113, 483, 298, (-11, 7), (-0.6, 4.6))
    a.grid([-10, -8, -6, -4, -2, 0, 2, 4, 6], [], xtitle="相对变化 / %")
    a.vline(0, INK, 2.4, ())
    for j, txt in enumerate(["综合代价", "关节正功", "峰值负荷率", "累计行程", "驱动时长"]):
        x = 100 * paired["fraction"][j]
        l, h = np.array(paired["interval"])[:, j] * 100
        c = TEAL if h < 0 else RUST if l > 0 else MUTED
        y = a.Y(4 - j)
        g.label(13, y, txt, 21, TEXT)
        g.line(a.X(l), y, a.X(h), y, c, 4.0)
        for u in (l, h):
            g.line(a.X(u), y - 7, a.X(u), y + 7, c, 2.6)
        g.marker(a.X(x), y, c, 6)
        g.label(
            a.X(h) + 14 if j in (1, 3) else a.X(l) - 14,
            y,
            f"{x:+.2f}",
            20,
            c,
            bold=True,
            align="left" if j in (1, 3) else "right",
            halo=WHITE,
        )
    for j, title in enumerate(["工况", "对数", "正功", "峰值负荷率", "行程"]):
        g.label(
            [747, 954, 1084, 1241, 1399][j],
            128,
            title,
            20,
            TEXT,
            align="left" if j == 0 else "right",
            bold=True,
        )
    for i, (key, txt) in enumerate(
        zip(
            ("limb", "partial", "rigid", "push", "cable"),
            ("肢体变化", "局部减重", "固定重物", "推触", "拖拽"),
            strict=True,
        )
    ):
        y = 183 + i * 57
        item = paired["by_family"][key]
        g.rect(743, y - 26, 678, 52, PALEGOLD if key == "rigid" else MIST if i % 2 == 0 else WHITE)
        g.label(750, y, txt, 21, TEXT, bold=key == "rigid")
        g.label(954, y, item["pairs"], 20, MUTED, align="right")
        base, gen = np.array(item["means"])
        for x, q in zip((1084, 1241, 1399), 100 * (gen[1:4] / base[1:4] - 1), strict=True):
            g.label(x, y, f"{q:+.2f}", 22, TEAL if q < 0 else RUST, bold=key == "rigid", align="right")
    g.label(748, 472, "峰值负荷率上升最多的是固定重物组。", 20, TEXT)
    g.save()


def anticipation(record=None):
    from scripts.conference.optical_summary import read_record

    if record is None:
        record = read_record("fresh")
    methods = [
        ("practice", "末端", RUST, (12, 4)),
        ("angle", "提前", BLUE, (5, 4)),
        ("anticipate", "提前并复估", TEAL, ()),
    ]
    samples = {}
    for method, *_ in methods:
        rows = [r for r in record["results"] if r["mode"] == method and r["outcome"] == "success"]
        common = {r["case"] for r in rows if r["step_us"] == 5000}
        samples[method] = {
            r["case"]: r["at_trim_deg"] for r in rows if r["case"] in common and r["step_us"] == 2500
        }
    paired = set.intersection(*[set(q) for q in samples.values()])
    if len(paired) != 138:
        raise ValueError("Changed common subset")
    g = Figure("anticipation", 531)
    g.title(5, 23, "a", "左臂缺失的铁球", 347)
    g.title(387, 23, "b", "提前调整余下路径", 440)
    g.title(895, 23, "c", "进入末端修正前的角差", 530)
    g.plate("forearm-0", 0, 50, 341, 290, group="responses")
    for y, s, col in [
        (355, "5.64 s   第一次提前修正", TEAL),
        (399, "10.44 s   主路径结束", TEXT),
        (444, "12.72 s   撤去驱动力矩", TEXT),
    ]:
        g.label(15, y, s, 21, col, bold=y == 355)
    g.line(358, 54, 358, 470, GRID, 1.5)
    a = Axes(g, 462, 119, 377, 321, (10.38, 11.15), (-40, 30))
    g.rect(a.l, a.Y(0), a.w, a.b - a.Y(0), "#fbebe7")
    a.grid(
        [10.4, 10.6, 10.8, 11.0],
        [-40, -30, -20, -10, 0, 10, 20, 30],
        xtitle="从试探开始的时间 / s",
        ytitle="最近间距 / mm",
        fmtx=lambda v: f"{v:.1f}",
    )
    for x, key, label, col, dash in [
        (403, "forearm", "只在末端调整", RUST, (11, 4)),
        (632, "ahead", "提前并复估", TEAL, ()),
    ]:
        z = fleet("observed-" + key)
        g.key(x, 73, label, col, dash=dash)
        a.plot(z["t"], z["clearance"], col, 3.8, dash)
    a.hline(0, INK, 1.3, ())
    a.vline(10.44, MUTED, 1.7, (6, 4))
    g.label(a.X(10.805), a.Y(-17), "−35.79 mm", 21, RED, bold=True, halo="#fbebe7")
    b = Axes(g, 980, 119, 426, 321, (-5, -1), (0, 100))
    b.grid(
        range(-5, 0),
        range(0, 101, 20),
        xtitle="角差 / °",
        ytitle="累计比例 / %",
        fmtx=lambda v: "10⁻" + "⁰¹²³⁴⁵"[-v],
    )
    for x, (key, label, col, dash) in zip([954, 1093, 1224], methods, strict=True):
        g.key(x, 73, label, col, dash=dash)
        u = np.log10(sorted(samples[key][i] for i in paired))
        t = np.arange(len(u) + 1) * 100 / len(u)
        b.plot(np.r_[-5, np.repeat(u, 2), -1], np.repeat(t, 2), col, 3.4, dash)
        g.marker(
            *b.point(np.log10(np.median([samples[key][i] for i in paired])), 50), col, 5.5, 0, WHITE
        )
    g.label(16, 504, "右图空心圆标出中位数", 19, MUTED)
    g.save()
