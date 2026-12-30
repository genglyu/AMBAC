"""Show what changed inside a control interval, across start choices and on the host clock."""

import numpy as np

from scripts.conference.art.plot import (
    BLUE,
    GOLD,
    GRID,
    HAZE,
    INK,
    MIST,
    MUTED,
    NAMES,
    PALE,
    PALEGOLD,
    PETROL,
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


def slip():
    w = data("windows")
    g = Figure("slip", 503)
    g.title(5, 24, "a", "检查右前臂与机身", 335)
    g.title(386, 24, "b", "原带载任务 027", 445)
    g.title(946, 24, "c", "独立带载任务 122", 476)
    p, locate = g.plate("pause", 6, 61, 345, 309, group="investigations")
    r = fleet("observed-skipped")["summary"]["witness"]
    origin = np.asarray(p["root"])
    x, y = locate(origin + np.asarray(r["point"]) @ (p["basis"] - origin))
    for rr, c, stroke in [(20, WHITE, 6), (20, RED, 3.7)]:
        g.circle(x, y, rr, edge=c, lw=stroke)
    g.line(x + 20, y, 315, y, RED, 2.5)
    g.label(313, y - 19, "重叠", 20, RED, bold=True, align="right", halo=WHITE)
    g.label(179, 383, "85.190 s", 23, INK, align="center", bold=True)
    g.label(179, 427, "吉翁号缺左臂", 21, TEXT, align="center")
    g.label(179, 463, "右臂固定载荷 787.1 kg", 21, TEXT, align="center")
    for i, (batch, old, new) in enumerate(
        [("cargo", "anticipate", "interior"), ("loaded", "neighbours", "checked")]
    ):
        rows = {
            r["mode"]: r
            for r in w["results"]
            if r["batch"] == batch and r["coarse_us"] == 2500 and r["refined_us"] == 25
        }
        a = Axes(g, 452 + 551 * i, 117, 408, 315, (0, 40), (-10, 60))
        g.rect(a.l, a.Y(0), a.w, a.b - a.Y(0), "#fae6df")
        a.grid(
            [0, 10, 20, 30, 40],
            [-10, 0, 10, 20, 30, 40, 50, 60],
            xtitle="自 85.16 s 起经过的时间 / ms",
            ytitle="同一对盒的几何距离 / mm",
        )
        a.hline(0, TEXT, 1.8, ())
        for j, (key, col, dash) in enumerate([(old, RED, (9, 5)), (new, TEAL, ())]):
            r = rows[key]
            t = (np.asarray(r["t_s"]) - w["start_s"]) * 1000
            mm = np.asarray(r["engine_mm"])
            g.key(a.l + 4 + j * 196, 75, ["只查边界", "增加拍间检查"][j], col, dash=dash)
            a.plot(t, mm, col, 3.6, dash)
            for n in [0, -1]:
                g.marker(*a.point(t[n], mm[n]), col, 5.6, j, WHITE)
            k = int(np.argmin(mm))
            g.marker(*a.point(t[k], mm[k]), col, 5, j)
            g.label(
                a.X(23 if j == 0 else 31),
                a.Y(-5 if j == 0 else 33),
                f"{mm[k]:+.2f}".replace("-", "−"),
                21,
                col,
                bold=True,
                align="right" if j == 0 else "center",
                halo=WHITE,
            )
            if j == 1:
                g.line(a.X(34), a.Y(31), a.X(t[k]) - 4, a.Y(mm[k]) - 9, col, 1.3)
            else:
                g.line(a.X(23.5), a.Y(-5), a.X(t[k]) - 9, a.Y(mm[k]), col, 1.3)
    g.save()


def choices():
    g = Figure("choices", 588)
    g.title(5, 24, "a", "同一试探，选择不同的起点", 638)
    g.title(830, 24, "b", "离目标还有多远", 548)
    a = Axes(g, 901, 153, 508, 337, (0, 40), (0, 36))
    a.area(18, 40, MIST)
    a.grid(
        [0, 5, 10, 15, 20, 25, 30, 35, 40],
        [0, 5, 10, 15, 20, 25, 30, 35],
        xtitle="从试探开始的时间 / s",
        ytitle="姿态角差 / °",
    )
    a.vline(18, GOLD, 2, (7, 5))
    g.label(a.X(18) + 11, a.Y(33.5), "18 s", 21, GOLD, bold=True)
    g.label(112, 72, "铁球缺右臂", 20, MUTED, align="center")
    for i, (m, lab, col, dash) in enumerate(
        [("shared", "最近轴优先", BLUE, (9, 5)), ("learned", "按用时评分", TEAL, ())]
    ):
        z = fleet("observed-order-" + m)
        q = z["summary"]["measurements"]
        y = 109 + 243 * i
        end = q["cutoff_s"]
        g.rect(3, y, 153, 191, MIST if i == 0 else PALE)
        g.label(79, y + 35, lab, 22, col, bold=True, align="center")
        g.label(79, y + 79, f"{end:.2f} s", 24, INK, align="center", bold=True)
        g.label(79, y + 120, "关节正功", 19, MUTED, align="center")
        g.label(79, y + 153, f"{q['positive_work_J'] / 1000:.1f} kJ", 22, col, align="center")
        for j, t in enumerate((4, 10, 14.08)):
            x = 166 + 211 * j
            g.plate(f"order-{m}-{j}", x, y - 9, 206, 205, group="investigations")
            if not i:
                g.label(x + 103, 72, f"{t:.2f} s", 22, INK, bold=True, align="center")
            error = np.interp(t, z["t"], z["error"])
            text = f"{error:.2f}°" if error > 0.0001 else "< 0.0001°"
            g.label(x + 103, y + 212, text, 20, col, bold=True, align="center")
            g.marker(*a.point(t, error), col, 5.7, i, WHITE)
        g.key(945 + 219 * i, 85, lab, col, dash=dash, size=21)
        mask = np.asarray(z["t"]) < end
        dx, dy = [np.asarray(z[key])[mask] for key in ("t", "error")]
        a.plot(np.r_[dx, end], np.r_[dy, q["target_error_deg"]], col, 3.6, dash)
        g.marker(*a.point(end, 0), col, 6, i)
        g.line(a.X(end), a.Y(0.8), a.X(end + (0.9 if i else 0.75)), a.Y(2.1), col, 1.6)
        g.label(a.X(end + 0.55), a.Y(3.5), f"{end:.2f}", 20, col, bold=True, align="center", halo=WHITE)
    g.line(805, 61, 805, 566, GRID, 1.4)
    g.save()


def routes():
    from ambac.twin.control.adaptive.path import DIRECTIONS
    from scripts.conference import recovery_summary as rec

    d = rec.read_record("general")
    fine = next(
        v
        for v in d["results"]
        if v["case"] == 187 and v["step_us"] == 2500 and v["mode"] == "neighbours"
    )
    u = np.asarray(fine["request"]["goal"]["relative_rotvec_deg"]) / 30
    g = Figure("routes", 462)
    g.title(5, 23, "a", "食人魔机动舱 187，从五个方向借用路径", 663)
    g.title(723, 23, "b", "增加四个备选起点能找回多少解", 669)
    g.label(27, 79, "次序", 20, MUTED)
    g.label(116, 79, "模板轴与目标轴夹角", 20, MUTED)
    g.label(438, 79, "修正与推演结果", 20, MUTED)
    g.line(14, 107, 670, 107, GRID, 1.5)
    for i, z in enumerate(fine["lookups"]):
        deg = np.degrees(np.arccos(DIRECTIONS[z["direction"]] @ u))
        y = 142 + 50 * i
        if z.get("skipped") == "outside_grant":
            msg, col = "超出动作时限", GOLD
        elif z.get("skipped") == "shape_residual":
            msg, col = "残差过大", MUTED
        elif z["reviews"][-1]["outcome"] == "success":
            msg, col = "通过，采用", TEAL
        else:
            assert all("speed" in q["reason"] for q in z["reviews"])
            msg, col = "两种节奏都超速", RED
        g.label(50, y, i + 1, 21, INK, bold=True, align="center")
        g.rect(116, y - 12, deg * 3.65, 24, col)
        g.label(130 + deg * 3.65, y, f"{deg:.1f}°", 20, col, bold=True)
        g.label(438, y, msg, 21, col, bold=i == 4)
    g.label(22, 409, "最终驱动 70.80 s，另有 2 s 滑行。", 21, TEXT)
    g.key(739, 79, "按时通过", TEAL)
    g.key(928, 79, "原有超时解", BLUE)
    g.key(1140, 79, "新增超时解", GOLD)
    paired = {(q["case"], q["mode"]): q for q in d["results"] if q["step_us"] == 5000}
    for j, key in enumerate(["ball", "zeong", "oggo"]):
        sample = [q for (i, m), q in paired.items() if q["vehicle"] == key and m == "anticipate"]
        orig = sum(q["outcome"] == "success" for q in sample)
        count = sum(paired[q["case"], "neighbours"]["outcome"] == "success" for q in sample)
        timely = sum(q["within_18s"] for q in sample)
        assert timely == sum(paired[q["case"], "neighbours"]["within_18s"] for q in sample)
        y = 163 + j * 85
        g.label(878, y, NAMES[key], 21, INK, align="right")
        g.rect(893, y - 15, 384, 30, HAZE)
        start = 893
        for n, col in ((timely, TEAL), (orig - timely, BLUE), (count - orig, GOLD)):
            if n > 0:
                g.rect(start, y - 15, n * 4.8, 30, col)
                start += n * 4.8
        g.label(1295, y, f"{orig} → {count}", 22, INK, bold=True)
    g.label(1073, 408, "每台 80 项，浅灰表示仍无可验收解。", 21, TEXT, align="center")
    g.save()


def host():
    from scripts.conference import rollout_summary, servo_summary

    g = Figure("host", 517)
    g.title(4, 25, "a", "初次建议，78 对共同完成的任务", 657)
    g.title(728, 25, "b", "途中修正，3 604 次局部控制调用", 681)
    a = Axes(g, 94, 115, 568, 318, (0, 16), (0, 100))
    a.grid(
        range(0, 17, 2), range(0, 101, 20), xtitle="自最后一帧读数至形成建议 / s", ytitle="累计占比 / %"
    )
    c = Axes(g, 815, 115, 588, 318, (0, 70), (0, 100))
    c.area(40, 70, PALEGOLD)
    c.grid(
        range(0, 71, 10), range(0, 101, 20), xtitle="含推演的单次计算时间 / ms", ytitle="累计占比 / %"
    )
    c.vline(40, GOLD, 2, (6, 4))
    g.label(c.X(40) + 10, c.Y(39), "40 ms", 21, GOLD, bold=True)
    rows = rollout_summary.read_record("reuse")["results"]
    calls = servo_summary.read_record()["results"]
    ms = np.array([p["ns"] for z in calls for p in z["paired"]]) * 1e-6
    for i, (mode, label, choice, col, dash) in enumerate(
        [
            ("checked", "逐次重算", "全部梯度", BLUE, (8, 5)),
            ("shared", "本次复用", "仅近邻梯度", TEAL, ()),
        ]
    ):
        v = [
            u["frame_to_advice_ms"] / 1000
            for u in rows
            if u["step_us"] == 5000 and u["mode"] == mode and u["outcome"] == "success"
        ]
        assert len(v) == 78 and len(ms) == 3604
        g.key(165 + 212 * i, 74, label, col, dash=dash)
        g.key(890 + 226 * i, 74, choice, col, dash=dash)
        for chart, values in [(a, v), (c, ms[:, i])]:
            # Right-continuous empirical CDF, including the final plateau.
            t = np.repeat(np.sort(values), 2)
            y = np.repeat(np.arange(len(values) + 1) * 100 / len(values), 2)
            chart.plot(np.r_[0, t, chart.xlim[1]], y, col, 3.4, dash=dash)
        g.label(a.X(9), a.Y(40 - i * 14), f"中位 {np.median(v):.3f} s", 21, col, bold=True, halo=WHITE)
        late = np.count_nonzero(ms[:, i] > 40)
        g.label(c.X(42), c.Y(71 - i * 14), f"超期 {late} 次", 21, col, bold=True, halo=WHITE)
    g.save()


def deadlines():
    from scripts.conference.selection import HZ, ORDER, table

    t = table(data("selection"))
    shortest = t[:, :, 3]
    g = Figure("deadlines", 535)
    g.title(6, 24, "a", "时限改变时，能通过多少个任务", 685)
    g.title(824, 24, "b", "限时 4 s，每台机体各 26 个方向", 608)
    a = Axes(g, 91, 116, 655, 342, (0, 18), (0, 130))
    a.grid(
        [0, 2, 4, 6, 8, 10, 12, 14, 16, 18],
        [0, 20, 40, 60, 80, 100, 120, 130],
        xtitle="最晚关断时间 / s",
        ytitle="按时完成的任务数",
    )
    a.vline(4, GOLD, 1.8, (4, 4))
    colors = [TEAL, BLUE, INK]
    for j, (series, txt, col, dash) in enumerate(
        zip(
            [t[:, :, 0], t[:, :, 1], shortest],
            ["纯肢体", "仅喷口", "允许联合"],
            colors,
            [(9, 5), (3, 5), ()],
            strict=True,
        )
    ):
        g.key(123 + 198 * j, 72, txt, col, dash=dash)
        times, c = np.unique(series[series <= 18 * HZ], return_counts=True)
        x = np.r_[0, np.repeat(times / HZ, 2), 18]
        y = np.repeat(np.r_[0, np.cumsum(c)], 2)
        a.plot(x, y, col, 3.8 if j == 2 else 3.4, dash)
        g.marker(*a.point(4, (series <= 4 * HZ).sum()), col, 6.4, j, WHITE)
    g.label(a.X(4) + 11, a.Y(12), "4 s", 20, GOLD, bold=True)
    g.label(
        a.X(11.1),
        a.Y(30),
        f"允许联合时，{shortest.max() / HZ:.2f} s 可覆盖全部任务",
        20,
        INK,
        bold=True,
        align="center",
    )
    g.line(783, 45, 783, 501, GRID, 1.5)
    loc = [1018, 1117, 1210, 1301, 1398]
    for x, lab in zip(loc, ["肢体", "喷口", "同时用", "允许联合", "最慢"], strict=True):
        g.label(x, 87, lab, 20, MUTED, align="center")
    g.line(823, 114, 1437, 114, TEXT, 1.5)
    g.rect(1255, 116, 92, 253, PALE)
    for i, k in enumerate(ORDER):
        y = 140 + 51 * i
        g.label(827, y, NAMES[k], 21, INK)
        u = shortest[i]
        for j, v in enumerate([*(t[i] <= 4 * HZ).sum(0), f"{u.max() / HZ:.2f}"]):
            g.label(
                loc[j],
                y,
                f"{v}/26" if j < 4 else f"{v} s",
                20,
                INK if j != 3 else PETROL,
                bold=j == 3,
                align="center",
            )
    g.line(823, 371, 1437, 371, TEXT, 1.5)
    g.label(827, 401, "五机合计", 21, INK, bold=True)
    for j, v in enumerate([*(t <= 4 * HZ).sum((0, 1)), f"{np.max(shortest) / HZ:.2f}"]):
        g.label(
            loc[j],
            401,
            f"{v}/130" if j < 4 else f"{v} s",
            19,
            PETROL if j == 3 else INK,
            bold=True,
            align="center",
        )
    g.label(825, 459, "末列取允许联合后，26 个方向中最长的动作时间。", 20, TEXT)
    g.label(825, 495, "等于时限也计入。各方向均另验 2 s 无驱动滑行。", 20, MUTED)
    g.save()


def rankers():
    """Do not align the same outcome-sorted rectangles as if they were matched tasks."""
    r = data("deadline_test")["studies"]["timing"]
    g = Figure("rankers", 486)
    g.title(4, 24, "a", "三种顺序各执行 600 个任务", 720)
    g.title(805, 24, "b", "同一任务改用按时评分后", 620)
    labels = ("最近轴", "平均用时", "按时评分")
    g.key(146, 76, "18 s 内", TEAL, dash=())
    g.key(306, 76, "超时完成", BLUE, dash=())
    g.key(483, 76, "失败或未知", MUTED, dash=())
    for j, mode in enumerate(("shared", "learned", "due")):
        z = r["methods"][mode]
        y = 138 + 88 * j
        g.label(4, y, labels[j], 22, INK, bold=True)
        x = 139
        for v, c, b in (
            (z["timely"], TEAL, WHITE),
            (z["passed"] - z["timely"], BLUE, WHITE),
            (600 - z["passed"], HAZE, INK),
        ):
            g.rect(x, y - 25, v, 50, c)
            g.label(x + v / 2, y, str(v), 22, b, align="center", bold=True)
            x += v
    g.label(5, 397, "三种顺序都能通过的 506 项中，按时评分先试成功", 20, TEXT)
    g.label(5, 438, "436 项，最近轴优先为 395 项。这里只统计 5 ms 组。", 20, TEXT)
    g.line(775, 59, 775, 460, GRID, 1.5)
    g.label(805, 77, "与最近轴优先逐项配对，正值表示新增按时解", 20, MUTED)
    a = Axes(g, 837, 179, 559, 157, (-25, 25), (0, 2))
    a.grid(list(range(-20, 21, 10)), [], xtitle="按时任务数的变化 / 项")
    g.label(818, 138, "新增 23 项，失去 5 项", 22, INK, bold=True)
    a.vline(0, TEXT, 2.2)
    f = r["comparison"]["effects"]["timely"]
    for y, v, c, sign in [(1.52, f["gained"], TEAL, 1), (0.53, f["lost"], RUST, -1)]:
        x = a.X(0)
        g.rect(min(x, a.X(v * sign)), a.Y(y) - 19, abs(x - a.X(v * sign)), 38, c)
        g.label(
            a.X(sign * v / 2),
            a.Y(y),
            ("+" if sign > 0 else "−") + str(v),
            21,
            WHITE,
            align="center",
            bold=True,
        )
    g.label(810, 448, "净增 18 / 600 项，变化全部来自铁球。", 21, PETROL, bold=True)
    g.save()
