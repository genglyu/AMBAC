"""Matched-clock actuation budgets, measured rotation and rigid-body bounds."""

import numpy as np

from scripts.conference.art.plot import (
    BLUE,
    GRID,
    HAZE,
    INK,
    MIST,
    MUTED,
    NAMES,
    PALE,
    PETROL,
    RIGS,
    RUST,
    TEAL,
    TEXT,
    VIOLET,
    WHITE,
    Figure,
    data,
    table,
)
from scripts.conference.media import OUT, read

COLOURS = TEAL, BLUE, RUST


def clip(key):
    return read(OUT / "replay" / f"fuel-{key}.json")


def wheels():
    f = Figure("wheels", 572)
    f.label(5, 23, "第 08 号方向  ·  沿目标轴累计的 30° 转角", 23, INK, bold=True)
    for x, col, label in zip(
        (747, 950, 1157), COLOURS, ("肢体", "反作用轮", "喷口产生的角动量"), strict=True
    ):
        f.rect(x, 13, 17, 17, col)
        f.label(x + 29, 21, label, 21, col, bold=True)
    values = data("fuel")["rated"]["example"]
    for j, k in enumerate(RIGS):
        panel = 287 * j
        x = panel + 144
        left = panel + 20
        w = 248
        if j:
            f.line(panel, 56, panel, 561, GRID, 1.2)
        f.label(x, 74, NAMES[k], 23, INK, bold=True, align="center")
        meta, _ = f.plate(f"cycle-{k}-5", panel + 17, 89, 254, 215, group="learning")
        f.label(x, 315, f"关节偏移最大时刻   {meta['spec']['time']:.2f} s", 18.5, MUTED, align="center")
        r = clip(k)
        for i, role in enumerate(["locked", "active"]):
            top = 346 + i * 56
            centre = "锁定" if not i else "协同"
            u = left + 56
            angles = r[role]["progress_deg"][-1]
            f.label(left, top + 18, centre, 19, TEXT)
            for angle, col in zip(angles, COLOURS, strict=True):
                if angle < 1e-5:
                    continue
                d = (w - 56) * angle / 30
                f.rect(u, top, d, 37, col)
                if d > 51:
                    f.label(u + d / 2, top + 18, f"{angle:.1f}°", 18, WHITE, bold=True, align="center")
                u += d
        f.line(left, 457, left + w, 457, GRID, 1)
        a = values[k]
        for n, (caption, before, after, units) in enumerate(
            [
                ("冲量", a["baseline_Ns"] / 1000, a["selected_Ns"] / 1000, "kN·s"),
                ("正功", a["base_work_kJ"], a["selected_work_kJ"], "kJ"),
            ]
        ):
            y = 482 + n * 48
            f.label(panel + 12, y, caption, 18, MUTED)
            fmt = ".2f" if not n else ".1f"
            f.label(panel + 118, y, format(before, fmt), 18.5, TEXT, align="right")
            f.arrow(panel + 127, y, panel + 148, y, MUTED, 1.5, 8)
            f.label(panel + 221, y, format(after, fmt), 18.5, PETROL, align="right", bold=True)
            f.label(panel + 234, y, units, 17, MUTED)
    f.save()


def axis(f, left, top, width, height, minimum, maximum, ticks):
    def x(t):
        return left + width * t / 20

    def y(value):
        return top + (maximum - value) * height / (maximum - minimum)

    f.rect(x(18), top, x(20) - x(18), height, HAZE)
    for t in ticks:
        f.label(left - 13, y(t), f"{t:g}", 18, MUTED, align="right")
        f.line(x(0), y(t), x(20), y(t), GRID, 1.2)
    for t in [0, 3, 6, 9, 12, 15, 18, 20]:
        f.line(x(t), y(minimum), x(t), y(minimum) + 5, MUTED, 1.3)
        f.label(x(t), y(minimum) + 20, str(t), 18, MUTED, align="center")
    f.line(x(18), top, x(18), top + height, MUTED, 1.5, (5, 5))
    return x, y


def profile():
    f = Figure("profile", 729)
    f.title(5, 23, "(a)", "吉翁号  ·  关节复位，轮系归零，滑行两秒")
    vals = clip("zeong")
    z = vals["active"]
    for i, t in enumerate([0, 4.5, 9, 13.5, 18]):
        cx = 146 + 286 * i
        f.plate(f"cycle-zeong-{i}", cx - 137, 40, 274, 248, group="learning")
        label = "初态" if t == 0 else "18 s  关断" if i == 4 else f"{t:g} s"
        f.label(cx, 292, label, 20, TEAL if i == 4 else TEXT, bold=i == 4, align="center")
    f.line(5, 322, 1434, 322, GRID, 1.3)
    f.title(5, 355, "(b)", "累计分量（°）")
    f.title(497, 355, "(c)", "三轴轮速占比（%）")
    f.title(978, 355, "(d)", "喷口总冲量（kN·s）")
    x, y = axis(f, 53, 443, 399, 221, -1, 13, [0, 3, 6, 9, 12])
    for j, (col, label) in enumerate(zip(COLOURS, ("肢体", "轮系", "角动量"), strict=True)):
        dash = [(), (11, 5), (3, 4)][j]
        f.key(14 + 142 * j, 402, label, col, dash=dash)
        f.path(
            zip(x(np.asarray(z["t"])), y(np.asarray(z["progress_deg"])[:, j]), strict=True), col, 3, dash
        )
    x, y = axis(f, 553, 443, 392, 221, -100, 100, [-100, -50, 0, 50, 100])
    f.line(x(0), y(0), x(20), y(0), MUTED, 1.3)
    for j, (col, label) in enumerate(zip((BLUE, VIOLET, TEAL), ("x 轴", "y 轴", "z 轴"), strict=True)):
        dash = [(), (11, 5), (3, 4)][j]
        f.key(507 + 141 * j, 402, label, col, dash=dash)
        f.path(
            zip(x(np.asarray(z["t"])), y(np.asarray(z["wheel_pct"])[:, j]), strict=True), col, 3.2, dash
        )
    x, y = axis(f, 1024, 443, 388, 221, 0, 38, [0, 10, 20, 30])
    for j, (role, label, col) in enumerate([("locked", "锁定关节", BLUE), ("active", "关节协同", TEAL)]):
        d = vals[role]
        dash = (10, 6) if j == 0 else ()
        f.key(985 + 192 * j, 402, label, col, dash=dash)
        f.path(
            zip(x(np.asarray(d["t"])), y(np.asarray(d["impulse_Ns"]) / 1000), strict=True),
            col,
            3.2,
            dash,
        )
        v = d["impulse_Ns"][-1] / 1000
        f.label(x(16.2), y(v), f"{v:.2f}", 18, col, bold=True, halo=WHITE, align="right")
    for mid in [245, 750, 1210]:
        f.label(mid, 715, "时间（s）", 19, TEXT, align="center")
    f.save()


def separation():
    f = Figure("separation", 695)
    f.label(7, 24, "协同冲量和刚性下界，均以同组锁定解为 100%", 23, INK, bold=True)
    f.key(704, 24, "刚性下界", BLUE, 4, fill=WHITE)
    f.key(912, 24, "低于下界", TEAL, 0)
    f.key(1120, 24, "未能用下界区分", RUST, 1)
    doc = data("fuel_floor")
    numbers = [r for r in doc["rows"] if r["capacity"] == "rated"]
    f.label(11, 79, "机型", 20, MUTED)
    f.label(790, 69, "目标轴编号", 18, MUTED, align="center")
    f.label(1417, 82, "低于下界", 18, MUTED, align="right")
    for i in range(26):
        x = 218 + 43.1 * i
        if i == 8:
            f.rect(x - 20, 88, 40, 602, PALE)
        f.label(x, 102, f"{i:02d}", 18, TEAL if i == 8 else MUTED, bold=i == 8, align="center")
    for j, key in enumerate(RIGS):
        top = 125 + j * 115
        f.label(8, top + 40, NAMES[key], 21, INK, bold=True)
        if j in (0, 2, 4):
            f.rect(194, top, 1122, 82, MIST, opacity=0.6)
        for frac in (0, 1):
            y = top + (1 - frac) * 82
            f.label(181, y, str(frac * 100), 17, MUTED, align="right")
            f.line(194, y, 1316, y, GRID, 1.3)
        items = [r for r in numbers if r["vehicle"] == key]
        f.label(
            1412,
            top + 40,
            f"{sum(r['below_floor'] for r in items)} / 26",
            21,
            PETROL,
            align="right",
            bold=True,
        )
        for r in items:
            x = 218 + 43.1 * r["axis"]
            y0 = top + 82 * (1 - r["floor_Ns"] / r["locked_Ns"])
            y1 = top + 82 * (1 - r["active_Ns"] / r["locked_Ns"])
            col = TEAL if r["below_floor"] else RUST
            f.line(x, y0, x, y1, col, 2.4, opacity=0.58)
            f.marker(x, y0, BLUE, 5.5, 4, fill=WHITE)
            f.marker(x, y1, col, 4.4, 0 if r["below_floor"] else 1)
    f.save()


def regimes():
    f = Figure("regimes", 474)
    z = data("fuel")
    f.title(6, 22, "(a)", "各机 26 个方向合计冲量的降幅")
    f.title(741, 22, "(b)", "试验容量下，协同相对锁定解的正功与功率")
    f.key(151, 64, "轮速锁零", VIOLET, 1)
    f.key(421, 64, "有限轮系容量", TEAL)
    f.key(790, 64, "正功合计之比", VIOLET, 4, fill=WHITE)
    f.key(1096, 64, "峰值功率比的中位数", TEAL, 0)
    f.line(714, 10, 714, 455, GRID, 1.3)
    costs = [r for r in table(OUT / "fuel.csv") if r["capacity"] == "rated"]
    rows = []
    for key in RIGS:
        g = z["rated"]["vehicles"][key]
        both = [
            float(r["selected_peak_kW"]) / float(r["base_peak_kW"]) for r in costs if r["vehicle"] == key
        ]
        rows.append(
            (g["selected_work_kJ"]["total"] / g["base_work_kJ"]["total"], float(np.median(both)))
        )

    def left(value):
        return 151 + 4.53 * value

    def right(value):
        return 810 + 110 * np.log2(value / 0.5)

    for i in (0, 25, 50, 75, 100):
        x = left(i)
        f.line(x, 98, x, 407, GRID, 1.2)
        f.label(x, 440, f"{i}%", 19, MUTED, align="center")
    for value in (0.5, 1, 2, 4, 8, 16):
        x = right(value)
        f.line(
            x,
            98,
            x,
            407,
            MUTED if value == 1 else GRID,
            1.8 if value == 1 else 1.1,
            (5, 5) if value == 1 else (),
        )
        f.label(x, 440, f"{value:g} 倍", 19, MUTED, align="center")
    for j, k in enumerate(RIGS):
        y = 123 + 64 * j
        f.label(7, y, NAMES[k], 21, INK, bold=True)
        for i, (study, col) in enumerate([("fixed", VIOLET), ("rated", TEAL)]):
            r = z[study]["vehicles"][k]["sum_saving_pct"]
            p = y - 12 + i * 24
            f.rect(left(0), p - 7, left(r) - left(0), 14, col, opacity=0.75)
            f.marker(left(r), p, col, 5.4, 1 - i)
            f.label(left(r) + 12, p, f"{r:.1f}%", 18.5, col, bold=True)
        f.line(741, y, 1392, y, GRID, 1.1, (4, 6))
        for i, (value, col) in enumerate(zip(rows[j], (VIOLET, TEAL), strict=True)):
            x = right(value)
            p = y - 12 + i * 24
            f.line(right(1), p, x, p, col, 2.3)
            f.marker(x, p, col, 6, 0 if i else 4, fill=col if i else WHITE)
            f.label(x + 12, p, f"{value:.2f}", 19, col, bold=True, halo=WHITE)
    f.save()


def signed():
    """Every signed endpoint, plus one task in both directions and its new solution."""
    f = Figure("signed", 661)
    f.title(5, 22, "(a)", "各轴的有符号转角分量  ·  原解库的 130 条协同轨迹", 863)
    for j, label in enumerate(["肢体", "反作用轮", "外角动量"]):
        f.key(932 + 168 * j, 23, label, COLOURS[j], kind=j)
    entries = {(r["trial"], r["arm"]): r for r in data("fuel_audit")["results"]}

    def y(v):
        return 296 - v * 6.64

    for j, k in enumerate(RIGS):
        x0 = 60 + 277 * j
        f.label(x0 + 128, 64, NAMES[k], 22, INK, bold=True, align="center")
        for t in (30, 20, 10, 0, -5):
            if not j:
                f.label(45, y(t), f"{t:d}°", 17.5, MUTED, align="right")
            f.line(x0 - 5, y(t), x0 + 259, y(t), MUTED if not t else GRID, 1.4 if not t else 1.0)
        for i in range(26):
            x = x0 + 10.15 * i
            row = entries[f"rated-{k}-{i:02d}", "active"]["components_deg"]
            if i in (3, 22) and k in ("zaku", "zeong"):
                f.rect(x - 5, y(30) - 7, 10, y(-5) - y(30) + 7, HAZE)
            for d, (angle, col) in enumerate(zip(row, COLOURS, strict=True)):
                f.marker(x, y(angle), col, 3.18, d)
                if angle < -1e-4:
                    f.circle(x, y(angle), 7, None, RUST, 1.7)
            if i in (0, 3, 8, 13, 18, 22, 25):
                f.label(x, 350, f"{i:02d}", 17, MUTED, align="center")
    f.label(58, 384, "横轴为方向编号。描边标出反向分量，同一方向的三个分量合计 30°。", 19.5, MUTED)
    f.line(5, 411, 1434, 411, GRID, 1.5)
    f.title(5, 442, "(b)", "扎古  ·  把相反方向的解用于 03 号任务")
    f.title(742, 442, "(c)", "运动时间均为 18 s，代价分别复算")
    trial = data("reversal")["packets"]["rated-zaku-03-active"]
    before = table(OUT / "fuel.csv")
    r = {v["trial"]: v for v in before}
    rev = trial["readings"][-1]
    lines = [
        ("03  锁定", entries["rated-zaku-03", "locked"]["components_deg"], "03", "base"),
        ("03  协同", entries["rated-zaku-03", "active"]["components_deg"], "03", "selected"),
        ("22  协同", entries["rated-zaku-22", "active"]["components_deg"], "22", "selected"),
        ("03  迁移", trial["components_deg"], "03", "transfer"),
    ]
    for x, label, col in zip(
        [326, 496, 675, 942, 1178, 1411],
        ["肢体", "反作用轮", "外角动量", "冲量  kN·s", "正功  kJ", "峰值  kW"],
        [*COLOURS, *([MUTED] * 3)],
        strict=True,
    ):
        f.label(x, 485, label, 20, col, bold=True, align="right")
    for i, (name, angles, idx, cat) in enumerate(lines):
        y0 = 523 + 37 * i
        if i in (0, 2, 3):
            f.rect(6, y0 - 17, 1427, 34, HAZE if i == 3 else MIST)
        f.label(45, y0, name, 20, PETROL if i == 3 else TEXT, bold=True)
        for x, angle in zip((326, 496, 675), angles, strict=True):
            f.label(
                x,
                y0,
                f"{angle if abs(angle) > 0.0005 else 0:.3f}°",
                20,
                RUST if angle < -0.0005 else TEXT,
                bold=angle < -0.0005,
                align="right",
            )
        row = r["rated-zaku-" + idx]
        if i == 3:
            a, b, c = rev["scalar_Ns"], rev["work_kJ"], rev["peak_power_kW"]
        else:
            a = float(row["baseline_Ns" if cat == "base" else "selected_Ns"])
            b = float(row[cat + "_work_kJ"])
            c = float(row[cat + "_peak_kW"])
        for x, v in zip((942, 1178, 1411), (a / 1000, b, c), strict=True):
            f.label(x, y0, f"{v:,.2f}", 20, PETROL if i == 3 else TEXT, bold=i == 3, align="right")
    f.line(714, 434, 714, 652, GRID, 1.3)
    f.save()
