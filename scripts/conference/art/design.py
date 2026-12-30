"""Matched comparisons for the limits of a design conclusion."""

import numpy as np

from scripts.conference.art.plot import (
    GRID,
    INK,
    MIST,
    MUTED,
    NAMES,
    PALE,
    PALETTE,
    PETROL,
    RIGS,
    RUST,
    TEAL,
    TEXT,
    WHITE,
    Axes,
    Figure,
    between,
    data,
)


def comparisons():
    jets = {
        (r["vehicle"], r["axis"]): r["readings"][1]["kg_2000"] for r in data("jet_sphere")["results"]
    }
    rows = data("envelope")["results"]
    ticks = {(r["vehicle"], r["axis"]): r["bracket_ticks"][1] for r in rows if r["mode"] == "jets"}
    for r in rows:
        if r["mode"] != "hybrid" or "matched" not in r:
            continue
        key = r["vehicle"], r["axis"]
        fuel = r["matched"][1]["kg_2000"] / jets[key] - 1
        time = r["bracket_ticks"][1] / ticks[key] - 1
        yield key[0], key[1], fuel * 100, time * 100


def envelope():
    g = Figure("envelope", 546)
    g.title(4, 23, "a", "相对仅喷口的改变量", 500)
    g.title(832, 23, "b", "同机、同方向配对的任务数", 590)
    for j, (key, x) in enumerate(zip(RIGS, (92, 222, 347, 478, 626), strict=True)):
        g.key(x, 66, NAMES[key], PALETTE[j], j, fill=WHITE)
    ax = Axes(g, 85, 99, 688, 375, (-105, 110), (-35, 75))
    g.rect(ax.l, ax.Y(0), ax.X(0) - ax.l, ax.b - ax.Y(0), PALE)
    ax.grid(
        [-100, -75, -50, -25, 0, 25, 50, 75, 100],
        [-30, -15, 0, 15, 30, 45, 60, 75],
        xtitle="相同时限下的耗剂变化 / %",
        ytitle="各自缩时后的时长变化 / %",
    )
    ax.hline(0, INK, 2, ())
    ax.vline(0, INK, 2, ())
    r = list(comparisons())
    for k, _, x, y in r:
        j = RIGS.index(k)
        g.marker(*ax.point(x, y), PALETTE[j], 5.8, j, WHITE)
    g.label(ax.l + 18, ax.b - 21, "更快且省剂", 20, TEAL, bold=True)
    a = np.array(
        [
            [sum((int(f >= 0), np.sign(t)) == (i, j) for _, _, f, t in r) for i in (0, 1)]
            for j in (-1, 0, 1)
        ]
    )
    if a.tolist() != [[51, 0], [9, 3], [33, 20]]:
        raise ValueError("Changed comparison groups")
    totals = np.c_[a, a.sum(1)]
    totals = np.vstack([totals, totals.sum(0)])
    x0 = 988
    for j, txt in enumerate(("耗剂减少", "耗剂增加", "合计")):
        g.label(x0 + j * 148 + 74, 88, txt, 21, TEXT, bold=True, align="center")
    for i, txt in enumerate(("协同更快", "拍数相同", "协同更慢", "合计")):
        y = 119 + i * 79
        g.label(x0 - 24, y + 37, txt, 21, TEXT, align="right", bold=i == 3)
        for j in range(3):
            count = totals[i, j]
            if i < 3 and j < 2:
                fill = between(MIST, TEAL if j == 0 else RUST, count / 51)
                g.rect(x0 + j * 148, y, 146, 77, fill)
            g.label(
                x0 + j * 148 + 74,
                y + 37,
                count,
                31 if i < 3 and j < 2 else 26,
                WHITE if i < 3 and j < 2 and count > 29 else INK,
                align="center",
                bold=True,
            )
    g.line(840, 119 + 237, 1434, 119 + 237, INK, 2)
    g.line(x0 + 296, 66, x0 + 296, 417, GRID, 1.5)
    g.label(836, 461, "另有 14 个方向的协同候选没有通过。", 21, TEXT)
    g.label(836, 502, "8 个推力分配失败，6 个规划姿势发生冲突。", 20, MUTED)
    g.save()


def distribution():
    g = Figure("distribution", 543)
    g.title(3, 22, "a", "前臂增重后，弱轴能力如何变化", 485)
    g.title(527, 22, "b", "沿用关节路径的角差 / °", 435)
    g.title(1034, 22, "c", "重新解算的时长 / 基准", 398)
    for i, (txt, x) in enumerate(zip(RIGS, [47, 223, 401, 574, 772], strict=True)):
        g.key(x, 69, NAMES[txt], PALETTE[i], i, fill=WHITE)
    g.label(1427, 69, "总质量不变，横轴为前臂所得的整机质量百分点", 19, MUTED, align="right")
    keys = [-1, 0, 1, 3, 5]
    pairs = [r for r in data("authority")["results"] if not r["arms_only"]]
    results = data("distribution")["results"]
    ax = Axes(g, 88, 131, 375, 336, (0.78, 2.25), (0.82, 1.1))
    ax.grid(
        [0.8, 1.0, 1.4, 1.8, 2.2],
        [0.85, 0.9, 0.95, 1.0, 1.05, 1.1],
        xtitle="角速率比值",
        ytitle="起动角加速度比值",
        fmtx=lambda a: f"{a:.1f}",
        fmty=lambda a: f"{a:.2f}",
    )
    ax.hline(1, INK, 2, ())
    ax.vline(1, INK, 2, ())
    g.label(275, 111, "从原构型到前臂增加 5 个百分点", 18, MUTED, align="center")
    bx = Axes(g, 1060, 120, 351, 347, (-1.35, 5.35), (0.49, 1.45))
    bx.grid(keys, [0.5, 0.7, 0.9, 1.0, 1.2, 1.4], xtitle="质量转移 / 百分点")
    bx.hline(1, INK, 1.7, ())
    bx.vline(0, INK, 1.7, ())
    for j, k in enumerate(keys):
        g.label(587 + j * 85, 134, f"{k:+d}" if k != 0 else "0", 21, MUTED, align="center")
    for j, rig in enumerate(RIGS):
        col = PALETTE[j]
        raw = {round(r["shifted_fraction"] * 100): r for r in pairs if r["vehicle"] == rig}
        v, a = (
            [raw[i][key]["semiaxes"][-1] for i in (0, 5)]
            for key in ("speed_deg_s", "acceleration_deg_s2")
        )
        x, y = ax.point(v[1] / v[0], a[1] / a[0])
        x0, y0 = ax.point(1.0, 1.0)
        g.line(x0, y0, x, y, col, 2.2, (6, 5))
        g.marker(x, y, col, 6.5, j, WHITE)
        rows = {round(r["shift"] * 100): r for r in results if r["vehicle"] == rig}
        times = np.array([rows[i]["fresh"]["duration_s"] for i in keys])
        bx.plot(keys, times / times[1], col, 2.7)
        for k, t in zip(keys, times / times[1], strict=True):
            g.marker(*bx.point(k, t), col, 5.6, j, WHITE)
        cy = 184 + 62 * j
        g.marker(524, cy, col, 7, j, WHITE)
        for n, k in enumerate(keys):
            item = rows[k]["original"].get("refined", {}).get("task_error_deg")
            if item is None:
                g.rect(546 + 85 * n, cy - 29, 83, 58, "#fae5d3")
                g.label(587 + 85 * n, cy, "超限", 20, RUST, bold=True, align="center")
            else:
                u = (item / 19) ** 0.52
                g.rect(546 + 85 * n, cy - 29, 83, 58, between(MIST, PETROL, u))
                g.label(587 + 85 * n, cy, f"{item:.2f}", 21, WHITE if u > 0.54 else INK, align="center")
    g.circle(*ax.point(1.0, 1.0), 4.2, INK)
    g.label(755, 496, "同一路径均用 18 秒。中列为原构型。", 19, TEXT, align="center")
    g.save()
