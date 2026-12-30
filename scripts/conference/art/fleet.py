"""Plates and comparisons for the five registered bodies."""

import math

import numpy as np

from scripts.conference.art.plot import (
    BLUE,
    GOLD,
    GRID,
    HAZE,
    IDS,
    INK,
    MIST,
    MONO,
    MUTED,
    NAMES,
    PALE,
    PALEGOLD,
    PETROL,
    RIGS,
    RUST,
    TEAL,
    TEXT,
    WHITE,
    Axes,
    Figure,
    W,
    archive,
    data,
)


def pure(k, b="rated"):
    return data("maneuvers")["vehicles"][k]["trials"][b]["refined"]


def power(k, assist):
    options = [
        r["refined"]
        for r in data("powered")["trials"]
        if r["vehicle"] == k and bool(r["gain"]) == assist
    ]
    return min(options, key=lambda item: item["time_s"])


def overview():
    g = Figure("overview", 470)
    selected = data("showcase")["vehicles"]
    g.rect(0, 0, W, 300, MIST)
    for i, k in enumerate(RIGS):
        x = i * 288
        if i:
            g.line(x, 12, x, 467, GRID, 1.4)
        g.label(x + 144, 24, NAMES[k], 25, bold=True, align="center")
        g.label(x + 144, 52, IDS[k], 19, MUTED, align="center", face=MONO)
        rec, _ = g.plate("pick-" + k, x + 25, 62, 238, 238, group="joint")
        unit = 238 * 5 / rec["lens"]["span"]
        left = x + 17
        g.line(left, 270 - unit, left, 270, MUTED, 2.5)
        for y in (270 - unit, 270):
            g.line(left, y, left + 8, y, MUTED, 2.5)
        g.label(left + 6, 282, "5 m", 17, TEXT)
        r = selected[k]
        mode = r["allow"]["mode"]
        paint = {"limbs": TEAL, "jets": BLUE, "both": RUST}
        for j, (code, label) in enumerate(
            zip(("limbs", "jets", "allow"), ("纯肢体", "仅喷口", "允许联合"), strict=True)
        ):
            t = r[code]["ticks"] / 25
            col = paint[r[code]["mode"]]
            y = 321 + j * 40
            g.label(x + 14, y, label, 20, col if j == 2 else TEXT, bold=j == 2)
            g.rect(x + 102, y - 5, 88, 10, HAZE)
            g.rect(x + 102, y - 5, 88 * t / 18, 10, col)
            g.label(x + 275, y, f"{t:.2f} s", 21, INK, align="right", bold=j == 2)
        diff = (min(r["limbs"]["ticks"], r["jets"]["ticks"]) - r["allow"]["ticks"]) / 25
        g.rect(x + 6, 423, 276, 43, PALE if mode == "limbs" else PALEGOLD)
        g.label(
            x + 144,
            444,
            "关阀 · 用时持平" if mode == "limbs" else f"联合 · 快 {diff:.2f} s",
            20.5,
            paint[mode],
            align="center",
            bold=True,
        )
    g.save()


def bodies():
    g = Figure("bodies", 434)
    g.label(5, 21, "登记构型与计算几何", 23, bold=True)
    g.label(1435, 21, "外观与刚体分段示意  /  各列独立缩放", 20, MUTED, align="right")
    g.line(5, 48, 1435, 48, INK, 2)
    for i, k in enumerate(RIGS):
        x = i * 288
        a = archive(k)
        g.label(x + 144, 73, NAMES[k], 22, INK, align="center", bold=True)
        g.plate("model-" + k, x + 1, 92, 159, 215)
        g.plate("body-" + k, x + 146, 105, 136, 180)
        if i:
            g.line(x, 55, x, 421, GRID, 1.3)
        g.label(
            x + 144,
            325,
            f"{a['mass'] / 1000:g} t   ·   {len(a['joints'])} 轴",
            23,
            align="center",
            bold=True,
        )
        active = next(r["apertures"] for r in data("jet_sphere")["results"] if r["vehicle"] == k)
        g.label(
            x + 144,
            362,
            f"{active} / {len(a['latest']['ports'])} 个静态可用喷口",
            20,
            MUTED,
            align="center",
        )
        m = pure(k)
        g.label(x + 144, 401, f"路径余量 {m['path_margin'] * 100:.2f}%", 20, PETROL, align="center")
    g.line(5, 428, 1435, 428, INK, 2)
    g.save()


def timeline():
    g = Figure("timeline", 497)
    g.title(5, 19, "a", "同一目标的动作时间  /  s")
    g.title(831, 19, "b", "纯肢体解的峰值与代价")
    for j, (title, col) in enumerate(
        zip(("原肢体", "新肢体", "协同", "仅喷口"), (MUTED, TEAL, BLUE, RUST), strict=True)
    ):
        g.key(26 + 126 * j, 59, title, col, j if j < 3 else 4, fill=WHITE if j == 0 else None)
    g.key(908, 59, "峰值力矩 / 额定值", TEAL, 1)
    g.key(1177, 59, "正功 / kJ", RUST, 4)
    ys = np.arange(5) * 68 + 115
    ax = Axes(g, 193, 85, 582, 330, (0.5, 100), (0, 1), logx=True)
    ax.area(18, 100, PALEGOLD)
    ax.grid([0.5, 1, 2, 4, 8, 18, 40, 90], [], base=False)
    ax.vline(18, GOLD, 2.2, (5, 4))
    g.label(ax.X(18) + 8, 60, "期限 18 s", 20, GOLD, bold=True)
    g.label(485, 480, "时长取对数刻度", 19, MUTED, align="center")
    g.line(812, 50, 812, 470, GRID, 1.6)
    right = Axes(g, 890, 85, 180, 330, (0, 100), (0, 1))
    right.grid([0, 50, 100], [], base=False)
    work = Axes(g, 1178, 85, 201, 330, (50, 20000), (0, 1), logx=True)
    work.grid([100, 1000, 10000], [], base=False)
    for i, k in enumerate(RIGS):
        y = ys[i]
        m = pure(k)
        b = next(r for r in data("timing")["trials"] if r["vehicle"] == k)
        values = [
            b["published"]["own"]["attempted_s"],
            m["time_s"],
            power(k, True)["time_s"],
            power(k, False)["time_s"],
        ]
        g.label(4, y, NAMES[k], 21, TEXT, bold=True)
        x0, x1 = ax.X(values[:2])
        g.arrow(x0, y - 10, x1, y - 10, MUTED, 1.7, 8)
        for j, (t, col) in enumerate(zip(values, (MUTED, TEAL, BLUE, RUST), strict=True)):
            x = ax.X(t)
            dy = [-10, -10, 10, 22][j]
            g.marker(x, y + dy, col, 6 if j != 3 else 8, j if j != 3 else 4, WHITE if j == 0 else None)
        tx = m["peak_torque"] * 100
        g.rect(right.l, y - 5, right.X(tx) - right.l, 11, TEAL)
        g.label(1080, y, f"{tx:.1f}%", 19, INK)
        w = m["work_kJ"]
        g.line(work.l, y, work.X(w), y, RUST, 2)
        g.marker(work.X(w), y, RUST, 7, 4)
        g.label(
            work.X(w) + 13,
            y - 14,
            f"{w:,.0f}",
            19,
            INK,
            align="left" if w < 8000 else "right",
            halo=WHITE,
        )
    g.label(1136, 480, "正功取对数刻度，未计保持损耗", 19, MUTED, align="center")
    g.save()


def ellipsoids():
    g = Figure("local", 470)
    g.label(4, 21, "初态可达角速度椭球的平面截线", 23, bold=True)
    g.label(1434, 21, "单位球约束   ·   角速度按每秒度数计", 20, MUTED, align="right")
    g.key(2, 59, "滚转与俯仰平面", TEAL, dash=())
    g.key(269, 59, "滚转与偏航平面", RUST, dash=(7, 4))
    g.key(537, 59, "参考圆半径 10°/s，外两圈为 30、60°/s", MUTED, dash=(2, 4))
    g.label(1434, 59, "所有面板共用坐标尺度", 20, MUTED, align="right")
    R = 67
    for i, k in enumerate(RIGS):
        d = next(
            r
            for r in data("authority")["results"]
            if r["vehicle"] == k and not r["arms_only"] and r["shifted_fraction"] == 0
        )
        p = d["speed_deg_s"]
        u = np.array(p["body_basis"])
        G = (u / np.square(p["semiaxes"])) @ u.T
        a = i * 288 + 144
        g.label(a, 108, NAMES[k], 23, align="center", bold=True)
        panel = Axes(g, a - 127, 127, 254, 254, (-R, R), (-R, R))
        g.circle(a, 254, 127 * 10 / R, None, MUTED, 1.55, dash=(2, 4))
        for n in (30, 60):
            g.circle(a, 254, 127 * n / R, None, GRID, 1.3)
        panel.vline(0, GRID, dash=())
        panel.hline(0, GRID, dash=())
        t = np.linspace(0, math.tau, 241)
        for axis, col, dash in [(1, TEAL, ()), (2, RUST, (6, 4))]:
            vec = np.zeros((len(t), 3))
            vec[:, 0], vec[:, axis] = np.cos(t), np.sin(t)
            values = vec / np.sqrt(((vec @ G) * vec).sum(1, keepdims=True))
            panel.plot(values[:, 0], values[:, axis], col, 3.5, dash)
        g.label(a, 402, f"最短半轴 {p['semiaxes'][-1]:.2f}°/s", 20, TEXT, align="center")
        g.label(a, 438, f"轴比 {p['isotropy']:.3f}", 20, PETROL, align="center", bold=True)
    g.save()
