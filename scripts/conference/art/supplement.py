"""Supplemental diagrams. All reaction maps and integration residuals come from crosscheck."""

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
    PETROL,
    RIGS,
    RUST,
    TEAL,
    TEXT,
    VIOLET,
    WHITE,
    Axes,
    Figure,
    W,
    between,
    data,
    plates,
)


def rulers():
    g = Figure("rulers", 585)
    positions = (0, 222, 451, 834, 1144, 1440)
    g.rect(0, 43, W, 408, MIST)
    g.line(0, 245, W, 245, GRID, 1.7, (8, 4))
    for i, key in enumerate(RIGS):
        v = data("crosscheck")["geometry"][key]
        a, b = positions[i : i + 2]
        x = (a + b) / 2
        if i:
            g.line(a, 15, a, 526, GRID, 1.2)
        g.label(x, 21, NAMES[key], 24, INK, bold=True, align="center")
        name = "shell-" + key
        bounds = plates("rulers")[name]["bounds"]
        side = 436
        cx = 0.5 * (bounds["l"] + bounds["r"]) / 984
        with g.clip(a, 44, b - a, 407):
            p, at = g.plate(name, x - cx * side, 245 - side * 0.5, side, side, group="rulers")
        if p["lens"]["span"] != 28:
            raise ArithmeticError("Scale mismatch")
        u, vv = at(p["com"])
        g.circle(u, vv, 9, WHITE, PETROL, 2.5)
        g.circle(u, vv, 4, PETROL)
        g.label(x, 68, f"{v['kg'] * 0.001:g} t", 21, PETROL, bold=True, align="center")
        share = v["hull_kg"] / v["kg"]
        fraction = np.trace(np.asarray(v["orbital"])[:, :3]) / np.trace(v["inertia"])
        for row, f, col in [(0, share, TEAL), (1, fraction, BLUE)]:
            y = 472 + row * 35
            g.rect(x - 92, y - 6, 111, 12, HAZE)
            g.rect(x - 92, y - 6, f * 111, 12, col)
            g.label(x + 94, y, f"{100 * f:.1f}%", 20, col, bold=True, align="right")
    y = 291
    g.line(36, y, 36, y + 5 * side / 28, TEXT, 2.3)
    for z in (y, y + 5 * side / 28):
        g.line(29, z, 43, z, TEXT, 2.3)
    g.label(37, y + 5 * side / 28 + 20, "5 m", 19, TEXT, align="center")
    g.line(0, 532, W, 532, GRID, 1.5)
    g.circle(208, 558, 9, WHITE, PETROL, 2.5)
    g.circle(208, 558, 4, PETROL)
    g.label(232, 558, "整机质心", 21, TEXT)
    g.key(470, 558, "机身刚体质量占比", TEAL, 1, size=21)
    g.key(839, 558, "平行轴项占总惯量迹的比例", BLUE, 1, size=21)
    g.save()


def coupling():
    g = Figure("coupling", 504)
    g.title(6, 25, "a", "铁球的六个轴", 398)
    g.title(459, 25, "b", "左肩俯仰轴的角动量系数", 436)
    g.title(923, 25, "c", "机身对各轴的角速度响应", 513)
    g.rect(6, 60, 418, 426, MIST)
    p, at = g.plate("body-ball", 7, 55, 415, 420, group="responses")
    c = at(p["com"])
    g.circle(*c, 8, WHITE, PETROL, 3)
    g.line(c[0], c[1] - 7, c[0], 144, PETROL)
    g.label(c[0], 124, "质心", 21, PETROL, align="center", bold=True, halo=WHITE)
    for i, (key, x, y) in enumerate(
        [("upper_l", 332, 203), ("fore_l", 338, 379), ("upper_r", 87, 414), ("fore_r", 204, 448)]
    ):
        col = TEAL if i < 2 else BLUE
        u, v = at(p["links"][key])
        for ink, w in [(WHITE, 5), (col, 2.2)]:
            g.line(x, y, u, v, ink, w)
        g.circle(u, v, 6, col, WHITE, 2)
        label = ["左肩  1、2", "左肘  3", "右肩  4、5", "右肘  6"][i]
        width = 128 if "肩" in label else 99
        g.rect(x - width / 2, y - 17, width, 34, WHITE)
        g.label(x, y, label, 20, col, bold=True, align="center")
    v = data("crosscheck")["geometry"]["ball"]
    g.key(490, 83, "自转", BLUE, 1, size=21)
    g.key(639, 83, "绕质心运动", TEAL, 1, size=21)
    a = Axes(g, 507, 126, 352, 262, (-80, 30), (0, 3))
    a.grid([-80, -60, -40, -20, 0, 20], [], xtitle="10³ kg·m²")
    a.vline(0, MUTED, 1.8, ())
    for i, k in enumerate("xyz"):
        y = a.Y(2.5 - i)
        g.label(476, y, k, 23, INK, align="center", bold=True)
        for j, key, col in [(0, "spin", BLUE), (1, "orbital", TEAL)]:
            z = v[key][i][3] * 0.001
            ypos = y - 15 + 30 * j
            g.rect(a.X(min(z, 0)), ypos - 8, a.w * abs(z) / 110, 16, col)
            u = max(a.X(z), a.X(0)) if z >= 0 or z < -55 else a.X(z)
            g.label(
                u + (10 if z >= 0 or z < -55 else -10),
                ypos,
                f"{z:.2f}" if abs(z) > 0.005 else "0",
                19,
                col,
                bold=True,
                align="left" if z >= 0 or z < -55 else "right",
            )
    values = np.asarray(v["reaction"])
    for i, k in enumerate("xyz"):
        y = 157 + i * 88
        g.label(940, y + 38, k, 22, INK, bold=True)
        for j, z in enumerate(values[i]):
            x = 967 + j * 77
            if not i:
                g.label(x + 37, 132, j + 1, 20, TEAL if j < 3 else BLUE, bold=True, align="center")
            ratio = abs(z) / 0.175
            fill = between(MIST, RUST if z < 0 else PETROL, ratio)
            g.rect(x, y, 74, 84, fill)
            text = "0" if abs(z) < 0.0005 else f"{z:.3f}".replace("0.", ".").replace("-", "−")
            g.label(x + 37, y + 41, text, 20, WHITE if ratio > 0.58 else INK, bold=True, align="center")
    for j, tag, col in [(0, "左臂", TEAL), (1, "右臂", BLUE)]:
        x = 967 + 231 * j
        g.line(x, 106, x + 227, 106, col, 2)
        g.label(x + 114, 80, tag, 21, col, bold=True, align="center")
    g.label(1194, 453, "相同的单位角速率，正负表示响应方向", 20, TEXT, align="center")
    g.save()


def convergence():
    g = Figure("convergence", 536)
    g.title(5, 22, "a", "三种旋转累积方法与参照解的最大角差", 674)
    g.title(720, 22, "b", "忽略旋转次序时，误差对路径的依赖", 696)
    records = data("crosscheck")["records"]
    for i, (name, col) in enumerate([("直接相加", RUST), ("按时序相乘", BLUE), ("加入叉积修正", TEAL)]):
        g.key(107 + 183 * i, 79, name, col, i)
    ax = Axes(g, 110, 116, 535, 341, (3.5, 143), (3e-8, 12), logx=True, logy=True)
    ax.grid(
        [4, 8, 16, 32, 64, 128],
        [1e-7, 1e-5, 1e-3, 0.1, 10],
        fmty=lambda v: {1e-7: "10⁻⁷", 1e-5: "10⁻⁵", 1e-3: "10⁻³", 0.1: "0.1", 10: "10"}[v],
        xtitle="每段样条的等宽小区间数",
        ytitle="最大角差 / °",
    )
    ax.hline(0.001, GOLD, 2, (6, 4))
    x = [v["subdivisions"] for v in records[0]["convergence_deg"]]
    for i, (name, col) in enumerate([("sum", RUST), ("simpson", BLUE), ("magnus", TEAL)]):
        y = np.max([[v[name] for v in r["convergence_deg"]] for r in records], axis=0)
        ax.plot(x, y, col)
        for u, v in zip(x, y, strict=True):
            g.marker(*ax.point(u, v), col, 5.3, i)
    g.label(148, ax.Y(0.001) + 23, "停稳角差门槛的量级", 19, GOLD, halo=WHITE)
    g.key(902, 79, "末姿自由", BLUE, 0)
    g.key(1095, 79, "关节复位", VIOLET, 1)
    b = Axes(g, 880, 116, 502, 341, (0, 4.7), (0, 5))
    b.grid(range(5), [], xtitle="每段取 100 个小区间时的角差 / °")
    for i, k in enumerate(RIGS):
        y = b.Y(4.5 - i)
        g.label(862, y, NAMES[k], 20, TEXT, bold=True, align="right")
        z = []
        for closed in (False, True):
            items = next(
                v["convergence_deg"] for v in records if v["vehicle"] == k and v["closed"] == closed
            )
            z.append(next(r["sum"] for r in items if r["subdivisions"] == 100))
        g.line(b.X(z[0]), y, b.X(z[1]), y, GRID, 6)
        for j, v in enumerate(z):
            col = (BLUE, VIOLET)[j]
            g.marker(b.X(v), y, col, 7, j)
            g.label(
                b.X(v),
                y + (-19 if not j else 20),
                f"{v:.2f}",
                19,
                col,
                bold=True,
                align="center",
                halo=WHITE,
            )
    g.save()
