"""Time, propellant, and mechanical effort of independently verified candidates."""

import numpy as np

from scripts.conference.art.fleet import pure
from scripts.conference.art.plot import (
    BLUE,
    FILM,
    GRID,
    INK,
    MUTED,
    RUST,
    TEAL,
    TEXT,
    VIOLET,
    WHITE,
    Axes,
    Figure,
    data,
    table,
)


def ball_set():
    old = [r for r in table(FILM / "fleet/verified.csv") if r["vehicle"] == "ball"]
    mass = {
        r["case"]: float(r["kg_2000"])
        for r in table(FILM / "propulsion/ledger.csv")
        if r["group"] == "turn" and r["vehicle"] == "ball"
    }
    choices = {r["id"]: r["priority"] for r in table(FILM / "fleet/turns.csv") if r["vehicle"] == "ball"}
    points = []
    for item in old:
        kind = {"dry": 0, "jets": 2}.get(item["kind"], 1)
        k = item["id"]
        t = float(item["time_s"])
        if not (t <= 18.000001 and abs(mass[k] - float(item["fuel_kg"]) * 0.11) < 1e-7):
            raise ValueError("Uncorrected propellant")
        points.append(
            (t, mass[k], float(item["load"]) * 100, float(item["work_kJ"]), kind, choices.get(k))
        )
    if len(points) != 37 or len(choices) != 4:
        raise ValueError("Unexpected original candidate set")
    return points


def costs():
    g = Figure("costs", 471)
    points = ball_set()
    g.title(4, 21, "a", "原候选的推进剂与时间", 480)
    g.title(489, 21, "b", "原候选的力矩占比与时间", 480)
    g.title(979, 21, "c", "只改变新路径的时序", 455)
    colors = (TEAL, BLUE, RUST)
    g.key(32, 67, "纯肢体", TEAL, 0)
    g.key(175, 67, "协同", BLUE, 1)
    g.key(299, 67, "仅喷口", RUST, 2)
    g.circle(543, 67, 12, WHITE, INK, 2.2)
    g.label(568, 67, "圈出表中四个入选动作", 20, TEXT)
    g.label(981, 67, "关节正功 / kJ", 20, MUTED)
    g.key(1146, 67, "等相速", VIOLET, 4)
    g.key(1297, 67, "变速", TEAL, 0)
    g.label(25, 106, "推进剂 / kg", 20, MUTED)
    g.label(499, 106, "力矩峰值 / 额定值（%）", 20, MUTED)
    axes = [
        Axes(g, 63, 136, 376, 273, (4, 19.0), (-0.22, 4.8)),
        Axes(g, 548, 136, 376, 273, (4, 19.0), (0.45, 116), logy=True),
    ]
    for j, (ax, ticks) in enumerate(
        zip(axes, ([0, 1, 2, 3, 4], [0.5, 1, 2, 5, 10, 20, 50, 100]), strict=True)
    ):
        ax.grid([5, 8, 11, 14, 17], ticks, xtitle="动作时间 / s")
        ax.vline(18, MUTED, 1.8)
        for row in points:
            x, y = ax.point(row[0], row[j + 1])
            if row[-1]:
                g.circle(x, y, 12.4, None, INK, 2.4)
        for row in sorted(points, key=lambda r: (bool(r[-1]), r[-2])):
            x, y = ax.point(row[0], row[j + 1])
            i = row[-2]
            g.marker(x, y, colors[i], 5.9 if row[-1] else 4.3, i, None if row[-1] or i == 2 else WHITE)
    for x in (466, 951):
        g.line(x, 7, x, 450, GRID, 1.4)
    right = Axes(g, 1050, 136, 339, 273, (3, 19), (2.6, 130), logy=True)
    right.grid([4, 8, 12, 16, 18], [3, 5, 10, 20, 50, 100], xtitle="动作时间 / s")
    row = next(r for r in data("timing")["trials"] if r["vehicle"] == "ball")
    for label, col, mark in [("uniform", VIOLET, 4), ("variable", TEAL, 0)]:
        pair = [row[label][q]["rows"][1] for q in ("own", "common")]
        ta = pair[0]["time_s"]
        ts = np.linspace(ta, 18, 100)
        w = pair[0]["work_kJ"] * (ta / ts) ** 2
        if abs(w[-1] - pair[1]["work_kJ"]) > 0.001:
            raise ValueError("Different path")
        right.plot(ts, w, col, 3.6)
        for j, r in enumerate(pair):
            x, y = right.point(r["time_s"], r["work_kJ"])
            g.marker(x, y, col, 6, mark)
            a = f"{r['work_kJ']:.2f}"
            if not j:
                g.label(x + 16, y - 10, a, 20, col, bold=True, halo=WHITE)
            else:
                g.label(x + 11, y + (-18 if not mark else 16), a, 20, col, bold=True, halo=WHITE)
    g.label(1005, 106, "曲线按时间平方反比计算", 19, TEXT)
    g.save()


def power():
    g = Figure("power", 438, 686)
    r = pure("rx78")
    z = pure("zaku")
    g.label(4, 21, "功率限制对动作时长的影响", 23, bold=True)
    g.key(71, 67, "高达", TEAL, 0)
    g.key(206, 67, "扎古", RUST, 1)
    g.label(677, 67, "空心点为仅受单轴限制时的读数", 18, MUTED, align="right")
    ax = Axes(g, 93, 109, 552, 262, (0.58, 1.22), (0, 2600))
    ax.grid(
        [0.6, 0.7, 0.8, 0.9, 1.0, 1.1, 1.2],
        [0, 500, 1000, 1500, 2000, 2500],
        xtitle="动作时间 / s",
        size=18,
    )
    g.label(16, 240, "峰值正功率 / kW", 20, TEXT, align="center", angle=-90)
    for j, (k, item, col) in enumerate([("rx78", r, TEAL), ("zaku", z, RUST)]):
        t = np.linspace(item["time_s"], 1.2)
        w = item["peak_power_kW"] * (item["time_s"] / t) ** 3
        ax.plot(t, w, col, 3.7)
        for b in ("rated", "plant", "half"):
            row = pure(k, b)
            x, y = ax.point(row["time_s"], row["peak_power_kW"])
            g.marker(x, y, col, 6.5, j, WHITE if b == "rated" else None)
            if b != "rated":
                a = round(row["peak_power_kW"])
                dx, dy = (6, -25) if j else (-14, 27)
                g.label(x + dx, y + dy, f"{a:,}", 19, col, align="center", bold=True, halo=WHITE)
    g.save()


def postures():
    from scripts.conference.art.plot import HAZE, NAMES, PALE, RED, RIGS, archive, fleet

    g = Figure("shapes", 659)
    g.rect(0, 62, 1440, 209, HAZE)
    g.rect(0, 273, 1440, 209, PALE)
    axes = {"hip_pitch_l": "左髋俯仰", "pitch_r": "右肩俯仰", "spread_r": "右臂外展"}
    chars = ["关节初态", "自由末姿", "差值最大轴", "自由用时", "复位用时"]
    for tag, y in zip(chars, (169, 376, 518, 570, 625), strict=True):
        g.label(4, y, tag, 21, INK, bold=True)
    g.line(1, 54, 1430, 54, INK, 1.9)
    g.line(1, 652, 1430, 652, INK, 1.9)
    for i, k in enumerate(RIGS):
        x = 252 + 263 * i
        g.label(x, 23, NAMES[k], 24, INK, bold=True, align="center")
        g.line(x - 131, 63, x - 131, 482, WHITE, 3)
        for j in (0, 1):
            g.plate(f"shape-{k}-{j}", x - 114, 67 + 211 * j, 228, 199, group="cycles")
        q = np.array(fleet(k)["rated"]["q"])
        i0 = int(np.argmax(abs(q[-1] - q[0])))
        a = archive(k)["joints"][i0]["name"]
        angle = np.rad2deg(abs(q[-1, i0] - q[0, i0]))
        closed = next(r for r in data("closed")["checks"] if r["vehicle"] == k)
        if abs(closed["free_deg"] - angle) > 1e-4:
            raise ValueError("Different joint excursion")
        g.label(x, 518, f"{axes[a]}   {angle:.1f}°", 21, TEXT, align="center")
        for j, t in enumerate((pure(k)["time_s"], closed["refined"]["time_s"])):
            y = 570 + 55 * j
            col = RED if t > 18 else (BLUE if j else TEAL)
            g.rect(x - 107, y - 6, 132, 12, HAZE)
            g.rect(x - 107, y - 6, 132 * t / 27, 12, col)
            g.line(x - 19, y - 15, x - 19, y + 15, MUTED, 2)
            g.label(x + 119, y, f"{t:.2f} s", 21, col, align="right", bold=True)
    g.save()
