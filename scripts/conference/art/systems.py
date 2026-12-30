"""Angular momentum, contact, staging and flight paths."""

import numpy as np

from scripts.conference.art.plot import (
    BLUE,
    GRID,
    INK,
    MIST,
    MUTED,
    PALE,
    RUST,
    TEAL,
    TEXT,
    WHITE,
    Axes,
    Figure,
    archive,
    data,
    fleet,
)


def spin():
    g = Figure("spin", 505)
    g.title(5, 23, "a", "同一组关节动作", 356)
    g.title(387, 23, "b", "机身角速率", 410)
    g.title(934, 23, "c", "全系统角动量的模", 461)
    g.plate("spin_off-0", 16, 52, 299, 170, group="escape")
    g.label(170, 237, "初始角速率  3.742 °/s", 20, TEXT, align="center")
    for j, (key, txt, col) in enumerate([("spin_off", "关闭", RUST), ("spin_on", "开启", TEAL)]):
        g.plate(f"{key}-3", j * 175 + 3, 264, 174, 164, group="escape")
        g.label(87 + j * 175, 459, txt + "喷口", 20, col, bold=True, align="center")
    g.line(364, 57, 364, 461, GRID, 1.4)
    for idx, (left, ylim, dy, unit) in enumerate(
        [(455, 8, 2, "角速率 / °·s⁻¹"), (1000, 80, 20, "角动量 / kN·m·s")]
    ):
        a = Axes(g, left, 117, 401, 311, (0, 16.4), (0, ylim))
        a.grid(range(0, 17, 4), range(0, ylim + 1, dy), xtitle="驱动时间 / s", ytitle=unit)
        for j, (tag, txt, col, dash) in enumerate(
            [("off", "关闭喷口", RUST, (10, 5)), ("on", "开启喷口", TEAL, ())]
        ):
            z = archive("mech-spin_" + tag)
            g.key(left + 20 + 177 * j, 74, txt, col, dash=dash)
            t = z["t"]
            value = np.linalg.norm(z["H"], axis=1) if idx else z["speed"]
            a.plot(t, value, col, 3.6, dash)
            g.marker(*a.point(t[-1], value[-1]), col, 5, 0, WHITE)
        if idx == 0:
            g.label(a.X(16.2), a.Y(4.12), "3.358 °/s", 20, RUST, bold=True, align="right", halo=WHITE)
        else:
            g.label(a.X(16.1), a.Y(65), "57.53", 20, RUST, bold=True, align="right", halo=WHITE)
            g.label(a.X(13.5), a.Y(7), "趋于零", 18, TEAL, bold=True, align="center", halo=WHITE)
    g.save()


def collision():
    g = Figure("collision", 474)
    g.title(5, 22, "a", "前臂撞上机身", 603)
    g.title(735, 22, "b", "运动中受到偏心外冲量", 681)
    g.plate("internal-2", 0, 66, 213, 213, group="incidents")
    g.label(113, 310, "吉翁号 · 被动接触", 19, INK, bold=True, align="center")
    g.label(113, 348, "关节入射 28 °/s", 19, TEXT, align="center")
    g.label(113, 394, "总动量不变", 20, TEAL, bold=True, align="center")
    a = Axes(g, 300, 111, 377, 289, (0, 80), (0, 60))
    a.grid(range(0, 81, 20), [0, 15, 30, 45, 60], xtitle="时间 / ms", ytitle="累计法向冲量 / kN·s")
    a.vline(20, MUTED)
    z = archive("zeong")["latest"]["film"]["hit"]
    a.plot(np.array(z["t"]) * 1000, z["impulse"], BLUE, 3.8)
    g.label(304, 69, "左前臂与机身的接触对", 19, MUTED)
    g.label(a.X(52), a.Y(47), "54.48 kN·s", 21, BLUE, bold=True, halo=WHITE)
    g.label(a.X(22), a.Y(8), "首次接触", 18, MUTED, halo=WHITE)
    g.line(714, 60, 714, 452, GRID, 1.4)
    g.plate("out-1", 729, 61, 217, 224, group="incidents")
    g.label(839, 310, "吉翁号 · 主动恢复", 19, INK, bold=True, align="center")
    g.label(839, 348, "喷口与关节协同", 19, TEXT, align="center")
    g.label(839, 394, "9.72 s 关机", 20, TEAL, bold=True, align="center")
    b = Axes(g, 1035, 111, 367, 289, (0, 11.72), (0, 110))
    b.area(9.72, 11.72, PALE)
    b.grid(
        [0, 2, 4, 6, 8, 10], [0, 25, 50, 75, 100], xtitle="冲击后的时间 / s", ytitle="相对冲击后初值 / %"
    )
    z = fleet("observed-impact")
    for j, (key, title, col, dash) in enumerate(
        [("speed", "质心速率", RUST, (9, 5)), ("H", "角动量的模", TEAL, ())]
    ):
        g.key(1015 + 188 * j, 70, title, col, dash=dash)
        value = np.array(z[key]) if j == 0 else np.linalg.norm(z[key], axis=1)
        b.plot(z["t"], 100 * value / value[0], col, 3.6, dash)
    g.label(b.X(10.72), b.Y(81), "滑行", 19, TEAL, bold=True, align="center")
    g.save()


def release():
    g = Figure("release", 720)
    g.title(5, 22, "a", "握柄时点火的取刀动作", 918)
    g.label(1425, 23, "视图分别跟随机体，时间从开始预摆算起", 20, MUTED, align="right")
    z = archive("rx78")["latest"]
    for i, (idx, tag) in enumerate(
        [
            (1, "0.56 s  甩盾"),
            (3, "3.72 s  伸手"),
            (4, "4.24 s  握柄点火"),
            (5, "5.36 s  已抽出"),
            (8, "8.40 s  过线"),
        ]
    ):
        x = i * 287
        g.plate(f"powered-{idx}", x, 48, 286, 177, group="escape")
        g.label(x + 143, 246, tag, 20, INK, bold=True, align="center")
    g.line(8, 278, 1432, 278, GRID, 1.5)
    g.title(6, 312, "b", "机体质心沿航向的位移", 708)
    a = Axes(g, 89, 403, 588, 236, (0, 13), (0, 65))
    a.grid(range(0, 13, 2), [0, 15, 30, 45, 60], xtitle="时间 / s", ytitle="沿航向的位移 / m")
    for j, (key, txt, col, dash) in enumerate(
        [("powered", "握柄时点火", TEAL, ()), ("draw", "先取刀再点火", RUST, (10, 5))]
    ):
        v = z["rush"][key]
        t = v["summary"]["t60"]
        g.key(116 + 254 * j, 356, txt, col, dash=dash)
        idx = np.array(v["t"]) < t
        a.plot(np.r_[np.array(v["t"])[idx], t], np.r_[np.array(v["along"])[idx], 60], col, 4, dash)
        g.marker(*a.point(t, 60), col, 6, j, WHITE)
        g.label(a.X(t) - 27, a.Y(54), f"{t:.3f} s", 21, col, bold=True, align="right", halo=WHITE)
    g.title(745, 312, "c", "穿过 60 m 平面时的代价", 650)
    g.label(745, 356, "两种动作的刀柄初始都在背包上", 19, MUTED)
    for x, txt in [(751, "指标"), (1195, "握柄时点火"), (1414, "先取刀再点火")]:
        g.label(x, 407, txt, 21, TEXT, bold=True, align="left" if x < 800 else "right")
    rows = {s["name"]: s for s in z["drawCosts"]["rows"] if s["distance_m"] == 60}
    for j, (label, key, k, digits) in enumerate(
        [
            ("过线时刻 / s", "time_s", 1, 3),
            ("等效耗剂 / kg", "fuel_kg", 0.11, 2),
            ("正功 / kJ", "work_kJ", 1, 1),
            ("速率 / m·s⁻¹", "speed_m_s", 1, 2),
            ("横向偏移 / m", "cross_m", 1, 5),
        ]
    ):
        y = 458 + 51 * j
        g.rect(742, y - 23, 684, 46, MIST if j % 2 == 0 else WHITE)
        g.label(751, y, label, 21, TEXT)
        for method, x, col in [("powered", 1195, TEAL), ("draw", 1414, RUST)]:
            g.label(x, y, f"{rows[method][key] * k:.{digits}f}", 22, col, align="right", bold=True)
    g.save()


def flightpaths():
    g = Figure("flightpaths", 733)
    g.title(4, 22, "a", "纯肢体转身，质心继续直行", 789)
    g.label(1425, 22, "高达，起始速率 30 m/s，机体放大显示", 20, MUTED, align="right")
    g.arrow(42, 157, 1408, 157, TEAL, 2.2, 12, (9, 5))
    z = fleet("route-turn")
    for i, t in enumerate((0, 6.5, 13, 19.5, 26)):
        x = 120 + 300 * i
        g.plate("turn-" + str(i), x - 130, 36, 260, 229, group="escape")
        g.marker(x, 266, TEAL, 5, 0, WHITE)
        xx = round(float(np.interp(t, z["t"], np.array(z["com"])[:, 0])))
        g.label(x, 300, f"{t:g} s    {xx:.0f} m", 21, INK, bold=True, align="center")
    g.line(82, 266, 1362, 266, TEAL, 1.6)
    g.line(10, 338, 1426, 338, GRID, 1.4)
    g.title(4, 374, "b", "滚转时沿飞行轴看质心", 644)
    g.title(732, 374, "c", "两机交错时的相对位置", 699)
    x, y, r = 202, 567, 122
    g.circle(x, y, r, MIST)
    g.line(x - r - 13, y, x + r + 13, y, GRID, 1.5)
    g.line(x, y - r - 13, x, y + r + 13, GRID, 1.5)
    for i, (tag, label, col) in enumerate([("barrel", "绕行滚转", TEAL), ("axial", "直线滚转", BLUE)]):
        z = fleet("route-" + tag)
        t = np.array(z["t"])
        u = np.array(z["com"])[(t >= 8) & (t <= 24)] / 32 * r
        if not i:
            g.path(zip(x - u[:, 1], y - u[:, 2], strict=True), col, 3.6)
        else:
            g.marker(x, y, col, 8, 1)
        g.key(405, 450 + i * 132, label, col, i)
        stats = data("routes")["reports"][tag][-1]
        g.label(407, 493 + i * 132, "横向半径  " + ("0 m" if i else "32 m"), 20, TEXT)
        g.label(407, 532 + i * 132, f"耗剂  {stats['leg_propellant_kg']:.2f} kg", 22, col, bold=True)
    for i, (a, b) in enumerate([(0, 1), (-1, 0), (0, -1), (1, 0)]):
        g.marker(x + r * a, y + r * b, TEAL, 5.7, 0, WHITE)
        g.label(
            x + (r + 34) * a,
            y + (r + 22) * b,
            ["8, 24 s", "12 s", "16 s", "20 s"][i],
            18,
            MUTED,
            align="center",
        )
    g.arrow(x - 56, y + 109, x - 73, y + 98, TEAL, 3.4, 10)
    g.label(x - 11, y - 22, "原点", 18, BLUE, align="right")
    g.line(693, 415, 693, 710, GRID, 1.5)
    z = fleet("route-scissors-a")
    other = fleet("route-scissors-b")
    d = np.array(z["com"]) - np.array(other["com"])
    a = Axes(g, 848, 477, 542, 170, (5, 33.4), (-48, 48))
    a.grid([6, 12, 18, 24, 30], [-40, 0, 40], xtitle="时间 / s", ytitle="位置差 / m")
    a.hline(0, TEXT, 1.3, ())
    for j, (s, col, dash) in enumerate(
        [("前后", TEAL, ()), ("左右", RUST, (10, 5)), ("高度", BLUE, (3, 5))]
    ):
        g.key(855 + 164 * j, 422, s, col, dash=dash)
        a.plot(z["t"], d[:, j], col, 3.2, dash)
    for _i, t in enumerate(data("routes")["reports"]["pair"]["lead_changes_s"]):
        g.marker(*a.point(t, 0), TEAL, 6, 0, WHITE)
        g.label(a.X(t), a.Y(-12), f"{t:g}", 18, TEXT, halo=WHITE, align="center")
    g.save()
