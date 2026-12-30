"""Measured acceleration fields, closed shape experiment and external interactions."""

import numpy as np
from scipy.spatial import cKDTree

from ambac.twin.envelope import grid
from scripts.conference.art.plot import (
    BLUE,
    FILM,
    GOLD,
    GRID,
    HAZE,
    INK,
    MIST,
    MUTED,
    NAMES,
    PALEGOLD,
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
    archive,
    cairo,
    data,
    fleet,
    table,
)
from scripts.conference.time_labels import stamp

BINS = (0.125, 0.25, 0.5, 1, 2, 4)
RAMP = ("#e6f1f5", "#a9d7d9", "#4fa7a4", "#126672", "#233452", "#b75121", "#761930")


def hemisphere(grid_size=800):
    """Nearest recorded axis for each pixel of an equal-area Hammer projection."""
    d, _, _ = grid(data("fields")["level"])
    h = grid_size // 2
    y, x = np.mgrid[:h, :grid_size]
    u, v = (
        (x + 0.5 - grid_size / 2) * 4 * np.sqrt(2) / grid_size,
        (h / 2 - y - 0.5) * 4 * np.sqrt(2) / grid_size,
    )
    sel = u * u / 8 + v * v / 2 <= 1
    u, v = u[sel], v[sel]
    z = np.sqrt(1 - u * u / 16 - v * v / 4)
    phi = np.arcsin(z * v)
    lon = 2 * np.arctan2(z * u, 4 * z * z - 2)
    w = np.column_stack((np.cos(phi) * np.cos(lon), np.cos(phi) * np.sin(lon), np.sin(phi)))
    return sel, cKDTree(d).query(w)[1]


def draw_map(g, x, y, radius, selection, samples):
    sel, nearest = selection
    h, w = sel.shape
    pixels = np.zeros((h, w), np.uint32)
    colors = np.array([int("ff" + t[1:], 16) for t in RAMP], np.uint32)
    pixels[sel] = colors[np.searchsorted(BINS, np.asarray(samples)[nearest], side="right")]
    surface = cairo.ImageSurface.create_for_data(pixels, cairo.FORMAT_ARGB32, w, h)
    ctx = g.c
    ctx.save()
    ctx.translate(x - radius, y - radius / 2)
    ctx.scale(2 * radius / w, 2 * radius / w)
    ctx.set_source_surface(surface)
    ctx.paint()
    ctx.restore()

    def point(lon, lat):
        q = np.sqrt(1 + np.cos(lat) * np.cos(lon / 2))
        return (x + radius * np.cos(lat) * np.sin(lon / 2) / q, y - 0.5 * radius * np.sin(lat) / q)

    poles = np.linspace(-np.pi / 2, np.pi / 2, 145)
    for lon in (-np.pi, -np.pi / 2, 0, np.pi / 2, np.pi):
        edge = abs(lon) == np.pi
        g.path(
            [point(lon, t) for t in poles],
            MUTED if edge else WHITE,
            1.5 if edge else 1.3,
            opacity=1 if edge else 0.56,
        )
    g.line(x - radius, y, x + radius, y, WHITE, 1.3, opacity=0.64)
    g.circle(x, y, 4.4, WHITE, INK, 1.7)


def fields():
    g = Figure("fields", 1132)
    selection = hemisphere()
    values = data("fields")["samples"]
    stats = {(r["id"], r["mode"]): r for r in table(FILM / "fleet/fields.csv")}
    g.title(4, 26, "a", "保持登记姿势时的平移加速度", 453)
    g.label(483, 26, "m/s²", 20, MUTED)
    for i, color in enumerate(RAMP):
        x = 578 + i * 115
        g.rect(x, 14, 115, 24, color)
        if i:
            g.label(x, 57, f"{BINS[i - 1]:g}", 19, TEXT, align="center")
    for _i, title, x in [(0, "机体", 87), (1, "立即开喷", 390), (2, "允许预转 0.5 s", 795)]:
        g.label(x, 96, title, 23, INK, bold=True, align="center")
    g.label(1097, 96, "峰值 / (m/s²)", 21, INK, bold=True, align="center")
    g.label(1308, 96, "≥ 1 m/s² 的面积", 21, INK, bold=True, align="center")
    for i, key in enumerate(RIGS):
        y = 205 + i * 187
        if i % 2:
            g.rect(0, y - 92, W, 184, MIST)
        g.line(0, y - 93, W, y - 93, GRID, 1.2)
        g.label(88, y - 14, NAMES[key], 23, INK, bold=True, align="center")
        g.label(
            88, y + 18, ["RX-78-2", "MS-06", "RB-79", "MSN-02", "MP-02A"][i], 19, MUTED, align="center"
        )
        for j, mode in enumerate(("instant", "swing")):
            draw_map(g, 390 + 405 * j, y, 170, selection, values[key + "_" + mode])
            r = stats[key, mode]
            y0 = y + 49 * j - 24.5
            col = (BLUE, TEAL)[j]
            g.label(1001, y0, ["即", "预"][j], 19, col, bold=True)
            for x, name, mx, pattern in [
                (1034, "max_m_s2", 8, "{:.2f}"),
                (1221, "area_1_pct", 13, "{:.2f}%"),
            ]:
                z = float(r[name])
                g.rect(x, y0 - 7, 102, 14, HAZE)
                g.rect(x, y0 - 7, z / mx * 102, 14, col)
                g.label(x + 112, y0, pattern.format(z), 19, col, bold=True)
    g.line(0, 1048, W, 1048, GRID, 1.5)
    g.circle(84, 1089, 6, WHITE, INK, 2)
    g.label(103, 1089, "前方朝中心，后方在两边，上方朝北极，左舷在图的右半侧", 20, TEXT)
    g.key(863, 1089, "即刻状态", BLUE, 1)
    g.key(1080, 1089, "允许提前调整喷口指向", TEAL, 1)
    g.save()


def twelve():
    g = Figure("twelve", 607)
    g.title(5, 25, "a", "分级力矩组的四条复位轨迹", 699)
    g.title(752, 25, "b", "同一时钟上的目标角差与最大力矩利用率", 660)
    labels = ("最快", "最省推进剂", "最低负荷", "最少正功")
    a = Axes(g, 822, 116, 570, 159, (-0.25, 18.25), (-1, 50))
    b = Axes(g, 822, 355, 570, 175, (-0.25, 18.25), (-2, 102))
    a.grid(range(0, 19, 3), range(0, 51, 10), ytitle="角差 / °")
    b.grid(range(0, 19, 3), range(0, 101, 20), ytitle="力矩利用率 / %", xtitle="动作时间 / s")
    for j, t in enumerate(("初始", "动作中点", "复位")):
        g.label(244 + 171 * j, 66, t, 20, TEXT, bold=True, align="center")
    for i, key in enumerate(("time", "fuel", "load", "work")):
        z = archive("mech-" + key)
        y = 149 + 127 * i
        if not i % 2:
            g.rect(2, y - 62, 682, 124, MIST)
        col = (BLUE, TEAL, VIOLET, RUST)[i]
        dash = ((), (9, 3), (4, 3), (12, 4, 3, 4))[i]
        g.line(16, y - 15, 43, y - 15, col, 3, dash)
        g.label(50, y - 15, labels[i], 20, col, bold=True)
        g.label(50, y + 17, f"{z['end']:.2f} s", 20, INK)
        for j in range(3):
            g.plate(f"reset-{i}-{j}", 181 + 171 * j, y - 63, 126, 126, group="limits")
        a.plot(z["t"], z["err"], col, 3, dash)
        b.plot(z["t"], np.max(z["util"], axis=1), col, 3, dash)
        g.marker(*a.point(z["end"], 0), col, 5, i)
    g.label(1096, 71, "标记表示动作结束，不含后续 2 s 的检查", 20, TEXT, align="center")
    g.label(1096, 327, "每一时刻取 12 个关节中的最大值", 20, TEXT, align="center")
    g.save()


def wire():
    g = Figure("wire", 930)
    g.title(4, 23, "a", "吉翁号机身跟随视角", 598)
    g.label(1415, 23, "各帧独立缩放，标尺均为 5 m", 20, MUTED, align="right")
    g.rect(0, 57, W, 236, MIST)
    z = archive("zeong")["latest"]["turn"]["turn"]
    for i, tag in enumerate(("双手弹出", "两手到位", "母机改向", "左侧捕获", "右侧捕获", "完成锁合")):
        x = i * 240
        if i:
            g.line(x, 64, x, 357, GRID, 1.2)
        p, _ = g.plate(f"wire-{i}", x + 3, 61, 234, 218, group="limits")
        unit = 5 * 218 / p["lens"]["span"]
        g.line(x + 16, 281, x + 16 + unit, 281, PETROL, 2.4)
        for a in (0, unit):
            g.line(x + 16 + a, 276, x + 16 + a, 286, PETROL, 2.4)
        g.label(x + 120, 314, stamp(p["spec"]["time"]), 21, INK, bold=True, align="center")
        g.label(x + 120, 343, tag, 20, TEXT, align="center")
    g.title(4, 400, "b", "惯性系航迹，俯视", 457)
    g.title(537, 400, "c", "两侧放缆长度与母机角速率", 703)
    a = Axes(g, 120, 465, 288, 396, (-5, 47.8), (-44.6, 28))
    a.grid(
        [0, 10, 20, 30, 40], [-40, -30, -20, -10, 0, 10, 20], xtitle="前向 x / m", ytitle="左向 y / m"
    )
    t = np.asarray(z["t"])
    for i, (tag, col) in enumerate([("母机", INK), ("左手", TEAL), ("右手", RUST)]):
        g.key(72 + 125 * i, 437, tag, col, i)
        p = np.array(z["tracks"][i])
        a.plot(p[:, 0], p[:, 1], col, 3)
        for s in (0, 20.2, 32, 62.68):
            j = np.argmin(abs(t - s))
            g.marker(*a.point(*p[j, :2]), col, 5.6, i)
        for s in (18, 41):
            j = np.argmin(abs(t - s))
            g.tip(*a.point(*p[j - 3, :2]), *a.point(*p[j, :2]), col, 11)
    a.fig.label(a.X(0), a.Y(-4), "起点", 19, INK, align="center", halo=WHITE)
    x, y = a.point(*np.array(z["tracks"][0])[-1, :2])
    g.label(x - 15, y, "锁合", 19, INK, align="right", halo=WHITE)
    for m, name, top, ylim, yticks in [
        (0, "放缆长度 / m", 473, 26, range(0, 26, 5)),
        (1, "角速率 / (°/s)", 712, 1.44, [0, 0.4, 0.8, 1.2]),
    ]:
        b = Axes(g, 635, top, 755, 149 if not m else 149, (-0.1, 63), (-0.03 * ylim, ylim))
        b.area(53.28, 56.36, PALEGOLD)
        b.grid([0, 10, 20, 30, 40, 50, 60], yticks, xtitle="弹出后时间 / s" if m else None, ytitle=name)
        for s in (22.2, 22.6):
            b.vline(s, MUTED, 1, (4, 4))
        if m:
            b.plot(t, z["spin"], INK, 3)
            g.label(b.X(22.4), top - 25, "开始回收", 19, MUTED, align="center")
            g.label(b.X(55), top - 25, "两侧先后捕获", 19, GOLD, align="center")
            g.label(
                b.X(62.68),
                b.Y(z["spin"][-1]) - 25,
                "0.84°/s",
                19,
                INK,
                bold=True,
                align="right",
                halo=WHITE,
            )
        else:
            for side, col, dash in [("l", TEAL, ()), ("r", RUST, (8, 4))]:
                b.plot(t, z["lines"][side]["paid"], col, 3, dash)
            g.key(1036, 437, "左手", TEAL, dash=())
            g.key(1179, 437, "右手", RUST, dash=(8, 4))
    g.save()


def landing():
    g = Figure("landing", 806)
    g.title(4, 27, "a", "高达原地蹲起与落地", 491)
    g.label(1431, 27, "名义制动，无推力损失。截帧在质心附近居中，未画喷流。", 20, MUTED, align="right")
    g.rect(0, 61, W, 218, MIST)
    v = fleet("observed-vertical")
    for i, tag in enumerate(("站立", "下蹲", "离地", "最高点", "下降", "接地", "屈膝", "复归")):
        x = i * 180
        if i:
            g.line(x, 66, x, 345, GRID, 1.2)
        p, at = g.plate(f"vertical-{i}", x + 5, 60, 170, 219, group="limits")
        u, y = at(p["com"])
        g.circle(u, y, 5, WHITE, TEAL, 2)
        g.label(x + 90, 302, stamp(v["t"][i]), 21, INK, bold=True, align="center")
        g.label(x + 90, 333, tag, 20, TEXT, align="center")
    g.title(5, 393, "b", "制动推力损失 10% 的落地对照", 688)
    g.key(930, 393, "保持参考时序", RUST, dash=(8, 4))
    g.key(1154, 393, "关断后重算腿部动作", TEAL, dash=())
    for i, k in enumerate(("rx78", "zaku")):
        left = i * 727
        g.label(left + 110, 447, NAMES[k], 24, INK, bold=True)
        g.label(left + 408, 447, "双足竖直支撑力与自重之比", 21, TEXT, align="center")
        a = Axes(g, left + 90, 481, 601, 242, (-25, 155), (0.3, 900), logy=True)
        a.grid(
            [-20, 0, 20, 40, 60, 80, 100, 120, 140],
            [0.3, 1, 3, 10, 30, 100, 300, 900],
            xtitle="相对计划接地时刻 / ms",
            fmtx=lambda x: str(x).replace("-", "−"),
        )
        a.vline(0, INK, 1.8, (6, 5))
        for j, mode, col in [(0, "fixed10", RUST), (1, "retime10", TEAL)]:
            record = data("contact")["traces"][k + "_" + mode]
            y = np.asarray(record["weight"])
            x = np.arange(len(y)) * record["dt_ms"] + record["start_ms"]
            a.plot(x, np.clip(y, 0.22, 1e4), col, 3.5, () if j else (8, 4))
            ix = np.argmax(y)
            u, v = a.point(x[ix], y[ix])
            g.marker(u, v, col, 5.5, 1 if j else 0)
            if j:
                g.path([(u, v), (u + 38, v - 42), (u + 99, v - 42)], col, 1.8)
                g.label(u + 107, v - 42, f"{y[ix]:.1f}", 21, col, bold=True, halo=WHITE)
            else:
                g.label(u + 16, v - 5, f"{y[ix]:.1f}", 21, col, bold=True, halo=WHITE)
    g.save()
