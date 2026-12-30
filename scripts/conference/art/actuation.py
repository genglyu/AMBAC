"""Coupled maneuver readouts. These compare program outcomes, not host times."""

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
    PALEGOLD,
    PETROL,
    RED,
    RIGS,
    RUST,
    TEAL,
    TEXT,
    WHITE,
    Axes,
    Figure,
    data,
    fleet,
)
from scripts.conference.atlas_data import HZ
from scripts.conference.selection import table

LABELS = {"limbs": "纯肢体", "jets": "仅喷口", "both": "同时使用", "allow": "允许联合"}
PENS = {"limbs": TEAL, "jets": BLUE, "both": RUST, "allow": INK}


def simultaneous():
    g = Figure("simultaneous", 695)
    g.title(6, 24, "a", "铁球的三次转姿，按物理时间对齐", 797)
    g.title(847, 24, "b", "剩余角与推进剂消耗", 549)
    c = data("showcase")["vehicles"]["ball"]
    g.label(90, 80, "动作 / 关断", 20, MUTED, align="center")
    times = [0.76, 1.52, 2.28]
    for j, t in enumerate(times):
        x = 184 + j * 212
        if j == 2:
            g.rect(x, 55, 211, 630, PALE)
        g.label(x + 105, 80, f"{t:.2f} s", 22, INK, align="center", bold=True)
    a = Axes(g, 918, 120, 494, 181, (0, 4.5), (0, 40))
    a.grid([0, 1, 2, 3, 4], [0, 10, 20, 30, 40], ytitle="剩余角 / °")
    b = Axes(g, 918, 433, 494, 177, (0, 4.5), (0, 7))
    b.grid([0, 1, 2, 3, 4], [0, 2, 4, 6], xtitle="自起动经过的时间 / s", ytitle="累计等效耗剂 / kg")
    for ax in [a, b]:
        ax.vline(2.28, RUST, 1.8, (5, 4))
    g.label(a.X(2.28), a.Y(36), "2.28 s", 19, RUST, bold=True, halo=WHITE, align="center")
    programs = data("direct")["trials"] + data("renewed")["trials"]
    for i, mode in enumerate(("limbs", "both", "jets")):
        z = fleet("observed-joint-ball-" + mode)
        choice = c[mode]
        T = choice["ticks"] / HZ
        col = PENS[mode]
        y = 106 + i * 194
        g.line(5, y, 817, y, GRID, 1.5)
        g.label(87, y + 43, LABELS[mode], 23, col, align="center", bold=True)
        g.label(87, y + 88, f"{T:.2f} s", 26, INK, align="center", bold=True)
        g.label(
            87,
            y + 148,
            f"{choice['work_kJ']:.1f} kJ" if mode != "jets" else "≈ 0 kJ",
            20,
            MUTED,
            align="center",
        )
        for j, t in enumerate(times):
            x = 184 + j * 212
            meta, proj = g.plate(f"sync-{mode}-{j}", x + 15, y, 180, 161, group="joint")
            if meta["spec"]["time"] != t or z["t"][-1] < t:
                raise ValueError("Unmatched pose")
            for d in meta["ports"]:
                if d["value"] > 0.15:
                    xp, yp = proj(d["p"])
                    g.circle(xp, yp, 5.0, WHITE, col, 2.2)
                    g.circle(xp, yp, 1.8, col)
            err = np.interp(t, z["t"], z["error"])
            g.label(
                x + 105,
                y + 170,
                "< 0.001°" if err < 0.001 else f"{err:.2f}°",
                21,
                col,
                align="center",
                bold=True,
            )
            if t <= T:
                g.marker(*a.point(t, err), col, 5.4, i, WHITE)
        dash = [(9, 4), (), (3, 5)][i]
        g.key([873, 1055, 1268][i], 77, LABELS[mode], col, dash=dash, size=20)
        g.label(
            [936, 1109, 1349][i],
            384,
            f"{choice['kg']:.3f} kg" if mode != "limbs" else "关阀",
            21,
            col,
            bold=True,
            align="center",
        )
        mask = np.array(z["t"]) <= T
        a.plot(np.array(z["t"])[mask], np.array(z["error"])[mask], col, 3.6, dash)
        g.marker(*a.point(T, 0), col, 6, i)
        source = next(
            r
            for r in programs
            if r["study"] == choice["source"].split("/")[0]
            and r["axis"] == 8
            and r["settings"]["key"] == "ball"
            and r["settings"]["mode"] == mode
        )
        u = source["commands"]
        dt = np.asarray(u["ticks"]) / HZ
        t = np.r_[0, np.cumsum(dt)]
        w = np.r_[0, np.cumsum(np.asarray(u["valves_N"]).sum(0) * dt) / (9.80665 * 2000)]
        if not np.allclose([t[-1], w[-1]], [T, choice["kg"]]):
            raise ValueError("Impulse discrepancy")
        b.plot(t, w, col, 3.6, dash)
        g.marker(*b.point(T, w[-1]), col, 6, i)
    g.line(5, 688, 817, 688, GRID, 1.5)
    g.save()


def gains():
    d = data("selection")
    counts = table(d)
    delta = counts[:, :, :2].min(axis=2) - counts[:, :, 2]
    g = Figure("gains", 526)
    g.title(5, 24, "a", "同时摆动与点火，能否超过两种单独方案中的快者", 850)
    g.label(1436, 24, "单位为控制周期，每个周期 40 ms", 21, TEXT, align="right")
    g.line(6, 53, 1435, 53, INK, 1.8)
    base = 154
    widths = 42
    g.label(7, 83, "方向编号", 20, MUTED)
    for j in range(26):
        x = base + widths * j
        if j == 8:
            g.rect(x - 1, 57, widths, 355, None, INK, 2)
        g.label(x + 20, 83, f"{j:02d}", 19, INK if j == 8 else MUTED, align="center", bold=j == 8)
    g.label(1345, 83, "严格提前", 20, MUTED, align="center")
    for i, k in enumerate(RIGS):
        y = 142 + i * 58
        g.label(6, y, NAMES[k], 21, INK, bold=True)
        for j, x in enumerate(delta[i]):
            l = base + widths * j + 1
            if not np.isfinite(x):
                g.rect(l, y - 23, 38, 46, WHITE, GRID)
                g.line(l + 6, y + 15, l + 32, y - 15, MUTED, 1.7)
                continue
            shades = [
                (HAZE, MUTED),
                (PALE, PETROL),
                (TEAL, WHITE),
                (PETROL, WHITE),
                ("#fbe6de", RED),
                ("#aa4229", WHITE),
            ]
            index = (
                0
                if x == 0
                else 1
                if x == 1
                else 2
                if 1 < x < 10
                else 3
                if x >= 10
                else 4
                if x > -6
                else 5
            )
            col, fg = shades[index]
            g.rect(l, y - 23, 38, 46, col)
            g.label(
                l + 19,
                y,
                ("+" if x > 0 else "−") + str(int(abs(x))) if x else "=",
                18.7,
                fg,
                align="center",
                bold=x != 0,
                limit=36,
            )
        n = int(np.sum(delta[i] > 0))
        g.label(1344, y, f"{n} / 26", 23, PETROL if n else INK, bold=True, align="center")
    g.line(6, 417, 1435, 417, INK, 1.8)
    for x, lab, col, fg, mark in [
        (12, "提前 66 项", TEAL, WHITE, "+"),
        (263, "持平 43 项", HAZE, MUTED, "="),
        (503, "更慢 20 项", "#aa4229", WHITE, "−"),
        (752, "缺少 1 项", WHITE, MUTED, "／"),
    ]:
        g.rect(x, 443, 34, 34, col, GRID, 1.3)
        g.label(x + 17, 459, mark, 20, fg, align="center", bold=True)
        g.label(x + 49, 459, lab, 21, TEXT)
    g.label(1434, 459, "允许关阀或锁形后，66 项提前，64 项持平", 21, INK, align="right", bold=True)
    g.label(
        9,
        506,
        "方框标出主任务。每列是一个归一化方向，第 i 列和第 25−i 列指向相反。等号表示关断时刻相同。",
        20,
        MUTED,
    )
    g.save()


def coordinated():
    from ambac.twin.control.spline_clock import clamped

    archive = data("coordination")
    recs = archive["results"]
    raw = data("repath")["results"]
    g = Figure("coordinated", 683)
    g.title(5, 24, "a", "22 条原先超时的纯肢体路线", 680)
    g.title(741, 24, "b", "食人魔机动舱 11 号方向，六轴同时运动", 684)
    g.line(711, 58, 711, 666, GRID, 1.7)
    left = Axes(g, 99, 123, 563, 442, (12, 50), (10, 50))
    left.area(12, 18, MIST)
    g.rect(left.l, left.Y(18), left.w, left.b - left.Y(18), PALE)
    left.grid(
        [15, 20, 25, 30, 35, 40, 45, 50],
        [10, 15, 20, 25, 30, 35, 40, 45, 50],
        xtitle="原路线用时 / s",
        ytitle="新路线用时 / s",
    )
    left.plot([12, 50], [12, 50], MUTED, 2, (8, 6))
    left.hline(18, TEAL, 2.3)
    left.vline(18, MUTED, 1.5)
    g.key(91, 78, "食人魔机动舱", TEAL, kind=0)
    g.key(315, 78, "吉翁号", BLUE, kind=1)
    g.key(478, 78, "新旧等时", MUTED, dash=(8, 6))
    for i in recs:
        x = left.X(i["original"]["duration_s"])
        y = left.Y(i["replanned"]["duration_s"])
        og = i["key"].startswith("oggo")
        g.marker(x, y, TEAL if og else BLUE, 6, 0 if og else 1, WHITE)
        if i["key"] == "oggo-11":
            g.circle(x, y, 10, edge=RUST, lw=2.4)
            g.line(x, y + 10, x, y + 31, RUST, 1.8)
            g.label(x, y + 48, "11", 19, RUST, align="center", bold=True)
    g.label(
        left.X(39.6),
        left.Y(14.35),
        "8 项赶上 18 s 时限",
        22,
        PETROL,
        bold=True,
        align="center",
        halo=PALE,
    )
    g.label(left.X(14.2), left.Y(44.6), "22 项均提前", 22, INK, bold=True, halo=WHITE)
    g.label(left.X(14.2), left.Y(41.3), "中位用时 26.40 → 21.90 s", 21, TEXT, halo=WHITE)
    g.label(381, 658, "两次均从相同初态出发，关节末姿自由", 19, MUTED, align="center")
    case = next(r for r in recs if r["key"] == "oggo-11")
    old = data("shapes")["trajectories"]["oggo-11"]["offsets_rad"]
    new = next(r for r in raw if r["key"] == "oggo-11")["stages"][-1]["offsets_rad"]
    g.key(808, 77, "各轴归一化路径导数的绝对值", MUTED, dash=())
    g.key(1184, 77, "逐点最大值", RUST, dash=())
    speed = archive["rate_rad_s"]["oggo"]
    for i, u in enumerate((old, new)):
        y = 121 + 267 * i
        a = Axes(g, 811, y + 31, 597, 158, (0, 1), (0, 43))
        a.grid(
            [0, 0.2, 0.4, 0.6, 0.8, 1],
            [0, 10, 20, 30, 40],
            ytitle="导数 / s",
            xtitle="路径相位" if i else None,
        )
        s = np.linspace(0, 1, 2201)
        q = np.abs(clamped(np.array(u) / speed)(s, 1))
        maximum = q.max(1)
        with g.clip(a.l, a.t, a.w, a.h):
            g.path(
                [a.point(0, 0), *zip(a.X(s), a.Y(maximum), strict=True), a.point(1, 0)],
                col=None,
                fill=PALEGOLD,
                close=True,
            )
        for z in q.T:
            a.plot(s, z, MUTED, 1.45, opacity=0.86)
        a.plot(s, maximum, RUST, 2.9)
        rec = case[["original", "replanned"][i]]
        g.label(
            795, y - 2, ["原路线", "新路线"][i] + f"   {rec['duration_s']:.2f} s", 22, INK, bold=True
        )
        g.label(
            1417,
            y - 2,
            f"六轴总和 {np.mean(rec['sum_s']):.2f} s     包络面积 {np.mean(rec['parallel_s']):.2f} s",
            20,
            RUST,
            align="right",
            bold=True,
        )
    g.save()


def split():
    """Path decomposition and actuator removals answer different questions."""
    rows = {
        r["label"]: r["replays"][-1]
        for r in data("turn_split")["trials"]
        if r["label"].endswith("-08-both")
    }
    g = Figure("split", 669)
    g.title(6, 24, "a", "沿实际机身路径，累积到目标轴的转角 / °", 670)
    g.key(740, 24, "合计", INK, dash=(7, 4))
    g.key(920, 24, "关节运动项", TEAL, dash=())
    g.key(1170, 24, "总角动量项", RUST, dash=())
    g.line(6, 54, 1435, 54, INK, 1.65)
    left, width = 164, 253
    g.label(6, 86, "第 08 轴", 21, MUTED)
    g.label(6, 124, "关断时间", 20, MUTED)
    g.label(6, 363, "时间 / 各自时长", 19, MUTED)
    for y, label, color in [
        (414, "关节运动项", TEAL),
        (452, "总角动量项", RUST),
        (556, "关阀后角差", TEXT),
        (597, "锁形后角差", TEXT),
        (638, "锁形后角速率", TEXT),
    ]:
        g.label(6, y, label, 20, color, bold=y < 500)
    g.line(6, 388, 1435, 388, GRID, 1.7)
    g.line(6, 477, 1435, 477, GRID, 1.7)
    g.title(6, 514, "b", "保留原控制时钟，分别撤去喷口推力或固定关节", 750)
    g.label(1433, 514, "记录撤力后两秒内的最大值", 20, MUTED, align="right")
    for j, k in enumerate(RIGS):
        row = rows[k + "-08-both"]
        v = np.vstack((np.zeros((1, 2)), row["progress_deg"]))
        ctr = left + width * (j + 0.5)
        g.label(ctr, 86, NAMES[k], 22, INK, bold=True, align="center")
        g.label(ctr, 124, f"{(len(v) - 1) / HZ:.2f} s", 22, INK, align="center")
        ax = Axes(g, ctr - 100, 159, 200, 182, (0, 1), (-5, 32))
        ax.grid([0, 0.5, 1], [0, 10, 20, 30], fmtx=lambda x: f"{int(x * 100)}%", ylabels=j == 0, size=18)
        ax.hline(0, MUTED, 1.2, ())
        x = np.linspace(0, 1, len(v))
        if v.min() < -5 or v.max() > 32:
            raise ValueError("Axis crop")
        ax.plot(x, v[:, 0], TEAL, 4.6)
        ax.plot(x, v[:, 1], RUST, 4.5)
        ax.plot(x, v.sum(axis=1), INK, 2.5, (7, 4))
        for col, y, num in ((TEAL, 414, v[-1, 0]), (RUST, 452, v[-1, 1])):
            lab = "< 0.001°" if 0 < num < 0.001 else f"{num:.2f}°"
            g.label(ctr, y, lab, 22, col, bold=True, align="center")
        for y, source, key, unit in [
            (556, "valves", "error_deg", "°"),
            (597, "joints", "error_deg", "°"),
            (638, "joints", "hold_rate_deg_s", "°/s"),
        ]:
            a = row[source]
            if "interrupted" in a:
                if a["interrupted"] != "Smooth path needs contact feedback":
                    raise ValueError("Unexpected interruption")
                label = "接触中断"
            else:
                label = ("< 0.001" if a[key] < 0.001 else f"{a[key]:.2f}") + unit
            g.label(
                ctr,
                y,
                label,
                21,
                TEAL if a["passed"] else RED if not label.startswith("<") else TEXT,
                align="center",
            )
    g.line(6, 665, 1435, 665, INK, 1.6)
    g.save()


def budgets():
    """Raw paired outcomes at each motor power, then a change of starting point."""
    from scripts.conference import power_menu as pm

    pairs = pm.paired()
    g = Figure("budgets", 692)
    g.title(6, 24, "a", "相同关节功率上限、相同初值，点火并摆动能提前几拍", 820)
    g.label(1432, 24, "每拍 40 ms　· 表示等时　斜线表示缺解", 20, TEXT, align="right")
    g.line(6, 52, 1434, 52, INK, 1.6)
    x0, dx = 303, 43.5
    for x, t in [(8, "机体"), (103, "限值 / kW"), (215, "初值")]:
        g.label(x, 82, t, 19, MUTED)
    for i in range(26):
        g.label(
            x0 + dx * (i + 0.5),
            82,
            f"{i:02d}",
            19,
            INK if i == 4 else MUTED,
            align="center",
            bold=i == 4,
        )
    for j, k in enumerate(RIGS[:2]):
        subset = [p for p in pairs if p[0]["vehicle"] == k]
        primary = [p[0] for p in subset if p[0]["budget"] == "rated"]
        half = [p for p in subset if p[0]["budget"] == "half"]
        for h, case in enumerate((primary, [p[0] for p in half], [p[1] for p in half])):
            y = 129 + j * 152 + h * 48
            if h == 1:
                g.label(6, y, NAMES[k], 22, INK, bold=True)
            g.label(162, y, f"{case[0]['cap_kW']:,.0f}", 20, INK, align="center")
            g.label(243, y, ("无上限", "无上限", "参考值")[h], 20, TEXT, align="center")
            for i, r in enumerate(case):
                if i != r["axis"]:
                    raise ValueError("Unexpected direction order")
                x = x0 + i * dx
                n = pm.gain(r)
                if n is None:
                    g.rect(x + 1, y - 21, 40, 41, WHITE, GRID)
                    g.line(x + 10, y + 13, x + 30, y - 13, MUTED, 2)
                    continue
                bg, fg = [(HAZE, MUTED), (PALE, PETROL), (TEAL, WHITE), (RUST, WHITE)][
                    0 if not n else 1 if n == 1 else 2 if n > 1 else 3
                ]
                g.rect(x + 1, y - 21, 40, 41, bg)
                g.label(
                    x + 21,
                    y,
                    "·" if n == 0 else f"{n:+d}".replace("-", "−"),
                    24 if not n else 20,
                    fg,
                    bold=True,
                    align="center",
                )
        g.line(6, 253 + 152 * j, 1434, 253 + 152 * j, GRID if not j else INK, 1.7)
    g.rect(x0 + dx * 4 - 1, 307, 44, 94, None, INK, 2)
    g.title(6, 441, "b", "扎古 04 轴　保持 488 kW 上限，改变两种方法的共同初值", 805)
    g.label(1435, 441, "时长 / s　越短越快", 20, TEXT, align="right")
    g.key(315, 484, "原路放慢", MUTED, kind=2)
    g.key(540, 484, "纯肢体重解", TEAL)
    g.key(800, 484, "同时使用重解", RUST, kind=1)
    g.label(1335, 484, "差距", 20, MUTED, align="center")
    x = 268
    for t in np.arange(0, 2.51, 0.5):
        xpos = x + 361 * t
        g.line(xpos, 516, xpos, 647, GRID, 1.3)
        g.label(xpos, 671, "起动" if not t else f"{t:g}", 19, MUTED, align="center")
    g.label(6, 671, "驱动段时长 / s", 19, MUTED)
    for j, r in enumerate(
        next(p[:2] for p in pairs if p[0]["vehicle"] == "zaku" and p[0]["axis"] == 4 and p[1])
    ):
        y = 543 + j * 74
        g.label(6, y, ["从无上限解开始", "从参考功率解开始"][j], 21, INK, bold=True)
        g.label(1335, y, f"{pm.gain(r)} 拍", 22, INK, align="center", bold=True)
        t = [r[k + "_s"] for k in ("both", "limbs", "dilate")]
        g.line(x, y, x + t[-1] * 361, y, HAZE, 4)
        g.line(x + t[0] * 361, y, x + t[1] * 361, y, INK, 2.7)
        for i, (col, kind) in enumerate(((RUST, 1), (TEAL, 0), (MUTED, 2))):
            xp = x + t[i] * 361
            g.marker(xp, y, col, 7, kind)
            labx = xp + ([-20, 0, 20][i] if j else 0)
            g.label(
                labx,
                y + (23 if i == 1 else -21),
                f"{t[i]:.2f}",
                20,
                col,
                bold=True,
                align="center",
                halo=WHITE,
            )
    g.save()
