"""Link trajectory plates to estimation and paired evaluation of learned advice."""

import gzip
import json
import math

import numpy as np

from scripts.conference.art.plot import (
    BLUE,
    FOLDER,
    GRID,
    INK,
    MUTED,
    PALE,
    RUST,
    TEAL,
    TEXT,
    VIOLET,
    WHITE,
    Figure,
    data,
)
from scripts.conference.media import OUT, read


def recorded(stem):
    return read(OUT / "replay" / f"{stem}.json")


def contact(index, method="transfer"):
    return recorded(f"response-learning-{index}-{method}")


def trials(scope):
    with gzip.open(FOLDER / "learning" / (scope + ".json.gz"), "rt") as src:
        return json.load(src)["items"]


def updates(z):
    return [(z["estimate"]["com_time_s"], z["estimate"]["payload_kg"])] + [
        (r["t_s"], r["payload_kg"]) for r in z["reviews"] if r["updated"]
    ]


def learning_open():
    f = Figure("learning_open", 387)
    z = contact(3)
    y = recorded("fuel-zeong")
    f.title(4, 22, "(a)", "缺臂后推物")
    f.title(349, 22, "(b)", "从相对运动估计物体质量")
    f.title(890, 22, "(c)", "相同的 30° 转姿与 18 s 时限")
    f.line(321, 5, 321, 380, GRID, 1.6)
    f.line(862, 5, 862, 380, GRID, 1.6)
    meta, at = f.plate("push-3", 4, 35, 295, 311, group="learning")
    cx, cy = at(meta["com"])
    f.circle(cx, cy, 6, WHITE, TEAL, 2.8)
    f.line(cx + 6, cy, 238, 155, TEAL, 1.6)
    f.label(303, 138, "系统质心", 19, TEAL, align="right")
    # The amber sphere and the arm are sampled at the same time.
    f.label(15, 148, "物体", 19, RUST)
    f.arrow(40, 164, *at((306, 493)), RUST, 1.8, 9)
    f.label(160, 362, f"高达  ·  {z['t'][-1]:.2f} s  ·  右臂施力", 20, TEXT, align="center")

    def tx(t):
        return 411 + 392 * t / z["t"][-1]

    def ty(m):
        return 308 - (m - 4720) * 5.62

    true = z["scene"]["attachment"]["mass_kg"]
    f.label(350, 55, "kg", 19, MUTED)
    f.key(411, 56, "观测估计", TEAL)
    f.key(588, 56, f"仿真真值  {true:,.1f}", RUST, dash=(6, 6))
    for m in [4720, 4730, 4740, 4750, 4760]:
        f.label(400, ty(m), m, 18, MUTED, align="right")
        f.line(tx(0), ty(m), tx(1.4), ty(m), GRID, 1.2)
    for t in [0, 0.24, 0.8, 1.2, 1.4]:
        f.line(tx(t), 308, tx(t), 314, MUTED, 1.4)
        f.label(tx(t), 328, f"{t:g}", 18, MUTED, align="center")
    f.line(tx(0), ty(true), tx(1.4), ty(true), RUST, 2.4, (6, 6))
    last = None
    for t, m in updates(z):
        if last is not None:
            f.line(tx(t), ty(last), tx(t), ty(m), TEAL, 2.4)
        last = m
    for (t, m), end in zip(updates(z), [r[0] for r in updates(z)[1:]] + [1.4], strict=True):
        f.line(tx(t), ty(m), tx(end), ty(m), TEAL, 3)
        f.marker(tx(t), ty(m), TEAL, 5.3, fill=WHITE)
    f.label(tx(0.24) + 14, ty(updates(z)[0][1]) - 19, f"{updates(z)[0][1]:,.1f}", 19, TEAL)
    f.label(tx(1.4), ty(last) + 21, f"{last:,.1f}", 19, TEAL, align="right")
    f.label(606, 362, "执行时间（s）", 20, TEXT, align="center")
    f.plate("cycle-zeong-5", 874, 32, 205, 198, group="learning")
    for i, (label, col) in enumerate(
        zip(("肢体", "反作用轮", "喷口产生的总角动量"), (TEAL, BLUE, RUST), strict=True)
    ):
        f.rect(1097, 72 + i * 43, 19, 19, col)
        f.label(1132, 81 + i * 43, label, 21, col, bold=True)
    for j, (name, role) in enumerate([("锁姿", "locked"), ("协同", "active")]):
        top = 227 + 54 * j
        f.label(896, top + 21, name, 21, TEXT)
        x = 956
        for angle, col in zip(y[role]["progress_deg"][-1], (TEAL, BLUE, RUST), strict=True):
            w = angle * 15.5
            if w > 0.001:
                f.rect(x, top, w - 2, 42, col)
                f.label(x + w / 2, top + 20, f"{angle:.2f}°", 21, WHITE, align="center", bold=True)
            x += w
    f.label(1158, 362, "吉翁号  ·  沿目标轴的累计转角分解", 20, TEXT, align="center")
    f.save()


def local_trials():
    rows = [t for t in trials("local") if t["task"]["suite"] == "sphere"]
    assert len(rows) == 400
    return rows


def acquisition():
    f = Figure("acquisition", 458)
    rows = local_trials()
    f.title(6, 23, "(a)", "双步长通过数  /  每类 80 项")
    f.title(459, 23, "(b)", "推拉物体的相对质量误差")
    f.title(969, 23, "(c)", "任务 003  ·  右臂推力大小")
    f.key(10, 65, "标称分配", RUST, 1)
    f.key(164, 65, "辨识与学习修正", TEAL)
    keys = ("limb", "partial", "rigid", "push", "cable")
    names = ("躯干", "左小腿", "刚性负载", "推物", "牵引")
    for j, v in enumerate(range(0, 81, 20)):
        x = 111 + 3.26 * v
        f.line(x, 97, x, 366, GRID, 1)
        f.label(x, 388, str(20 * j), 18, MUTED, align="center")
    for j, (k, name) in enumerate(zip(keys, names, strict=True)):
        y = 118 + j * 56
        part = [r for r in rows if r["task"]["family"] == k]
        f.label(8, y, name, 20, TEXT)
        for m, col, by in [("nominal", RUST, y - 11), ("transfer", TEAL, y + 11)]:
            b = sum(all(u["outcome"] == "success" for u in r["runs"][m]) for r in part)
            w = 3.26 * b
            f.rect(111, by - 7, w, 14, col)
            f.label(119 + w, by, b, 18, col, bold=True)
    f.label(206, 431, "辨识后的三种方法通过数相同", 20, MUTED, align="center")
    f.line(435, 13, 435, 442, GRID, 1.5)
    f.key(462, 65, "推物", TEAL, 0)
    f.key(582, 65, "牵引", BLUE, 1, fill=WHITE)
    f.key(703, 65, "前后相等", MUTED, dash=(5, 6))

    def lx(a):
        return 589 + (math.log10(a) + 4) * 59

    def ly(b):
        return 369 - (math.log10(b) + 4) * 50

    for a in [0.0001, 0.001, 0.01, 0.1, 1, 10]:
        f.line(lx(a), ly(0.0001), lx(a), ly(20), GRID, 1.2)
        f.line(lx(0.0001), ly(a), lx(20), ly(a), GRID, 1.2)
        f.label(lx(a) - (9 if a == 0.0001 else 0), 390, f"{a:g}", 17.5, MUTED, align="center")
        f.label(lx(0.0001) - 11, ly(a), f"{a:g}", 18, MUTED, align="right")
    f.line(lx(0.0001), ly(0.0001), lx(20), ly(20), MUTED, 2, (5, 6))
    f.label(476, 238, "末次估计误差（%）", 20, TEXT, align="center", angle=-90)
    f.label(723, 431, "试探后误差（%）", 20, TEXT, align="center")
    for r in rows:
        if r["task"]["family"] not in ("cable", "push"):
            continue
        q = r["runs"]["transfer"][-1]
        true = r["task"]["scene"]["attachment"]["mass_kg"]
        x = lx(abs(q["estimate_kg"] / true - 1) * 100)
        y = ly(abs(q["latest"]["payload_kg"] / true - 1) * 100)
        if q["interaction"] == "push":
            f.circle(x, y, 4.4, TEAL, opacity=0.76)
        else:
            f.rect(x - 3.5, y - 3.5, 7, 7, WHITE, BLUE, 1.7, opacity=0.83)
        if r["task"]["index"] == 398:
            f.circle(x, y, 9, None, RUST, 2)
            f.line(x + 3, y + 10, x + 9, y + 63, RUST, 1.7)
            f.label(930, y + 79, "398", 18, RUST, align="right", halo=WHITE)
    f.line(949, 13, 949, 442, GRID, 1.5)
    f.key(974, 65, "标称分配", RUST, dash=(7, 5))
    f.key(1147, 65, "辨识与学习修正", TEAL, dash=())
    z = contact(3)

    def tx(t):
        return 1027 + 389 * t / z["t"][-1]

    def ty(k):
        return 369 - (k - 1) * 157

    window = z["measurements"]["active_window_s"]
    end = z["t"][-1]
    f.rect(tx(end - window), ty(2.7), tx(end) - tx(end - window), ty(1) - ty(2.7), PALE)
    for k in (1, 1.4, 1.8, 2.2, 2.6):
        f.line(tx(0), ty(k), tx(end), ty(k), GRID, 1)
        f.label(1016, ty(k), f"{k:.1f}", 19, MUTED, align="right")
    f.label(978, 101, "kN", 18, MUTED)
    for t in (0, 0.4, 0.8, 1.2, 1.4):
        f.line(tx(t), ty(1), tx(t), ty(1) + 5, MUTED, 1)
        f.label(tx(t), 390, f"{t:g}", 18.5, MUTED, align="center")
    f.label(1215, 431, "执行时间（s）", 20, TEXT, align="center")
    goal = z["request"]["goal"]["force_N"] / 1000
    f.line(tx(0), ty(goal), tx(end), ty(goal), MUTED, 2.2, (3, 5))
    f.label(tx(0) + 3, ty(goal) - 21, f"目标 {goal:.3f}", 18, MUTED, halo=WHITE)
    for name, col, dash in (("nominal", RUST, (7, 5)), ("transfer", TEAL, ())):
        a = contact(3, name)
        f.path(
            [(tx(t), ty(abs(g) / 1000)) for t, g in zip(a["t"], a["force"], strict=True)], col, 3, dash
        )
    f.label(1411, ty(1.25), "验收段", 18, TEAL, align="right")
    f.save()


def experience():
    f = Figure("experience", 506)
    f.title(5, 22, "(a)", "160 项推拉  ·  学习修正相对冻结雅可比的变化")
    f.title(743, 22, "(b)", "同样缩短行程，正功和综合代价的变化相反")
    f.key(14, 62, "综合代价降低", TEAL)
    f.key(208, 62, "综合代价升高", RUST, 1, fill=WHITE)
    f.key(410, 62, "110 项无变化", MUTED, 3)
    f.line(713, 11, 713, 492, GRID, 1.4)

    def tx(a):
        return 99 + 172 * (a + 2.5)

    def ty(b):
        return 255 - 26.8 * b

    for x in [-2.5, -2, -1.5, -1, -0.5, 0, 0.5]:
        f.line(tx(x), ty(-6.3), tx(x), ty(6.3), GRID if x else MUTED, 1 if x else 1.6)
        f.label(tx(x), 446, f"{x:g}", 19, MUTED, align="center")
    for y in range(-6, 7, 2):
        f.line(tx(-2.5), ty(y), tx(0.85), ty(y), GRID if y else MUTED, 1 if y else 1.6)
        f.label(tx(-2.5) - 14, ty(y), str(y), 19, MUTED, align="right")
    f.label(24, 255, "正功差（kJ）", 21, TEXT, align="center", angle=-90)
    f.label(359, 480, "关节总行程差（rad）", 21, TEXT, align="center")
    for r in local_trials():
        if r["task"]["family"] not in ("cable", "push"):
            continue
        i = r["task"]["index"]
        a, b = (r["runs"][k][-1]["metrics"] for k in ("local", "transfer"))
        dx = b["joint_travel_rad"] - a["joint_travel_rad"]
        dy = (b["positive_work_J"] - a["positive_work_J"]) / 1000
        score = b["cutoff_s"] - a["cutoff_s"] + dy / 20 + 0.1 * dx + b["torque_frac"] - a["torque_frac"]
        if abs(score) <= 1e-10:
            continue
        x, y = tx(dx), ty(dy)
        col = TEAL if score < 0 else RUST
        f.marker(x, y, col, 5.3, 0 if score < 0 else 1, fill=col if score < 0 else WHITE)
        if i in (233, 89):
            f.circle(x, y, 10, None, col, 1.8)
            right = i == 233
            bx, by = (x - 67, y + 85) if right else (x + 15, y - 97)
            f.line(x, y + (10 if right else -10), bx, by + (-14 if right else 14), col, 2)
            f.label(bx, by, f"{i:03}", 19, col, align="center", halo=WHITE, bold=True)
    f.marker(tx(0), ty(0), MUTED, 6, 3)
    for j, (idx, kind) in enumerate([(233, "推物"), (89, "牵引")]):
        top = 50 + 227 * j
        a, b = (contact(idx, k) for k in ("local", "transfer"))
        col = TEAL if j == 0 else RUST
        f.plate(f"push-{idx}", 731, top - 3, 188, 208, group="learning")
        extra = "途中重规划一次" if j else "直接完成"
        f.label(
            933, top + 18, f"{idx:03}   {kind}     {b['t'][-1]:.2f} s     {extra}", 21, col, bold=True
        )
        f.label(1190, top + 53, "修正前", 18, MUTED, align="right")
        f.label(1409, top + 53, "修正后", 18, MUTED, align="right")
        for i, (key, label) in enumerate(
            [
                ("work", "正功（kJ）"),
                ("travel", "行程（rad）"),
                ("peak", "峰值负荷率"),
                ("cost", "综合代价"),
            ]
        ):
            y = top + 84 + 32 * i
            f.label(934, y, label, 20, TEXT)
            for u, pos in [(a, 1190), (b, 1409)]:
                m = u["measurements"]
                t = m["cutoff_s"]
                p, l, w = m["torque_frac"], m["joint_travel_rad"], m["positive_work_J"] / 1000
                cost = t + p + l / 10 + w / 20
                value = dict(work=f"{w:.2f}", travel=f"{l:.2f}", peak=f"{p:.1%}", cost=f"{cost:.3f}")
                f.label(pos, y, value[key], 20, col if u is b else INK, align="right", bold=u is b)
            f.arrow(1225, y, 1300, y, MUTED, 1.7, 9)
    f.line(745, 259, 1418, 259, GRID, 1.5)
    f.save()


def critical():
    f = Figure("critical", 618)
    f.title(7, 23, "(a)", "单臂铁球  ·  同一方向编号的两种起点")
    f.title(879, 23, "(b)", "姿态角差（°）与关断时间")
    f.key(889, 63, "原路径修正", BLUE, dash=(6, 4))
    f.key(1093, 63, "练习路径修正", TEAL, dash=())
    f.key(1310, 63, "关断", TEXT, 4)
    for i, label in enumerate(["试探前", "4 s", "8 s", "12 s"]):
        f.label(268 + i * 163, 65, label, 20, MUTED, align="center")
    for j, idx in enumerate((30, 45)):
        y0 = 93 + j * 268
        rows = [recorded(f"observed-skill-nearby-{idx}-{method}") for method in ("closest", "transfer")]
        angle = np.linalg.norm(rows[0]["summary"]["direction"])
        side = "缺左臂" if "left_arm" in rows[0]["summary"]["scene"]["limbs"] else "缺右臂"
        f.label(12, y0 + 17, f"{idx:03}   {side}", 21, INK, bold=True)
        f.label(12, y0 + 54, f"目标 {angle:.2f}°", 20, TEXT)
        f.label(12, y0 + 152, "原路径", 21, BLUE, bold=True)
        f.label(12, y0 + 190, "练习路径", 21, TEAL, bold=True)
        f.line(132, y0 + 152, 174, y0 + 91, BLUE, 1.9)
        f.line(132, y0 + 190, 174, y0 + 190, TEAL, 1.9)
        f.line(844, y0 + 6, 844, y0 + 245, GRID, 1.4)

        def tx(t):
            return 913 + t * 16.7

        def ty(d, y0=y0):
            return y0 + 195 - 4.55 * d

        for a in [0, 10, 20, 30, 40]:
            f.label(895, ty(a), a, 18, MUTED, align="right")
            f.line(tx(0), ty(a), tx(30), ty(a), GRID, 1.2)
        for t in [0, 6, 12, 18, 24, 30]:
            f.line(tx(t), ty(0), tx(t), ty(0) + 6, MUTED, 1.3)
            f.label(tx(t), ty(0) + 22, str(t), 18, MUTED, align="center")
        f.line(tx(18), ty(40), tx(18), ty(0), RUST, 2, (5, 6))
        f.label(tx(18) + 9, ty(37), "18 s", 18, RUST, halo=WHITE)
        for k, (method, motion) in enumerate(zip(("closest", "transfer"), rows, strict=True)):
            for i in range(4):
                f.plate(
                    f"arm-{idx}-{method}-{i}",
                    189 + i * 163,
                    y0 + 128 * k - 3,
                    151,
                    121,
                    group="learning",
                )
            t = motion["summary"]["time"]
            col = BLUE if not k else TEAL
            pts = [
                (tx(v), ty(e))
                for v, e in zip(motion["t"], motion["error"], strict=True)
                if v <= t + 1e-6
            ]
            f.path(pts, col, 3 if k else 4, () if k else (10, 8))
            f.marker(tx(t), ty(0), col, 6, 4, fill=WHITE if not k else col)
            f.label(
                920 + k * 253,
                y0 + 244,
                f"{'原路径' if not k else '练习路径'}   {t:.2f} s",
                20,
                col,
                bold=True,
            )
    f.line(4, 350, 1436, 350, GRID, 1.5)
    f.save()


def crossed():
    """Independent replication and exact decomposition of the post-hoc loss."""
    from scripts.conference.learning.crossed import stratum
    from scripts.conference.learning.summary import executed_cost

    f = Figure("crossed", 496)
    f.title(4, 20, "(a)", "24 种条件  ·  每格 10 对的平均代价差 × 1 000")
    f.title(719, 20, "(b)", "时长、正功、力矩和行程各自贡献了多少？", w=717)
    f.line(698, 10, 698, 484, GRID, 1.5)
    cells = {}
    for r in trials("crossed"):

        def loss(method, r=r):
            return executed_cost(r["runs"][method][-1])

        cells.setdefault(stratum(r["task"]), []).append(loss("transfer") - loss("local"))
    for i, s in enumerate(("接触", "左臂", "阻尼", "无噪声", "标准", "十倍")):
        f.label([51, 150, 253, 372, 494, 616][i], 72, s, 20, MUTED, bold=True, align="center")
    f.line(3, 96, 674, 96, GRID)
    for j in range(8):
        y = 119 + j * 42
        absent, damped = (j % 4 >= 2), bool(j % 2)
        if not j % 4:
            f.label(52, y + 63, ("推物", "牵引")[j // 4], 22, TEXT, bold=True, align="center")
        if not j % 2:
            f.label(150, y + 21, "缺失" if absent else "完好", 21, TEXT, align="center")
        if j and not j % 2:
            f.line(3 if j == 4 else 105, y - 21, 674, y - 21, MUTED if j == 4 else GRID, 1.2)
        f.label(253, y, "有" if damped else "无", 20, TEXT, align="center")
        for k, n in enumerate((0, 1, 10)):
            vals = cells["push" if j < 4 else "cable", absent, damped, n]
            assert len(vals) == 10
            d = 1000 * np.mean(vals)
            col = RUST if d > 0 else TEAL if d < 0 else MUTED
            x = 372 + k * 122
            f.rect(x - 59, y - 19.5, 118, 39, col, opacity=0.08 + 0.81 * abs(d) / 37)
            f.label(
                x,
                y,
                f"{d:+.1f}" if d else "0",
                21,
                WHITE if abs(d) > 20 else INK,
                bold=True,
                align="center",
            )
    f.label(4, 466, "负值表示学习后代价更低。每格分别抽取任务，读数保留一位小数。", 19, TEXT)
    source = data("crossed")["effects"]["local"]["measured"]
    desc = ["用时", "正功", "峰值力矩占比", "行程", "合计"]
    values = ["seconds", "work_kJ", "peak_fraction", "travel_rad", "cost"]
    scale = [1, 0.05, 1, 0.1, 1]
    f.label(726, 69, "配对均差 × 1 000", 20, MUTED)
    f.label(1429, 69, "横线为分层重采样 95% 区间", 20, TEXT, align="right")

    def tx(k):
        return 1140 + 8.35 * k

    for x in range(-30, 31, 10):
        f.line(tx(x), 108, tx(x), 406, MUTED if x == 0 else GRID, 1.7 if x == 0 else 1)
        f.label(tx(x), 428, str(x), 18, MUTED, align="center")
    base = 0
    for j, (name, key, mult) in enumerate(zip(desc, values, scale, strict=True)):
        y = 133 + j * 60
        r = source[key]["delta"]
        mean = r["mean"] * mult * 1000
        lo, hi = np.array(r["percentile95"]) * mult * 1000
        col = (RUST if mean > 0 else TEAL) if j != 4 else INK
        if j == 4:
            assert abs(base - mean) < 1e-9
            f.line(721, y - 32, 1432, y - 32, MUTED, 1.3)
        base += mean
        f.label(726, y, name, 20, TEXT, bold=j == 4)
        f.rect(min(tx(0), tx(mean)), y - 12, abs(tx(mean) - tx(0)), 24, col, opacity=0.12)
        f.line(tx(lo), y, tx(hi), y, col, 3)
        for x in (lo, hi):
            f.line(tx(x), y - 8, tx(x), y + 8, col, 2.5)
        f.marker(tx(mean), y, col, 6, 3 if j == 4 else 0)
        x = tx(max(hi, 0)) + 15 if mean < 0 else tx(min(lo, 0)) - 15
        f.label(x, y - 1, f"{mean:+.2f}", 20, col, bold=True, align="left" if mean < 0 else "right")
    f.label(726, 467, "每项按代价函数加权，分量的均差相加等于总均差。", 19, TEXT)
    f.save()


def armtransfer():
    from scripts.conference.learning.archive import times

    rows = [p for p in trials("large") if p["task"]["suite"] != "drill"]
    assert len(rows) == 240
    f = Figure("armtransfer", 539)
    f.title(7, 22, "(a)", "共同通过的 198 项  ·  关断时刻（s）")
    f.title(692, 22, "(b)", "新增与失去的解")
    f.title(1087, 22, "(c)", "越过 18 s 的五项", w=340)
    f.line(659, 12, 659, 526, GRID, 1.6)
    f.line(1052, 12, 1052, 526, GRID, 1.6)

    def x(t):
        return 107 + t * 5.24

    def y(t):
        return 461 - t * 4.15

    f.rect(x(0), y(90), x(18) - x(0), y(18) - y(90), RUST, opacity=0.055)
    for i in (0, 18, 36, 54, 72, 90):
        f.line(x(i), y(90), x(i), y(0), RUST if i == 18 else GRID, 1.4, (6, 4) if i == 18 else ())
        f.line(x(0), y(i), x(90), y(i), RUST if i == 18 else GRID, 1.4, (6, 4) if i == 18 else ())
        f.label(x(i), y(0) + 23, str(i), 19, TEXT, align="center")
        f.label(x(0) - 13, y(i), str(i), 19, TEXT, align="right")
    f.line(x(0), y(0), x(90), y(90), MUTED, 1.8)
    f.label(344, 517, "最近轴  ·  原路径", 21, TEXT, align="center")
    f.label(33, 271, "经验换序并替换路径", 21, TEXT, align="center", angle=-90)
    f.key(91, 59, "铁球", TEAL)
    f.key(226, 59, "吉翁号", BLUE, 1, fill=WHITE)
    f.key(379, 59, "食人魔机动舱", VIOLET, 2, fill=WHITE)
    marginal = []
    missing = []
    colors = {"ball": (TEAL, 0), "zeong": (BLUE, 1), "oggo": (VIOLET, 2)}
    for p in rows:
        task = p["task"]
        id = ("邻" if task["suite"] == "nearby" else "球") + str(task["index"]).zfill(3)
        key = task["request"]["state"]["vehicle"].split("_")[0]
        col, kind = colors[key]
        a, b = (times(p["runs"][m]) for m in ["closest", "transfer"])
        if (a is None) != (b is None):
            missing.append((id, key, a, b))
        elif a is not None:
            f.marker(x(a), y(b), col, 4.4, kind, fill=WHITE if kind else col)
            if (a <= 18) != (b <= 18):
                f.circle(x(a), y(b), 9.1, None, RUST, 1.8)
                marginal.append((id, key, a, b))
    assert len(marginal) == 5 and len(missing) == 6
    for j, (xx, cases) in enumerate([(683, missing), (1076, marginal)]):
        for dx, caption in [(0, "任务"), (186, "原路径"), (322, "替换后")]:
            f.label(xx + dx, 75, caption, 20, MUTED, align="right" if dx else "left")
        for i, (title, key, a, b) in enumerate(cases):
            y0 = 131 + 54 * i
            f.line(xx, y0 - 27, xx + 331, y0 - 27, GRID, 1.3)
            col, kind = colors[key]
            f.marker(xx + 9, y0, col, 5.4, kind, fill=WHITE if kind else col)
            f.label(xx + 27, y0, title, 20, TEXT, bold=True)
            for u, t in [(186, a), (322, b)]:
                info = "未知" if t is None else f"{t:.2f}"
                tone = (
                    MUTED
                    if t is None
                    else RUST
                    if j and u == 322
                    else TEAL
                    if (not j and u == 322)
                    else TEXT
                )
                f.label(xx + u, y0, info, 20, tone, bold=t is not None, align="right")
        if j:
            f.line(xx, 374, xx + 331, 374, GRID, 1.3)
            f.label(xx, 401, "共同通过，替换后超时", 20, RUST, bold=True)
        f.label(xx, 457, ["“邻”表示在练习方向附近抽样", "“球”表示在单位球面上抽样"][j], 20, TEXT)
        f.label(xx, 499, ["未知项没有可计入的时长", "左图橙圈标出这五对任务"][j], 20, TEXT)
    f.save()
