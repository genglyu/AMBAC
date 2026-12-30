"""Free fall, launch, measured stance and equipment in the inertial frame."""

import numpy as np

from scripts.conference.art.plot import (
    BLUE,
    GOLD,
    GRID,
    INK,
    MIST,
    MUTED,
    PALE,
    PALEGOLD,
    RUST,
    TEAL,
    TEXT,
    WHITE,
    Axes,
    Figure,
    data,
    fleet,
)


def falling():
    g = Figure("falling", 490)
    g.title(6, 22, "a", "驱动结束时的高达", 573)
    g.title(599, 22, "b", "机身角度", 360)
    g.title(1044, 22, "c", "质心下落距离", 387)
    a = Axes(g, 680, 100, 276, 291, (0, 1.28), (0, 32))
    b = Axes(g, 1105, 100, 294, 291, (0, 1.28), (0, 8.4))
    ticks = [0, 0.4, 0.8, 1.28]
    a.grid(ticks, [0, 10, 20, 30], xtitle="时间 / s", ytitle="相对初始朝向 / °")
    b.grid(ticks, [0, 2, 4, 6, 8], xtitle="时间 / s", ytitle="下落距离 / m")
    for i, (file, name, col, dash) in enumerate(
        [("zero", "无重力", TEAL, ()), ("moon", "月面", BLUE, (12, 6)), ("earth", "地球", RUST, (2, 8))]
    ):
        z = fleet("observed-fall-" + file)
        x = 190 * i
        m, place = g.plate(file, x - 7, 74, 212, 308, group="freefall")
        xp, yp = place(m["com"])
        if i == 0:
            ref = yp
        g.line(xp - 80, ref, xp + 80, ref, MUTED, 1.4, (4, 5))
        if i != 0:
            g.line(xp, yp, xp - 76, yp, col, 1.8)
            g.line(xp - 76, yp, xp - 76, ref, col, 2.4)
        g.marker(xp, yp, col, 7, 0, WHITE)
        g.label(x + 95, 401, name, 21, col, bold=True, align="center")
        g.label(x + 95, 440, f"{abs(z['summary']['drop_m']):.2f} m", 21, TEXT, align="center")
        t = z["t"]
        a.plot(t, z["angle"], col, 5.2 - i, dash)
        b.plot(t, z["drop"], col, 4, dash)
        g.key(965 + i * 152, 62, name, col, dash=dash, size=19)
    g.label(703, 145, "三条曲线重合", 19, MUTED, halo=WHITE)
    g.save()


def lunar():
    g = Figure("lunar", 662)
    g.title(5, 22, "a", "月面重力下的起跳与落地", 728)
    g.label(1430, 22, "高达  /  喷口关闭  /  两脚共同起跳", 20, MUTED, align="right")
    z = fleet("rx78-lunar")
    event = z["summary"]
    lift, land = event["takeoff_s"], event["touchdown_s"]
    for i, (t, label) in enumerate(
        [
            (0, "初态"),
            (3.16, "屈膝"),
            (lift, "离地"),
            (event["apex_s"], "最高点"),
            (land, "触地"),
            (7.45, "缓冲"),
            (z["t"][-1], "恢复"),
        ]
    ):
        center = i * 205 + 103
        g.plate("rx78-moon-" + str(i), center - 104, 36, 208, 230, group="jumps")
        g.label(
            center,
            282,
            f"{t:.2f} s  {label}" if t else label,
            19,
            TEAL if i in (2, 3, 4) else TEXT,
            bold=i in (2, 4),
            align="center",
        )
    g.line(10, 315, 1430, 315, GRID, 1.4)
    for j, (x, title, ys, ticks, unit, line) in enumerate(
        [
            (7, "质心高度", (8, 10.5), [8, 8.5, 9, 9.5, 10, 10.5], "高度 / m", np.array(z["com"])[:, 2]),
            (485, "机身朝向", (-5, 15), [-5, 0, 5, 10, 15], "偏航角 / °", z["yaw"]),
            (
                966,
                "两脚的竖直接触力",
                (0, 5),
                [0, 1, 2, 3, 4, 5],
                "竖向力 / 当地体重",
                np.sum(z["loads"], axis=1),
            ),
        ]
    ):
        g.title(x, 350, "bcd"[j], title, 448)
        a = Axes(g, x + 88, 390, 351, 200, (2.5, 8), ys)
        a.area(lift, land, PALE)
        a.grid(
            [3, 4, 5, 6, 7, 8], ticks, xtitle="时间 / s", ytitle=unit, fmtx=str, fmty=lambda v: f"{v:g}"
        )
        for t in (lift, land):
            a.vline(t, TEAL, 1.5, (5, 4))
        a.plot(z["t"], line, [TEAL, BLUE, RUST][j], 3.4)
        if j == 2:
            g.label(a.X(5.05), a.Y(3.33), "腾空 2.52 s", 19, TEAL, align="center")
    g.save()


def course():
    g = Figure("course", 646)
    g.title(4, 24, "a", "从进场到落地的五个时刻", 669)
    g.label(1431, 24, "高达  /  步枪与盾  /  同一地平面，各格随身体水平移动", 20, MUTED, align="right")
    for i, (j, t, name) in enumerate(
        [
            (0, 3.29, "蹬地"),
            (1, 3.68, "将离地"),
            (3, 4.61, "越障"),
            (5, 5.49, "将接地"),
            (6, 5.78, "屈膝"),
        ]
    ):
        x = 145 + i * 287
        _, p = g.plate(f"profile-{j}", x - 161, 41, 322, 260, group="freefall")
        baseline = p([0, 1146 * (0.5 + 11.7 / 26)])[1]
        g.line(x - 135, baseline, x + 135, baseline, MUTED, 1.6)
        g.label(x, 314, f"{t:.2f} s   {name}", 21, INK, bold=True, align="center")
    g.title(5, 374, "b", "两脚交替支撑与越障", 653)
    g.label(1419, 374, "横轴按实际用时，空白区间包括各步的腾空", 19, MUTED, align="right")
    z = data("course")["trials"]["rx78-rifle-on"]
    from scripts.conference.media import ROOT, read

    source = read(ROOT / "results/motion/armed/rx78-rifle.json")
    a = Axes(g, 96, 433, 1307, 144, (0, 13.48), (0, 10))
    a.area(z["lift_s"], z["land_s"], PALE)
    a.grid(range(14), [0, 2, 4, 6, 8, 10], xtitle="时间 / s", ytitle="足底载荷 / 体重")
    for i, (name, col, dash) in enumerate([("左脚", TEAL, ()), ("右脚", BLUE, (8, 3))]):
        g.key(497 + 145 * i, 374, name, col, dash=dash)
        a.plot(source["t"], np.array(source["loads"])[:, i], col, 3.3, dash)
    g.label(
        a.X((z["lift_s"] + z["land_s"]) / 2), a.Y(6), "腾空 1.81 s", 20, TEAL, bold=True, align="center"
    )
    g.save()


def aiming():
    g = Figure("aiming", 537)
    g.title(3, 22, "a", "同一姿态目标", 346)
    g.title(348, 22, "b", "触地前后，步枪偏了多少", 544)
    g.title(929, 22, "c", "全程峰值 / °", 500)
    g.plate("rx78-rifle-detail-0", 0, 85, 320, 249, group="jumps")
    g.label(166, 355, "高达 · 5.56 s", 20, TEXT, bold=True, align="center")
    g.label(166, 401, "右手步枪，左臂盾牌", 19, MUTED, align="center")
    g.label(166, 442, "两组均保留平衡反馈", 19, MUTED, align="center")
    z = data("course")["trials"]
    a = Axes(g, 416, 123, 433, 303, (-120, 300), (0, 4.6))
    a.grid(
        [-120, -60, 0, 60, 120, 180, 240, 300],
        [0, 1, 2, 3, 4],
        xtitle="相对各自触地时刻 / ms",
        ytitle="纵轴偏角 / °",
    )
    a.vline(0, MUTED)
    g.label(a.X(-6), a.Y(4.26), "触地", 18, MUTED, align="right")
    for i, (tag, name, col, dash) in enumerate(
        [("off", "去掉指向反馈", RUST, (10, 4)), ("on", "保留指向反馈", TEAL, ())]
    ):
        g.key(377 + i * 244, 71, name, col, dash=dash)
        v = z["rx78-rifle-" + tag]
        t = (np.array(v["t"]) - v["land_s"]) * 1000
        a.plot(t, v["deviation"], col, 3.3, dash)
        dt = (v["peak_near_s"] - v["land_s"]) * 1000
        g.marker(*a.point(dt, v["peak_near_deg"]), col, 5.5, i, WHITE)
        g.label(
            a.X(105),
            a.Y(4.1 if not i else 0.7),
            f"{v['peak_near_deg']:.3f}°",
            20,
            col,
            bold=True,
            halo=WHITE,
        )
    g.line(895, 58, 895, 481, GRID, 1.5)
    for j, (label, x) in enumerate([("机体与装备", 930), ("去掉", 1264), ("保留", 1411)]):
        g.label(x, 95, label, 20, MUTED, align="right" if j else "left")
    for i, (tag, name) in enumerate(
        [
            ("rx78-rifle", "高达 · 步枪"),
            ("rx78-launcher", "高达 · 肩扛"),
            ("zaku-rifle", "扎古 · 机枪"),
            ("zaku-launcher", "扎古 · 肩扛"),
        ]
    ):
        y = 157 + 71 * i
        g.rect(920, y - 30, 506, 61, MIST if i % 2 == 0 else WHITE)
        g.label(930, y, name, 21, INK, bold=not i)
        for _j, (key, x, col) in enumerate([("off", 1264, RUST), ("on", 1411, TEAL)]):
            g.label(x, y, f"{z[tag + '-' + key]['peak_deg']:.3f}", 22, col, bold=True, align="right")
    g.label(932, 448, "偏角相对固定的世界前向测量", 19, MUTED)
    g.label(932, 486, "峰值从完整积分记录提取", 19, MUTED)
    g.save()


def equipment():
    g = Figure("equipment", 436)
    g.title(6, 21, "a", "扎古右手换装", 620)
    g.title(726, 21, "b", "相同质量下的动作差异", 690)
    z = data("course")["trials"]
    for i, (tag, name, col) in enumerate([("rifle", "机枪", TEAL), ("launcher", "肩扛装备", RUST)]):
        g.plate("zaku-" + tag + "-detail-0", 2 + i * 351, 74, 346, 252, group="jumps")
        g.label(175 + i * 351, 365, name + "  1.5 t", 22, col, bold=True, align="center")
    g.line(695, 57, 695, 404, GRID, 1.5)
    for i, (title, x) in enumerate([("指标", 728), ("机枪", 1117), ("肩扛", 1261), ("变化", 1416)]):
        g.label(x, 78, title, 20, MUTED, align="right" if i else "left")
    for i, (label, key, k, digits) in enumerate(
        [
            ("质心前移均值 / cm", "forward", 100, 2),
            ("质心上移均值 / cm", "up", 100, 2),
            ("右肘角度范围 / °", "right_elbow_rom_deg", 1, 2),
            ("肩俯仰峰值 / MN·m", "peak_right_shoulder_pitch_MNm", 1, 3),
            ("右臂正功 / MJ", "right_arm_positive_MJ", 1, 3),
        ]
    ):
        y = 140 + 59 * i
        g.rect(720, y - 27, 708, 53, PALEGOLD if i == 3 else MIST if i % 2 == 0 else WHITE)
        g.label(729, y, label, 20, INK, bold=i >= 3)
        values = []
        for tag, x, col in [("rifle", 1117, TEAL), ("launcher", 1261, RUST)]:
            s = z["zaku-" + tag + "-on"]["equipment"]
            v = s[key] if key in s else s["mean_shift_m"][0 if key == "forward" else 2]
            values.append(v)
            g.label(x, y, f"{v * k:.{digits}f}", 21, col, bold=True, align="right")
        ratio = 100 * (values[1] / values[0] - 1)
        g.label(1416, y, f"{ratio:+.1f}%", 21, TEXT, bold=i >= 3, align="right")
    g.save()


def footfall():
    g = Figure("footfall", 625)
    g.title(4, 21, "a", "带载扎古越障，侧推后如何落脚", 721)
    g.label(1428, 20, "留出试验  /  横向速度增量 +0.069 m/s", 20, MUTED, align="right")
    r = data("footfall")["detail"]
    measured = r["follow"]
    for i, (tag, t) in enumerate(
        [
            ("离地", 3.68125),
            ("最高点", 4.607),
            ("确认落地", 5.48075),
            ("抬左脚", 6.06975),
            ("左脚承重", 6.284),
        ]
    ):
        x = 144 + 287 * i
        g.plate("follow-" + str(i), x - 153, 22, 306, 208, group="freefall")
        g.label(x, 248, f"{t:.3f} s   {tag}", 20, TEAL if i in (2, 4) else TEXT, align="center")
    g.line(12, 282, 1425, 282, GRID, 1.6)
    g.title(5, 321, "b", "下一步的左脚离地高度", 501)
    g.title(743, 321, "c", "提前接触的累计冲量", 509)
    for i, (_tag, txt, col, dash) in enumerate(
        [("sensed", "原反馈", RUST, (9, 4)), ("follow", "增加抬脚", TEAL, ())]
    ):
        g.key(382 + 161 * i, 321, txt, col, dash=dash)
    a = Axes(g, 91, 368, 576, 185, (6.04, 6.30), (-6, 54))
    b = Axes(g, 866, 368, 536, 185, (6.04, 6.30), (0, 20))
    for j, axes in enumerate([a, b]):
        axes.area(6.04, measured["window_s"][1], PALEGOLD)
        axes.grid(
            [6.04, 6.10, 6.15, 6.20, 6.25, 6.30],
            [0, 10, 20, 30, 40, 50] if not j else [0, 5, 10, 15, 20],
            xtitle="时间 / s",
            ytitle="左脚最低点 / mm" if not j else "冲量 / 体重·ms",
            fmtx=lambda t: f"{t:.2f}",
        )
        axes.vline(measured["window_s"][1], GOLD, 1.8, (6, 4))
        for tag, col, dash in [("sensed", RUST, (9, 4)), ("follow", TEAL, ())]:
            z = r[tag]
            t = np.array(z["t"])
            y = np.array(z["height_mm"]) if not j else np.array(z["early_impulse"]) * 1000
            take = (t >= 6.0395) & (t < 6.301)
            axes.plot(t[take], y[take], col, 3.6, dash)
    a.hline(0, MUTED, 1.6, ())
    g.label(b.X(6.13), b.Y(5.8), "提前计分", 19, GOLD, align="center")
    g.label(b.X(6.227), b.Y(15), "17.77", 21, RUST, bold=True, align="center")
    g.label(b.X(6.227), b.Y(2.5), "0.00", 21, TEAL, bold=True, align="center")
    g.label(1420, 319, "6.175 s 截止", 19, GOLD, align="right")
    g.save()
