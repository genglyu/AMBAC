"""Numerical examples in the solver and its validation."""

from types import SimpleNamespace

import numpy as np

from ambac.twin.control.spline_clock import clamped
from ambac.twin.pace import Timed
from scripts.conference.art.plot import (
    BLUE,
    GRID,
    INK,
    MIST,
    MUTED,
    PETROL,
    RUST,
    TEAL,
    TEXT,
    WHITE,
    Axes,
    Figure,
    between,
    data,
    fleet,
)
from scripts.conference.time_labels import stamp


def ball_clock():
    p = Figure("clock", 708)
    p.title(4, 20, "a", "铁球的变速转姿")
    p.label(1433, 20, "一行六帧，在动作内等时取样", 21, MUTED, align="right")
    p.rect(0, 46, 1440, 236, MIST)
    clip = fleet("ball")["rated"]
    for j in range(6):
        x = 120 + 240 * j
        m, _ = p.plate(f"turn-ball-{j}", x - 107, 44, 214, 211, group="principle")
        t = m["spec"]["time"]
        p.label(x - 5, 260, stamp(t), 20, INK, align="right")
        angle = float(np.interp(t, clip["t"], clip["error"]))
        p.label(x + 9, 260, f"差 {angle:.1f}°", 20, TEAL)
    p.title(4, 320, "b", "左肩俯仰  /  °")
    p.title(494, 320, "c", "相位速度  /  s⁻¹")
    p.title(987, 320, "d", "最重一轴的力矩占比  /  %")
    controls = data("maneuvers")["vehicles"]["ball"]["controls"]
    path = clamped(np.array(controls["offsets_rad"]))
    timed = Timed(
        SimpleNamespace(key="ball", course=None, gates=np.arange(2)), controls["clock_coefficients"]
    )
    s = np.linspace(0, 1, 2001)
    b = Axes(p, 57, 397, 374, 238, (0, 1), (-30, 70))
    c = Axes(p, 547, 397, 375, 238, (0, 1), (0, 0.45))
    d = Axes(p, 1040, 397, 372, 238, (0, 1), (0, 102))
    for a, y in [(b, [-20, 0, 20, 40, 60]), (c, [0, 0.1, 0.2, 0.3, 0.4]), (d, [0, 25, 50, 75, 100])]:
        a.grid([0, 0.25, 0.5, 0.75, 1], y, xtitle="路径相位 s")
    b.hline(0)
    sites = np.array([np.mean(path.t[i + 1 : i + 6]) for i in range(len(path.c))])
    phi = np.rad2deg(path.c[:, 0])
    b.plot(s, np.rad2deg(path(s)[:, 0]), TEAL, 4)
    b.plot(sites, phi, MUTED, 2, (6, 5))
    for si, vi in zip(sites, phi, strict=True):
        p.marker(*b.point(si, vi), MUTED, 4.5, fill=WHITE)
    p.key(54, 359, "控制多边形", MUTED, dash=(6, 5))
    p.key(260, 359, "关节路径", TEAL, dash=())
    p.key(541, 359, "等相速 6.84 s", BLUE, dash=(8, 5))
    p.key(762, 359, "变速 3.96 s", TEAL, dash=())
    for name, col, dash in [("uniform", BLUE, (8, 5)), ("rated", TEAL, ())]:
        z = fleet("ball")[name]
        T = z["summary"]["time"]
        u = np.clip(np.array(z["t"]) / T, 0, 1)
        if name == "rated":
            angle = timed.phase(u)
            ds = timed.phase(s, 1) / T
            c.plot(timed.phase(s), ds, col, 3.8)
        else:
            angle = u
            c.hline(1 / T, col, 3.8, dash)
        d.plot(angle, 100 * np.array(z["load"]), col, 3.5, dash)
    d.hline(100, RUST, 2.3, (3, 4))
    p.key(1040, 359, "单轴额定上限", RUST, dash=(3, 4))
    p.save()


def coast():
    p = Figure("coast", 447, 686)
    p.label(3, 19, "撤力后两秒内的姿态误差  /  °", 23, INK, bold=True)
    proper, early = data("coast")["trials"][-2:]
    g = Axes(p, 91, 99, 546, 275, (0, 2), (1e-8, 4), logy=True)
    g.area(0, 2, MIST)
    g.grid(
        [0, 0.5, 1, 1.5, 2],
        [1e-8, 1e-6, 1e-4, 1e-3, 1e-2, 1],
        fmty=lambda u: {1e-8: "10⁻⁸", 1e-6: "10⁻⁶", 1e-4: "10⁻⁴", 1e-3: "10⁻³", 1e-2: "10⁻²", 1: "1"}[u],
        xtitle="撤力后的时间  /  s",
    )
    g.hline(0.001, MUTED, 2.3, (8, 5))
    for z, col in ((early, RUST), (proper, TEAL)):
        angle = np.array(z["track"])[:, 0]
        if min(angle) < 1e-8:
            raise ValueError("Under-range coast")
        g.plot(z["at_s"], angle, col, 3.6)
        p.marker(*g.point(0, angle[0]), col, 5, fill=WHITE)
        p.marker(*g.point(2, angle[-1]), col, 5)
    p.key(72, 62, "按计划撤力", TEAL, dash=())
    p.key(270, 62, "提前 2.5 ms", RUST, dash=())
    p.key(474, 62, "验收线", MUTED, dash=(8, 5))
    p.label(616, 145, "1.074°", 20, RUST, align="right", halo=MIST, bold=True)
    p.label(615, 284, "2.63 × 10⁻⁶ °", 19, TEAL, align="right", halo=MIST, bold=True)
    p.save()


def witness(z):
    """Closest points of the two specified registered boxes, in the hull frame."""
    import fcl
    import mujoco as mj

    from ambac.twin.ms_ambac import initial

    job, _, _, inv = initial("zeong_ms_wire")
    i = z["index"]
    m = job.craft.plant.model
    d = mj.MjData(m)
    s = i / (len(z["ids"]) - 1)
    X = np.array(data("maneuvers")["vehicles"]["zeong"]["controls"]["offsets_rad"])
    d.qpos[7:] = inv.q0 + clamped(X)(s)
    mj.mj_fwdPosition(m, d)
    obj = []
    for name in z["pairs"][z["ids"][i]]:
        j = m.geom(name).id
        tf = fcl.Transform(d.geom_xmat[j].reshape(3, 3).copy(), d.geom_xpos[j].copy())
        obj.append(fcl.CollisionObject(fcl.Box(*(2 * m.geom_size[j])), tf))
    f = fcl.DistanceResult()
    dist = fcl.distance(*obj, fcl.DistanceRequest(enable_nearest_points=True), f)
    if (
        abs(dist - z["gap_m"][i]) > 1e-7
        or abs(dist - np.linalg.norm(np.diff(f.nearest_points, axis=0))) > 1e-7
    ):
        raise ValueError("Different separation")
    np.testing.assert_allclose(d.qpos[:7], [0, 0, 0, 1, 0, 0, 0], atol=1e-8)
    return np.mean(f.nearest_points, axis=0)


def clearance():
    z = data("clearance")
    p = Figure("clearance", 441)
    p.title(3, 21, "a", "单臂引导图")
    p.title(533, 21, "b", "双臂运动的最小间距  /  mm")
    p.title(1088, 21, "c", "右前臂与机身")
    a = Axes(p, 83, 99, 387, 269, (-20, 116), (-11, 27))
    a.grid([0, 30, 60, 90], [0, 10, 20], xtitle="肩俯仰  /  °", ytitle="肩外展  /  °")
    pitch, spread, elbow = [np.array(s) for s in z["grid_deg"]]
    d = np.array(z["pitch_spread_connected"])
    palette = [between("#eff4f6", TEAL, u / d.max()) for u in range(int(d.max() + 1))]
    with p.clip(a.x, a.y, a.w, a.h):
        for i, j in zip(*np.nonzero(d), strict=True):
            x, y = a.point(pitch[i] - 0.75, spread[j] + 0.75)
            p.rect(
                x, y, a.X(pitch[i] + 0.75) - x + 0.24, a.Y(spread[j] - 0.75) - y + 0.24, palette[d[i, j]]
            )
    p.label(21, 62, "相连的肘角格数", 19, TEXT)
    for i, col in enumerate(palette):
        p.rect(209 + i * 4, 53, 4.1, 17, col)
    p.label(199, 62, 0, 19, TEXT, align="right")
    p.label(410, 62, int(d.max()), 19, TEXT)
    mark = np.degrees(fleet("zeong")["rated"]["q"])[0]
    p.marker(*a.point(*mark[:2]), RUST, 6, fill=WHITE)
    p.label(235, 133, "起始构型", 19, PETROL, halo=WHITE)
    p.arrow(227, 136, *a.point(10, 19), PETROL, 2, 10)
    b = Axes(p, 587, 99, 452, 269, (0, 14.44), (0, 365))
    b.grid([0, 3, 6, 9, 12, 14.44], [0, 100, 200, 300], xtitle="时间  /  s")
    g = 1000 * np.array(z["gap_m"])
    b.plot(z["seconds"], g, TEAL, 2.7)
    i = z["index"]
    x, y = b.point(z["seconds"][i], g[i])
    b.vline(z["seconds"][i], RUST, 2, (4, 6))
    p.marker(x, y, RUST, 5.5)
    p.label(583, 63, "4,201 个等相位采样", 19, MUTED)
    p.label(1026, 63, f"{z['seconds'][i]:.2f} s", 20, RUST, align="right", bold=True)
    p.line(1064, 49, 1064, 436, GRID, 1.5)
    m, at = p.plate("near-0", 1076, 55, 363, 358, group="near")
    root = np.array(m["root"])
    x, y = at(witness(z) @ (np.array(m["basis"]) - root) + root)
    p.circle(x, y, 15, None, RUST, 3.0)
    p.path([(x - 12, y - 12), (x - 61, y - 57), (x - 103, y - 57)], RUST, 2)
    p.label(1085, y - 77, f"{g[i]:.2f} mm", 20, RUST, bold=True, halo=WHITE)
    p.save()


def supply():
    p = Figure("supply", 468)
    p.title(4, 21, "a", "同一拍开通的喷口")
    p.title(410, 21, "b", "各口推力  /  kN")
    p.title(954, 21, "c", "推力与角动量的变化")
    z = fleet("ball")["assist"]
    t0 = np.array(z["t"])
    t = t0[:501:4]
    u = np.array(z["u"])[:500:4]
    H = np.array(z["H"])[:501:4] @ np.array([-1, 1, 1]) / np.sqrt(3) * 1e-3
    axis_moment = np.diff(H) / np.diff(t)
    sizes = u.sum(axis=1)
    selected = np.argmax(sizes)
    mask = u[selected] > 1e-4
    print(
        "impulse",
        sizes.sum() * 40,
        "active",
        np.sum(mask),
        "torque",
        axis_moment.min(),
        axis_moment.max(),
    )
    assert abs(t[selected] - 3.88) < 1e-8 and np.sum(mask) == 8
    p.rect(0, 48, 380, 378, MIST)
    m, at = p.plate("assist-ball", 0, 49, 380, 352)
    for i, v in enumerate(m["ports"]):
        if not mask[i]:
            continue
        x, y = at(v["p"])
        p.circle(x, y, 3.2 * np.sqrt(u[selected, i]), RUST, WHITE, 1.8)
    p.label(17, 70, "3.88 s", 20, INK, bold=True)
    p.label(18, 405, "8 口合计 30.57 kN", 21, RUST, bold=True)
    p.label(191, 449, "圆面积与推力成正比", 19, MUTED, align="center")
    rank = np.argsort(-u.sum(axis=0))
    rank = rank[u.sum(axis=0)[rank] > 1e-4]
    h = Axes(p, 478, 100, 410, 293, (0, 5), (0, len(rank)))
    h.grid([0, 1, 2, 3, 4, 5], [], xtitle="时间  /  s", vertical=False)
    p.label(412, 62, "喷口序号", 19, MUTED)
    p.label(604, 62, "0", 18, MUTED, align="right")
    p.label(876, 62, "8", 18, MUTED)
    for j in range(81):
        p.rect(616 + 3 * j, 54, 3.1, 17, between(MIST, RUST, j / 80))
    for i, k in enumerate(rank):
        y = h.y + (i + 0.5) * h.h / len(rank)
        p.label(h.x - 10, y, f"{k + 1:02d}", 17.2, TEXT, align="right")
        for j, value in enumerate(u[:, k]):
            p.rect(
                h.X(t[j]),
                y - h.h / len(rank) * 0.47,
                h.w / len(u) + 0.21,
                h.h / len(rank) * 0.94,
                between(MIST, RUST, value / 8),
            )
    h.vline(t[selected], INK, 1.4, (4, 4))
    p.line(920, 46, 920, 444, GRID, 1.5)
    c = Axes(p, 989, 100, 417, 293, (0, 5), (-36, 36))
    c.grid([0, 1, 2, 3, 4, 5], [-30, -15, 0, 15, 30], xtitle="时间  /  s")
    c.hline(0, MUTED, 1.5, ())
    c.vline(t[selected], INK, 1.4, (4, 4))
    p.key(948, 62, "标量和  /  kN", RUST, dash=(), size=19)
    p.key(1159, 62, "轴向力矩  /  kN·m", TEAL, dash=(), size=19)
    for v, col in [(sizes, RUST), (axis_moment, TEAL)]:
        c.plot(np.repeat(t, 2)[1:-1], np.repeat(v, 2), col, 2.8)
    p.marker(*c.point(t[selected], sizes[selected]), RUST, 5.8)
    p.save()


def repetition():
    from scripts.conference.art.plot import OUT, read

    z = read(OUT / "replay/repeat-rx78-6.json")
    t = np.array(z["t"])
    duration = z["summary"]["time"]
    marks = np.linspace(0, duration, 7)
    distance = np.degrees(np.abs(np.array(z["q"]) - z["q"][0])).max(axis=1)
    angle = np.array(z["error"])
    p = Figure("repetition", 625)
    p.title(3, 20, "a", "高达每轮转过 30°，六轮共用 14.88 s")
    p.label(1434, 20, "每轮 2.48 s  /  固定相机  /  喷口关闭", 20, MUTED, align="right")
    p.rect(0, 44, 1440, 211, MIST)
    scale = Axes(p, 104, 310, 1232, 152, (0, duration), (0, 185))
    for i in range(7):
        x = scale.X(marks[i])
        p.plate(f"roll-{2 * i}", x - 99, 34, 198, 198, group="cycles")
        p.label(x, 232, "初态" if not i else "累计 " + stamp(marks[i]), 19, INK, align="center")
    p.title(3, 283, "b", "距离最终朝向的角差  /  °")
    p.key(960, 283, "实际角差", TEAL, dash=())
    p.key(1143, 283, "周期交界点", TEAL, fill=WHITE)
    scale.grid(marks, [0, 60, 120, 180], xlabels=False)
    scale.plot(t, angle, TEAL, 4)
    for i, u in enumerate(marks):
        p.marker(*scale.point(u, 180 - 30 * i), TEAL, 5.7, fill=WHITE)
    a = Axes(p, 104, 490, 1232, 77, (0, duration), (0, 81))
    a.grid(marks, [0, 75], fmtx=lambda u: f"{u:g}")
    a.plot(t, distance, BLUE, 3.3)
    p.key(446, 283, "偏离起始位置最大的关节角  /  °", BLUE, dash=())
    p.label(720, 611, "从启动起累计的时间  /  s", 20, MUTED, align="center")
    p.save()
