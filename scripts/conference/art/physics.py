"""Conservation, time evolution, the analytic six-joint loop and the impulse boundary."""

import numpy as np

from scripts.conference.art.plot import (
    BLUE,
    GRID,
    INK,
    MIST,
    MUTED,
    OUT,
    PALE,
    PETROL,
    RUST,
    TEAL,
    TEXT,
    WHITE,
    Axes,
    Figure,
    read,
)
from scripts.conference.holonomy import connection
from scripts.conference.time_labels import stamp


def demo(name):
    return read(OUT / f"replay/mech-demo-{name}.json")


def cycle():
    p = Figure("cycle", 624)
    p.title(4, 20, "a", "闭合路径的七个等时采样")
    p.label(1435, 20, "同一惯性视角，时长 9.24 s", 21, MUTED, align="right")
    p.rect(0, 46, 1440, 206, MIST)
    for j in range(7):
        x = 102 + 206 * j
        meta, _ = p.plate(f"loop-{j}", x - 92, 39, 184, 184, group="matched")
        p.label(x, 231, stamp(meta["spec"]["time"]), 19, INK, align="center")
    p.title(4, 284, "b", "左肩与髋部外展角")
    p.title(748, 284, "c", "机身偏航角  /  °")
    x = Axes(p, 93, 343, 565, 215, (-65, 65), (-4, 42))
    x.grid(
        [-60, -30, 0, 30, 60], [0, 10, 20, 30, 40], xtitle="左肩摆角 β  /  °", ytitle="外展角 γ  /  °"
    )
    loop = demo("loop")
    path = np.asarray(loop["angles"])
    coords = np.column_stack([x.X(path[:, 0]), x.Y(path[:, 3])])
    p.path(coords, None, fill=PALE, close=True)
    for s0 in (1, 2, 4, 5):
        i = int(round(s0 / 6 * (len(path) - 1)))
        p.tip(*coords[i - 3], *coords[i], TEAL, 20)
    x.plot(path[:, 0], path[:, 3], TEAL, lw=4)
    y = Axes(p, 807, 343, 520, 215, (0, 9.24), (-22, 22))
    y.grid([0, 2, 4, 6, 8, 9.24], [-20, -10, 0, 10, 20], xtitle="时间  /  s")
    y.hline(0, MUTED, 1.3, ())
    for tag, col, dash, txt in [
        ("swing", MUTED, (8, 6), "0°"),
        ("back", RUST, (2, 6), "−15°"),
        ("loop", TEAL, (), "+15°"),
    ]:
        z = demo(tag)
        a = np.asarray(z["angles"])
        if tag == "swing":
            x.plot(a[:, 0], a[:, 3], col, 3, dash)
        y.plot(z["t"], z["yaw"], col, 3.7, dash)
        y0 = y.Y(z["yaw"][-1])
        p.marker(y.r, y0, col, 5)
        p.label(y.r + 16, y0, txt, 22, col, bold=True)
    p.marker(x.X(0), x.Y(0), INK, 5, fill=WHITE)
    p.label(291, 389, "相反顺序", 19, RUST)
    p.arrow(428, 406, 318, 406, RUST, 2.4, 11, (2, 5))
    p.label(373, 469, "起点与终点", 20, PETROL, align="center")
    p.arrow(373, 487, x.X(0), x.Y(0) - 9, PETROL, 1.7, 9)
    p.key(771, 318, "原路回摆", MUTED, dash=(7, 5))
    p.key(952, 318, "沿箭头", TEAL, dash=())
    p.key(1101, 318, "反向", RUST, dash=(2, 5))
    p.save()


def mechanism():
    p = Figure("inertia", 425)
    p.title(4, 20, "a", "六轴对称模型")
    p.title(487, 20, "b", "双腿展开时的偏航惯量")
    p.title(1007, 20, "c", "肩部到机身的转动比例")
    p.line(466, 48, 466, 413, GRID, 1.5)
    p.line(989, 48, 989, 413, GRID, 1.5)
    m, at = p.plate("loop-3", 24, 29, 389, 399, group="matched")
    x, y = at(m["com"])
    p.circle(x, y, 8, WHITE, INK, 2)
    p.line(x - 13, y, x + 13, y, INK, 2)
    p.line(x, y - 13, x, y + 13, INK, 2)
    p.path([(x + 10, y), (x + 90, y), (x + 127, y - 35)], INK, 1.8)
    p.label(x + 97, y - 51, "质心", 21, INK, halo=WHITE)
    p.label(10, 77, "躯干 30 t", 19, TEXT)
    p.label(10, 111, "每臂 6 t", 19, TEXT)
    p.label(10, 145, "每腿 9 t", 19, TEXT)
    p.label(441, 396, "γ = 35°", 20, TEAL, align="right", bold=True)
    p.label(518, 62, "10³ kg·m²", 20, MUTED)
    p.label(1042, 62, "|dψ / dβ|", 20, MUTED)
    a = Axes(p, 559, 90, 382, 259, (0, 45), (300, 850))
    b = Axes(p, 1079, 90, 328, 259, (0, 45), (0, 0.5))
    a.grid([0, 15, 30, 45], [300, 450, 600, 750], xtitle="外展角 γ  /  °")
    b.grid([0, 15, 30, 45], [0, 0.1, 0.2, 0.3, 0.4, 0.5], xtitle="外展角 γ  /  °")
    gamma = np.linspace(0, 45, 301)
    for beta, col, dash in ((0, TEAL, ()), (45, BLUE, (9, 6))):
        gain, _, I = connection(np.deg2rad(beta), np.deg2rad(gamma))
        a.plot(gamma, I / 1000, col, 4, dash)
        b.plot(gamma, abs(gain), col, 4, dash)
    for axes in (a, b):
        axes.vline(35)
    for gamma in (0, 35):
        gain, _, I = connection(0, np.deg2rad(gamma))
        p.marker(*a.point(gamma, I / 1000), TEAL)
        p.marker(*b.point(gamma, -gain), TEAL)
        p.label(
            a.X(gamma) + 11,
            a.Y(I / 1000) + (-36 if gamma == 0 else 22),
            f"{I / 1000:.1f}",
            19,
            TEAL,
            halo=WHITE,
        )
        p.label(
            b.X(gamma) + 10, b.Y(-gain) + (-18 if gamma else 39), f"{-gain:.3f}", 19, TEAL, halo=WHITE
        )
    p.key(667, 62, "β = 0°", TEAL, dash=())
    p.key(809, 62, "β = 45°", BLUE, dash=(9, 5))
    p.save()
