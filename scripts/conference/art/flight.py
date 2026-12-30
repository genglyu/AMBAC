"""A symmetric probe and the held-out outcome of deciding when to rehearse."""

import numpy as np

from scripts.conference.art.plot import (
    BLUE,
    GRID,
    HAZE,
    INK,
    MUTED,
    RUST,
    TEAL,
    TEXT,
    VIOLET,
    WHITE,
    Figure,
    data,
)


def rehearsal():
    result = data("flight_survey")["test"]
    f = Figure("rehearsal", 413)
    f.title(4, 23, "(a)", "一次对称的轮矩试探")
    f.line(462, 6, 462, 405, GRID, 1.7)
    f.line(924, 6, 924, 405, GRID, 1.7)
    # Normalise by torque, momentum and displacement over one closed cycle.
    for k, (label, color) in enumerate([("轮矩", RUST), ("轮动量", BLUE), ("机身转角", TEAL)]):
        center = 104 + k * 103
        f.label(5, center, label, 19, color, bold=True)
        f.line(103, center, 439, center, GRID, 1.4)
        for t in range(5):
            f.line(103 + t * 84, center - 43, 103 + t * 84, center + 43, GRID, 1.1)
    start, vel = 0, 0
    for i, sign in enumerate([1, -1, -1, 1]):
        x = 103 + i * 84
        f.line(x, 104 - 34 * sign, x + 84, 104 - 34 * sign, RUST, 3.2)
        if i == 1 or i == 3:
            f.line(x, 70, x, 138, RUST, 3.2)
        f.line(x, 207 - 34 * vel, x + 84, 207 - 34 * (vel + sign), BLUE, 3.2)
        path = [
            (x + 84 * u, 287 + 62 * (start + u * vel + 0.5 * u * u * sign)) for u in np.arange(21) / 20
        ]
        f.path(path, TEAL, 3.1)
        if i % 2 == 0:
            f.marker(x, path[0][1], TEAL, 5.8, fill=WHITE)
        start += vel + 0.5 * sign
        vel += sign
    f.marker(439, 287, TEAL, 5.8, fill=WHITE)
    for i in range(5):
        f.label(103 + 84 * i, 365, f"{i * 0.3:g}", 18, MUTED, align="center")
    f.label(236, 397, "单轴归一化示意  ·  时间（s）", 19, TEXT, align="center")
    f.title(485, 23, "(b)", "按时完成的任务数")
    f.title(952, 23, "(c)", "需追加的推演次数")
    times = ("6", "10", "18")

    def count(d, method, field="on_time"):
        return result["deadlines"][d]["methods"][method][field]

    groups = [
        ("conventional", "锁定关节", MUTED),
        ("active", "辨识协同", TEAL),
        ("nominal", "原参数", VIOLET),
        ("observed", "辨识择优", BLUE),
        ("learned", "学习复核", RUST),
    ]
    for i, (method, label, col) in enumerate(groups):
        y = 118 + 54 * i
        if i == 4:
            f.rect(484, y - 24, 418, 48, HAZE)
        f.label(490, y, label, 21, col, bold=True)
        for j, d in enumerate(times):
            x = 638 + 106 * j
            if not i:
                f.label(x, 69, d + " s", 21, TEXT, align="center")
            n = count(d, method)
            f.label(x, y - 6, n, 21, INK, bold=i == 4, align="center")
            f.line(x - 43, y + 14, x + 43, y + 14, GRID, 5.4)
            f.line(x - 43, y + 14, x - 43 + n * 86 / result["tasks"], y + 14, col, 5.4)
    f.label(690, 397, "各时限使用同一批 520 个目标", 19, TEXT, align="center")
    for i, (key, name, col) in enumerate(
        [("reviewAll", "逐项", MUTED), ("forecastOnly", "按冲量", TEAL), ("learned", "按学习分数", RUST)]
    ):
        f.key([962, 1082, 1220][i], 69, name, col)
        for j, d in enumerate(times):
            n = count(d, key, "extra")
            yy = 107 + j * 92 + i * 25
            if not i:
                f.label(968, yy + 25, d + " s", 21, INK)
            f.rect(1036, yy - 8, 316, 16, HAZE)
            f.rect(1036, yy - 8, 316 * n / 450, 16, col)
            f.label(1424, yy, n, 19, TEXT, bold=i == 2, align="right")
    f.label(1181, 397, "仅计原参数方案在估计机体上的复核", 19, TEXT, align="center")
    f.save()
