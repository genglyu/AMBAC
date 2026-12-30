"""Coverage, cost and the difference between a single success and a repertoire."""

from functools import lru_cache

import numpy as np

from ambac.twin.authority import DIRECTIONS
from scripts.conference.art.plot import (
    BLUE,
    GRID,
    INK,
    MUTED,
    NAMES,
    PETROL,
    RIGS,
    RUST,
    TEXT,
    WHITE,
    Figure,
    between,
    data,
)


@lru_cache(maxsize=1)
def winners():
    a = sum((data(name)["results"] for name in ("sphere", "practice", "expanded")), [])
    best = data("expanded")["stages"][-1]["witness"]
    result = {(r["vehicle"], r["axis"]): (a[i], i) for k, i in best.items() for r in [a[i]]}
    if len(result) != 130:
        raise ValueError("Incomplete study")
    return result


def heat(v):
    if v <= 18:
        a = np.clip(np.log(v / 0.5) / np.log(36), 0, 1)
        return between("#063c42", "#e7f3ef", a), WHITE if a < 0.43 else INK
    a = np.clip((v - 18) / 30, 0, 1) ** 0.72
    return between("#fee7c9", "#aa3017", a), WHITE if a > 0.69 else "#592814"


def directions():
    p = Figure("coverage", 637)
    p.label(4, 21, "30° 纯肢体样条  /  前 412 次搜索的通过时间（秒）", 23, INK, bold=True)
    p.label(611, 21, "旋转轴分量依次为 x、y、z", 20, TEXT)
    p.marker(954, 20, INK, 4.8)
    p.label(973, 21, "首次无解", 20, TEXT)
    p.marker(1120, 20, INK, 5.4, 1, fill=WHITE)
    p.label(1136, 21, "首次已解但超时", 20, TEXT)
    p.rect(1330, 9, 22, 22, None, BLUE, 2.6)
    p.label(1361, 21, "开发轴", 20, TEXT)
    first = {(r["vehicle"], r["axis"]): r for r in data("sphere")["results"]}
    # Each direction is shown above its antipode.
    order = [21, 15, 13, 24, 18, 22, 20, 16, 14, 25, 23, 19, 8]
    apts = data("jet_sphere")["summary"]
    left, step = 194, 84
    for j in range(2):
        top = 98 + j * 261
        p.label(2, top - 27, "轴向" if j == 0 else "相反轴向", 20, PETROL, bold=True)
        p.label(1360, top - 27, "按时", 20, TEXT, bold=True)
        for r, key in enumerate(RIGS):
            p.label(3, top + 21 + 42 * r, NAMES[key], 21, INK, bold=True)
            n = 0
            for col, ii in enumerate(order):
                i = ii if not j else 25 - ii
                x = left + col * step
                y = top + 42 * r
                if not r:
                    sign = "".join("+" if v > 0 else "−" if v < 0 else "0" for v in DIRECTIONS[i])
                    p.label(x + 16, top - 27, f"{i:02}", 17.7, MUTED, align="center")
                    p.label(
                        x + 53, top - 27, sign, 19.5, BLUE if i == 8 else TEXT, bold=True, align="center"
                    )
                chosen, _ = winners()[key, i]
                base = first[key, i]
                v = chosen["time_s"]
                n += int(chosen["on_time"])
                col0, col1 = heat(v)
                p.rect(x + 1, y + 1, step - 2, 40, col0)
                if not base["on_time"]:
                    p.marker(
                        x + 9,
                        y + 9,
                        col1,
                        3.3,
                        int(base["passed"]),
                        fill=col0 if base["passed"] else col1,
                    )
                p.label(x + step / 2 + 2, y + 21, f"{v:.2f}", 20, col1, align="center")
            if apts[key] != 26:
                raise ValueError("Jet baseline changed")
            p.label(1377, top + 21 + 42 * r, f"{n} / 13", 20, TEXT, align="center")
        for col in [3, 9]:
            x = left + col * step
            p.line(x, top - 40, x, top + 211, WHITE, 6)
            p.line(x, top - 40, x, top + 211, GRID, 1)
    p.rect(left + 12 * step - 1, 51, step + 2, 259, None, BLUE, 2.5)
    p.label(5, 603, "按时", 20, INK, bold=True)
    for j, v in enumerate([0.5, 1, 2, 4, 8, 12, 18, 20, 25, 30, 35, 40, 45, 48]):
        x = 74 + 82 * j + int(j >= 7) * 115
        if j == 7:
            p.label(x - 85, 603, "超时", 20, RUST, bold=True)
        col, text = heat(v)
        p.rect(x, 586, 81, 34, col)
        p.label(x + 40.5, 603, f"{v:g}", 19, text, align="center")
    p.save()
