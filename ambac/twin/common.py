"""Shared SI conventions and kinematic data types. No rendering dependencies."""

from dataclasses import asdict, dataclass

import numpy as np

SIDES = ("l", "r")
D2R = np.pi / 180
MAIN_N = 220000.0
LEG_N = 60000.0
AUX_N = 4000.0
AUX_TOTAL_N = 24000.0
G0 = 9.80665
HOLD = 2.0
ISP = 220.0


def unit(x):
    a = np.asarray(x, float)
    length = np.linalg.norm(a, axis=-1, keepdims=True)
    if not np.all(np.isfinite(length)) or np.any(length < 1.0e-12):
        raise ValueError("Null axis")
    return a / length


@dataclass
class Joint:
    name: str
    parent: str
    link: str
    origin: list
    axis: list
    limits: list
    effort: float
    speed: float

    @property
    def range(self):
        return np.deg2rad(self.limits)


def articulated(table):
    return [
        {
            "name": r.name,
            "parent": r.parent,
            "link": r.link,
            "origin": r.origin,
            "axis": r.axis,
            "limits_deg": r.limits,
            "effort_Nm": r.effort,
            "speed_rad_s": r.speed,
        }
        for r in table
    ]


@dataclass
class Jet:
    name: str
    link: str
    group: str
    pos: list
    axis: list
    limit: float
    mounting: str
    source: str

    radius_m: float | None = None

    def record(self):
        data = asdict(self)
        if self.radius_m is None:
            data.pop("radius_m")
        return data


def limits(table):
    return (
        np.array([r.range for r in table]).reshape(-1, 2).T,
        np.array([r.effort for r in table]),
        np.array([r.speed for r in table]),
    )


def fk(table, q):
    """An independent tree traversal used to check all three file formats."""
    from scipy.spatial.transform import Rotation

    q = np.asarray(q, float)
    if q.shape[-1] != len(table):
        raise ValueError(f"Expected {len(table)} angles")
    shape = (*q.shape[:-1], 3)
    out = {"hull": (np.zeros(shape), np.broadcast_to(np.eye(3), (*shape, 3)))}
    for i, j in enumerate(table):
        p, A = out[j.parent]
        a = q[..., i, None] * np.array(j.axis)
        B = Rotation.from_rotvec(a.reshape(-1, 3)).as_matrix().reshape(*shape, 3)
        out[j.link] = p + A @ np.asarray(j.origin), A @ B
    return out
