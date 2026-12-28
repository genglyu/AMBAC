"""Three six-joint plants meet the same 60 m / 24 m/s gate as the humanoids.

The drum and hull angles on the carrier can trade almost one for one. The
last two seconds use parallel, fully open mains with their combined thrust
line through the instantaneous centre of mass. No pose or velocity resets.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from .build import write
from .common import D2R, unit
from .envelope import safe_limits
from .flight import norm
from .layout_exit import ENTRY, TIME
from .mobility import table
from .morphology import DIRECTORY, Prototype
from .retreat import CORRIDOR, DT, RESERVE, Exit, horizon, ray
from .retreat_study import measure

FOLDER = DIRECTORY / "departures"
POSES = {
    "ball_ready": ("ball", "ready"),
    "ball_fold": ("ball", "fold"),
    "zeong_ready": ("zeong", "ready"),
    "zeong_fold": ("zeong", "fold"),
    **{f"oggo_{angle:03}": ("oggo", angle) for angle in (0, 45, 90, 120, 135, 150, 160)},
}


def trim(rig, q):
    """Parallel reaction axes through the thrust-weighted centre of the mains."""
    ids = np.flatnonzero(rig.main)
    x = rig.at(q)
    pivot = np.average(x.r[ids], axis=0, weights=rig.caps[ids])
    n = unit(x.c - pivot)
    tilt = np.arctan2(n[2], -n[0]) / D2R % 360
    if norm(n - ray(tilt)) > 1.0e-9:
        raise ArithmeticError("Not a symmetric configuration")
    mount = rig.d.xmat[rig.bodies[ids]].reshape(-1, 3, 3)
    local = mount.transpose(0, 2, 1) @ n
    power = np.where(rig.main, rig.caps, 0.0)
    torque = np.cross(x.r - x.c, power[:, None] * n).sum(0)
    if norm(torque) > 1.0e-5:
        raise ArithmeticError("Full-power trim torque")
    return float(tilt), (ids, local, power.sum() / rig.mass, power)


class DrumExit(Exit):
    """Feed forward a turning couple from two independently swivelling bells."""

    def steer(self, rig):
        self.knots = np.linspace(self.times[2], self.times[3], 1 + round(self.stages[2].seconds / DT))
        _, w, alpha, Q, dq, ddq = self.basis(self.knots)
        moments = np.array([rig.at(*args).w[3:] for args in zip(Q, dq, ddq, w, alpha, strict=True)])
        x = rig.at(Q[0])
        arm = x.r[self.ids] - x.c
        span = arm[:, 1]
        if len(span) != 2 or abs(span.sum()) > 1.0e-8 or abs(span[0]) < 1.0e-6:
            raise ArithmeticError("Expected two symmetric mains")
        # Linearized at full thrust. Common pitch gives a moment about Y.
        # Opposite offsets use the lateral lever to bank about the thrust axis.
        # The subsequent LP and MuJoCo both use the exact trigonometric axes.
        force = self.levels.sum()
        differential = moments @ ray(self.stages[2].pitch) / force
        pitch = moments[:, 1] / (force * norm(arm.mean(0)))
        self.offset = differential[:, None] / span + pitch[:, None]
        self.offset[[0, -1]] = 0.0

    def directions(self, t):
        nominal = super().directions(t)
        angles = np.column_stack([np.interp(t, self.knots, column) for column in self.offset.T])
        c, s = np.cos(angles), np.sin(angles)
        x, y, z = nominal.transpose(2, 0, 1)
        return np.stack((x * c - z * s, y, z * c + x * s), axis=-1)


def prepare(name, folder):
    key, stance = POSES[name]
    plant = Prototype(key).compile(folder)
    if key == "oggo":
        q = plant.q.copy()
        q[[0, 3]] = stance * D2R
    else:
        q = plant.configuration(stance)
    # Conservatively disable any auxiliary port that crosses a link on the
    # way to the selected pose. Independently audit every integrated step.
    initial = plant.rig()
    blocked = set()
    for sample in np.linspace(plant.q, q, 65 if np.any(q != plant.q) else 1):
        limits, _ = safe_limits(initial, sample)
        for j in np.flatnonzero(limits < 0.0):
            if not initial.aux[j]:
                raise ArithmeticError("Unavailable main")
            blocked.add(initial.names[j])
    rig = plant.rig(blocked=sorted(blocked))
    angle, axes = trim(rig, q)
    cls = DrumExit if key == "oggo" else Exit
    plan = cls(
        30.0,
        15.0,
        12.0,
        46.0,
        direction=-1.0,
        lean=10.0,
        open_s=1.2,
        tilt=angle,
        stance=q,
        nozzles=axes,
        vehicle=rig,
        fold=(),
    )
    if isinstance(plan, DrumExit):
        plan.steer(rig)
    return plan, rig, plant


def run(args):
    name, resolution = args
    with TemporaryDirectory() as tmp:
        plan, rig, plant = prepare(name, Path(tmp))
    horizon(
        plan,
        rig,
        limit=CORRIDOR,
        reserve=RESERVE,
        no_advance=True,
        gate=(2, 60.0),
        entry_state=ENTRY,
        thrift=0.002 * 60000.0 / rig.mass,
    )
    row = measure(plan, rig, name, resolution, output=FOLDER, prototype=plant)
    start = row["stages"][1]
    dp, dv = norm(np.array([start["position_m"], start["velocity_m_s"]]) - ENTRY)
    trial = row["stages"][-1]
    row.update(
        gate_position_error_m=float(dp),
        gate_speed_error_m_s=float(dv),
        tilt_deg=trial["pitch_deg"],
        q_end_deg=(plan.stages[-1].stance / D2R).tolist(),
        blocked=list(rig.blocked),
        mass_kg=float(rig.mass),
        fuel_pct=100.0 * row["fuel_kg"] / rig.mass,
        main_kN=float(rig.caps[rig.main].sum() / 1000.0),
        axial_accel_m_s2=float(plan.boost),
        drum_deg=POSES[name][1] if rig.key == "oggo" else None,
    )
    for stage in row["stages"]:
        del stage["min_sole_kN"], stage["mean_sole_kN"]
    if (
        not row["passed"]
        or dp > 1.0e-4
        or dv > 1.0e-5
        or abs(start["t_s"] - TIME) > 1.0e-8
        or abs(trial["min_main_kN"] - row["main_kN"]) > 1.0e-5
    ):
        raise ArithmeticError(f"Gate or departure check failed for {name}")
    return row


def study(workers):
    FOLDER.mkdir(exist_ok=True, parents=True)
    with ProcessPoolExecutor(max_workers=workers) as pool:
        rows = list(pool.map(run, [(n, r) for r in (1, 2) for n in POSES]))
    cases, fine = ({a["id"]: a for a in rows if a["resolution"] == res} for res in (1, 2))
    write(
        FOLDER / "summary.json",
        dict(cases=cases, half_step=fine, gate_s=TIME, entry=ENTRY.tolist(), rcs_fraction=0.1),
    )
    fields = (
        "id",
        "key",
        "resolution",
        "drum_deg",
        "tilt_deg",
        "mass_kg",
        "total_s",
        "gate_position_error_m",
        "gate_speed_error_m_s",
        "main_kN",
        "axial_accel_m_s2",
        "reserve",
        "rear_m",
        "fuel_kg",
        "fuel_pct",
        "work_kJ",
        "hold_error_deg",
        "hold_rate_deg_s",
        "passed",
    )
    course = ("final_speed_m_s", "min_radius_m", "radius_speed_m_s", "velocity_error_deg")
    table(
        FOLDER / "summary.csv",
        [{**{k: a[k] for k in fields}, **{k: a["exit_course"][k] for k in course}} for a in rows],
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=6)
    study(parser.parse_args().workers)
