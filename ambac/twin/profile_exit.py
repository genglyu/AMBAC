"""Continuous rearward-to-oblique departures for the five design-scale vehicles.

Use the same inertial gate and clock as the six-axis baseline. The last two
seconds sustain a verified torque-free throttle pattern. Full power on every
valve is not always possible without an external moment.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from .build import write
from .clearance import audit
from .common import D2R
from .design import FOLDER as PROFILES
from .design import Design
from .envelope import Envelope
from .flight import norm
from .layout_exit import ENTRY, FLEX, RED, TIME
from .mobility import table
from .morph_exit import DrumExit, trim
from .retreat import CORRIDOR, RESERVE, Exit, horizon, ray
from .retreat_study import measure
from .vector import Limits

FOLDER = PROFILES / "departures"
# Candidate from the stance search. Like the common 51° overshoot, it
# is a feasible design choice, not a dimension or a global optimum.
RX = D2R * np.array([-54, 15, 10, 10] * 2 + [-31, 11, -12, 12, -5, 29] * 2)
KEYS = ("rx78", "zaku", "ball", "zeong", "oggo", "oggo_deployed", "ball_slanted")


def design(name):
    key, _, mode = name.partition("_")
    with TemporaryDirectory() as tmp:
        return Design(key, mode or "nominal").compile(Path(tmp))


def steady(plant, q, tilt):
    r = plant.rig(rcs_scale=0.0)
    if tilt is None:
        return trim(r, q)
    envelope = Envelope(r, q, limits=Limits(14.83, 9.8))
    f, z = envelope.ray(ray(tilt))
    levels = envelope.command(z)
    if f < 1.0 or np.max(levels - r.caps) > 1.0e-4 or len(envelope.ids) != sum(~r.aux):
        raise ValueError(("Insufficient trim", f, np.max(levels - r.caps)))
    axes = r.steering_axes.copy()
    return tilt, (envelope.ids.copy(), axes, f * 1000 / r.mass, levels)


def setup(name, *, posture=None, tilt=None, flex=None, lean=10.0, over=51.0):
    plant = design(name)
    key = plant.name
    human = key in ("rx78", "zaku")
    q = posture if posture is not None else {"rx78": RX, "zaku": RED}.get(name, plant.q)
    if tilt is None:
        tilt = {"rx78": 131.0, "zaku": 169.9, "ball": 104.75, "ball_slanted": 116.5}.get(name)
    angle, axes = steady(plant, q, tilt)
    r = plant.rig()
    cls = DrumExit if key == "oggo" else Exit
    plan = cls(
        30.0,
        15.0,
        12.0,
        over,
        direction=-1.0,
        lean=lean,
        open_s=TIME - lean,
        tilt=angle,
        stance=q,
        nozzles=axes,
        vehicle=r,
        fold=(FLEX if human else ()) if flex is None else flex,
    )
    if key == "oggo":
        plan.steer(r)
    t = np.linspace(0, plan.T, 760)
    points = plan.basis(t)[3]
    jets = {j: v for j, v in zip(plan.ids, plan.directions(t).transpose(1, 0, 2), strict=True)}
    report = audit(key, points, True, steering=jets, prototype=plant)
    blocked = sorted({p.split("/")[0] for p in report["plume"]})
    if report["body"] or set(blocked) & set(np.array(r.names)[~r.aux]):
        raise ArithmeticError(("Occlusion", report))
    r = plant.rig(blocked=blocked)
    r.steering = plan
    r.steering_axes = plan.target
    x = r.at(q)
    force = x.n * plan.levels[:, None]
    torque = np.cross(x.r - x.c, force).sum(0)
    if norm(torque) > 1.0e-3 or norm(force.sum(0) - r.mass * plan.boost * ray(angle)) > 1.0e-3:
        raise ArithmeticError(("trim", torque))
    r.steering_axes = None
    return plan, r, plant


def optimize(plan, rig, *, infeasibility_check=None):
    horizon(
        plan,
        rig,
        limit=CORRIDOR,
        reserve=RESERVE,
        no_advance=True,
        gate=(2, 60.0),
        entry_state=ENTRY,
        thrift=0.002 * 60000 / rig.mass,
        trimmed=True,
        infeasibility_check=infeasibility_check,
    )


def run(task, output=FOLDER):
    name, res = task
    plan, r, p = setup(name)
    optimize(plan, r)
    row = measure(plan, r, name, res, output=output, prototype=p)
    gate = row["stages"][1]
    dp, dv = norm(np.array([gate["position_m"], gate["velocity_m_s"]]) - ENTRY)
    row.update(
        gate_position_error_m=float(dp),
        gate_speed_error_m_s=float(dv),
        tilt_deg=gate["pitch_deg"],
        mass_kg=r.mass,
        blocked=list(r.blocked),
        q_end_deg=(plan.stages[-1].stance / D2R).tolist(),
        trim_N=plan.sustained.tolist(),
        axial_accel_m_s2=float(plan.boost),
        main_pct=100 * float(plan.sustained[r.main].sum() / r.caps[r.main].sum()),
        leg_pct=100 * float(plan.sustained[r.leg].sum() / r.caps[r.leg].sum()) if any(r.leg) else None,
        fuel_pct=100 * float(row["fuel_kg"] / r.mass),
        pose_name=name,
    )
    for stage in row["stages"]:
        for prefix in ("min", "mean"):
            stage[prefix + "_leg_kN"] = stage.pop(prefix + "_sole_kN")
    if not row["passed"] or dp > 1.0e-4 or dv > 1.0e-5 or abs(gate["t_s"] - TIME) > 1.0e-7:
        raise ArithmeticError(
            ("Failed departure", str(row)[:600], row.get("geometry"), row["gimbal"]["leg_angle"], dp, dv)
        )
    return row


def study(workers):
    FOLDER.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(workers) as pool:
        values = list(pool.map(run, [(k, r) for r in (1, 2) for k in KEYS]))
    cases, fine = ({a["id"]: a for a in values if a["resolution"] == res} for res in (1, 2))
    write(
        FOLDER / "summary.json",
        dict(cases=cases, half_step=fine, gate_s=TIME, entry=ENTRY.tolist(), rcs_fraction=0.10),
    )
    fields = (
        "id",
        "key",
        "resolution",
        "tilt_deg",
        "mass_kg",
        "total_s",
        "gate_position_error_m",
        "gate_speed_error_m_s",
        "main_pct",
        "leg_pct",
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
        [{**{k: a[k] for k in fields}, **{k: a["exit_course"][k] for k in course}} for a in values],
    )


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--workers", type=int, default=7)
    study(ap.parse_args().workers)
