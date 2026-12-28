"""Control for the airborne correction experiment: finish first, turn afterwards.

The old command finishes at t=3.2 s. The new action uses its actual final
state immediately, without a feedback hold, a reset or an interposed wait.
It is independent of when, prior to t=3.2 s, the change was requested.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace

import numpy as np
from scipy.spatial.transform import Rotation

from .continuation import Transfer
from .experiment import save_csv
from .flight import FlightController
from .mission import Weights
from .origin_study import initial_state, record, restore, write_json
from .origin_verify import bound_gap
from .retarget import AXES, OUT, Window, archive, target_vector
from .simulate import simulate
from .spatial import quaternion, rotation


def baseline(tag, deg, *, nominal=3.2, steps=2000, command=None):
    label = f"wait_{tag}_{deg:g}"
    w = Window(0.35, nominal, steps)
    m = w.m
    d = initial_state(w.task)
    ctrl = FlightController(m, w.p, steps)
    m.opt.timestep = nominal / steps
    base = simulate(m, w.p, controller=ctrl, state=d)
    base.validate(closed=False)
    shift = target_vector(AXES[tag], deg)
    goal = w.old * Rotation.from_rotvec(shift)
    if command is None:
        z = Transfer(
            goal,
            rotation(d.qpos[3:7]),
            d.qpos[7:],
            plant=m,
            options=replace(w.task.options, refine=44, multistart=False),
        )
        z.trial(direct=True)
        z.trial(amplitude=0.04)
        if not z.candidates:
            z.search()
        v = z.run(label, state=d, steps=steps)
    else:
        z, c = restore(command, plant=m)
        v = z.verify(c, label, state=d, steps=steps)
    a = v.stats
    b = base.stats
    if not (
        np.array_equal(v.data["qpos"][0], base.data["qpos"][-1])
        and np.array_equal(v.data["qvel"][0], base.data["qvel"][-1])
    ):
        raise AssertionError("Interrupted transfer between the two actions")
    upper = a["duration_s"] + nominal
    if abs(d.time - upper - a["hold_s"]) > 1.0e-6:
        raise AssertionError("Handover timing error")
    work = a["positive_work_J"] + b["positive_work_J"]
    metrics = dict(
        name=label,
        axis=tag,
        offset_deg=deg,
        nominal_s=nominal,
        total_s=upper,
        extra_s=a["duration_s"],
        work_J=work,
        propellant_kg=0.0,
        loss=Weights().loss(0.0, work, upper),
        peak_power_W=max(a["stage_peak_power_W"], b["stage_peak_power_W"]),
        peak_torque_Nm=max(a["requested_torque_Nm"], b["requested_torque_Nm"]),
        peak_rate_deg_s=max(a["peak_rate_deg_s"], b["peak_rate_deg_s"]),
        peak_force_N=0.0,
        clearance_m=min(a["min_clearance_m"], b["min_clearance_m"]),
        reserve=a["slack_fraction"],
        hold_error_deg=a["hold_error_deg"],
        hold_omega_deg_s=a["hold_omega_deg_s"],
        hold_s=a["hold_s"],
    )
    return w, shift, metrics, base, v, record(z, v)


def check(job):
    tag, deg = job
    w, shift, s, pre, post, command = baseline(tag, deg)
    _, _, check, _, _, _ = baseline(tag, deg, steps=4000, command=command)
    if abs(check["work_J"] - s["work_J"]) > 50.0:
        raise AssertionError("Work integral failed to converge")
    s["step_refinement_deg"] = check["hold_error_deg"]
    s["tail_bound_m"] = bound_gap(w.m, post.plan, post.stats["min_clearance_m"])["gap_lower_m"]
    p = dict(
        goal=list(quaternion(w.old * Rotation.from_rotvec(shift))), first=asdict(w.p), second=command
    )
    if tag == "diag" and deg in (3, 6):
        archive(s["name"], w, shift, p, s, [pre, post], post.data["hold"], OUT)
    else:
        write_json(OUT / (s["name"] + ".json"), dict(proposal=p, stats=s))
    print(s["name"], round(s["total_s"], 3), round(s["work_J"] / 1000.0, 1), flush=True)
    return s


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=8)
    args = p.parse_args()
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        records = list(pool.map(check, [(tag, deg) for tag in AXES for deg in (1, 3, 6, 12)]))
    save_csv(OUT / "wait.csv", records)


if __name__ == "__main__":
    main()
