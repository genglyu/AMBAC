"""Zero-propellant portability: replay joint curves or solve with new inertia.

Prescribe no attitude constraint in MuJoCo. Its unactuated base is measured
after a two-second torque-free hold. For a replay only the desired angles,
rates and accelerations are copied. The usual joint torque servo remains on
the actual plant, so the frozen trajectory gets the benefit of re-tracking.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from functools import lru_cache

import numpy as np
from scipy.spatial.transform import Rotation

from .authority import DIRECTIONS
from .build import write
from .common import D2R
from .controller import Request, Snapshot, capture, inverse, passive_candidate, separated_candidate
from .design_data import ORDER
from .flight import flight
from .ms_model import FOLDER
from .ms_trials import read
from .state_study import write_rows

OUT = FOLDER / "ambac"


@lru_cache(maxsize=18)
def initial(name):
    job = dict(state=dict(vehicle=name), options=dict(mode="ambac", self_contact="allow"))
    req = Request.parse(job)
    c = req.craft
    r = c.vehicle("native")
    state = Snapshot.start(req, r)
    return req, r, capture(c, r, state), inverse(c, r, c.q)


def solve(name, target, loop):
    req, r, c, inv = initial(name)
    return passive_candidate(replace(req, target=target), c, r, inv, loop=loop)


def verify(name, target, path, res, save):
    req, r, c, _ = initial(name)
    z, m = flight(r, path.path, path.T, resolution=res, settle=0.0, passive=True, preload=c.x.load)
    if np.any(z["u"]) or m["fuel_kg"] != 0.0 or np.any(z["tau"][z["t"] >= path.T + 1.0e-9]):
        raise ArithmeticError("Power after release or unexpected propellant")
    if not np.array_equal(z["qpos"][0], c.x.pos) or not np.array_equal(z["qvel"][0], c.x.vel):
        raise AssertionError("Initial condition changed")
    hold = z["t"] >= path.T - 1.0e-9
    error = float(
        np.max(
            (target.inv() * Rotation.from_quat(z["qpos"][hold, 3:7], scalar_first=True)).magnitude()
            / D2R
        )
    )
    ok = req.craft.audit(z["qpos"][:, 7:], np.zeros(r.ng, bool))["passed"]
    if not ok:
        raise ArithmeticError("Geometry overlap")
    if save is not None:
        np.savez_compressed(
            save,
            **{k: z[k][::res] for k in ("qpos", "qvel", "q_cmd", "com", "H", "tau", "energy", "t", "u")},
        )
    return dict(
        passed=bool(
            m["hold_pass"] and error <= 0.001 and max(m["H_error_Nms"], m["P_error_Ns"]) <= 0.002
        ),
        error_deg=error,
        step_s=m["step_s"],
        time_s=m["total_s"],
        coast_s=m["drift_s"],
        work_kJ=m["work_kJ"],
        fuel_kg=m["fuel_kg"],
        spin_deg_s=m["hold_rate_deg_s"],
        drift_deg=m["joint_drift_deg"],
        margin=m["reserve"],
        torque_frac=m["torque_frac"],
        rate_frac=m["speed_frac"],
        P_error_Ns=m["P_error_Ns"],
        H_error_Nms=m["H_error_Nms"],
        energy_error_J=m["energy_error_J"],
        joint_error_deg=m["joint_error_deg"],
    )


def run_one(args):
    key, deg, i, reuse, guarded = args
    target = Rotation.from_rotvec(DIRECTIONS[i] * D2R * deg)
    label = f"{key}_{deg}_{i:02d}"
    root = OUT / ("guarded" if guarded else "records")
    if reuse and (root / (label + ".json")).exists():
        return read(root / (label + ".json"))
    results = []
    old = None
    for mode, suffix in [("legacy", ""), ("ports", "_ms_ports"), ("replay", "_ms"), ("resolved", "_ms")]:
        name = key + suffix
        row = dict(
            id=label,
            vehicle=name,
            mode=mode,
            family=key,
            index=i,
            angle_deg=deg,
            axis=DIRECTIONS[i].tolist(),
            passed=False,
            attempted=True,
        )
        results.append(row)
        if mode in ("replay", "ports") and old is None:
            row.update(attempted=False, reason="No verified legacy stroke")
            continue
        stage = "plan"
        try:
            if mode in ("legacy", "resolved"):
                try:
                    path = solve(name, target, False)
                except (ValueError, ArithmeticError):
                    if guarded:
                        req, r, c, inv = initial(name)
                        path = separated_candidate(replace(req, target=target), c, r, inv)
                    elif deg == 1:
                        raise
                    else:
                        path = solve(name, target, True)
            else:
                path = old
            row["planner"] = path.name
            row.update(path.detail)
            stage = "forward"
            save = root / (label + "_" + mode + ".npz") if deg > 1 else None
            m = verify(name, target, path, path.res, save)
            row.update(m)
            row["passed"] = False
            stage = "refined"
            b = verify(name, target, path, path.res * 2, None)
            row.update({"half_" + k: v for k, v in b.items() if k != "passed"})
            passed = m["passed"] and b["passed"]
            row.update(passed=passed, reason="" if passed else "Terminal error or momentum residual")
            if mode == "legacy" and passed:
                old = path
        except (ArithmeticError, ValueError, AssertionError) as e:
            if isinstance(e, AssertionError) and str(e) != "Hardware limit":
                raise
            row["reason"] = stage + ": " + str(e)[:180]
    write(root / (label + ".json"), results)
    print(
        label,
        [
            (m["mode"], m["passed"], round(m.get("error_deg", -1), 6), m.get("reason", "")[:36])
            for m in results
        ],
        flush=True,
    )
    return results


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=8)
    p.add_argument("--reuse", action="store_true")
    p.add_argument("--combined", action="store_true")
    p.add_argument("--guarded", action="store_true")
    a = p.parse_args()
    (OUT / ("guarded" if a.guarded else "records")).mkdir(parents=True, exist_ok=True)
    jobs = [(k, 30, 8, a.reuse, a.guarded) for k in reversed(ORDER)]
    if not a.combined:
        jobs.extend((k, 1, i, a.reuse, a.guarded) for i in range(26) for k in ORDER)
    with ProcessPoolExecutor(max_workers=a.workers) as pool:
        rows = [m for r in pool.map(run_one, jobs) for m in r]
    write_rows(("guarded_" if a.guarded else "") + ("combined" if a.combined else "summary"), rows, OUT)


if __name__ == "__main__":
    main()
