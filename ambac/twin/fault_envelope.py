"""Post-recovery thrust and rotation authority of the remaining hardware.

The relative directions are in the hull frame at the measured post-coast shape.
These are instantaneous maxima with frozen joints. No acceleration is inferred
from a kinematic reach or from a thrust-to-total-mass ratio.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor

import mujoco as mj
import numpy as np

from .authority import DIRECTIONS
from .build import write
from .common import D2R
from .condition import assemble
from .envelope import Envelope
from .mobility import evaluate, sphere, table
from .post_fault import limbs
from .recovery import CASES, OUT

FOLDER = OUT / "envelope"


def rotation_authority(rig, q, axis):
    """Max signed-axis angular acceleration from rest at zero COM force.
    Neutral nozzle axes. Check the LP result by applying real forces in MuJoCo.
    """
    x = rig.at(q, alpha=axis)
    try:
        thrust, load = rig.allocate(x, peak=True)
    except ValueError as exc:
        if "Infeasible jet demand" not in str(exc):
            raise
        return dict(axis=axis.tolist(), rate_deg_s2=0.0, feasible=False)
    levels = thrust / load
    tau = (x.tau - x.D @ thrust) / load
    m = rig.m
    d = mj.MjData(m)
    d.qpos[7:] = q
    mj.mj_fwdPosition(m, d)
    rig.fire(d, levels)
    d.ctrl[:] = tau
    mj.mj_forward(m, d)
    err = float(np.max(abs(d.qacc[3:] - np.r_[axis / load, np.zeros(m.nu)])))
    force = float(np.linalg.norm(x.B[:3] @ levels))
    if err > 1.0e-6 or force > 0.001 or np.max(abs(tau) / rig.effort, initial=0) > 1.00001:
        raise ArithmeticError("Unbalanced acceleration")
    return dict(
        axis=axis.tolist(),
        rate_deg_s2=float(1 / (load * D2R)),
        feasible=True,
        force_error_N=force,
        accel_error_rad_s2=err,
        thrust_N=levels.tolist(),
        torque_Nm=tau.tolist(),
    )


def one(args):
    key, case, level = args
    name = f"{key}_{case}"
    craft = assemble(key, limbs=limbs(key, case))
    with np.load(OUT / "records" / f"{name}_parallel.npz") as z:
        q = z["qpos"][-1, 7:].copy()
    rig = craft.vehicle("native")
    env = Envelope(rig, q, 0.5)
    data = evaluate(
        env, key, case, level, FOLDER / "solutions", name=name, validate=True, peak_tol=0.005
    )
    static = craft.vehicle("native", q=q)
    rotations = [rotation_authority(static, q, n) for n in DIRECTIONS]
    write(
        FOLDER / "solutions" / f"{name}_angular.json",
        dict(ports=static.names, joints=[j.name for j in craft.table], rays=rotations),
    )
    return dict(
        key=key,
        case=case,
        mass_kg=float(rig.mass),
        active_joints=rig.m.nu,
        guaranteed_m_s2=data["min_m_s2"],
        mean_m_s2=data["mean_m_s2"],
        max_m_s2=data["max_m_s2"],
        p10_m_s2=data["p10_m_s2"],
        area_05_pct=data["area_05_pct"],
        **{k + "_m_s2": v["a"] for k, v in data["tests"].items() if k not in ("peak", "weak")},
        min26_deg_s2=min(ray["rate_deg_s2"] for ray in rotations),
        max26_deg_s2=max(ray["rate_deg_s2"] for ray in rotations),
        coarse_mean_m_s2=data["coarse"]["mean_m_s2"],
        max_burn_error_m_s=max(v["error_m_s"] for v in data["tests"].values()),
        max_burn_rotation_deg=max(v["measured"]["angle_deg"] for v in data["tests"].values()),
    )


def run(workers=8, level=4):
    FOLDER.mkdir(exist_ok=True, parents=True)
    dirs, faces, w = sphere(level)
    np.savez_compressed(FOLDER / "sphere.npz", directions=dirs, faces=faces, weights=w)
    with ProcessPoolExecutor(workers) as pool:
        rows = list(pool.map(one, [(k, c, level) for k, c in CASES]))
    write(FOLDER / "summary.json", rows)
    table(FOLDER / "summary.csv", rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--level", type=int, default=4, choices=range(2, 7))
    run(**vars(parser.parse_args()))
