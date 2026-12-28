"""Fly the 3-D departure with three tank positions and a measured mass history.

Each counterfactual uses exactly the same 25 Hz valve history as the original
fixed-mass arc. Corrected runs replan and then close the force and moment loop.
No external wrench or velocity reset is used between phases.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from .build import write
from .clearance import audit
from .common import D2R, ISP
from .depletion import (
    CAPACITY,
    TANKS,
    VE,
    Balance,
    ChangingMass,
    Tank,
    plan_exit,
    rollout,
    rotation,
)
from .effort import Vehicle
from .envelope import Envelope
from .flight import norm
from .mechanical import GROSS
from .mobility import read, table
from .retreat import CORRIDOR, DT, PUSH, RESERVE, horizon
from .retreat_study import FOLDER as SOURCE
from .vector import Limits

FOLDER = SOURCE.parent / "depletion"


def static(name):
    """Maximum acceleration along the specified axis, with no RCS."""
    tank = Tank.from_hull(name)
    b = Balance(tank)
    rig = Vehicle("rx78", rcs_scale=0.0)
    plant = ChangingMass(rig, tank)
    rows = []
    for loss in np.arange(0.0, CAPACITY + 0.1, 100.0):
        plant.drain(loss)
        c = b.center(PUSH[0], loss)
        M = np.cross(b.loc - c, b.force * b.n).sum(0)
        theta = b.arm(loss)
        row = dict(
            tank=name,
            used_kg=float(loss),
            old_moment_kNm=float(M[1]),
            offset_m=float(norm(c - b.center(PUSH[0], 0.0))),
            trim_arm_deg=float(theta / D2R),
        )
        for label, arm in (("original", PUSH[0]), ("balanced", theta)):
            q = PUSH.copy()
            q[[0, 4]] = arm
            e = Envelope(rig, q)
            f, z = e.ray(b.axis)
            jets = e.unpack(z)
            levels = norm(jets)
            if (
                norm(np.cross(e.lever, jets).sum(0)) > 1.0e-5
                or norm(jets.sum(0) - f * b.axis) > 1.0e-5
                or e.max_gap > 1.0e-4
            ):
                raise ArithmeticError("Failed static trim")
            row.update(
                {
                    label + "_" + k: float(v)
                    for k, v in dict(
                        force_kN=f,
                        main_kN=levels[rig.main].sum(),
                        sole_kN=levels[rig.leg].sum(),
                        accel_m_s2=f * 1000.0 / rig.mass,
                        gap_kN=e.max_gap,
                    ).items()
                }
            )
        rows.append(row)
    return rows


def initial():
    """Read the baseline command table and cumulative propellant budget."""
    with np.load(SOURCE / "arc.npz") as z:
        nodes = np.rint(np.arange(571) * DT / z["t"][1]).astype(int)
        if not np.allclose(z["t"][nodes], np.arange(571) * DT):
            raise ValueError("Mismatched control clock")
        return z["integrals"][nodes, 9] / VE, z["u"][nodes[:-1]]


def analyze(z, meta, plan, corrected):
    rig = Vehicle("rx78")
    dt = float(z["t"][1])
    entry, boost, cut = np.rint(plan.times[2:] / dt).astype(int)
    direction = plan.exit_axis

    def angle(x):
        return float(np.arctan2(norm(np.cross(x, direction)), x @ direction) / D2R)

    q = z["qpos"][:, 7:]
    joint_margin = np.minimum(q - rig.range[0], rig.range[1] - q)
    hit = np.flatnonzero(joint_margin.min(1) < -1.0e-9)
    # Stop the external flux audit at shutdown. A failed negative control
    # can drive a passive joint into its dissipative limit during the coast.
    x = z["balance"][: cut + 1]
    body = rotation(z["qpos"][:, 3:7])
    er = (body.inv() * rotation(z["r_cmd"])).magnitude() / D2R
    p, v = z["com"], z["velocity"]
    rates = norm(z["qvel"][:, 3:6]) / D2R
    g, u = z["gimbal"], z["u"]
    if u[cut:].any() or z["tau"][cut:].any():
        raise AssertionError("The coast is powered")
    amps = np.divide(u, rig.caps, out=np.zeros_like(u), where=rig.caps > 0.0)
    m = rig.main[plan.ids]
    limits = Limits()
    tilt = 2.0 * np.arcsin(norm(g - plan.nominal) * 0.5) / D2R
    slew = 2.0 * np.arcsin(norm(np.diff(g, axis=0)) * 0.5) / dt / D2R
    cap = max(
        tilt[:, m].max() / limits.main_deg,
        tilt[:, ~m].max() / limits.leg_deg,
        slew[:, m].max() / limits.main_deg_s,
        slew[:, ~m].max() / limits.leg_deg_s,
    )
    steering = {j: g[:, i] for i, j in enumerate(plan.ids)}
    geom = audit("rx78", q, u > 0.0001, steering=steering)
    mass_err = np.max(abs(GROSS - z["mass"] - z["integrals"][:, 9] / VE))
    h = slice(boost, cut)
    hold = slice(cut, None)
    out = dict(
        step_s=dt,
        cut_s=float(z["t"][cut]),
        gate_s=float(z["t"][entry]),
        gate_rear_m=float(-p[entry, 0]),
        gate_speed_m_s=float(norm(v[entry])),
        gate_cross_m=float(abs(p[: entry + 1, 1:]).max()),
        gate_reference_cross_m=float(abs(z["virtual"][: entry + 1, 1:]).max()),
        final_rear_m=float(-p[cut, 0]),
        speed_m_s=float(norm(v[cut])),
        velocity_error_deg=angle(v[cut]),
        thrust_error_deg=angle(z["force"][cut - 1]),
        cut_angle_deg=float(er[cut]),
        cut_rate_deg_s=float(rates[cut]),
        hold_angle_deg=float(er[hold].max()),
        hold_rate_deg_s=float(rates[hold].max()),
        end_angle_deg=float(er[-1]),
        hold_joint_deg=float(abs(q[hold] - q[cut]).max() / D2R),
        first_limit_s=float(z["t"][hit[0]]) if hit.size else None,
        limit_excess_deg=float(max(0.0, -joint_margin.min()) / D2R),
        shoulder_deg=float(q[cut, 0] / D2R),
        fuel_kg=float(GROSS - z["mass"][-1]),
        work_kJ=float(z["integrals"][-1, 7] * 0.001),
        main_min_kN=float(u[h][:, rig.main].sum(1).min() * 0.001),
        sole_min_kN=float(u[h][:, rig.leg].sum(1).min() * 0.001),
        rcs_mean_N=float(u[h][:, rig.aux].sum(1).mean()),
        final_com_shift_m=float(norm(z["virtual"][cut] - p[cut])),
        final_reference_m=float(norm(z["virtual"][cut] - z["p_cmd"][cut])),
        peak_angle_deg=float(er.max()),
        peak_gimbal_ratio=float(cap),
        valve_ratio=float(max(amps.max(), u[:, rig.aux].sum(1).max() / rig.bank)),
        mass_error_kg=float(mass_err),
        P_error_Ns=float(norm(x[:, :3]).max()),
        H_error_Nms=float(norm(x[:, 3:6]).max()),
        E_error_J=float(abs(x[:, 6]).max()),
        passed_geometry=bool(geom["passed"]),
        **{k: float(v) for k, v in meta.items()},
    )
    out["stable"] = bool(
        max(out["hold_angle_deg"], out["hold_rate_deg_s"], out["hold_joint_deg"]) < 0.001
        and max(out["velocity_error_deg"], out["thrust_error_deg"]) < 0.001
        and not hit.size
    )
    ok = (
        out["stable"] == corrected
        and out["main_min_kN"] > 439.999
        and out["sole_min_kN"] > 119.999
        and not (u[:, ~rig.usable] > 0.0001).any()
        and u.min() > -0.0001
        and max(out["torque_ratio"], out["rate_ratio"], out["valve_ratio"], cap) < 1.000001
        and out["range_excess"] < 1.0e-7
        and out["passed_geometry"]
        and mass_err < 1.0e-6
        and max(out["P_error_Ns"], out["H_error_Nms"], out["E_error_J"]) < 0.1
    )
    if corrected:
        ok = ok and out["gate_rear_m"] > 30.0 and out["gate_reference_cross_m"] < CORRIDOR + 0.005
    if not ok:
        raise AssertionError(out)
    return out


def execute(args):
    name, mode = args
    tank = Tank.from_hull(name)
    loss, previous = initial()
    corrected = mode == "adapt"
    updates = []
    if corrected:
        # Iterate on actual valve integrals, not LP estimates. The LP
        # reserves capacity and leaves feedback to the forward rollout.
        for _ in range(6):
            plan = plan_exit(tank, loss)
            z, meta = rollout(tank, plan)
            actual = GROSS - z["mass"][: round(plan.T / 0.01) + 1 : round(DT / 0.01)]
            updates.append(float(np.max(abs(actual - loss))))
            if updates[-1] < 0.02:
                break
            loss = actual
        else:
            raise ArithmeticError("No convergence in cumulative mass")
        previous = None
    else:
        plan = Balance(tank).mount
        horizon(plan, Vehicle("rx78"), limit=CORRIDOR, reserve=RESERVE, no_advance=True, gate=(2, 30.0))
        z, meta = rollout(tank, plan, replay=previous)
    case = name + "_" + mode
    rows = []
    for resolution in (1, 2):
        if resolution > 1:
            z, meta = rollout(tank, plan, resolution=resolution, replay=previous)
        record = dict(id=case, tank=name, mode=mode, **analyze(z, meta, plan, corrected))
        if resolution == 1:
            np.savez_compressed(FOLDER / (case + ".npz"), **z, predicted_kg=loss)
        rows.append(record)
        print(
            case,
            resolution,
            "speed",
            round(record["speed_m_s"], 4),
            "rate",
            round(record["cut_rate_deg_s"], 8),
            "stable",
            record["stable"],
            flush=True,
        )
    return rows, updates


def study(workers):
    FOLDER.mkdir(parents=True, exist_ok=True)
    keys = [(name, mode) for mode in ("adapt", "replay") for name in TANKS]
    with ProcessPoolExecutor(min(workers, len(keys))) as pool:
        data = list(pool.map(execute, keys))
        sweep = sum(pool.map(static, TANKS), [])
    original = read(SOURCE / "summary.json")["cases"]["arc"]
    rows = [row[0] for row, _ in data]
    metrics = dict(
        capacity_kg=CAPACITY,
        initial_mass_kg=GROSS,
        isp_s=ISP,
        baseline="arc",
        original_speed_m_s=original["speed_m_s"],
        original_fuel_kg=original["fuel_kg"],
        cases={row["id"]: row for row in rows},
        half_step={row[1]["id"]: row[1] for row, _ in data},
        iterations_max_error_kg={row[0]["id"]: update for row, update in data if update},
        static=[row for row in sweep if row["used_kg"] == 3700.0],
        tanks={
            n: dict(
                center_m=Tank.from_hull(n).position.tolist(),
                specific_inertia_m2=Tank.from_hull(n).inertia.tolist(),
            )
            for n in TANKS
        },
    )
    write(FOLDER / "summary.json", metrics)
    table(FOLDER / "summary.csv", rows)
    table(FOLDER / "trim.csv", sweep)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=6)
    study(p.parse_args().workers)
