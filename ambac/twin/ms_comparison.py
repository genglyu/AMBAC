"""Registered five-vehicle experiments used in the conference film.

Each case keeps its own URDF effort and speed limits. The directional
envelope is an inverse wrench problem at a frozen pose, followed by a
MuJoCo forward witness. The independent three-axis experiment integrates
an entire flight and a two-second unpowered hold.
"""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from ..experiment import save_csv
from .authority import DIRECTIONS
from .common import D2R, G0
from .controller import Shape, powered_candidate, separated_candidate
from .design_data import DATA, ORDER
from .flight import PERIOD, flight
from .mobility import sphere, statistics
from .ms_ambac import initial, solve
from .ms_authority import Station
from .ms_trim import FLIGHT

DEFAULT = Path("results/film/fleet")
ASSETS = Path("assets/test-MS-models")
TARGET = Rotation.from_rotvec(DIRECTIONS[8] * np.pi / 6)
DEADLINE = 18.0


def scenario(name):
    k = name.split("_")[0]
    meta = DATA[k]
    thrust = meta["thrust_alternate_kgf" if name.endswith("_low") else "thrust_kgf"]
    return k, meta, thrust, thrust / meta["thrust_kgf"]


def field(arg):
    path, folder, name, mode, level = arg
    k, meta, thrust, scale = scenario(name)
    task = Station(path, k, mode, supply_scale=scale)
    r = task.r
    directions, _, w = sphere(level)
    samples = [task.sample(axis) for axis in directions]
    a, u, tau, axes, sites, permitted = map(np.array, zip(*samples, strict=True))
    card = a[(np.vstack([np.eye(3), -np.eye(3)]) @ directions.T).argmax(1)]
    N = thrust * G0
    if u.sum(1).max() > N + 1.0e-4 or task.max_ratio > 1.000001 or a.max() > N / r.mass + 1.0e-6:
        raise ArithmeticError("Physical supply exceeded")
    np.savez_compressed(
        folder / f"{name}_{mode}.npz",
        a=a,
        u=u,
        tau=tau,
        axes=axes,
        sites=sites,
        permitted=permitted,
        q=task.q,
        names=np.asarray(r.names),
        ids=task.ids,
    )
    row = dict(
        id=name,
        mode=mode,
        samples=len(a),
        weight_kg=float(r.mass),
        height_m=meta["height_m"],
        thrust_kgf=thrust,
        budget_N=N,
        budget_kind=meta["thrust_kind"],
        source=meta["thrust_source"],
        lead_s=task.delay,
        ideal_m_s2=N / r.mass,
        nonzero=int((a > 1e-7).sum()),
        min_m_s2=float(a.min()),
        max_m_s2=float(a.max()),
        **statistics(a, w),
        **dict(zip(("forward", "left", "up", "back", "right", "down"), card.tolist(), strict=True)),
        most_loaded=float(np.max(abs(tau) / r.effort)),
        max_demand=float(task.max_ratio),
        max_residual=float(task.peak_error),
    )
    print(name, mode, round(a.min(), 5), round(a.max(), 5), flush=True)
    return row


def grid_experiment(args, pool):
    direction, triangles, weight = sphere(args.level)
    np.savez_compressed(args.out / "grid.npz", direction=direction, triangles=triangles, weight=weight)
    rows = list(
        pool.map(
            field,
            [
                (args.assets, args.out, k, v, args.level)
                for k in (*ORDER, "zaku_low")
                for v in ("instant", "swing")
            ],
        )
    )
    save_csv(args.out / "fields.csv", rows)
    (args.out / "fields.json").write_text(json.dumps(rows, ensure_ascii=False, indent=2) + "\n")


def motor_allocation(r, x, *, reserve=1.0, permitted=None, minimum=None):
    """Minimize the worst relative joint demand at one valve update.

    Variables are nonnegative kN and a normalized peak. Keep the actual
    six-component wrench, common manifold, and all individual valve bounds.
    A tiny flow cost discourages wasteful cancelling pairs on optimal faces.
    """
    if minimum is not None:
        raise ValueError("The comparison uses freely throttleable nozzles")
    caps = r.cap * reserve
    if permitted is not None:
        caps = np.where(permitted, caps, 0.0)
    A = np.column_stack(
        [np.vstack([x.B, r.aux, -x.D, x.D]), np.r_[np.zeros(7), -r.effort * 0.001, -r.effort * 0.001]]
    )
    hi = np.r_[x.w * 0.001, r.bank * 0.001 * reserve, -x.tau * 0.001, x.tau * 0.001]
    lo = np.r_[x.w * 0.001, np.full(len(hi) - 6, -np.inf)]
    out = r.lp.solve(np.r_[np.full(r.ng, 1.0e-8), 1.0], A, lo, hi, np.r_[caps, reserve])
    u = np.maximum(0, out[:-1] * 1000.0)
    ratio = np.max(abs(x.tau - x.D @ u) / r.effort)
    if (
        max(np.max(abs(x.B @ u - x.w)), np.max(u - caps * 1000), u[r.aux].sum() - r.bank * reserve)
        > 1.0e-3
        or ratio > out[-1] + 1.0e-7
    ):
        raise ArithmeticError("Inconsistent minimum motor LP")
    return u, float(ratio)


class Slower:
    """Uniform time dilation only for a zero-momentum, unpowered shape path."""

    def __init__(self, base):
        self.base = base

    def sample(self, t, T):
        b = self.base
        scale = b.T / T
        x = b.path.sample(t * scale, b.T)
        return replace(
            x,
            v=x.v * scale,
            a=x.a * scale**2,
            w=x.w * scale,
            alpha=x.alpha * scale**2,
            dq=x.dq * scale,
            ddq=x.ddq * scale**2,
        )


def dry_candidate(name, *, target=TARGET):
    req, r, c, inv = initial(name)
    try:
        return solve(name, target, False)
    except (ValueError, ArithmeticError):
        return separated_candidate(replace(req, target=target), c, r, inv)


def load_case(path, name, gain, *, target=TARGET):
    k, _, _, scale = scenario(name)
    machine = k + FLIGHT[k][0]
    req, _, ch, inv = initial(machine)
    req = replace(req, target=target)
    if gain is None:
        c = dry_candidate(machine, target=target)
        return req, ch, c
    station = Station(path, k, "instant")
    rig = req.craft.vehicle("native")
    rig.caps[~station.enabled] = 0
    rig.caps *= scale
    rig.cap = rig.caps * 0.001
    rig.bank *= scale
    rig.usable = rig.caps > 0
    c = powered_candidate(req, ch, rig, inv)
    if gain:
        # A conservative intersection of all safe nozzles over the planned
        # excursion. The final flight is audited again at measured angles.
        change = np.clip(inv.K @ target.as_rotvec(), inv.lo, inv.hi) * gain
        poses = ch.x.q + np.linspace(0, 1, 141)[:, None] * change
        limits = req.craft.vehicle("native", scan=poses)
        rig.caps[~limits.usable] = 0.0
        rig.cap = rig.caps * 0.001
        rig.usable = rig.caps > 0
        c = replace(c, path=Shape(c.path, change, 0.0, c.T))
    return req, ch, c


def execute(case, key, gain, T, policy, res, folder, save=False):
    from functools import partial

    from .ms_aperture import replay
    from .ms_trim_mesh import mesh

    (req, ch, c), source = case
    k, _, thrust, _ = scenario(key)
    r = c.rig
    motion = Slower(c) if c.passive else c.path
    if gain:
        motion = Shape(c.path.path, c.path.delta, 0.0, T)
    diag = {}
    allocator = partial(motor_allocation, r) if policy == "balance" else None
    z, s = flight(
        r,
        motion,
        T,
        resolution=res,
        settle=0,
        passive=c.passive,
        preload=ch.x.load,
        reserve=0.99,
        allocator=allocator,
        diagnostics=diag,
    )
    hold = z["t"] >= T - 1.0e-7
    error = (
        req.target.inv() * Rotation.from_quat(z["qpos"][hold, 3:7], scalar_first=True)
    ).magnitude().max() / D2R
    if not s["hold_pass"] or error > 0.001 or max(s["H_error_Nms"], s["P_error_Ns"]) > 0.002:
        raise ArithmeticError(f"Failed coast or momentum at {T:g} s ({error:g} deg)")
    if s["reserve"] < 0.01 - 1.0e-6:
        raise ArithmeticError("No joint reserve")
    if not np.allclose(ch.x.pos, z["qpos"][0], atol=1.0e-8, rtol=0):
        raise ArithmeticError("Initial state changed")
    if gain:
        active = z["u"] > 1.0e-7
        active[1:] |= active[:-1].copy()
        # Both inertial envelope and user-mesh exhaust clearances matter here.
        if not req.craft.audit(z["qpos"][:, 7:], active)["passed"]:
            raise ArithmeticError("Geometry or plume overlap")
        audit = replay(req.craft.plant, mesh(source, k), z, [])
        if not (audit["measured_clear"] and audit["supplement_clear"]):
            raise ArithmeticError("Skin intercept " + str(list(audit["hits"])[:3]))
    elif c.passive:
        if not req.craft.audit(z["qpos"][:, 7:], np.zeros(r.ng, bool))["passed"]:
            raise ArithmeticError("Geometry overlap")
    elif np.max(np.ptp(z["qpos"][:, 7:], axis=0)) > 1.0e-8:
        raise ArithmeticError("Moved out of the static aperture witness")
    if np.any(z["u"][hold]) or np.any(z["tau"][hold]) or s["peak_thrust_N"] > thrust * G0 + 0.001:
        raise ArithmeticError("Invalid hold or total supply")
    axis_peaks = diag["motor_peak_Nm"]
    limiter = int(np.argmax(axis_peaks / r.effort))
    assert np.isclose(s["torque_frac"], axis_peaks[limiter] / r.effort[limiter])
    kind = "dry" if c.passive else f"assist{round(gain * 100)}" if gain else "jets"
    tag = f"{key}_{kind}_{policy}_{round(T * 100):04d}"
    if save:
        idx = slice(None, None, res)
        np.savez_compressed(
            folder / (tag + ".npz"),
            **{j: z[j][idx] for j in ("qpos", "qvel", "tau", "t", "com", "u", "H", "axes", "integrals")},
            names=np.asarray(r.names),
            motor_caps=r.effort,
            motor_peaks=axis_peaks,
        )
    return dict(
        vehicle=key,
        id=tag,
        kind=kind,
        gain=gain,
        policy=policy,
        step_s=s["step_s"],
        thrust_kgf=thrust,
        time_s=T,
        within_18s=bool(T <= DEADLINE + 1.0e-7),
        fuel_kg=s["fuel_kg"],
        work_kJ=s["work_kJ"],
        load=s["torque_frac"],
        limiter=r.m.joint(limiter + 1).name,
        peak_Nm=float(axis_peaks[limiter]),
        rating_Nm=float(r.effort[limiter]),
        margin=s["reserve"],
        hold_s=s["drift_s"],
        error_deg=float(error),
        spin_deg_s=s["hold_rate_deg_s"],
        hold_m=s["hold_error_m"],
        hold_speed=s["hold_speed_m_s"],
        drift_deg=s["joint_drift_deg"],
        delta_joint_deg=max(s["limb_sweep_deg"]),
        P_error_Ns=s["P_error_Ns"],
        H_error_Nms=s["H_error_Nms"],
    )


def explore(arg):
    path, out, key, gain = arg
    results = []
    errors = []
    try:
        task = load_case(path, key, gain)
        c = task[-1]
        T = c.T
        # Test two verified endpoints for dry gestures and multiple physical
        # clock lengths/allocators for powered motions. Keep long dry controls.
        opts = [("off", T)]
        if gain is None:
            if T < DEADLINE:
                opts.append(("off", DEADLINE))
        else:
            opts = [
                ("flow", round(np.ceil(T * factor / PERIOD - 1.0e-7) * PERIOD, 6))
                for factor in (0.80, 0.88, 0.9, 0.92, 1.0, 1.25)
                if T * factor <= DEADLINE
            ]
            opts.extend([("flow", DEADLINE), ("balance", DEADLINE)])
        for policy, duration in opts:
            try:
                row = execute((task, path), key, gain, duration, policy, c.res if c.passive else 1, out)
                results.append(row)
            except (ArithmeticError, ValueError, AssertionError) as e:
                errors.append([key, gain, duration, policy, str(e)])
    except (ArithmeticError, ValueError, AssertionError) as e:
        errors.append([key, gain, None, "prepare", str(e)])
    print(key, gain, len(results), len(errors), errors[:1], flush=True)
    return results, errors


def best(rows):
    pool = [x for x in rows if x["within_18s"]]
    if not pool:
        raise ValueError("No verified trajectory")
    winners = {}
    for priority, col in [
        ("time", "time_s"),
        ("fuel", "fuel_kg"),
        ("load", "load"),
        ("work", "work_kJ"),
    ]:

        def key(x, col=col):
            y = x[col]
            if col == "work_kJ" and y < 1.0e-6:
                y = 0.0
            return (y, x["time_s"], x["fuel_kg"], x["id"])

        winners[priority] = min(pool, key=key)
    return winners


def refine(arg):
    path, out, row = arg
    key, gain = row["vehicle"], row["gain"]
    case = load_case(path, key, gain)
    c = case[-1]
    previous = row
    errors = []
    for step in (2, 4, 8, 16):
        try:
            record = execute(
                (case, path),
                key,
                gain,
                row["time_s"],
                row["policy"],
                c.res * step if c.passive else step,
                out,
                True,
            )
        except (ArithmeticError, ValueError, AssertionError) as e:
            return dict(id=row["id"], rejection=str(e), factor=step)
        fields = ("fuel_kg", "load", "work_kJ")
        gap = {f: abs(record[f] - previous[f]) for f in fields}
        errors.append(dict(resolution=step, **gap))
        if all(np.isclose(record[f], previous[f], rtol=0.001, atol=1.0e-5) for f in fields):
            print(record["id"], "pass", step, flush=True)
            return dict(record, factor=step, **{"change_" + f: gap[f] for f in fields})
        previous = record
    return dict(id=row["id"], rejection="step sensitivity", deltas=errors)


def turn_experiment(args, pool):
    tasks = [
        (args.assets, args.out, k, gain)
        for gain in (None, 0.0, 0.08, 0.15, 0.25, 0.5, 1.0)
        for k in (*ORDER, "zaku_low")
        if not (gain is None and k == "zaku_low")
        and not (gain in (0.08, 0.15) and k in ("rx78", "zaku", "zaku_low"))
    ]
    checks = list(pool.map(explore, tasks))
    rows = [v for data, _ in checks for v in data]
    failures = [v for _, data in checks for v in data]
    # A changed thrust budget has no effect with every valve shut.
    for row in list(rows):
        if row["kind"] == "dry" and row["vehicle"] == "zaku":
            rows.append(
                dict(
                    row,
                    id=row["id"].replace("zaku", "zaku_low"),
                    vehicle="zaku_low",
                    thrust_kgf=scenario("zaku_low")[2],
                )
            )
    (args.out / "screen.json").write_text(
        json.dumps(dict(rows=rows, rejections=failures), indent=2) + "\n"
    )
    adjudicate(args, pool, rows)


def adjudicate(args, pool, rows):
    # A marginally feasible or step-sensitive flight must not displace
    # another candidate. Re-rank all passing shots after refinement.
    checked = list(pool.map(refine, [(args.assets, args.out, r) for r in rows]))
    valid = [r for r in checked if "rejection" not in r]
    rejected = [r for r in checked if "rejection" in r]
    (args.out / "refinement.json").write_text(json.dumps(rejected, indent=2) + "\n")
    save_csv(args.out / "verified.csv", valid)
    select = {k: best([x for x in valid if x["vehicle"] == k]) for k in (*ORDER, "zaku_low")}
    results = [dict(priority=p, **x) for b in select.values() for p, x in b.items()]
    save_csv(args.out / "turns.csv", results)
    (args.out / "turns.json").write_text(json.dumps(results, indent=2) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--assets", type=Path, default=ASSETS)
    parser.add_argument("--out", type=Path, default=DEFAULT)
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--level", type=int, choices=range(1, 6), default=4)
    parser.add_argument("--only", choices=["field", "turn", "all", "refine"], default="all")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(args.workers) as pool:
        if args.only in ("field", "all"):
            grid_experiment(args, pool)
        if args.only in ("turn", "all"):
            turn_experiment(args, pool)
        if args.only == "refine":
            adjudicate(args, pool, json.loads((args.out / "screen.json").read_text())["rows"])


if __name__ == "__main__":
    main()
