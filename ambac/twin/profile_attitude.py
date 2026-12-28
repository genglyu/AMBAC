"""Arbitrary rest-to-rest SO(3) targets on design-scale mechanisms.

The continuous bound is constructive for the specified fixed posture and
continuous valves. The discrete feedback flights are separate measurements.
"""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .authority import DIRECTIONS
from .build import write
from .common import D2R
from .design import FOLDER as PROFILES
from .design_data import ORDER
from .flight import PERIOD, AllocationError, flight
from .mobility import table
from .morph_loop import SEEDS, Repeat, solve
from .morph_turn import DiscreteTurn
from .profile_study import configure
from .slew import Stroke, step

FOLDER = PROFILES / "attitude"
NAMES = (*ORDER, "oggo_deployed")
LIMIT = 0.80
CROSS = ((0, 1), (0, 2), (1, 2))
# Degree inputs are intrinsic Z, Y, X. No interpolation takes place in this chart.
PAIRS = (
    ("mixed", "异向三轴", (20, 10, -45), (137, -52, 71)),
    ("pole", "俯仰 90°", (48, -27, 71), (-123, 90, -19)),
    ("wrap", "跨越 ±180°", (178, 15, -36), (-175, 17, -32)),
    ("oblique", "斜向翻身", (-113, -40, 78), (92, 61, 45)),
    ("roll", "倒置转正", (-78, 4, 175), (0, 0, 0)),
)
STEPS = (
    ("combined", "三轴 30°", 30, DIRECTIONS[8]),
    ("yaw", "偏航 90°", 90, np.array([0, 0, 1])),
    ("half", "三轴 180°", 180, np.array([2, -3, 1]) / np.sqrt(14)),
)


def euler(degrees):
    if not np.all(np.isfinite(degrees)):
        raise ValueError("Expected finite yaw pitch roll")
    return Rotation.from_euler("ZYX", degrees, degrees=True)


def targets():
    for tag, label, angle, axis in STEPS:
        yield tag, label, Rotation.identity(), Rotation.from_rotvec(angle * D2R * axis)
    for tag, label, start, finish in PAIRS:
        yield tag, label, euler(start), euler(finish)


def certificate(name):
    """Bound load for any axis by summing signed nonnegative LP witnesses.

    At fixed shape and zero COM acceleration, the demands (w,tau) are linear
    in angular acceleration plus a quadratic form in body angular velocity.
    At a common pose B and D are constant. Cross terms use polarization.
    """
    _, q, _, r = configure(name, 1.0)
    basis = np.eye(3)
    angular = [r.at(q, alpha=v) for v in basis]
    spin = [r.at(q, omega=v) for v in basis]
    terms = angular + spin
    for i, j in CROSS:
        x = r.at(q, omega=basis[i] + basis[j])
        terms.append(replace(x, w=x.w - spin[i].w - spin[j].w, tau=x.tau - spin[i].tau - spin[j].tau))
    levels = []
    loads = []
    for x in terms:
        jets, peaks = [], []
        for sign in (1, -1):
            u, rho = r.allocate(replace(x, w=sign * x.w, tau=sign * x.tau), peak=True)
            jets.append(u.tolist())
            peaks.append(float(rho))
        levels.append(jets)
        loads.append(peaks)
    worst = np.max(loads, axis=1)
    G = np.diag(worst[3:6])
    for a, (i, j) in zip(worst[6:], CROSS, strict=True):
        G[i, j] = G[j, i] = a / 2
    L = float(np.linalg.norm(worst[:3]))
    K = float(np.linalg.norm(G, 2))
    bound = float(np.sqrt((10 * np.pi / np.sqrt(3) * L + (1.875 * np.pi) ** 2 * K) / LIMIT))
    return dict(
        key=name,
        L=L,
        K=K,
        G=G.tolist(),
        limit=LIMIT,
        sufficient_s=bound,
        joint_rad=q.tolist(),
        valves=list(r.names),
        terms=["ax", "ay", "az", "xx", "yy", "zz", "xy", "xz", "yz"],
        signs=[1, -1],
        loads=loads,
        force_N=levels,
    )


class InertialTurn(DiscreteTurn):
    """Apply the requested initial attitude before integrating physical forces."""

    def __init__(self, q, start, target):
        super().__init__(q, (start.inv() * target).as_rotvec())
        self.start = start

    def sample(self, t, T):
        x = super().sample(t, T)
        return replace(x, R=self.start * x.R)


def powered(r, path, resolution):
    # At fixed shape both inertial and gyroscopic terms scale as T^-2.
    # The sampled peak only initializes a search. Check every actual command.
    _, velocity, accel = step(np.linspace(0, 1, 49))
    peak = max(
        r.allocate(r.at(path.q, omega=v * path.rv, alpha=a * path.rv), peak=True)[1]
        for v, a in zip(velocity, accel, strict=True)
    )
    ticks = max(4, int(np.ceil(np.sqrt(peak / LIMIT) / PERIOD)) + 1)
    for dilation in (1, 1.05, 1.15, 1.35, 1.65, 2):
        T = int(np.ceil(ticks * dilation)) * PERIOD
        for settle in (0.0, 0.20, 0.60, 1.20, 2.40):
            try:
                z, s = flight(r, path, T, resolution=resolution, settle=settle, reserve=0.92)
            except AllocationError:
                break
            if s["hold_pass"]:
                return z, s
    raise ArithmeticError("No physically verified RCS stop")


class Sequence:
    """Zero or more identical closed phases followed by one free-end stroke."""

    def __init__(self, loop, count, last):
        self.prefix = Repeat(loop, count) if count else None
        self.last = last
        self.offset = self.prefix.T if count else 0.0
        self.T = self.offset + last.T

    def sample(self, t, T):
        if abs(T - self.T) > 1e-8:
            raise ValueError("Sequence clock")
        if self.prefix is None:
            return self.last.sample(t, T)
        i = np.searchsorted(t, self.offset - 1e-10)
        first = self.prefix.sample(t[:i], self.offset)
        rest = self.last.sample(t[i:] - self.offset, self.last.T)
        values = {}
        for name, x in vars(first).items():
            y = getattr(rest, name)
            values[name] = Rotation.concatenate([x, y]) if name == "R" else np.concatenate([x, y])
        return replace(first, **values)


def joint_plan(p, inv, vec, flexible):
    """Search a small discrete family, using only the swept solid geometry."""
    choices = []
    for n in (1, 2, 3, 4, 5, 6, 8, 10, 12, 15, 20, 30):
        goal = Rotation.from_rotvec(vec / n)
        loops, tails = [], []
        if n > 1 or not flexible:
            for seed in range(len(SEEDS)):
                try:
                    k, pos = solve(inv, vec / n, seed, False, preserve_start=True)
                    clearance = p.clearance(pos)
                    stroke = Stroke(inv.rig, inv.conn, k, goal, q0=p.q)
                    loops.append((stroke.T, -clearance, seed, stroke))
                except ArithmeticError:
                    continue
            if not loops:
                continue
            _, _, _, first = min(loops)
            if not flexible:
                choices.append(Repeat(first, n))
                if len(choices) >= 2:
                    break
                continue
        else:
            first = None
        start = Rotation.from_rotvec(vec * ((n - 1) / n))
        for seed in range(-1, len(SEEDS)):
            try:
                if seed < 0:
                    x, _ = inv.optimize(vec / n, n=14)
                    x, _ = inv.correct(vec / n, x, n=90)
                    k = np.array([x])
                    pos = p.q + np.linspace(0, 1, 301)[:, None] * x
                else:
                    k, pos = solve(inv, vec / n, seed, True, preserve_start=True)
                clearance = p.clearance(pos)
                last = Stroke(inv.rig, inv.conn, k, goal, q0=p.q, start=start)
                tails.append((last.T, -clearance, seed, last))
            except ArithmeticError:
                continue
        if first is not None and (not tails or min(tails)[0] >= first.T):
            for deg in (9, 4, 1.5, 0.5):
                try:
                    k, pos = solve(
                        inv, vec / n, finish=True, preserve_start=True, near=first.keys, radius=D2R * deg
                    )
                    clearance = p.clearance(pos)
                    last = Stroke(inv.rig, inv.conn, k, goal, q0=p.q, start=start)
                    tails.append((last.T, -clearance, -2, last))
                    if last.T < first.T:
                        break
                except ArithmeticError:
                    continue
        if tails:
            choices.append(Sequence(first, n - 1, min(tails)[-1]))
            if n == 1 or len(choices) >= 2:
                break
    if not choices:
        raise ArithmeticError(("No clear shape path", p.name, p.mode, flexible))
    return min(choices, key=lambda x: x.T)


def simulate(name, tag, label, start, target, mode="rcs", resolution=3, directory=None):
    p, q, inv, r = configure(name, 1.0)
    path = InertialTurn(q, start, target)
    vec = path.rv
    angle = float(np.linalg.norm(vec))
    case = f"{name}_slew_{tag}_{mode}"
    metadata = dict(cycles=0, closed_keys_rad=None, tail_keys_rad=None)
    if mode == "rcs":
        z, s = powered(r, path, resolution)
    else:
        if start.magnitude() > 1e-10:
            raise ValueError("The joint benchmark starts from the identity")
        plan = joint_plan(p, inv, vec, mode == "open")
        prefix = plan if mode == "closed" else plan.prefix
        if prefix is not None:
            metadata.update(cycles=prefix.count, closed_keys_rad=prefix.stroke.keys.tolist())
        if mode == "open":
            metadata["tail_keys_rad"] = plan.last.keys.tolist()
        z, s = flight(inv.rig, plan, plan.T, resolution=resolution, settle=0.0, passive=True)
        if z["u"].any():
            raise AssertionError("Passive flight fired jets")
    gap = p.clearance(z["qpos"][:, 7:])
    i = round(s["total_s"] / s["step_s"])
    actual = Rotation.from_quat(z["qpos"][i:, 3:7], scalar_first=True)
    error = float((target.inv() * actual).magnitude().max() / D2R)
    reset = float(abs(z["qpos"][i:, 7:] - q).max() / D2R)
    if (
        not s["hold_pass"]
        or error > 0.001
        or (mode != "open" and reset > 0.001)
        or s["P_error_Ns"] > 0.002
        or s["H_error_Nms"] > 0.002
    ):
        raise ArithmeticError(
            (case, error, reset, s["P_error_Ns"], s["H_error_Nms"], s["hold_rate_deg_s"])
        )
    row = dict(
        id=case,
        key=name,
        mode=mode,
        tag=tag,
        label=label,
        angle_deg=angle / D2R,
        start_wxyz=start.as_quat(scalar_first=True).tolist(),
        target_wxyz=target.as_quat(scalar_first=True).tolist(),
        measured_wxyz=z["qpos"][-1, 3:7].tolist(),
        relative_rotvec_rad=vec.tolist(),
        resolution=resolution,
        passed=True,
        clearance_m=gap,
        target_error_deg=error,
        endpoint_change_deg=reset,
        **metadata,
        **{
            k: s[k]
            for k in (
                "total_s",
                "route_s",
                "step_s",
                "drift_s",
                "fuel_kg",
                "work_kJ",
                "peak_rate_deg_s",
                "peak_power_kW",
                "torque_frac",
                "speed_frac",
                "jet_frac",
                "reserve",
                "hold_error_deg",
                "hold_rate_deg_s",
                "joint_drift_deg",
                "hold_error_m",
                "hold_speed_m_s",
                "path_error_deg",
                "P_error_Ns",
                "H_error_Nms",
                "energy_error_J",
            )
        },
    )
    if directory is not None:
        directory.mkdir(exist_ok=True, parents=True)
        stride = round(PERIOD / s["step_s"])
        np.savez_compressed(
            directory / (case + ".npz"),
            **{
                k: z[k][::stride]
                for k in ("t", "qpos", "qvel", "com", "velocity", "u", "tau", "integrals")
            },
        )
    return row


def frequency(key, mode):
    # Heavy, fast arm sweeps require shorter integration intervals to
    # meet the same absolute angular-momentum residual as the small pods.
    return 12 if key == "zeong" and mode != "rcs" else 6


def bench(job):
    key, mode, target, res = job
    row = simulate(key, *target, mode, res, FOLDER / "records" if res == frequency(key, mode) else None)
    print(
        row["id"],
        res,
        round(row["total_s"], 2),
        round(row["fuel_kg"], 3),
        round(row["work_kJ"], 3),
        row["cycles"],
        flush=True,
    )
    return row


def run(workers=8):
    FOLDER.mkdir(parents=True, exist_ok=True)
    write(FOLDER / "certificates.json", [certificate(name) for name in NAMES])
    goals = list(targets())
    jobs = [
        (key, mode, target, res)
        for key in NAMES
        for mode in ("closed", "open", "rcs")
        for target in (goals if mode == "rcs" else goals[:1])
        for res in (frequency(key, mode), 2 * frequency(key, mode))
    ]
    with ProcessPoolExecutor(workers) as pool:
        results = list(pool.map(bench, jobs))
    rows = results[::2]
    deltas = {}
    for k in ("total_s", "fuel_kg", "work_kJ", "target_error_deg", "hold_rate_deg_s"):
        deltas[k] = max(abs(a[k] - b[k]) for a, b in zip(rows, results[1::2], strict=True))
    write(FOLDER / "summary.json", dict(rows=rows, refined=results[1::2], max_delta=deltas))
    table(FOLDER / "rows.csv", results)
    print(len(rows), "cases with half-step repeats", deltas)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--workers", type=int, default=8)
    cli.add_argument("--vehicle", choices=NAMES)
    cli.add_argument(
        "--start", type=float, nargs=3, default=[0.0, 0.0, 0.0], metavar=("YAW", "PITCH", "ROLL")
    )
    cli.add_argument("--goal", type=float, nargs=3, metavar=("YAW", "PITCH", "ROLL"))
    cli.add_argument("--output", type=Path, help="Optional directory for the custom RCS flight")
    args = cli.parse_args()
    if args.vehicle is None and args.goal is None:
        if args.output is not None or args.start != [0.0, 0.0, 0.0]:
            cli.error("A custom run requires --vehicle and --goal")
        run(args.workers)
    elif args.vehicle is not None and args.goal is not None:
        row = simulate(
            args.vehicle,
            "custom",
            "自定目标",
            euler(args.start),
            euler(args.goal),
            directory=args.output,
        )
        if args.output is not None:
            write(args.output / (row["id"] + ".json"), row)
        print(json.dumps(row, ensure_ascii=False, indent=2))
    else:
        cli.error("Specify both --vehicle and --goal")


if __name__ == "__main__":
    main()
