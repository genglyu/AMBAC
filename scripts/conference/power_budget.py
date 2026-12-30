"""Hold total positive mechanical work AND peak power to each actual locked reference.

The restricted search changes one amplitude per limb motor, plus optional smooth
closed deviations. Wheel rates and admissible valves remain decision variables.
No scene-specific relaxation of budgets is allowed after forward simulation.
"""

import argparse
import time
from pathlib import Path

import casadi as ca
import numpy as np

from ambac.twin.common import G0
from ambac.twin.control.coupled.command import Program
from ambac.twin.control.coupled.correct import factors
from ambac.twin.control.coupled.dynamics import body
from ambac.twin.control.coupled.guards import Walls, plumes
from ambac.twin.control.coupled.search import box
from ambac.twin.control.coupled.transcribe import Proposal, collocation, curve, profile
from ambac.twin.control.economy.dynamics import reduced
from ambac.twin.control.economy.optimize import bounded
from ambac.twin.control.economy.plant import HORIZON, TICKS
from ambac.twin.control.economy.shoot import kernel, preflight, shoot, strip
from ambac.twin.control.economy.verify import verify
from ambac.twin.control.gate import digest, file_digest
from ambac.twin.design_data import ORDER
from ambac.twin.flight import PERIOD
from ambac.twin.ms_comparison import scenario
from scripts.conference import fuel
from scripts.conference.media import pack, read


def basis(w, extra):
    # Low-roughness combinations, orthogonal to both terminal constraints.
    null = kernel(w, cyclic=True)
    weights = np.diff(null, axis=0) / np.sqrt(TICKS * PERIOD)[:, None]
    _, modes = np.linalg.eigh(weights.T @ weights)
    return null @ modes[:, :extra]


def motor(a):
    """Feed the original inverse dynamics the reconstructed angular velocity."""
    x = ca.SX.sym("x", 7)
    q = ca.SX.sym("q", a.n)
    v = ca.SX.sym("v", a.n + 3)
    acc = ca.SX.sym("z", a.n + 3)
    u = ca.SX.sym("valves", len(a.ids))
    B = a.rig.at(a.start).B[:, a.ids]
    dx, omega = reduced(a, False)(x, q, v, B[3:] @ u)
    tau = body(a.rig, a.ids)(ca.vertcat(q, ca.SX.zeros(3)), v, acc, omega, u)[2]
    return ca.Function("budget", [x, q, v, acc, u], [dx, tau])


def problem(a, pair, *, extra, margin):
    n, N, ids, w = a.n, len(TICKS), a.ids, a.window
    r, m = a.rig, len(ids)
    certified, active = [p["readings"][-1] for p in pair]
    locked, source = [Program.read(p["commands"]) for p in pair]
    limit = certified["peak_power_kW"] * 1000
    energy = certified["work_kJ"] * 1000
    if min(energy, limit) <= 0 or not 0.5 < margin <= 1:
        raise ValueError("The comparator needs measured nonzero budgets")
    target = a.request.target.as_quat(scalar_first=True)
    opt = ca.Opti()
    time_s = TICKS * PERIOD
    Q, V, _ = factors(time_s)
    begin = a.start[:n]
    h = np.tile(time_s, (n + 3, 1))
    gain = opt.variable(n)
    bounded(opt, gain, 0.0, 1.08)
    acc = ca.repmat(gain, 1, N + 1) * source.ddq[:n]
    regular = ca.sumsqr(gain)
    if extra:
        free = opt.variable(n, extra)
        acc += ca.repmat(r.speed[:n], 1, extra) * free @ basis(w, extra).T
        regular += ca.sumsqr(free)
    # Relative wheel phases are cyclic coordinates. Speeds must return to zero.
    wheel = opt.variable(3, N - 1)
    scaled = ca.horzcat(ca.MX.zeros(3), wheel, ca.MX.zeros(3))
    bounded(opt, wheel, -0.314, 0.314)
    acc = ca.vertcat(acc, ca.repmat(r.speed[-3:], 1, N + 1) * scaled)
    q = ca.repmat(begin, 1, N + 1) + acc[:n, :] @ Q.T
    v = acc @ V.T
    opt.subject_to(v[-3:, -1] / r.speed[-3:] == 0)
    u = opt.variable(m, N)
    mask = opt.parameter(m, N)
    bounded(opt, u, 0, mask)
    force = ca.repmat(r.caps[ids], 1, N) * u
    B = r.at(a.start).B[:, ids]
    opt.subject_to(B[:3] @ force / r.bank == 0)
    opt.subject_to(ca.sum1(force).T / (scenario(a.name)[2] * G0) <= 0.975)
    opt.subject_to((r.aux[ids][None, :].astype(float) @ force).T / r.bank <= 0.975)
    x = ca.horzcat([1.0] + [0.0] * 6, opt.variable(7, N))
    opt.subject_to(x[1:4, -1] == target[1:])
    opt.subject_to(x[4:, -1] == 0)
    opt.subject_to(x[0, 1:].T >= 0.6)
    f = motor(a)
    col, b = collocation(3)
    states = [opt.variable(7, N) for _ in col]
    samples = [*states, x[:, 1:], x[:, :-1]]
    buffer = opt.parameter(4, N)
    normals = opt.parameter(n * 4, N)
    lo, hi = box(a.name, a.original, N, local=True)
    eps = (r.range[1, :n] - r.range[0, :n])[:, None] * 0.018
    lower = np.maximum(lo, r.range[0, :n, None] + eps)
    upper = np.minimum(hi, r.range[1, :n, None] - eps)
    slices = slice(w, N - w)
    der = []
    joules = 0
    pads = []
    for j, (s, z) in enumerate(zip([*col, 1.0, 0.0], samples, strict=True)):
        pos, vel, ac = curve(
            ca.vertcat(q[:, :-1], ca.MX.zeros(3, N)), v[:, :-1], acc[:, :-1], acc[:, 1:], h, s
        )
        qj = pos[:n, :]
        dz, tau = f(z, qj, vel, ac, force)
        bounded(opt, tau / ca.repmat(r.effort, 1, N), -0.965, 0.965)
        bounded(opt, vel / ca.repmat(r.speed, 1, N), -0.94, 0.94)
        if j < 4:
            bounded(opt, qj[:, slices], lower[:, slices], upper[:, slices])
            for k in range(4):
                wall = ca.sum1(normals[k * n : (k + 1) * n, :] * qj) - buffer[k, :]
                opt.subject_to(wall[:, slices].T >= 0)
        # Epigraph of positive mechanical power for every motor at every node.
        pos_w = opt.variable(n + 3, N)
        pads.append(pos_w)
        opt.subject_to(ca.vec(pos_w) >= 0)
        opt.subject_to(ca.vec(pos_w - tau * vel / limit) >= 0)
        opt.subject_to(ca.sum1(pos_w).T <= margin)
        if j < 3:
            der.append(dz)
            joules += b[j, -1] * (ca.sum1(pos_w) @ time_s) * limit / energy
    opt.subject_to(joules <= margin)
    for j, z in enumerate(samples[:-1]):
        opt.subject_to(
            z
            == x[:, :-1]
            + ca.repmat(time_s[None, :], 7, 1) * sum(b[k, j] * dz for k, dz in enumerate(der))
        )
    primary = ca.sum1(force) @ time_s / certified["scalar_Ns"]
    opt.minimize(primary + 0.001 * joules + 0.00001 * regular)
    opt.solver(
        "ipopt",
        {
            "print_time": False,
            "ipopt": {
                "sb": "yes",
                "print_level": 0,
                "max_iter": 270,
                "max_cpu_time": 390.0,
                "tol": 1e-6,
                "constr_viol_tol": 2e-8,
                "acceptable_tol": 8e-6,
                "acceptable_iter": 5,
                "bound_relax_factor": 1e-11,
                "mu_strategy": "adaptive",
            },
        },
    )

    def solve(walls, limits, *, start=None, scale=0.7):
        cap = np.minimum(limits, 0.975)
        if w:
            cap[:, w:-w] = 0
        opt.set_value(mask, cap)
        normal, off = walls.cuts()
        opt.set_value(normals, normal)
        opt.set_value(buffer, off)
        if start is not None:
            opt.set_initial(opt.x, start)
        else:
            weight = (
                min(
                    1.0,
                    np.sqrt(
                        min(limit / 1000 / active["peak_power_kW"], energy / 1000 / active["work_kJ"])
                    ),
                )
                * scale
            )
            opt.set_initial(opt.x, np.zeros(opt.nx))
            opt.set_initial(gain, np.full(n, weight))
            blend = weight**2
            opt.set_initial(
                wheel, ((1 - blend) * locked.ddq + blend * source.ddq)[-3:, 1:-1] / r.speed[-3:, None]
            )
            init = ((1 - blend) * locked.levels + blend * source.levels)[ids] / r.caps[ids, None]
            opt.set_initial(u, np.minimum(init, cap))
            for vj in pads:
                opt.set_initial(vj, np.full(vj.shape, 0.3 / (n + 3)))
            t = np.cumsum(time_s) - time_s
            for s, z in zip([*col, 1.0], samples[:-1], strict=True):
                amount = profile((t + s * time_s) / HORIZON)
                seed = target[:, None] * amount
                seed[0] += 1 - amount
                opt.set_initial(z[:4, :], seed / np.linalg.norm(seed, axis=0))
        try:
            sol = opt.solve()
        except RuntimeError as exc:
            raise ArithmeticError("Collocation " + opt.return_status()) from exc
        accs = np.array(sol.value(acc))
        thrust = np.maximum(np.asarray(sol.value(force)), 0.0)
        p = Proposal(a.start[:, None] + accs @ Q.T, accs @ V.T, accs, None, thrust, time_s)
        return (
            p,
            sol.value(opt.x),
            dict(
                iterations=sol.stats()["iter_count"],
                gain=sol.value(gain).tolist(),
                predicted_Ns=float(thrust.sum(0) @ time_s),
            ),
        )

    return solve


def accepted(baseline, readings):
    return all(r[k] <= baseline[k] + 1e-7 for k in ("peak_power_kW", "work_kJ") for r in readings)


def solve(a, pair, extra, margin, limit=4):
    baseline = pair[0]["readings"][-1]
    make = problem(a, pair, extra=extra, margin=margin)
    walls = Walls(a.original, len(TICKS))
    limits = np.ones((len(a.ids), len(TICKS)))
    x = None
    attempts = []
    for _ in range(limit):
        record = {}
        attempts.append(record)
        try:
            p, x, log = make(walls, limits, start=x)
            record.update(log)
            h, prog, errors = shoot(a, p, False, limits)
            record.update(correction=errors)
            preflight(a, h, False)
            core = strip(h)
            if walls.find(core, n=40, buffer=0.025):
                record.update(discard="Collision")
            elif h.force.any() and plumes(a.name, a.request, a.original, core, a.ids, limits, n=32):
                record.update(discard="Exhaust cut")
            else:
                tests, z = verify(a, prog, False)
                if accepted(baseline, tests):
                    return dict(attempts=attempts, commands=prog.export(), readings=tests)
                record.update(
                    discard="Power or work",
                    peak_kW=tests[-1]["peak_power_kW"],
                    work_kJ=tests[-1]["work_kJ"],
                )
                break
            print(record, flush=True)
        except (ArithmeticError, AssertionError) as exc:
            record.update(discard=str(exc))
            break
    return dict(attempts=attempts, commands=None, readings=None)


def budget_pair(key, folder=None):
    slot = key, 8, "rated"
    rows = fuel.phases(folder, slot) if folder else fuel.documents()[fuel.label(*slot)]
    a = fuel.checked(slot, rows)
    pair = [p for _, p in fuel.selected(slot, rows)]
    if len(pair) != 2:
        raise ValueError("Expected accepted active and locked solutions")
    return a, pair


def run(key, folder, output, extra, margin):
    a, pair = budget_pair(key, folder)
    info = dict(
        vehicle=key,
        axis=8,
        study="rated",
        parents=digest(pair),
        extra=extra,
        margin=margin,
        source=file_digest(Path(__file__)),
    )
    dest = output / f"{key}-{extra}-{round(margin * 1000)}.json"
    if dest.exists():
        previous = read(dest)
        if not info.items() <= previous.items():
            raise ValueError("Changed power evaluation")
        return
    t = time.monotonic()
    trial = solve(a, pair, extra, margin)
    row = info | dict(plan=trial | dict(wall_s=time.monotonic() - t))
    pack(dest, row)
    print(key, extra, margin, round(row["plan"]["wall_s"], 2), flush=True)
    if trial["readings"]:
        for r in (pair[0]["readings"][-1], trial["readings"][-1]):
            print([round(r[k], 4) for k in ("scalar_Ns", "peak_power_kW", "work_kJ", "sweep_deg")])
    else:
        print(trial["attempts"][-1])


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("key", choices=ORDER)
    p.add_argument("output", type=Path)
    p.add_argument("--folder", type=Path)
    p.add_argument("--extra", type=int, choices=[0, 2, 3, 4, 5], default=0)
    p.add_argument("--margin", type=float, default=0.91)
    run(**vars(p.parse_args()))
