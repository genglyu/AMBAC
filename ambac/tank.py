"""Backpack depletion experiment on the collinear three-pulse mission.

Each interval coasts/accelerates at its midpoint mass. A mass transition
removes a co-moving slice of propellant from the backpack, preserving q, v and
time. The four external nozzle forces already include the relative exhaust
impulse. The co-moving part is accounted for separately in the flux audit.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from itertools import combinations, product

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation as Rot

from .course import BASE, SEGMENTS, attitude, norm, read, settings
from .dynamics import G0, ISP
from .experiment import save_csv
from .origin import parts
from .origin_study import write_json
from .propulsion import BUDGET
from .release import ramp
from .retiming import Clock, Profile
from .simulate import simulate
from .soles import HOME, Action, Drive, Rig
from .spatial import ZERO, Arc, Connection, integrate, quaternion, rotation
from .steering import Geometric, retime, shape
from .steering import Path as Turn

OUT = BASE / "tank"
VE = G0 * ISP


def parallel(r):
    return (r @ r) * np.eye(3) - np.outer(r, r)


def inertia(m, b=1):
    A = rotation(m.body_iquat[b]).as_matrix()
    return (A * m.body_inertia[b]) @ A.T


class Tank:
    def __init__(self, rig):
        self.rig = rig
        m = rig.m
        self.temp = mj.MjData(m)
        self.nominal = float(m.body_mass.sum())
        self.capacity = rig.layout.pack
        self.trunk_mass = m.body_mass[1]
        self.center = m.body_ipos[1].copy()
        self.tensor = inertia(m) + self.trunk_mass * parallel(self.center)
        tank = next(x for x in parts(rig.layout) if x["label"] == "backpack")
        self.c = np.array(tank["center_m"])
        size = np.array(tank["dimensions_m"])
        self.specific = np.diag((size @ size - size * size) / 12.0)
        self.origin = self.specific + parallel(self.c)
        self.world_P = np.zeros(3)
        self.world_L = np.zeros(3)
        self.mass = self.nominal

    def set_mass(self, mass, state=None):
        m = self.rig.m
        lost = self.nominal - mass
        if not 0.0 <= lost <= self.capacity:
            raise ValueError("Propellant tank empty or overfilled")
        change = self.mass - mass
        if change < -1.0e-7:
            raise ValueError("Cannot refuel in flight")
        if abs(change) < 1.0e-9:
            return
        if state is not None:
            # Co-moving mass and its intrinsic angular momentum leave as well.
            A = rotation(state.qpos[3:7])
            x = state.qpos[:3] + A.apply(self.c)
            omega = state.qvel[3:6]
            v = state.qvel[:3] + A.apply(np.cross(omega, self.c))
            self.world_P += change * v
            self.world_L += change * (np.cross(x, v) + A.apply(self.specific @ omega))
        kg = self.trunk_mass - lost
        pos = (self.trunk_mass * self.center - lost * self.c) / kg
        eigen, U = np.linalg.eigh(self.tensor - lost * self.origin - kg * parallel(pos))
        if min(eigen) <= 0.0:
            raise AssertionError("Depleted body lost positive inertia")
        if np.linalg.det(U) < 0:
            U[:, 0] *= -1.0
        m.body_mass[1] = kg
        m.body_ipos[1] = pos
        m.body_iquat[1] = quaternion(Rot.from_matrix(U))
        m.body_inertia[1] = eigen
        # mj_setConst resets only this scratch data object, never the live one.
        mj.mj_setConst(m, self.temp)
        self.rig.c = Connection(m)
        self.mass = mass
        if abs(m.body_subtreemass[1] - mass) > 1.0e-6:
            raise AssertionError("Stale mass cache")


def trim(rig, q):
    """Maximum parallel thrust. Enumerate all vertices of the two-row LP."""
    rig.fields(q)
    d, e = rig.d, rig.engines
    if np.max(abs(e.axes(d) - [1.0, 0.0, 0.0])) > 1.0e-6:
        raise ValueError("This allocation is specific to four collinear directions")
    r = d.site_xpos[e.sites] - d.subtree_com[1]
    A = np.cross(r, e.axes(d) * BUDGET[:, None])[:, 1:].T
    best = None
    for pair in combinations(range(4), 2):
        p = list(pair)
        left = [i for i in range(4) if i not in p]
        if abs(np.linalg.det(A[:, p])) < 1.0e-7:
            continue
        for levels in product((0.0, 1.0), repeat=2):
            x = np.zeros(4)
            x[left] = levels
            x[p] = np.linalg.solve(A[:, p], -A[:, left] @ levels)
            if min(x) < -1.0e-9 or max(x) > 1.0 + 1.0e-9:
                continue
            if best is None or x @ BUDGET > best @ BUDGET:
                best = x
    if best is None or best @ BUDGET < 0.5 * BUDGET.sum():
        raise AssertionError("No usable collinear thrust")
    best = np.clip(best, 0.0, 1.0)
    if norm(rig.fields(q, best)[1]) > 0.01:
        raise AssertionError("Thrust missed the COM")
    return best


def reshape(rig, turn, relative, opt, clock):
    """Keep exactly the original endpoints. Correct the interior for known inertia."""
    pivot = Geometric(rig.c, turn.q0, relative, finish=turn.end, opt=opt, n=60, controls=len(turn.keys))
    x = pivot.initial(np.array(turn.keys))
    y = pivot.correction(x)
    k = pivot.decode(y)[0]
    arc = Arc(rig.c, k, 800, trajectory=shape(turn.q0, k, 800))
    if (relative.inv() * integrate(arc.geometric)).magnitude() > 1e-9:
        raise AssertionError("Could not re-target the new inertia")
    new = Turn(
        turn.q0, k.tolist(), list(quaternion(relative)), 0.0, None, arc.measures(ZERO), turn.gap_m
    )
    # Keep the original speed profile for a direct comparison. Only change
    # its overall scale for new limits. This avoids switching local optima
    # in the subdivision and time-step convergence experiments.
    m = Profile(rig.c, new).predict(clock)
    factor = retime(opt, dict(**m, fuel=0.0))
    return new, Clock.from_coefficients(np.array(clock.coefficients) / factor**2)


def append_data(hist, run, state_t, m):
    a = run.data
    idx = np.unique(np.round(np.linspace(0, len(a["t"]) - 1, min(len(a["t"]), 180))).astype(int))
    x = np.column_stack(
        [
            a["t"][idx] + state_t,
            a["qpos"][idx],
            a["qvel"][idx],
            a["com"][idx],
            a["com_vel"][idx],
            a["H"][idx],
            a["jet_force"][idx],
            a["power"][idx],
            a["integral"][idx, 9],
            a["fuel"][idx],
            np.full(len(idx), m),
        ]
    )
    if hist:
        x[:, -3:-1] += hist[-1][-1, -3:-1]
        hist[-1] = hist[-1][:-1]
    hist.append(x)


def simulate_tank(plan, mode="adapt", slices=24, resolution=1, record=False):
    if mode not in ("blind", "balance", "adapt") or plan["trim"] != ["full90"] * 3:
        raise ValueError("Requires the three parallel-pulse plan")
    rig = Rig(90.0)
    m = rig.m
    tank = Tank(rig)
    d = mj.MjData(m)
    d.qpos[7:] = HOME
    opt = settings(plan["options"])
    m.actuator_ctrlrange[:] = [-opt.cap, opt.cap]
    vtargets = np.vstack((np.zeros(3), plan["velocity"]))
    desired = Rot.identity()
    comp = mode != "blind"
    history = []
    logs = []
    demands = []
    used = work = peak_t = peak_p = peak_rate = 0.0
    gap = 1.0e10
    expected_P = np.zeros(3)
    expected_L = np.zeros(3)
    min_thrust = 1.0e8
    worst_moment = 0.0
    bounds = []

    def stage(label, ref, T, u):
        nonlocal used, work, peak_t, peak_p, peak_rate, gap, expected_P, expected_L, worst_moment
        n = (ref.shape[1] - 1) // 2
        m.opt.timestep = T / n
        controller = Drive(m, T, ref, u)
        controller.frequency = min(92.0, max(14.0, controller.frequency))
        t = d.time
        r = simulate(
            m, Action(label, T, tuple(d.qpos[7:])), np.deg2rad(opt.rate), controller=controller, state=d
        )
        r.validate(closed=False, stationary=comp, inertial=False)
        s = r.stats
        used += s["propellant_kg"]
        work += s["positive_work_J"]
        peak_t = max(peak_t, s["requested_torque_Nm"])
        peak_p = max(peak_p, s["stage_peak_power_W"])
        peak_rate = max(peak_rate, s["peak_rate_deg_s"])
        gap = min(gap, s["min_clearance_m"])
        a = r.data
        if record:
            append_data(history, r, t, tank.mass)
        expected_P += a["integral"][-1, :3]
        # The world angular impulse is reconstructed from the COM impulse,
        # plus the moment of the interval's translation about the fixed origin.
        F = a["jet_force"].reshape(-1, 4, 3).sum(axis=1)
        from scipy.integrate import simpson

        expected_L += a["integral"][-1, 3:6] + simpson(np.cross(a["com"], F), x=a["t"], axis=0)
        if np.any(u):
            arms = a["jet_position"].reshape(-1, 4, 3) - a["com"][:, None, :]
            torque = np.cross(arms, a["jet_force"].reshape(-1, 4, 3)).sum(axis=1)
            worst_moment = max(worst_moment, norm(torque).max())
        d.ctrl.fill(0.0)
        d.qfrc_applied.fill(0.0)
        return s

    for j, label in enumerate(SEGMENTS):
        i = j // 2
        t = d.time
        if j % 2 == 0:
            turn = Turn(**plan["turns"][i])
            clock = Clock(**plan["clocks"][i])
            desired = desired * turn.relative
            if mode == "adapt" and i:
                turn, clock = reshape(rig, turn, rotation(d.qpos[3:7]).inv() * desired, opt, clock)
            n = resolution * max(1100, 225 * len(turn.keys))
            result = stage(label, clock.samples(turn, 2 * n), clock.seconds, np.zeros(4))
            if mode == "adapt":
                from .origin_verify import bound_gap

                bounds.append(bound_gap(m, turn, result["min_clearance_m"]))
            demands.append(dict(phase=label, turn=asdict(turn), clock=asdict(clock)))
        else:
            burn = plan["burns"][i]
            n = max(8, 2 * int(np.ceil(180 / slices))) * resolution
            v = norm(vtargets[i + 1] - vtargets[i])
            initial = tank.mass
            if comp:
                weights = initial * np.exp(-np.linspace(0.0, v / VE, slices + 1))
            else:
                weights = initial - np.linspace(0.0, burn["fuel_kg"], slices + 1)
            for left, right in zip(weights[:-1], weights[1:], strict=True):
                tank.set_mass(0.5 * (left + right), d)
                u = trim(rig, turn.end) if comp else np.array(burn["levels"])
                F = BUDGET @ u
                min_thrust = min(min_thrust, F)
                T = VE * (left - right) / F
                ref = ramp(np.linspace(0.0, 1.0, 2 * n + 1), turn.end, np.zeros(m.nu), T)
                stage(label, ref, T, u)
                demands.append(dict(phase=label, duration_s=T, mass_kg=tank.mass, levels=u.tolist()))
            tank.set_mass(weights[-1], d)
        mj.mj_forward(m, d)
        mj.mj_subtreeVel(m, d)
        p = tank.mass * d.subtree_linvel[1]
        L = d.subtree_angmom[1] + np.cross(d.subtree_com[1], p)
        logs.append(
            dict(
                phase=label,
                start_s=t,
                duration_s=d.time - t,
                mass_kg=tank.mass,
                x_m=d.subtree_com[1].tolist(),
                v_m_s=d.subtree_linvel[1].tolist(),
                propellant_kg=used,
                work_J=work,
                attitude_error_deg=np.rad2deg((desired.inv() * rotation(d.qpos[3:7])).magnitude()),
                omega_deg_s=np.rad2deg(norm(d.qvel[3:6])),
                speed_error_m_s=norm(d.subtree_linvel[1] - vtargets[(j + 1) // 2]),
                momentum_residual_Ns=norm(p + tank.world_P - expected_P),
                angular_residual_Nms=norm(L + tank.world_L - expected_L),
            )
        )
    elapsed = d.time
    m.opt.timestep = 0.0025 / resolution
    Q = attitude(plan["goal"])
    samples = []
    for i in range(41):
        if i:
            mj.mj_step(m, d, nstep=20 * resolution)
        mj.mj_forward(m, d)
        mj.mj_subtreeVel(m, d)
        if record:
            samples.append(
                np.r_[
                    d.time,
                    d.qpos,
                    d.qvel,
                    d.subtree_com[1],
                    d.subtree_linvel[1],
                    d.subtree_angmom[1],
                    np.zeros(13),
                    work,
                    used,
                    tank.mass,
                ]
            )
    if record:
        history[-1] = history[-1][:-1]
        history.append(np.array(samples))
    s = dict(
        mode=mode,
        slices=slices,
        resolution=resolution,
        elapsed_s=elapsed,
        work_J=work,
        peak_power_W=peak_p,
        peak_torque_Nm=peak_t,
        peak_rate_deg_s=peak_rate,
        min_separation_m=gap,
        min_bounded_gap_m=min((x["gap_lower_m"] for x in bounds), default=None),
        propellant_kg=used,
        mass_kg=tank.mass,
        min_thrust_N=min_thrust,
        worst_nozzle_torque_Nm=worst_moment,
        hold_time_s=d.time - elapsed,
        cutoff_error_deg=logs[-1]["attitude_error_deg"],
        hold_error_deg=np.rad2deg((Q.inv() * rotation(d.qpos[3:7])).magnitude()),
        omega_deg_s=np.rad2deg(norm(d.qvel[3:6])),
        speed_m_s=norm(d.subtree_linvel[1]),
        max_velocity_error_m_s=max(e["speed_error_m_s"] for e in logs),
        max_angular_residual_Nms=max(e["angular_residual_Nms"] for e in logs),
        max_linear_residual_Ns=max(e["momentum_residual_Ns"] for e in logs),
    )
    if (
        abs(tank.nominal - tank.mass - used) > 1.0e-6
        or abs(d.time - elapsed - 2.0) > 1.0e-6
        or np.any(d.warning.number)
    ):
        raise AssertionError("Unexpected mass, time or solver state")
    if (
        mode == "adapt"
        and max(s["hold_error_deg"], s["max_velocity_error_m_s"], s["omega_deg_s"]) > 1e-3
    ):
        raise AssertionError(f"Depletion compensation failed: {s}")
    if s["max_angular_residual_Nms"] > 0.5 or s["max_linear_residual_Ns"] > 0.05:
        raise AssertionError(f"Open-system balance failed: {s}")
    return dict(stats=s, stages=logs, commands=demands, bounds=bounds), np.vstack(
        history
    ) if record else None


def check(job):
    mode, slices, res = job
    archive = slices == 24 and res == 1
    report, data = simulate_tank(read(BASE / "full90.json")["plan"], mode, slices, res, record=archive)
    if archive:
        write_json(OUT / (mode + ".json"), report)
        np.savez_compressed(OUT / (mode + ".npz"), trace=data)
    s = report["stats"]
    print(
        f"{mode:7s} n={slices:3d} ×{res}  {s['elapsed_s']:.3f}s  {s['propellant_kg']:.5f}kg  {s['speed_m_s']:.7g}m/s  {s['hold_error_deg']:.7g}°  {s['omega_deg_s']:.5g}°/s",
        flush=True,
    )
    return s


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=6)
    args = p.parse_args()
    OUT.mkdir(exist_ok=True, parents=True)
    jobs = [
        (mode, k, n)
        for k, n in ((12, 1), (24, 1), (48, 1), (48, 2))
        for mode in ("blind", "balance", "adapt")
    ]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        results = list(pool.map(check, jobs))
    save_csv(OUT / "convergence.csv", results)


if __name__ == "__main__":
    main()
