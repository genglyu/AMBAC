"""Draw the measured RX saber under thrust.

While reaching, the legs and backpack settle into a second trim and
attitude jets compensate the residual momentum of the departing shield.
At grasp a horizon LP schedules the large and small valves together.
Every control tick then corrects the measured moment error. The simulator
still integrates the two free bodies and all joint loads at every substep.
"""

import argparse
from dataclasses import dataclass, replace
from pathlib import Path
from types import SimpleNamespace

import fcl
import numpy as np
from scipy.optimize import least_squares, linprog
from scipy.sparse import block_diag, csr_matrix, vstack
from scipy.spatial.transform import Rotation

from .build import write
from .common import D2R, fk
from .flight import PERIOD, norm
from .ms_aperture import gap, transform
from .ms_armed import DURATION, check_event, local_shield
from .ms_draw import OUT as SERIAL
from .ms_draw import Draw, follow, hardware, path, pickup_metrics, run
from .ms_inputs import UNPACKED
from .ms_rush import SIDE, Move, bias, geometry, measure, release, rotate
from .ms_rush_plan import (
    BURN_S,
    COAST_S,
    FORWARD,
    GIMBAL_S,
    MARGIN,
    SETTLE_S,
    START,
    shoot,
    transition,
    valves,
)
from .ms_rush_scores import crossing
from .ms_saber import SEAT, SLIDE, grip
from .slew import step

OUT = SERIAL.parent / "powered"


@dataclass(frozen=True)
class Powered(Draw):
    hip_limit_deg: float = 11.0
    compensation: float = 1.0
    inhibit_after_grip: tuple = ("rcs_outside_r", "rcs_front_l")
    schedule: bool = True
    rebalance: bool = True
    arm_ramp_s: float = 0.0

    def __post_init__(self):
        super().__post_init__()
        if not (
            9.0 < self.hip_limit_deg <= 38.0
            and 0 <= self.compensation <= 1.0
            and self.pull_s + self.turn_s + SETTLE_S < BURN_S
            and self.reach_s >= GIMBAL_S
            and 0 <= 2 * self.arm_ramp_s <= self.turn_s
            and abs(self.arm_ramp_s / PERIOD - round(self.arm_ramp_s / PERIOD)) < 1e-8
        ):
            raise ValueError("Invalid leg limits or timing for concurrent pickup")


def case():
    return Powered("powered", 3.0, bias(42, 0.08), closed=SIDE, side_N=-1900.0, side_weight=2.2)


def quick():
    """Same release, reach, grip and ignition. Require trim before 30 m."""
    return replace(case(), name="quick", pull_s=0.76, turn_s=2.04, arm_ramp_s=0.44)


def arm_progress(t, duration, ramp):
    """C2 arm motion with cubic velocity ramps and a constant-speed middle.

    Each ramp covers half the distance of an equal interval at top speed.
    Position, velocity and acceleration use seconds on every sampling grid.
    """
    if not (np.isfinite(duration) and 0 < 2 * ramp <= duration):
        raise ValueError("An arm ramp must fit twice in the available swing")
    x = np.clip(t, 0.0, duration)
    s = np.minimum(x, duration - x)
    u = np.clip(s / ramp, 0.0, 1.0)
    speed = 1.0 / (duration - ramp)
    y = speed * (ramp * (u**3 - 0.5 * u**4) + np.maximum(0.0, s - ramp))
    v = speed * u**2 * (3 - 2 * u)
    a = speed * 6 * u * (1 - u) / ramp * np.sign(0.5 * duration - x)
    return np.where(x < 0.5 * duration, y, 1 - y), v, a


def support(h, move):
    """Second leg keyframe for the arm extended over the backpack.

    Keep the six accelerators and their final gimbals fixed. Approximate
    their terminal wrench before motion. This is only a pose seed. Dynamic
    torque and actual valve levels are solved independently below.
    """
    trio, models, drive, trim = h
    q = np.deg2rad(trim["q_deg"])
    r = models[2]
    r.steering_axes = np.array([trim["axes"][name] for name in drive.names])
    if not move.rebalance:
        return q[10:]
    state = q.copy()
    state[:6] = grip(trio[2].plant, SEAT + SLIDE)
    thrust = np.array(trim["thrust_N"]) * 0.001
    ids = ~r.aux
    goal = r.at(q).B[:, ids] @ thrust
    scale = np.tile([10, 12, 9, 9, 4, 5], 2) * D2R

    def residual(x):
        state[10:] = x
        w = r.at(state).B[:, ids] @ thrust
        return np.r_[(x - q[10:]) / scale, (w[:3] - goal[:3]) / [2.0, 0.05, 2.0], w[3:] / 0.135]

    low = np.tile([-4, 9, -14, 30, -6, 21], 2) * D2R
    high = np.tile([16, 38, 17, 69, 6, 44], 2) * D2R
    high[1] = move.hip_limit_deg * D2R
    sol = least_squares(residual, np.clip(q[10:], low, high), bounds=(low, high), ftol=1e-7, max_nfev=80)
    if not sol.success:
        raise ArithmeticError("Failed to trim with the raised forearm")
    return sol.x


def schedule(r, plan, allowed, d, origin, axes):
    """Minimize impulse cost minus weighted downrange acceleration.

    There are three moment equalities per tick and four terminal
    equalities for transverse velocity and displacement. Midpoint force
    integration in the initial inertial frame is exact for the nominal
    piecewise constant force. Include two settling intervals.
    """
    n = len(plan.omega) // 2 + round(SETTLE_S / PERIOD)
    ids = np.flatnonzero(allowed & r.usable)
    force = []
    moment = []
    torque = []
    for i in range(n):
        j = min(2 * i + 1, len(plan.omega) - 1)
        R = plan.rotation[j]
        req = (
            R.inv().apply(plan.momentum[j + 1] - plan.momentum[j - 1]) * 0.001 / PERIOD
            if j % 2
            else np.zeros(3)
        )
        B = r.at(plan.ref.q[j]).B[:, ids]
        force.append(R.inv().apply(axes) @ B[:3])
        moment.append(B[3:])
        torque.append(req)
    delta = axes[1:] @ (d.subtree_com[1] - origin)
    v = axes[1:] @ d.subtree_linvel[1]
    force = np.asarray(force)
    impulse = force * PERIOD * 1000 / r.mass
    cost = 0.35 * r.cost[ids] + r.aux[ids] * 0.6 - (1.0 + np.linspace(0.18, 0, n))[:, None] * force[:, 0]
    t = PERIOD * (np.arange(n) + 0.5)

    def rows(y):
        return csr_matrix(y.transpose(1, 0, 2).reshape(2, -1))

    eq = vstack(
        [
            block_diag([csr_matrix(m) for m in moment]),
            rows(impulse[:, 1:]),
            rows((n * PERIOD - t)[:, None, None] * impulse[:, 1:]),
        ]
    )
    rhs = np.r_[np.array(torque).ravel(), -v, -delta - n * PERIOD * v]
    bank = block_diag([csr_matrix(r.aux[ids].astype(float)[None, :])] * n)
    limits = np.full(n, r.bank * 0.001 * 0.95)
    # Keep a few percent available for measured angular impulse errors.
    bounds = np.c_[np.zeros(n * len(ids)), np.tile(r.cap[ids] * 0.976, n)]
    res = linprog(cost.ravel(), A_eq=eq, b_eq=rhs, A_ub=bank, b_ub=limits, bounds=bounds, method="highs")
    if not res.success:
        raise ValueError(res.message)
    np.testing.assert_allclose(eq @ res.x, rhs, atol=1.0e-6)
    return ids, res.x.reshape(n, -1)


def correct(r, state, nominal, i):
    """Find a bounded minimum L1 correction to this tick's valve vector."""
    ids, U = nominal
    target = U[i]
    m = len(ids)
    A = np.block(
        [
            [state.B[3:, ids], np.zeros((3, m))],
            [r.aux[ids][None, :], np.zeros((1, m))],
            [np.eye(m), -np.eye(m)],
            [-np.eye(m), -np.eye(m)],
        ]
    )
    rhs = state.w[3:] * 0.001
    upper = np.r_[rhs, r.bank * MARGIN * 0.001, target, -target]
    res = r.lp.solve(
        np.r_[np.zeros(m), r.cost[ids]],
        A,
        np.r_[rhs, np.full(1 + 2 * m, -np.inf)],
        upper,
        np.r_[r.cap[ids] * MARGIN, np.full(m, np.inf)],
    )
    u = np.zeros(r.ng)
    u[ids] = np.maximum(0.0, res[:m]) * 1000
    return u


def local(r, state, allowed, axes, R, d, origin):
    """Comparison controller. Correct current cross-track errors only."""
    ids = np.flatnonzero(allowed & r.usable)
    B = state.B[:, ids]
    proj = R.inv().apply(axes) @ B[:3]
    slack = np.eye(5, 2)
    A = np.c_[np.vstack([proj[1:], B[3:]]), -slack, slack]
    A = np.vstack([A, np.r_[r.aux[ids], np.zeros(4)]])
    a = -(axes[1:] @ (d.subtree_com[1] - origin + 1.8 * d.subtree_linvel[1]))
    rhs = np.r_[a * r.mass, state.w[3:]] * 0.001
    costs = np.r_[0.25 * r.cost[ids] + 1.12 * r.aux[ids] - proj[0], np.full(4, 4.5)]
    cap = np.r_[r.cap[ids] * MARGIN, np.full(4, np.inf)]
    sol = r.lp.solve(costs, A, np.r_[rhs, -np.inf], np.r_[rhs, r.bank * MARGIN * 0.001], cap)
    out = np.zeros(r.ng)
    out[ids] = np.maximum(sol[:-4] * 1000, 0.0)
    return out


def reference(p, q0, q, legs, move, t):
    reaching = legs is not None
    if reaching:
        a = path(p, q0, t, move.reach_s, swing=move.around_deg)
        prep = q.copy()
        prep[10:] = legs
        b = transition(q0, prep, move.reach_s, t)
        mask = np.s_[:, 6:]
    else:
        a = path(p, q0, t, move.pull_s)
        b = transition(a.q[-1], q, move.turn_s, t - move.pull_s)
        if move.arm_ramp_s:
            # The path in arm joint space is unchanged. Leave the right arm
            # and both legs on the quintic used to balance the body.
            left = slice(0, 6)
            start = a.q[-1, left]
            delta = q[left] - start
            y, v, acc = arm_progress(t - move.pull_s, move.turn_s, move.arm_ramp_s)
            b.q[:, left] = start + y[:, None] * delta
            b.dq[:, left] = v[:, None] * delta
            b.ddq[:, left] = acc[:, None] * delta
        mask = t >= move.pull_s
    for field in ("q", "dq", "ddq"):
        getattr(a, field)[mask] = getattr(b, field)[mask]
    return a


def stage(h, z, q0, early, move, dt, axes, *, legs=None):
    trio, models, _, trim = h
    _, rack, ready, plate = models
    reaching = legs is not None
    r = rack if reaching else ready
    duration = move.reach_s if reaching else move.turn_s + move.pull_s
    length = duration if reaching else BURN_S + COAST_S
    t = np.arange(round(length * 2 / dt) + 1) * (0.5 * dt)
    q = np.deg2rad(trim["q_deg"])
    ref = reference(trio[2].plant, q0, q, legs, move, t)
    stride = round(PERIOD / dt)
    last = round(duration / dt)
    coarse = SimpleNamespace(**{k: v[: 2 * last + 1 : stride] for k, v in vars(ref).items()})
    start = Rotation.from_quat(z["qpos"][-1, 3:7], scalar_first=True)
    goal = START.inv() * Rotation.from_quat(trim["goal_wxyz"], scalar_first=True)
    plan = shoot(
        r,
        q0,
        ref.q[-1],
        duration,
        start,
        goal,
        z["spin"][-1],
        ref=coarse,
        compensation=0.0 if reaching else move.compensation,
    )
    closed = move.closed if reaching else move.closed + move.inhibit_after_grip
    allowed = ready.usable & ~np.isin(r.names, closed)
    full = np.zeros(r.ng)
    full[~r.aux] = trim["thrust_N"]
    nominal = None
    origin = z["com"][0]

    def controller(i, d):
        nonlocal nominal
        if not reaching and i >= last + round(SETTLE_S / dt):
            return full if i < round(BURN_S / dt) else np.zeros(r.ng)
        j = 2 * (i // stride) + 1
        if j < len(plan.omega):
            a = r.at(coarse.q[j], coarse.dq[j], coarse.ddq[j], plan.omega[j])
            R = plan.rotation[j]
            a.w[3:] = R.inv().apply(plan.momentum[j + 1] - d.subtree_angmom[1]) / PERIOD
        else:
            a = r.at(q)
            R = Rotation.from_quat(d.qpos[3:7], scalar_first=True)
            a.w[3:] = R.inv().apply(-d.subtree_angmom[1]) / PERIOD
        if reaching:
            return valves(r, a, allowed, move.side_weight, move.side_N)
        if move.schedule:
            if nominal is None:
                nominal = schedule(r, plan, allowed, d, origin, axes)
            levels = correct(r, a, nominal, i // stride)
        else:
            levels = local(r, a, allowed, axes, R, d, origin)
        if (
            levels[r.aux].sum() > MARGIN * r.bank + 1.0e-5
            or np.any(levels > r.caps * MARGIN + 1.0e-5)
            or norm(a.B[3:] @ levels - a.w[3:]) > 1.0e-4
        ):
            raise ArithmeticError("Valve or torque bound violated")
        return levels

    result, change, motor = follow(
        r, plate, z, ref, dt, early, controller=controller, coast=0 if reaching else round(COAST_S / dt)
    )
    return result, change, motor, ref.q[-1]


def foot_gap(trio, z):
    """Minimum over every sample and every left-foot proxy, including release."""
    plant = trio[1].plant
    x, A = fk(plant.joints, z["qpos"][:, 7:])["foot_l"]
    y, C = local_shield(z)
    shield = fcl.CollisionObject(fcl.Box(*trio[0].plant.parts["fore_l"][-1]["size"]))
    out = (np.inf, 0)
    for item in plant.parts["foot_l"]:
        box = fcl.CollisionObject(fcl.Box(*item["size"]))
        for i, t in enumerate(z["t"]):
            transform(box, x[i] + A[i] @ item["center"], A[i])
            transform(shield, y[i], C[i])
            out = min(out, (max(0.0, gap(box, shield)), float(t)))
    return out


def simulate(h, move, dt):
    trio, models, drive, trim = h
    loaded, rack, ready, plate = models
    stroke = Move(move.name, move.turn_s, move.reaction, spin_weight=move.spin_weight)
    z, early, q0 = release(trio[:2], (loaded, rack, plate), stroke, dt)
    # A right-handed frame along the desired route, in the initial body axes.
    side = np.cross([0.0, 0.0, 1.0], FORWARD)
    axes = START.inv().apply(np.vstack([FORWARD, side, np.cross(FORWARD, side)]))
    legs = support(h, move)
    z, _, _, q0 = stage(h, z, q0, early, move, dt, axes, legs=legs)
    z, change, motor, _ = stage(h, z, q0, early, move, dt, axes)
    rotate(z)
    t = z["t"]
    # Gimbals move unpowered during the reach. All powered samples use
    # the very same solved axes in MuJoCo, in the plume audit and in replay.
    a = drive.coordinates(drive.initial)
    b = drive.coordinates(ready.steering_axes)
    if not drive.clear(b).all() or np.any(1.875 * norm(b - a) / GIMBAL_S > drive.rate):
        raise ValueError("Unsafe backpack sweep")
    u = step(np.clip((t - DURATION) / GIMBAL_S, 0.0, 1.0))[0][:, None, None]
    z["gimbal"] = drive.directions(a + u * (b - a))
    z["lip"] = drive.sites(z["gimbal"])
    z["grasped"] = t >= move.grasp - 1e-8
    z["withdrawn"] = t >= move.handoff - 1e-8
    grip = round(move.grasp / dt)
    locked = round((move.handoff + move.turn_s + SETTLE_S) / dt)
    cut = grip + round(BURN_S / dt)
    r = measure(
        (trio[0], trio[2]),
        (loaded, ready, plate),
        drive,
        move,
        trim,
        z,
        motor,
        early,
        locked,
        cut,
        "hybrid",
        overlap=move.grasp,
    )
    pickup = r["pickup"] = pickup_metrics(z, trio[2].plant, move, dt, change)
    velocity = z["velocity"][-1]
    lateral = norm(velocity - FORWARD * (FORWARD @ velocity))
    dist, at = foot_gap(trio, z)
    w = z["u"]
    aux = w[:, ready.aux].sum(1)
    mains = w[:, ~ready.aux]
    if (
        np.any(w > ready.caps + 1.0e-5)
        or (w < 0).any()
        or aux.max() > ready.bank + 1.0e-5
        or mains[:grip].any()
        or not mains[grip].any()
        or aux[locked:].any()
    ):
        raise ValueError("Invalid firing sequence")
    r["crossings"] = [crossing(z, d) for d in (30, 60, 100)]
    r["overlap"] = dict(
        legs_deg=(legs / D2R).tolist(),
        trim_s=t[locked],
        grip_error_deg=z["error"][grip],
        peak_after_grip_deg=z["error"][grip:].max(),
        peak_RCS_N=aux.max(),
        main_impulse_Ns=float(mains.sum() * dt),
        aux_impulse_Ns=float(aux.sum() * dt),
        control_intervals=round((locked - grip) * dt / PERIOD),
        mean_boost_m_s2=(z["velocity_along"][cut] - z["velocity_along"][grip]) / BURN_S,
        final_cross_m=z["cross"][-1],
        final_cross_speed_m_s=lateral,
        foot_gap_m=dist,
        foot_time_s=at,
        moving_propellant_kg=z["fuel"][locked] - z["fuel"][grip],
        locked_propellant_kg=z["fuel"][cut] - z["fuel"][locked],
    )
    r["numerical_pass"] &= pickup["passed"] and r["t60_s"] > t[locked]
    r["numerical_pass"] = bool(r["numerical_pass"])
    return z, r, check_event(trio[:2], z, round(move.release / dt))


def control_trial(task):
    """A changed control law or a changed hip target, on the same release."""
    from tempfile import TemporaryDirectory

    from .ms_armed_mesh import Survey

    label, move, source = task
    with TemporaryDirectory() as temp:
        h = hardware(Path(temp))
        trio, models, drive, _ = h
        survey = Survey(source, "rifle", trio[0], models[0])
        rows = []
        for dt in (0.002, 0.001):
            z, metrics, _ = simulate(h, move, dt)
            check = geometry((trio[0], trio[-1]), drive, z, metrics, survey, rack=trio[1].plant)
            row = dict(
                dt_s=dt,
                strict_pass=check["strict_pass"],
                first_intersection=check["first_intersection"],
                proxy=check["proxy"],
                surface=check["surface"],
            )
            if row["strict_pass"]:
                row.update(
                    {
                        k: metrics[k]
                        for k in (
                            "overlap",
                            "t60_s",
                            "cut_speed_m_s",
                            "max_cross_m",
                            "joint_work_kJ",
                            "fuel_kg",
                            "crossings",
                            "peak_joint_rate_ratio",
                            "peak_torque_ratio",
                        )
                    }
                )
            rows.append(row)
        return label, rows


def compare(folder, source, jobs):
    from concurrent.futures import ProcessPoolExecutor
    from tempfile import TemporaryDirectory

    from .ms_draw import candidate
    from .ms_draw import simulate as sequential

    m = case()
    trials = {
        "final_legs_only": replace(m, rebalance=False),
        "local": replace(m, schedule=False),
        "hip12": replace(m, hip_limit_deg=12.0),
    }
    with ProcessPoolExecutor(max_workers=jobs) as pool:
        pending = [pool.submit(control_trial, (name, trial, source)) for name, trial in trials.items()]
        run(folder, source, move=m, integrate=simulate)
        rows = dict(future.result() for future in pending)
    # Reuse the 42 degree strong throw. This negative control has a different
    # outgoing momentum and no implication for another targeting law.
    strong = replace(candidate(), reaction=bias(42, 0.18))
    rows["serial_strong"] = []
    with TemporaryDirectory() as temp:
        h = hardware(Path(temp))
        for dt in (0.002, 0.001):
            try:
                sequential(h, strong, dt)
            except ValueError as exc:
                if str(exc) != "Infeasible jet demand":
                    raise
                rows["serial_strong"].append(dict(dt_s=dt, reason=str(exc), reaction=strong.reaction))
            else:
                raise AssertionError("Revisit the strong throw control")
    write(folder / "controls.json", rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path, default=UNPACKED)
    parser.add_argument("--output", type=Path, default=OUT)
    parser.add_argument("--jobs", type=int, default=3, help="Background processes for controls")
    parser.add_argument("--replay-only", action="store_true")
    opt = parser.parse_args()
    if opt.replay_only:
        run(opt.output, opt.archive, move=case(), integrate=simulate)
    else:
        compare(opt.output, opt.archive, opt.jobs)
