"""Mid-swing changes of target without an intermediate stop.

The leading part of the old command continues to run up to a switching time.
Deform just the remainder, matching position, velocity and acceleration at
the join. When a geometric correction alone is insufficient, a separate
body-momentum shooting variable allocates the residual to four RCS pods.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from functools import lru_cache
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.optimize import lsq_linear, minimize
from scipy.spatial.transform import Rotation as Rot

from .constrained import Separation
from .continuation import HI, LO, WIDTHS, D, shape_spline
from .course import cutoff, read
from .experiment import save_csv
from .flight import FlightController
from .mission import Weights
from .origin_controls import DEST
from .origin_study import initial_state, restore, write_json
from .simulate import clearance, simulate
from .spatial import ZERO, Arc, basis, integrate, quaternion, rotation
from .steering import differential, right_jacobian

OUT = DEST / "retarget"
SOURCE = "reserve20"
AXES = dict(
    x=(1.0, 0.0, 0.0),
    y=(0.0, 1.0, 0.0),
    z=(0.0, 0.0, 1.0),
    diag=(1.0, -1.0, 1.0),
    back=(-1.0, 1.0, -1.0),
    skew=(-2.0, -3.0, 1.0),
)


def target_vector(axis, angle_deg):
    a = np.asarray(axis, float)
    if a.shape != (3,) or not np.isfinite(a).all() or not np.isfinite(angle_deg):
        raise ValueError("Expected a finite axis and angle")
    scale = np.max(abs(a))
    if scale < 1e-8:
        raise ValueError("Expected an axis")
    a = a / scale
    return np.deg2rad(angle_deg) * a / np.linalg.norm(a)


def phase_map(s, remaining, extra):
    """Return old residual phase and its derivatives in new unit time.

    t=remaining*u+extra*(2*u^3-u^4) adds time late in the move.
    dt/du at zero and its derivative are unchanged.
    """
    s = np.asarray(s, dtype=float)
    total = remaining + extra
    if remaining <= 0 or extra < 0 or not np.isfinite(total) or not np.all((s >= 0.0) & (s <= 1.0)):
        raise ValueError("Phase outside [0, 1] or invalid duration")
    # The normalized clock is increasing and convex on [0, 1], and >= u^3.
    # Starting Newton above the inverse keeps it on this branch even if
    # a very late request turns the last 50 ms into several seconds.
    p = np.minimum(np.cbrt(s), s * (total / remaining))
    for _ in range(10):
        p = p - (p * remaining + extra * p**3 * (2.0 - p) - total * s) / (
            remaining + extra * p * p * (6.0 - 4.0 * p)
        )
    dt = remaining + extra * p * p * (6.0 - 4.0 * p)
    v = total / dt
    a = -extra * 12.0 * p * (1.0 - p) * v * v / dt
    return p, v, a


class Window:
    """One actual switch state and the unmodified remainder of the command."""

    def __init__(self, fraction=0.35, nominal=3.20, steps=2000):
        self.task, c = restore(read(DEST / "plans" / (SOURCE + ".json")))
        if not 0.0 < fraction < 1.0 or nominal < c.plan.duration - 1.0e-6 or steps < 400:
            raise ValueError("Invalid switch time or speed")
        self.p = replace(c.plan, duration=nominal)
        if self.p.direct or any(self.p.moment) or self.p.cycles != 1:
            raise ValueError("Expected a single internal curved movement")
        self.n = steps
        self.cut = round(steps * fraction)
        if not 20 <= self.cut <= steps - 20:
            raise ValueError("Switch outside the integration mesh")
        self.fraction = self.cut / steps
        self.remaining = (1.0 - self.fraction) * nominal
        self.old = rotation(self.p.goal)
        self.c = self.task.conn
        self.m = self.c.m
        self.state = initial_state(self.task)
        self.m.opt.timestep = nominal / steps
        ctrl = FlightController(self.m, self.p, steps)
        self.accel = ctrl.path[2, self.cut * 2].copy()
        ctrl.path = ctrl.path[:, : 2 * self.cut + 1]
        self.prefix = simulate(
            self.m,
            replace(self.p, duration=self.cut * nominal / steps),
            controller=ctrl,
            state=self.state,
        )
        self.prefix.validate(closed=False, stationary=False)
        self.handover = rotation(self.state.qpos[3:7])
        self.keys = np.asarray(self.p.keys).reshape(-1, D)
        if np.max(abs(self.state.qvel[6:] - ctrl.path[1, -1])) > 1.0e-6:
            raise AssertionError("Nominal velocity tracking is too far off to redirect")
        self.bounds = self.box()
        nominal, delta = self.matrix(100)
        self.sweep = Separation(self.m, basis=delta[0], offset=nominal[0], margin=0.045, terminal=0.108)

    def box(self, reserve=0.1):
        base, B = self.matrix(640)
        scalar = B[0, :, 0]
        active = scalar > 0.000001
        lower = np.max((LO + 0.0001 - base[0, active]) / scalar[active, None], axis=0)
        upper = np.min((HI - 0.0001 - base[0, active]) / scalar[active, None], axis=0)
        margin = reserve * WIDTHS
        lower = np.maximum(lower, LO + margin - base[0, -1])
        upper = np.minimum(upper, HI - margin - base[0, -1])
        if np.any(lower > 0.0) or np.any(upper < 0.0):
            raise ValueError("No margin for deformation")
        return lower, upper

    def matrix(self, n, extra=0.0):
        s = np.linspace(0.0, 1.0, n + 1)
        phase, v, a = phase_map(s, self.remaining, extra)
        f = shape_spline(len(self.keys))
        u = self.fraction + (1.0 - self.fraction) * phase
        du = (1.0 - self.fraction) * v
        ddu = (1.0 - self.fraction) * a
        q0 = self.p.q0
        k = self.keys - q0
        q = f(u) @ k + q0
        h = f(u, nu=1) @ k
        base = np.stack((q, h * du[:, None], (f(u, nu=2) @ k) * (du[:, None] ** 2) + h * ddu[:, None]))
        b = basis(phase)[:, :, 2]
        B = np.stack([b[0], b[1] * v, b[2] * v * v + b[1] * a])[:, :, None]
        return base, B

    def trajectory(self, n, delta, extra=0.0):
        a, b = self.matrix(n, extra)
        return a + b * delta

    def geometric(self, n, delta):
        q, v = self.trajectory(n, delta)[:2]
        I, L = self.c.momentum(q, v)
        return integrate(np.linalg.solve(I, -L[..., None])[..., 0])

    def steer(self, shift, *, damping=0.001, maxiter=14, avoid=True):
        """Bounded, minimum weighted change of the limb endpoints."""
        if np.linalg.norm(shift) < 1.0e-12:
            return np.zeros(D), 0
        goal = self.handover.inv() * self.old * Rot.from_rotvec(shift)
        low, high = self.bounds
        x = np.zeros(D)
        base, B = self.matrix(32)
        scale = np.tile([0.88, 1.0, 1.3, 1.0], 4)
        for j in range(maxiter):
            if j < 2 or (j > 2 and j % 3 == 0):
                q, v = (base + B * x)[:2]
                R, J = differential(self.c, q, v, B)
            if j >= 1:
                R = self.geometric(480, x)
            err = (goal.inv() * R).as_rotvec()
            gap, A = self.sweep.update(x[None, :]) if avoid else (np.array([1.0]), None)
            if j >= 1 and np.linalg.norm(err) < 2.0e-9 and gap.min() > -1.0e-5:
                return x, j
            G = np.linalg.solve(right_jacobian(err), J)
            # Shrink regularization with the attitude error. Early iterations
            # minimize total movement. Later ones minimize the remaining edit.
            ridge = min(damping, np.linalg.norm(err) * 0.18)
            rhs = np.r_[-err, -ridge * x * scale] if j < 3 else np.r_[-err, np.zeros(D)]
            step = lsq_linear(
                np.vstack([G, ridge * np.diag(scale)]), rhs, bounds=(low - x, high - x), method="bvls"
            )
            direction = step.x
            if avoid and (gap + A @ direction).min() < 0:
                # The dual witnesses from MuJoCo give one supporting plane
                # per pair of links. Recheck the nonlinear minimum afterwards.
                def objective(z, G=G, err=err, x=x, ridge=ridge):
                    g = G @ z + err
                    effort = scale * (x + z)
                    return (
                        0.5e4 * (g @ g + ridge**2 * (effort @ effort)),
                        1e4 * (g @ G + ridge**2 * scale * effort),
                    )

                use = (gap < 0.16) | (gap + A @ direction < 0.01)
                res = minimize(
                    objective,
                    np.zeros(D),
                    method="SLSQP",
                    jac=True,
                    bounds=list(zip(low - x, high - x, strict=True)),
                    constraints=[
                        dict(
                            type="ineq",
                            fun=lambda z, g=gap[use], a=A[use]: g + a @ z,
                            jac=lambda z, a=A[use]: a,
                        )
                    ],
                    options=dict(maxiter=66, ftol=1.0e-13),
                )
                direction = res.x
            x = np.clip(x + direction, low, high)
        raise ValueError("Target exceeds the remaining steering authority")

    def proposal(self, shift, share=1.0, extra=0.0, delta=None, n=320):
        if not 0 <= share <= 1 or not 0 <= extra <= 12:
            raise ValueError("Invalid command")
        if delta is None:
            delta = self.steer(shift * share)[0]
        goal = self.old * Rot.from_rotvec(shift)
        T = self.remaining + extra
        tr = self.trajectory(n, delta, extra)
        arc = Arc(self.c, self.keys, n, trajectory=tr)
        moment = arc.correction(self.handover.inv() * goal) if share < 1.0 else np.array(ZERO)
        m = arc.measures(moment)
        stats = dict(
            extra_s=extra,
            tail_s=T,
            total_s=T + self.state.time,
            share=share,
            motor_Nm=m["torque"] / T**2,
            rate_deg_s=np.rad2deg(m["rate"] / T),
            nozzle_N=m["force"] / T**2,
            peak_power_W=m["peak_power"] / T**3,
            work_J=m["work"] / T**2 + self.prefix.stats["positive_work_J"],
            fuel_kg=m["fuel"] / T,
            reserve=np.min(np.minimum(tr[0, -1] - LO, HI - tr[0, -1]) / WIDTHS),
        )
        cap = self.task.options
        violations = [
            stats["motor_Nm"] / cap.cap,
            stats["rate_deg_s"] / cap.rate,
            stats["nozzle_N"] / cap.pod_limit,
        ]
        stats["demand_fraction"] = max(violations)
        if cap.power_limit:
            stats["demand_fraction"] = max(
                stats["demand_fraction"], stats["peak_power_W"] / cap.power_limit
            )
        stats["valid"] = bool(stats["demand_fraction"] <= 0.998 and stats["reserve"] >= 0.1 - 1e-8)
        return dict(
            stats=stats,
            goal=list(quaternion(goal)),
            delta=delta.tolist(),
            moment=np.asarray(moment).tolist(),
        )

    def choices(
        self,
        shift,
        shares=(1.0, 0.75, 0.5, 0.25, 0.0),
        delays=(0.0, 0.10, 0.25, 0.50, 1.0, 2.0, 4.0, 8.0),
    ):
        good = []
        misses = []
        for share in shares:
            try:
                delta, its = self.steer(share * shift)
            except ValueError:
                misses.append(dict(share=share, reason="kinematics"))
                continue
            for extra in delays:
                rec = self.proposal(shift, share, extra, delta, n=160)
                if not rec["stats"]["valid"]:
                    misses.append(
                        dict(
                            share=share,
                            reason="hardware",
                            **{
                                k: rec["stats"][k]
                                for k in ("extra_s", "motor_Nm", "rate_deg_s", "nozzle_N")
                            },
                        )
                    )
                    continue
                high = self.proposal(shift, share, extra, delta, n=800)
                if not high["stats"]["valid"]:
                    continue
                q = self.trajectory(800, delta, extra)[0]
                z = np.tile(self.m.qpos0, (len(q), 1))
                z[:, 7:] = q
                gap = clearance(self.m, z, 1)
                if gap < 0.018:
                    misses.append(dict(share=share, reason="shell"))
                    break
                high["stats"].update(iterations=its, clearance_m=gap)
                good.append(high)
                break
        return good, misses

    def verify(self, rec):
        s = rec["stats"]
        m = self.m
        d = mj.MjData(m)
        mj.mj_copyData(d, m, self.state)
        old = d.time
        T = s["tail_s"]
        if not np.isclose(T, self.remaining + s["extra_s"], atol=1e-9, rtol=0) or not np.isclose(
            old + T, s["total_s"], atol=1e-8, rtol=0
        ):
            raise ValueError("Inconsistent switch clock")
        n = max(self.n, 20 * int(np.ceil(T * self.n / self.p.duration / 20)))
        m.opt.timestep = T / n
        p = replace(self.p, duration=T, goal=tuple(rec["goal"]), moment=tuple(rec["moment"]))
        ctrl = FlightController(m, p, n)
        ctrl.path = self.trajectory(2 * n, np.array(rec["delta"]), s["extra_s"])
        ctrl.path[1] /= T
        ctrl.path[2] /= T**2
        join = [
            np.max(abs(u - v))
            for u, v in zip(ctrl.path[:, 0], [d.qpos[7:], d.qvel[6:], self.accel], strict=True)
        ]
        if max(join) > 1.0e-5:
            raise AssertionError(f"Switch jump {join}")
        v = simulate(m, p, controller=ctrl, state=d)
        v.validate(closed=False, stationary=True)
        if ctrl.jets.peak_force > ctrl.jets.limit * 1.00001:
            raise AssertionError("RCS saturation")
        if abs(d.time - old - T) > 1.0e-7:
            raise AssertionError("Clock changed at the switch")
        if not (
            np.array_equal(v.data["qpos"][0], self.prefix.data["qpos"][-1])
            and np.array_equal(v.data["qvel"][0], self.prefix.data["qvel"][-1])
        ):
            raise AssertionError("Integration state changed when switching commands")
        d.ctrl.fill(0.0)
        d.qfrc_applied.fill(0.0)
        hold, h = cutoff(m, d, rotation(p.goal))
        b = self.prefix.stats
        a = v.stats
        positive = a["positive_work_J"] + b["positive_work_J"]
        fuel = a["propellant_kg"]
        reserve = np.min(np.minimum(v.data["qpos"][-1, 7:] - LO, HI - v.data["qpos"][-1, 7:]) / WIDTHS)
        if reserve < 0.1 - 1e-7:
            raise AssertionError("Insufficient final joint margin")
        if s["share"] == 1.0 and (fuel > 0 or any(rec["moment"])):
            raise AssertionError("A propellant-free command requested a jet")
        stats = dict(
            switch_s=old,
            nominal_s=self.p.duration,
            switch_fraction=self.fraction,
            total_s=old + T,
            extra_s=s["extra_s"],
            share=s["share"],
            propellant_kg=fuel,
            work_J=positive,
            loss=Weights().loss(fuel, positive, s["total_s"]),
            peak_power_W=max(a["stage_peak_power_W"], b["stage_peak_power_W"]),
            peak_torque_Nm=max(a["requested_torque_Nm"], b["requested_torque_Nm"]),
            peak_rate_deg_s=max(a["peak_rate_deg_s"], b["peak_rate_deg_s"]),
            peak_force_N=ctrl.jets.peak_force,
            clearance_m=min(a["min_clearance_m"], b["min_clearance_m"]),
            switch_spin_deg_s=np.rad2deg(np.linalg.norm(self.state.qvel[3:6])),
            switch_joint_deg_s=np.rad2deg(abs(self.state.qvel[6:]).max()),
            position_jump_rad=join[0],
            rate_jump_rad_s=join[1],
            accel_jump_rad_s2=join[2],
            changed_axes=int(
                np.sum(np.max(abs(np.reshape(rec["delta"], (-1, D))), axis=0) > np.deg2rad(0.1))
            ),
            max_endpoint_edit_deg=np.rad2deg(max(abs(np.reshape(rec["delta"], (-1, D))[-1]))),
            reserve=reserve,
            H_error_Nms=max(a["H_error_Nms"], b["H_error_Nms"]),
            P_error_Ns=max(a["P_error_Ns"], b["P_error_Ns"]),
            **h,
        )
        return stats, [self.prefix, v], hold


def clearance_bound(w, delta, near):
    """A speed bound in the old remaining phase, invariant to monotone re-timing."""
    from .origin_verify import shell_speed

    if not np.isfinite(near) or near <= 0:
        raise ValueError("Expected a positive finite clearance")
    n = 800
    _, v = w.trajectory(n, np.asarray(delta))[:2]
    # q'' is bounded by the old spline control polygon and the quintic edit.
    k = w.keys - w.p.q0
    old = (
        np.max(abs(shape_spline(len(k)).derivative(2).c @ k), axis=0)
        * ((w.remaining + getattr(w, "extra", 0.0)) / w.p.duration) ** 2
    )
    acc = old + 10.0 / np.sqrt(3.0) * abs(np.asarray(delta))
    velocity = np.max(abs(v), axis=0) + acc / (2 * n)
    speed = shell_speed(w.m, velocity)
    n = max(n, int(np.ceil(1.55 * speed / near)))
    for _ in range(5):
        q = w.trajectory(n, np.asarray(delta))[0]
        z = np.tile(w.m.qpos0, (n + 1, 1))
        z[:, 7:] = q
        g = clearance(w.m, z, 1)
        joint = np.min(np.minimum(q - LO, HI - q) - velocity / (2 * n))
        if g > speed / n and joint > 0.0:
            return g - speed / n
        n *= 2
    raise ValueError("Intersample bound too close to contact or a joint stop")


def archive(name, window, shift, rec, s, runs, hold, folder):
    folder.mkdir(parents=True, exist_ok=True)
    data = dict(hold=hold)
    for i, v in enumerate(runs):
        a = v.data
        ix = np.unique(np.rint(np.linspace(0, len(a["t"]) - 1, min(301, len(a["t"])))).astype(int))
        for k in (
            "t",
            "qpos",
            "qvel",
            "com",
            "com_vel",
            "integral",
            "jet_force",
            "jet_position",
            "tau",
            "power",
            "H",
        ):
            data[f"{i}_{k}"] = a[k][ix]
    np.savez_compressed(folder / (name + ".npz"), **data)
    write_json(
        folder / (name + ".json"),
        dict(
            source=SOURCE,
            old_goal=list(quaternion(window.old)),
            body_offset_deg=np.rad2deg(shift).tolist(),
            proposal=rec,
            stats=s,
        ),
    )


def solve_at(window, shift, *, shares=(1.0, 0.95, 0.85, 0.75, 0.5, 0.25, 0.0), delays=None, refine=6):
    if delays is None:
        delays = (0.0, 0.06, 0.125, 0.25, 0.4, 0.65, 1.0, 1.5, 2.0, 3.0, 4.0, 6.0, 8.0)
    found, rejected = window.choices(shift, shares, delays)
    result = []
    for rec in found:
        s = rec["stats"]
        if s["extra_s"] > 0.0 and refine:
            left = delays[list(delays).index(s["extra_s"]) - 1]
            right = s["extra_s"]
            for _ in range(refine):
                extra = (left + right) / 2
                attempt = window.proposal(shift, s["share"], extra, np.array(rec["delta"]), n=240)
                if attempt["stats"]["valid"]:
                    right = extra
                else:
                    left = extra
            proposal = window.proposal(shift, s["share"], right, np.array(rec["delta"]), n=800)
            if proposal["stats"]["valid"]:
                proposal["stats"].update(iterations=s["iterations"], clearance_m=s["clearance_m"])
                rec = proposal
        result.append(rec)
    return result, rejected


@lru_cache(maxsize=2)
def window_at(fraction, nominal):
    return Window(fraction, nominal)


def evaluate(job):
    fraction, nominal, tag, axis, deg, folder, publish = job
    w = window_at(fraction, nominal)
    shift = target_vector(axis, deg)
    plans, rejected = solve_at(w, shift, shares=(1.0, 0.95, 0.75, 0.5, 0.0), refine=6 if publish else 3)
    ident = f"{tag}_{deg:g}_{round(fraction * 100):02d}"
    results = []
    for rec in plans:
        name = ident + "_" + str(round(rec["stats"]["share"] * 100))
        try:
            s, runs, hold = w.verify(rec)
            if publish:
                bound = clearance_bound(w, rec["delta"], s["clearance_m"])
                test = Window(fraction, nominal, 4000).verify(rec)[0]
                if test["hold_error_deg"] > 0.001 or abs(test["work_J"] - s["work_J"]) > 50.0:
                    raise AssertionError("Time-step dependence")
                s.update(tail_bound_m=bound, step_refinement_deg=test["hold_error_deg"])
                archive(name, w, shift, rec, s, runs, hold, folder)
        except (ValueError, AssertionError) as e:
            rejected.append(dict(share=rec["stats"]["share"], reason="verification", error=str(e)))
            continue
        results.append(dict(name=name, axis=tag, offset_deg=deg, **s))
    report = dict(
        id=ident,
        fraction=fraction,
        nominal_s=nominal,
        axis=tag,
        unit_axis=(shift / np.linalg.norm(shift)).tolist(),
        angle_deg=deg,
        successes=[r["name"] for r in results],
        rejected=rejected,
    )
    return results, report


def study(folder=OUT, workers=8):
    folder.mkdir(exist_ok=True, parents=True)
    jobs = [
        (
            t,
            3.2,
            tag,
            axis,
            a,
            folder,
            tag == "diag" and a in (3, 6) and t in (0.15, 0.35, 0.55, 0.75, 0.90),
        )
        for t in (0.15, 0.35, 0.55, 0.75, 0.90)
        for tag, axis in AXES.items()
        for a in (1, 3, 6, 12)
    ]
    with ProcessPoolExecutor(max_workers=workers) as pool:
        rows = []
        ledger = []
        for plans, info in pool.map(evaluate, jobs):
            rows.extend(plans)
            ledger.append(info)
            if len(ledger) % 24 == 0:
                print(f"{len(ledger)} targets, {len(rows)} accepted commands", flush=True)
    for row in rows:
        row.setdefault("tail_bound_m", None)
        row.setdefault("step_refinement_deg", None)
    save_csv(folder / "summary.csv", rows)
    write_json(folder / "attempts.json", ledger)
    write_json(
        folder / "index.json", dict(cases=[x["name"] for x in rows if x["tail_bound_m"] is not None])
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", type=Path)
    p.add_argument("--workers", type=int, default=8)
    p.add_argument("--switch", type=float, default=0.35)
    p.add_argument("--nominal", type=float, default=3.2)
    p.add_argument("--axis", type=float, nargs=3, default=AXES["diag"])
    p.add_argument("--angle", type=float, default=3.0)
    p.add_argument("--weights", type=float, nargs=3, default=(1.0, 1.0, 1.0))
    p.add_argument("--study", action="store_true")
    p.add_argument("--mode", choices=["ambac", "hybrid", "jets", "auto"], default="auto")
    p.add_argument("--no-html", action="store_true")
    args = p.parse_args()
    if args.study:
        return study(args.out or OUT, args.workers)
    folder = args.out or DEST.parent / "custom" / "retarget"
    from .switch_plan import solve

    folder.mkdir(parents=True, exist_ok=True)
    try:
        choices = solve(vars(args), folder=folder)
    except ValueError as exc:
        p.error(str(exc))
    rows = [dict(name=k, **v.stats) for k, v in choices]
    if not args.no_html:
        from scripts.origin_report import custom

        custom(folder / "index.html", {k: v.viewer() for k, v in choices}, mode="switch")
    for s in rows:
        print(
            f"{s['name']:12s} {s['total_s']:7.3f} s  {s['propellant_kg']:.4f} kg  {s['work_J'] / 1.0e3:7.2f} kJ  J={s['loss']:.5f}"
        )
    print(folder)


if __name__ == "__main__":
    main()
