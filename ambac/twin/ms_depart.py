"""Fit the 60 m / 24 m/s gate and 3-D turn to the supplied nozzle layouts.

A directed fan supplies a feed-forward pointing schedule, never direct
forces. Horizon optimization and RK4 valve feedback both use physical sites.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import partial

import numpy as np
from scipy.interpolate import interp1d
from scipy.ndimage import gaussian_filter1d

from .build import write
from .clearance import audit, frames
from .common import D2R, unit
from .condition import assemble
from .design_data import ORDER
from .envelope import Envelope
from .layout_exit import ENTRY, TIME
from .ms_model import CANT_DEG, FOLDER
from .profile_exit import optimize
from .retreat import DT, RESERVE, Exit, ray
from .retreat_study import measure
from .slew import step
from .state_study import write_rows
from .vector import Fan, Limits

OUT = FOLDER / "departures"
# A single symmetric posture for both human designs. The extra cases hold
# the initial posture for a direct comparison. All share the same gate.
STANCE = D2R * np.array([-24, 23, 0, 32] * 2 + [11, 12, 0, 24, -3, 28] * 2)
CASES = (
    *ORDER,
    "rx78_held",
    "zaku_held",
    "ball_slow",
    "ball_no_steer",
    "ball_straight",
    "zaku_negative",
)


def trim(c, q):
    r = c.plant.rig(rcs_scale=0.0)
    if c.plant.name == "oggo":
        # Two nearly symmetric outlets need the line through the shifted
        # COM, almost never an exact multiple of a grid interval.
        x = r.at(q)
        left, right = x.r[r.main]
        fraction = (x.c[1] - right[1]) / (left[1] - right[1])
        pivot = fraction * left + (1 - fraction) * right
        axis = unit(x.c - pivot)
        tilt = float(np.arctan2(axis[2], -axis[0]) / D2R % 360.0)
        ids = np.flatnonzero(r.main)
        axes = np.tile(axis, (len(ids), 1))
        levels = np.zeros(r.ng)
        levels[ids] = (
            np.array([fraction, 1.0 - fraction]) * r.caps[ids].min() / max(fraction, 1.0 - fraction)
        )
        return tilt, levels.sum() / r.mass, ids, axes, levels
    e = Envelope(r, q, limits=Limits(14.8, 9.8))
    rows = []
    for angle in np.arange(76.0, 138.0, 0.5):
        try:
            f, z = e.ray(ray(angle))
        except ArithmeticError:
            continue
        if f < 1.0:
            continue
        levels = e.command(z)
        rows.append((f, angle, e.ids.copy(), r.steering_axes.copy(), levels))
    if not rows:
        raise ValueError("No steady trim on this pitch grid")
    f, angle, ids, axes, levels = max(rows, key=lambda x: x[0])
    return angle, f * 1000 / r.mass, ids, axes, levels


class GuidedExit(Exit):
    """Aim the three RB-79 bells together during bank using body torque
    demand. A smoothed schedule returns to the exact trim at both ends.
    """

    def steer(self, r, blur=0.4, extra=1.35, power=0.1):
        t = np.linspace(self.times[2], self.times[3], 1 + round(self.stages[2].seconds / DT))
        _, w, a, Q, dq, ddq = self.basis(t)
        r.steering_axes = None
        x = r.at(Q[0])
        ids = self.ids
        if not np.allclose(Q, Q[0]) or not np.all(r.main[ids]):
            raise ValueError("Expected fixed posture, main valves")
        R = r.d.xmat[r.bodies[ids]].reshape(-1, 3, 3)
        fan = Fan(r, ids, frames(self.nominal), np.full(len(ids), 14.8 * D2R), facets=16)
        n = np.vstack([x.n, np.einsum("nij,nj->ni", np.repeat(R, fan.facets, axis=0), fan.rays)])
        M = np.cross(x.r[fan.label] - x.c, n)
        A = np.vstack([M.T, fan.aux, fan.selector])
        cost = -(n @ ray(self.stages[0].pitch)) + fan.aux * (1.0 + power)
        force = []
        for i in range(len(t)):
            y = r.at(Q[i], dq[i], ddq[i], w[i], a[i])
            moment = y.w[3:] * 0.001
            lo = np.r_[moment, np.full(len(ids) + 1, -np.inf)]
            hi = np.r_[moment, r.bank * 0.001 * RESERVE, r.cap[ids] * RESERVE]
            u = r.lp.solve(cost, A, lo, hi, fan.cap * RESERVE)
            f = (u[r.ng :, None] * fan.rays).reshape(len(ids), fan.facets, 3).sum(1) + u[
                ids, None
            ] * self.nominal
            force.append(f)
        v = gaussian_filter1d(np.array(force), blur / DT, axis=0, mode="nearest")
        taper = step(np.clip(np.minimum(t - self.times[2], self.times[3] - t) / extra, 0, 1))[0]
        aims = unit(v + 0.001 * self.target)
        control = unit(self.target + (aims - self.target) * taper[:, None, None])
        # Maximum angular rate of normalized linear interpolation.
        h = np.max(np.linalg.norm(np.diff(control, axis=0), axis=2)) * 0.5
        velocity = 2 * h / np.sqrt(1.0 - h * h) / DT / D2R
        if velocity > Limits().main_deg_s:
            raise ArithmeticError("Too fast for the gimbal")
        self.generator = interp1d(t, control, axis=0, bounds_error=False, fill_value=self.target)

    def directions(self, t):
        return np.where(
            (np.atleast_1d(t) >= self.times[2])[:, None, None],
            unit(self.generator(t)),
            super().directions(t),
        )


def prepare(case):
    key = case.split("_")[0]
    profile = key + ("_ms_cant" if key in CANT_DEG else "_ms")
    c = assemble(profile, physical=True)
    p = c.plant
    q = c.q.copy()
    if key in CANT_DEG and not case.endswith("_held"):
        q = STANCE
    if key == "ball" and case != "ball_straight":
        q = D2R * np.array([0.0, 70.0, 0.0] * 2)
    angle, accel, ids, axes, levels = trim(c, q)
    r = c.vehicle("native")
    idx = np.flatnonzero(~r.aux)
    goal = np.array([v.axis for v in p.ports], float)
    goal[ids] = axes
    slow = case == "ball_slow"
    direction = 1.0 if key in ("zaku", "ball") and not slow and case != "zaku_negative" else -1.0
    cls = GuidedExit if case in ("ball", "ball_straight") else Exit
    plan = cls(
        30.0,
        15.0,
        16.0 if slow else 12.0,
        40.0 if slow else 51.0,
        direction=direction,
        lean=10.0,
        open_s=TIME - 10.0,
        tilt=angle,
        stance=q,
        nozzles=(idx, goal[idx], accel, levels),
        vehicle=r,
        fold=(),
    )
    t = np.linspace(0, plan.T, 660)
    pts = plan.basis(t)[3]
    p.clearance(pts)

    def blocked():
        jets = dict(zip(idx, plan.directions(t).transpose(1, 0, 2), strict=True))
        report = audit(key, pts, True, steering=jets, prototype=p)
        off = sorted({s.split("/")[0] for s in report["plume"]})
        if set(np.array(r.names)[idx]) & set(off) or report["body"]:
            raise ValueError(f"Body or major nozzle obstruction: {report}")
        return off

    if isinstance(plan, GuidedExit):
        # Obtain a conservative RCS mask on the stance curve before fitting
        # main gimbals. Their pointing cannot change any RCS shadow.
        plan.generator = lambda t: np.broadcast_to(plan.target, (len(t), *plan.target.shape))
    off = blocked()
    r = c.vehicle("native", blocked=off)
    r.steering = plan
    if isinstance(plan, GuidedExit):
        plan.steer(r)
        if off != blocked():
            raise ArithmeticError("Unexpected shadow change")
    return plan, r, p


def certify(case, eq, rhs, ub, h, lo, hi, extent):
    """An independent alternative to accepting an LP timeout as evidence.

    Stack equalities, inequalities and all finite bounds, form a numerical
    separating multiplier. For any feasible x, -|A' z|.extent <= z'Ax <= z'b.
    A strict reverse gap excludes the whole specified command schedule.
    The certificate is for this discrete optimization problem only.
    """
    import clarabel as cb
    import scipy.sparse as sp

    n = eq.shape[1]
    L, U = np.isfinite(lo), np.isfinite(hi)
    I = sp.eye(n, format="csr")
    A = sp.vstack([eq, ub, -I[L], I[U]], format="csc")
    b = np.r_[rhs, h, -lo[L], hi[U]]
    cones = [cb.ZeroConeT(len(rhs)), cb.NonnegativeConeT(len(b) - len(rhs))]
    opt = cb.DefaultSettings()
    opt.verbose = False
    opt.max_threads = 1
    opt.max_iter = 200
    opt.tol_feas = 1.0e-9
    s = cb.DefaultSolver(sp.csc_matrix((n, n)), np.zeros(n), A, b, cones, opt).solve()
    if str(s.status) not in ("PrimalInfeasible", "AlmostPrimalInfeasible"):
        return
    z = np.array(s.z)
    z[len(rhs) :] = np.maximum(0.0, z[len(rhs) :])
    lower = -float(abs(A.T @ z) @ extent)
    upper = float(b @ z)
    if not np.isfinite([lower, upper]).all() or lower - upper <= 1.0e-4:
        return
    folder = OUT / "certificates"
    folder.mkdir(exist_ok=True, parents=True)
    write(
        folder / (case + ".json"),
        dict(
            case=case,
            rows=A.shape[0],
            columns=n,
            equalities=len(rhs),
            lower=lower,
            upper=upper,
            separation=lower - upper,
            residual=float(np.max(abs(A.T @ z))),
            min_nonnegative=float(z[len(rhs) :].min()),
        ),
    )
    np.savez_compressed(
        folder / (case + ".npz"),
        z=z,
        b=b,
        extent=extent,
        eq=len(rhs),
        data=A.data,
        indices=A.indices,
        indptr=A.indptr,
        shape=A.shape,
    )
    raise ValueError(f"Discrete plan infeasible: verified multiplier gap {lower - upper:.6g}")


def one(case):
    stage = "prepare"
    try:
        plan, r, p = prepare(case)
        stage = "horizon"
        optimize(plan, r, infeasibility_check=partial(certify, case))
        stage = "verify"
        records = []
        for res in [1, 2]:
            m = measure(plan, r, case, res, output=OUT, prototype=p)
            gate = m["stages"][1]
            dp, dv = np.linalg.norm(np.array([gate["position_m"], gate["velocity_m_s"]]) - ENTRY, axis=1)
            if not m["passed"] or dp > 1e-4 or dv > 1e-5 or abs(gate["t_s"] - TIME) > 1e-8:
                raise ArithmeticError(f"Failed {case} at resolution {res}: {m['geometry']}, {dp}, {dv}")
            m.update(gate_position_error_m=dp, gate_speed_error_m_s=dv)
            records.append(m)
        m, f = records
        plan_data = dict(
            vehicle=p.profile,
            port_names=r.names,
            q_end_deg=(plan.stages[-1].stance / D2R).tolist(),
            blocked=r.blocked,
            prepared_main_deg=p.cant,
            trim_m_s2=plan.boost,
            sustained_N=plan.sustained.tolist(),
            steering=type(plan).__name__,
        )
        write(OUT / f"{case}.json", dict(plan=plan_data, primary=m, refined=f))
        course = m["exit_course"]
        return dict(
            case=case,
            profile=p.profile,
            passed=True,
            reason="",
            gate_s=m["stages"][1]["t_s"],
            gate_position_error_m=m["gate_position_error_m"],
            gate_speed_error_m_s=m["gate_speed_error_m_s"],
            total_s=m["total_s"],
            peak_m_s=m["speed_m_s"],
            exit_m_s=course["final_speed_m_s"],
            radius_m=course["min_radius_m"],
            speed_at_radius_m_s=course["radius_speed_m_s"],
            lateral_at_radius_m_s2=course["radius_normal_m_s2"],
            radius_time_s=course["radius_time_s"],
            lateral_m_s2=course["normal_accel_m_s2"],  # peak across the turn
            lateral_peak_time_s=course["normal_peak_time_s"],
            trim_m_s2=plan.boost,
            fuel_kg=m["fuel_kg"],
            work_kJ=m["work_kJ"],
            main_mean_kN=m["stages"][-1]["mean_main_kN"],
            sole_mean_kN=m["stages"][-1]["mean_sole_kN"],
            torque_frac=m["torque_frac"],
            speed_frac=m["speed_frac"],
            margin=m["reserve"],
            half_fuel_kg=f["fuel_kg"],
            half_exit_m_s=f["exit_course"]["final_speed_m_s"],
            half_radius_m=f["exit_course"]["min_radius_m"],
            half_gate_position_error_m=f["gate_position_error_m"],
            half_gate_speed_error_m_s=f["gate_speed_error_m_s"],
        )
    except (ArithmeticError, ValueError) as exc:
        return dict(case=case, passed=False, reason=stage + ": " + str(exc)[:252])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=4)
    a = p.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(a.workers) as pool:
        rows = list(pool.map(one, CASES))
    write_rows("summary", rows, OUT)
    for row in rows:
        print(row["case"], row["passed"], row["reason"][:130])
    if not all(row["passed"] for row in rows if row["case"] in ORDER):
        raise ArithmeticError("A primary departure failed")


if __name__ == "__main__":
    main()
