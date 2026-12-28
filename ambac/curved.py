"""Trajectory correction with interior shape controls for difficult late requests.

The original movement continues on its old clock. A quintic spline with
several independent shape controls starts with zero position, velocity and
acceleration, and ends at rest. The optimizer can move the elbow or knee
out of the way and back again even if its final change is small.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor

import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

from .constrained import Separation
from .continuation import HI, LO, WIDTHS, D, shape_basis, shape_spline
from .experiment import save_csv
from .origin_study import write_json
from .origin_verify import shell_speed
from .overlap import Overlay
from .retarget import AXES, OUT, target_vector, window_at
from .simulate import clearance
from .spatial import ZERO, Arc
from .steering import differential, right_jacobian


class Curve(Overlay):
    def __init__(self, w, extra, knots=4, reserve=0.102):
        self.__dict__.update(w.__dict__)
        self.extra = extra
        self.T = w.remaining + extra
        self.knots = knots
        if not 3 <= knots <= 10 or not 0.0 <= extra <= 20.0:
            raise ValueError("Invalid curve parameters")
        # Endpoint limits leave at least 10 percent room. Interior constraints
        # are checked on the composed motion, not on each summand in isolation.
        low = np.tile(-WIDTHS, (knots, 1))
        high = -low
        low[-1] = LO + reserve * WIDTHS - w.keys[-1]
        high[-1] = HI - reserve * WIDTHS - w.keys[-1]
        self.boxes = list(zip(low.ravel(), high.ravel(), strict=True))

    def matrix(self, n, extra=0.0):
        base, _ = super().matrix(n, extra)
        return base, shape_basis(n, False, self.knots)

    def trajectory(self, n, delta, extra=0.0):
        a, B = self.matrix(n, extra)
        return a + B @ np.reshape(delta, (-1, D))

    def problem(self, target, n, margin, control_weight=0.00012):
        base, B = self.matrix(n)
        b, L = self.matrix(max(116, n))
        obstacles = Separation(self.m, basis=L[0], offset=b[0], margin=margin, terminal=0.125)
        last = None
        scale = np.tile([1.0, 1.0, 0.8, 0.87], 4)
        penalty = (B[1].T @ B[1] + 0.006 * (B[2].T @ B[2])) / (n * self.T)

        def cost(x):
            k = x.reshape(self.knots, D)
            g = (penalty @ k) * scale
            return 0.5 * np.sum(g * k), g.ravel()

        def grad(x):
            nonlocal last
            if last is not None and np.array_equal(last[0], x):
                return last[1:]
            q, v = (base + B @ x.reshape(-1, D))[:2]
            R, J = differential(self.c, q, v, B)
            error = (target.inv() * R).as_rotvec()
            last = x.copy(), error, np.linalg.solve(right_jacobian(error), J)
            return last[1:]

        def soft(x):
            e, J = grad(x)
            f, g = cost(x)
            return 0.5 * (e @ e) + control_weight * f, e @ J + control_weight * g

        # Take the worst sample per hinge and sign, with an exact row of the
        # collocation Jacobian. Refresh witnesses whenever the control changes.
        def joint(x):
            q, v = (b + L @ x.reshape(-1, D))[:2]
            rate = 0.99 * np.deg2rad(self.task.options.rate)
            a = np.stack([q - LO - 0.001, HI - q - 0.001, rate - v / self.T, rate + v / self.T])
            i = np.argmin(a, axis=1)
            d = np.stack([L[0, i[0]], -L[0, i[1]], -L[1, i[2]] / self.T, L[1, i[3]] / self.T])
            return a.min(1).ravel(), (d[:, :, :, None] * np.eye(D)[None, :, None, :]).reshape(4 * D, -1)

        eq = dict(type="eq", fun=lambda x: grad(x)[0], jac=lambda x: grad(x)[1])
        con = [
            dict(
                type="ineq",
                fun=lambda x: obstacles.update(x.reshape(-1, D))[0],
                jac=lambda x: obstacles.update(x.reshape(-1, D))[1],
            ),
            dict(type="ineq", fun=lambda x: joint(x)[0], jac=lambda x: joint(x)[1]),
        ]
        return soft, cost, con, eq

    def torque_rows(self, x, n=64):
        """Linearize peak torques at each node around the current movement.

        q(t), qdot(t), qddot(t) depend separately on each control. Re-evaluate
        inverse dynamics with the same infinitesimal coordinate change on all
        nodes at once, then multiply by the corresponding spline derivatives.
        """
        base, B = self.matrix(n)
        trajectory = base + B @ x.reshape(-1, D)

        def required(path):
            return Arc(self.c, self.keys, n, trajectory=path).effort(ZERO)[0] / (
                self.T**2 * self.task.options.cap
            )

        val = required(trajectory)
        J = np.zeros((n + 1, D, self.knots, D))
        eps = 2e-6
        for f in range(3):
            for j in range(D):
                new = trajectory.copy()
                new[f, :, j] += eps
                J[:, :, :, j] += ((required(new) - val) / eps)[:, :, None] * B[f, :, None, :]
        J = J.reshape(-1, x.size)
        d = val.ravel()
        u = J @ x
        return np.vstack([J, -J]), np.r_[0.982 - d + u, 0.982 + d - u]

    def evaluate(self, shift, start=None, iterations=65):
        target = self.handover.inv() * self.old * Rotation.from_rotvec(shift)
        opt = dict(bounds=self.boxes, jac=True, method="SLSQP")
        soft, cost, ineq, eq = self.problem(target, 36, 0.056)
        x = np.zeros(self.knots * D) if start is None else start.ravel().copy()
        result = minimize(soft, x, constraints=ineq, options=dict(maxiter=iterations, ftol=2e-10), **opt)
        x = result.x
        if np.linalg.norm(eq["fun"](x)) > 0.095:
            raise ValueError("Insufficient geometric authority at this time")
        # Use the same constraints during equality shooting.
        result = minimize(
            lambda y: tuple(0.02 * v for v in cost(y)),
            x,
            constraints=ineq + [eq],
            options=dict(maxiter=32, ftol=1e-8),
            **opt,
        )
        x = result.x
        if np.linalg.norm(eq["fun"](x)) > 0.02:
            raise ValueError("Could not align attitude")
        _, _, ineq, eq = self.problem(target, 120, 0.045)
        for _ in range(5):
            nominal = x.copy()

            def objective(y, ref=nominal):
                z = y - ref
                return 0.5 * z @ z, z

            cap = self.proposal(shift, 1.0, self.extra, x, n=320)["stats"]["demand_fraction"]
            cons = ineq + [eq]
            if cap > 0.995:
                jac, limit = self.torque_rows(x)
                rows = (limit - jac @ x) < 0.40
                A, b = jac[rows], limit[rows]
                cons.append(dict(type="ineq", fun=lambda y, A=A, b=b: b - A @ y, jac=lambda y, A=A: -A))
            result = minimize(
                objective, x, constraints=cons, options=dict(maxiter=24, ftol=1.0e-11), **opt
            )
            x = result.x
            if np.linalg.norm(eq["fun"](x)) < 1.0e-6 and min(i["fun"](x).min() for i in ineq) > -0.0001:
                if self.proposal(shift, 1.0, self.extra, x, n=320)["stats"]["valid"]:
                    break
        for _ in range(5):
            error = (target.inv() * self.geometric(1280, x)).as_rotvec()
            if np.linalg.norm(error) < 1.0e-10:
                break
            x += np.linalg.lstsq(eq["jac"](x), -error, rcond=None)[0]
        if np.linalg.norm(error) > 1.0e-7:
            raise ValueError("Dense terminal correction failed")
        a = self.proposal(shift, 1.0, self.extra, x, n=1080)
        if not a["stats"]["valid"]:
            raise ValueError(
                f"Hardware ratio {a['stats']['demand_fraction']:.4f} reserve {a['stats']['reserve']:.6f}"
            )
        q = self.trajectory(1200, x)[0]
        z = np.tile(self.m.qpos0, (len(q), 1))
        z[:, 7:] = q
        gap = clearance(self.m, z, 1)
        if gap < 0.018 or np.min(np.minimum(q - LO, HI - q)) < 0.0:
            raise ValueError("Nonlinear joint or envelope violation")
        a["stats"].update(clearance_m=gap)
        a["knots"] = self.knots
        return a

    def bound(self, delta, near):
        if not np.isfinite(near) or near <= 0:
            raise ValueError("Expected a positive finite clearance")
        spline = shape_spline(self.knots)
        beta = spline.derivative(2).c @ np.reshape(delta, (-1, D))
        old = shape_spline(len(self.keys)).derivative(2).c @ (self.keys - self.p.q0)
        acc = np.max(abs(old), axis=0) * (self.T / self.p.duration) ** 2 + np.max(abs(beta), axis=0)
        n = 800
        speed = np.max(abs(self.trajectory(n, delta)[1]), axis=0) + acc / (2.0 * n)
        v = shell_speed(self.m, speed)
        n = max(1000, int(np.ceil(1.65 * v / near)))
        for _ in range(5):
            q = self.trajectory(n, delta)[0]
            z = np.tile(self.m.qpos0, (n + 1, 1))
            z[:, 7:] = q
            gap = clearance(self.m, z, 1)
            if gap > v / n and np.min(np.minimum(q - LO, HI - q) - speed / (2 * n)) > 0.0:
                return gap - v / n
            n *= 2
        raise AssertionError("Clearance bound not resolved")


def trial(job):
    tag, angle, t, T, knots, reserve = job
    w = window_at(t, 3.2)
    shift = target_vector(AXES[tag], angle)
    c = Curve(w, round(T - w.remaining, 7), knots, reserve=reserve)
    try:
        p = c.evaluate(shift)
        s, r, h = c.verify(p)
        name = (
            f"curve_{tag}_{angle}_{round(t * 100):02d}_{knots}_{round(T * 100)}_{round(1000 * reserve)}"
        )
        s.update(
            name=name,
            request=f"{tag}_{angle}_{round(t * 100):02d}",
            axis=tag,
            offset_deg=angle,
            knots=knots,
        )
        write_json(OUT / "paths" / (name + ".json"), dict(stats=s, plan=p))
        msg = f"{s['total_s']:.2f}s {s['work_J'] / 1000.0:.1f}kJ"
    except (ValueError, AssertionError) as e:
        msg = str(e)
        s = None
    if s is not None:
        print(job, msg, flush=True)
    return s


def requests():
    return [
        (tag, a, t)
        for tag, a in [("x", 12), ("diag", 12), ("x", 6)]
        for t in (0.15, 0.35, 0.55, 0.75, 0.9)
    ] + [("diag", 6, 0.9)]


def jobs():
    for tag, a, t in requests():
        remaining = 3.2 * (1.0 - t)
        times = (
            [1.2, 1.56, 1.9, 2.3, 2.76, 3.1, 3.5, 4.1]
            if a == 6
            else [1.9, 2.3, 2.6, 2.92, 3.2, 3.5, 3.9, 4.6, 5.4, 6.1]
        )
        settings = [(max(remaining, T), 4 if i % 3 != 1 else 5, 0.102) for i, T in enumerate(times)]
        settings += [(T, 4, 0.10) for T in (2.3, 3.5) if T >= remaining]
        settings += [(max(T, remaining), 6, 0.102) for T in (2.3, 3.5, 4.6)]
        settings += [(remaining, 4, 0.102), (remaining + 0.50, 5, 0.11)]
        for T, k, reserve in sorted(set(settings)):
            yield tag, a, t, T, k, reserve


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=8)
    a = p.parse_args()
    with ProcessPoolExecutor(max_workers=a.workers) as pool:
        results = [r for r in pool.map(trial, jobs()) if r is not None]
    save_csv(OUT / "curves.csv", results)
    print("Covered", len(set(x["request"] for x in results)), len(requests()))


if __name__ == "__main__":
    main()
