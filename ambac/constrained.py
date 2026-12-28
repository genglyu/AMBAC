"""Coupled shape, RCS momentum and timing optimization with moving payloads.

Optimize a coarse collocation grid, then re-shoot the exact quaternion, re-time
for continuous limits, and verify by forward dynamics. This module does not
step or prescribe the base angle. All variants reuse the same mass matrix.
"""

from dataclasses import replace

import mujoco as mj
import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation as Rot

from .dynamics import G0, ISP
from .guidance import STRAIGHT, correct, finish_seed, seed, size
from .mission import Mission
from .simulate import shell_pairs
from .spatial import HIGH, LOW, NQ, Arc, grid, integrate


class Separation:
    """Closest signed distance per pair of links, with analytic shape gradients.

    At a differentiable closest approach, tangential motion of either witness
    makes zero first-order contribution to distance. Differentiate just the
    normal separation. Switch witnesses whenever another feature is closer.
    """

    def __init__(self, m, n=40, margin=0.055, *, basis=None, offset=0.0, terminal=None):
        self.m, self.d, self.margin = m, mj.MjData(m), margin
        self.basis = grid(n)[0] if basis is None else basis
        self.offset = offset
        self.a, self.b = np.array(shell_pairs(m)).T
        self.pairs, self.which = np.unique(
            m.geom_bodyid[np.stack([self.a, self.b], axis=1)], axis=0, return_inverse=True
        )
        self.end_extra = max(0, (terminal or margin) - margin)
        self.range = min(0.38, margin * 4) + self.end_extra
        self.limit = (m.geom_rbound[self.a] + m.geom_rbound[self.b] + self.range) ** 2
        self.last = None

    def update(self, k):
        if np.array_equal(k, self.last):
            return self.gap, self.jac
        m, d = self.m, self.d
        self.last = k.copy()
        q = self.offset + self.basis @ k
        dist = np.full(len(self.pairs), self.range)
        active = {}
        segment = np.zeros(6)
        for step, pose in enumerate(q):
            extra = self.end_extra if step == len(q) - 1 else 0.0
            d.qpos[7:] = pose
            mj.mj_fwdPosition(m, d)
            r = d.geom_xpos[self.a] - d.geom_xpos[self.b]
            close = np.flatnonzero(np.einsum("ij,ij->i", r, r) < self.limit)
            for i in close:
                j = self.which[i]
                gap = mj.mj_geomDistance(m, d, self.a[i], self.b[i], max(1e-6, dist[j] + extra), segment)
                # MuJoCo returns distmax for clipped results, including when
                # distmax is less than the actual separation.
                if gap - extra < dist[j]:
                    dist[j] = gap - extra
                    active[j] = (step, segment.copy(), gap)
        deriv = np.zeros((len(dist), self.basis.shape[1], m.nu))
        jl, jr = np.zeros((2, 3, m.nv))
        for j, (step, line, value) in active.items():
            if abs(value) < 1e-10:
                continue
            d.qpos[7:] = q[step]
            mj.mj_fwdPosition(m, d)
            u, v = self.pairs[j]
            mj.mj_jac(m, d, jl, None, line[:3], u)
            mj.mj_jac(m, d, jr, None, line[3:], v)
            grad = ((line[3:] - line[:3]) / value) @ (jr[:, 6:] - jl[:, 6:])
            deriv[j] = self.basis[step, :, None] * grad
        self.gap = dist - self.margin
        self.jac = deriv.reshape(len(dist), -1)
        return self.gap, self.jac


class Shooting:
    """One local SQP problem. Include time explicitly to constrain all peaks."""

    def __init__(self, mission, cycles, *, hybrid=False, duty=0.5, open_end=False, n=20):
        self.mission = mission
        self.conn = mission.conn
        self.opt = mission.options
        self.cycles = cycles
        self.hybrid = hybrid
        self.open = open_end
        self.duty = duty
        self.n = n
        self.goal = Rot.from_rotvec(mission.relative.as_rotvec() / cycles)
        self.separation = Separation(self.conn.m, n=160)
        self.which = np.arange((3 if open_end else 2) * NQ)
        if self.opt.lock_bends:
            self.which = self.which[self.which % 3 != 2]
        self.shape_dim = len(self.which)
        self.bounds = [(LOW[i % NQ], HIGH[i % NQ]) for i in self.which]
        if hybrid:
            self.bounds.extend([(-9.0, 9.0)] * 3)
        self.bounds.append((0.002, None))
        self.last = self.diff_at = None
        self.snapshots = []

    def decode(self, x):
        k = STRAIGHT.copy()
        k.flat[self.which] = x[: self.shape_dim]
        moment = self.conn.initial @ x[-4:-1] if self.hybrid else np.zeros(3)
        return k, moment, x[-1] * 10.0

    def burn(self, arc, moment, period):
        tau, thrust, ix = arc.effort(moment, edges=self.hybrid, fixed_axes=self.opt.fixed_axes)
        v = arc.v[ix]
        pos = np.maximum(tau * v, 0).sum(axis=1)
        w = np.trapezoid(pos, ix / self.n) / period**2
        fuel = np.trapezoid(thrust.sum(axis=1), ix / self.n) / (G0 * ISP * period)
        cost = self.opt.weights.loss(fuel, w, period) * self.cycles
        constraints = [
            1.0 - np.abs(tau.ravel()) / (self.opt.cap * period**2),
            1.0 - np.abs(arc.v.ravel()) / (np.deg2rad(self.opt.rate) * period),
        ]
        if self.opt.power_limit:
            constraints.append(1.0 - pos / (self.opt.power_limit * period**3))
        if self.hybrid:
            constraints.append(1.0 - thrust.ravel() / (self.opt.pod_limit * period**2))
        if self.open:
            q = grid(180)[0] @ arc.keys
            constraints.extend([(q - 0.993 * LOW).min(0), (0.993 * HIGH - q).min(0)])
        return cost, np.concatenate(constraints)

    def evaluate(self, x):
        if np.array_equal(x, self.last):
            return self.value
        k, moment, period = self.decode(x)
        arc = self.arc(k)
        miss = (self.goal.inv() * integrate(arc.omega(moment))).as_rotvec()
        loss, inequality = self.burn(arc, moment, period)
        self.value = np.r_[loss, miss, inequality]
        self.last = x.copy()
        return self.value

    def arc(self, k):
        return Arc(self.conn, k, self.n, self.duty)

    def diff(self, x):
        if np.array_equal(x, self.diff_at):
            return self.grad
        base = self.evaluate(x)
        eps = 2.0e-6
        self.grad = np.column_stack(
            [(self.evaluate(x + delta) - base) / eps for delta in np.eye(len(x)) * eps]
        )
        self.diff_at = self.last = x.copy()
        self.value = base
        return self.grad

    def gap(self, x):
        return self.separation.update(self.decode(x)[0])[0]

    def gap_jac(self, x):
        partial = self.separation.update(self.decode(x)[0])[1]
        return np.pad(partial[:, self.which], ((0, 0), (0, len(x) - self.shape_dim)))

    def save(self, x):
        y = self.evaluate(x)
        if np.linalg.norm(y[1:4]) < 0.002 and self.gap(x).min() > -0.022:
            self.snapshots.append((y[0], x.copy()))

    def initial(self, shape):
        k = shape.copy()
        if self.opt.lock_bends:
            k[:, 2::3] = 0
        arc = self.arc(k)
        x = k.ravel()[self.which]
        moment = np.zeros(3)
        if self.hybrid:
            moment = arc.correction(self.goal)
            x = np.r_[x, np.linalg.solve(self.conn.initial, moment)]
        m = arc.measures(moment, fixed_axes=self.opt.fixed_axes)
        period = self.opt.weights.period(
            m,
            max(
                0.5,
                np.sqrt(m["torque"] / self.opt.cap),
                m["rate"] / np.deg2rad(self.opt.rate),
                np.sqrt(m["force"] / self.opt.pod_limit),
                np.cbrt(m["peak_power"] / self.opt.power_limit) if self.opt.power_limit else 0,
            ),
        )
        return np.r_[x, period / 10.0]

    def optimize(self, shape, maxiter):
        x = self.initial(shape)
        constraints = [
            dict(type="eq", fun=lambda a: self.evaluate(a)[1:4], jac=lambda a: self.diff(a)[1:4]),
            dict(type="ineq", fun=lambda a: self.evaluate(a)[4:], jac=lambda a: self.diff(a)[4:]),
            dict(type="ineq", fun=self.gap, jac=self.gap_jac),
        ]
        self.res = minimize(
            lambda a: self.evaluate(a)[0],
            x,
            jac=lambda a: self.diff(a)[0],
            method="SLSQP",
            bounds=self.bounds,
            constraints=constraints,
            callback=self.save,
            options=dict(maxiter=maxiter, ftol=1e-7),
        )
        return [self.res.x] + [a for _, a in sorted(self.snapshots, key=lambda v: v[0])[:4]]

    def solve(self, shape, maxiter):
        proposals = self.optimize(shape, maxiter)
        for vector in proposals:
            k, moment, _ = self.decode(vector)
            try:
                if not self.hybrid:
                    if np.linalg.norm(self.evaluate(vector)[1:4]) > 0.025:
                        continue
                    k = correct(
                        self.conn, k, self.goal, closed=not self.open, lock_bends=self.opt.lock_bends
                    )
                if not self.mission.safe(k, margin=0.018):
                    continue
                candidate = self.mission.candidate(
                    k,
                    self.cycles,
                    self.duty,
                    "hybrid" if self.hybrid else "ambac",
                    "sqp",
                    n=160,
                    guess=moment,
                )
                return candidate
            except (ValueError, np.linalg.LinAlgError):
                continue
        raise ValueError(f"SQP failed to yield a valid shot after {self.res.nit} iterations")


class CargoMission(Mission):
    """Rerun the same constrained problem on any of the interchangeable plants."""

    def trial(
        self,
        cycles=1,
        *,
        open_end=False,
        hybrid=False,
        duty=0.5,
        amplitude=1.0,
        seed_keys=None,
        iterations=None,
        n=20,
    ):
        problem = Shooting(self, cycles, hybrid=hybrid, duty=duty, open_end=open_end, n=n)
        if seed_keys is not None:
            k = np.array(seed_keys).reshape(3, NQ)
        elif open_end:
            k = finish_seed(self.conn, problem.goal)
            if amplitude > 0:
                k += seed(problem.goal) * amplitude
        else:
            k = seed(problem.goal) * amplitude
        return problem.solve(k, iterations or self.options.refine or 50)

    def add_trial(self, cycles, **kwargs):
        try:
            c = self.trial(cycles, **kwargs)
        except (ValueError, np.linalg.LinAlgError) as e:
            self.rejections.append(str(e))
        else:
            self.candidates.append(c)

    def search(self):
        """Explore feasible cycle counts, duty factors and endpoint conditions.

        Keep the neural proposal + shooting method as a fallback. The objective
        comparison is made only after re-timing and a dense quaternion solve.
        """
        options = self.options
        if not options.refine or self.relative.magnitude() < 1e-12 or options.mode == "jets":
            return super().search()
        self.options = replace(options, refine=0)
        try:
            super().search()
        except ValueError:
            pass
        finally:
            self.options = options
        if options.mode in ("auto", "ambac"):
            radius = size(self.relative)
            lo = max(1, int(np.ceil(radius / 4.0)))
            hi = max(lo + 1, int(np.ceil(radius / 2.25)))
            if options.multistart:
                lo = max(1, lo - 1)
                hi += 1
            if options.lock_bends:
                hi += 2
            for count in range(lo, hi + 1):
                self.add_trial(count)
                if options.multistart and count <= lo + 1:
                    self.add_trial(count, amplitude=0.67)
            if not options.reset:
                for amp in (0.0, 0.25, 0.65, 1.0) if options.multistart else (0.0, 0.4):
                    self.add_trial(1, open_end=True, amplitude=amp)
        if options.mode in ("auto", "hybrid"):
            duties = (0.15, 0.3, 0.4, 0.5) if options.multistart else (0.4, 0.5)
            for duty in duties:
                for amp in (0.24, 0.64, 1.0) if options.multistart else (0.65,):
                    self.add_trial(1, hybrid=True, duty=duty, amplitude=amp)
                if not options.reset:
                    self.add_trial(1, hybrid=True, duty=duty, amplitude=0.15, open_end=True)
        if not self.candidates and options.mode == "ambac":
            for count in range(hi + 1, hi + 7):
                self.add_trial(count, amplitude=0.7)
                if self.candidates:
                    break
        if not self.candidates:
            raise ValueError("No verified shape proposed. Try additional seeds.")
        self.candidates.sort(key=lambda x: x.cost)
        # A second mesh reduces peak underestimation and collocation error.
        if options.refine >= 30:
            viable = [c for c in self.candidates if c.source == "sqp"]
            for c in viable[: 2 if options.multistart else 1]:
                p = c.plan
                self.add_trial(
                    p.cycles,
                    hybrid=c.kind == "hybrid",
                    open_end=not p.closed,
                    duty=p.duty,
                    seed_keys=p.keys,
                    n=40,
                    iterations=min(45, options.refine),
                )
            self.candidates.sort(key=lambda x: x.cost)
        return self.candidates
