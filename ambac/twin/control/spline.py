"""An optional multi-knot AMBAC planner for intact registered vehicles at rest.

All trajectories returned here remain proposals. Tracking, actuator bounds,
the independent geometry audit, resolution refinement and delegation occur
in the ordinary flight path. No velocities or torques are set on the hull.
"""

from dataclasses import asdict, dataclass, replace

import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

from ...spatial import integrate
from ...steering import differential, right_jacobian
from ..slew import omega
from .model import NoSolution, cycle_vector
from .spline_clearance import Contacts, Field
from .spline_clock import MAX_KNOTS, Curve, Repeat, dilation, grid, retime
from .tracking import Candidate, Oriented


@dataclass(frozen=True)
class Recipe:
    knots: int
    seed: int
    inertia: float
    guard: float = 0.0
    interior: float = 0.018
    limit: float = 0.95
    clock: int = 0

    def __post_init__(self):
        if (
            not 1 <= self.knots <= MAX_KNOTS
            or not 0.01 <= self.interior <= 0.4
            or not 0 < self.limit <= 1
        ):
            raise ValueError("Invalid spline search limits")


# Explicit calibrations and search settings. These are benchmark-tuned
# initializations, not a performance guarantee for different targets.
SETTINGS = {
    "rx78": Recipe(2, 0, 2, interior=0.03, limit=0.965, clock=20),
    "zaku": Recipe(2, 0, 2, interior=0.03, limit=0.965, clock=20),
    "ball": Recipe(10, 1, 3, limit=0.965, clock=20),
    "oggo": Recipe(36, 1, 0.28),
    "zeong": Recipe(42, 1, 0.28, guard=0.023),
}


# Screened on the same compound 30-degree rotation. The final coefficient
# is fixed at the initial pose for all three-axis closed-path proposals.
CLOSED = {
    name: replace(SETTINGS[name], knots=n, seed=seed)
    for name, n, seed in (
        ("rx78", 5, 2),
        ("zaku", 5, 2),
        ("ball", 18, 1),
        ("zeong", 78, 3),
        ("oggo", 54, 1),
    )
}


class Search:
    def __init__(self, inv, target, options, field=None, *, closed=False):
        self.inv = inv
        self.goal = target
        self.opts = options
        self.key = inv.rig.key
        self.closed = closed
        self.n = n = options.knots - int(closed)
        if closed and n < 2:
            raise NoSolution("Two independent offsets are required for a shape cycle")
        self.d = len(inv.q0)
        self.field = field
        self.long = self.key in ("zeong", "oggo")
        if self.key == "zeong" and field is None:
            self.field = Field.build(inv)
        if self.field is not None and (
            self.key != "zeong" or not np.array_equal(self.field.home, inv.q0)
        ):
            raise ValueError("Unexpected arm field")
        self.check = Contacts(inv)
        steps = options.knots * (4 if self.long else 6)
        self.base = b = self.basis(steps)
        self.fine = self.basis(options.knots * 100)
        self.span = np.ptp(inv.rig.range, axis=0)
        # Stay outside the contact solver's soft stop, including on
        # short-stroke bearings where it exceeds the normal search margin.
        stop = inv.rig.m.jnt_margin[1 : 1 + self.d]
        interior = np.maximum(options.interior * self.span, stop + 0.01 * self.span)
        self.lo = inv.rig.range[0] + interior - inv.q0
        self.hi = inv.rig.range[1] - interior - inv.q0
        # Deliberate search boxes; hard stops and the full two-arm geometry
        # remain independently checked throughout the measured flight.
        if self.key == "oggo":
            drums = [i for i in range(self.d) if inv.rig.m.joint(i + 1).name.startswith("drum_pitch")]
            self.lo[drums] = np.maximum(self.lo[drums], np.deg2rad(-8.55))
            self.hi[drums] = np.minimum(self.hi[drums], np.deg2rad(8.55))
        if self.key == "zeong":
            self.lo = np.maximum(self.lo, np.deg2rad(np.tile([-13.0, -23.0, -40.0], self.d // 3)))
            self.hi = np.minimum(self.hi, np.deg2rad(np.tile([105.0, 4.8, 20.0], self.d // 3)))
        if np.any(self.lo >= self.hi):
            raise NoSolution("Empty shape search interval")
        self.bounds = list(zip(self.lo, self.hi, strict=True)) * n
        self.P = np.diag(inv.rig.speed**-2) + options.inertia * inv.H / np.linalg.eigvalsh(inv.H).max()
        self.Q = (b[1].T @ b[1] + 0.00035 * (b[2].T @ b[2])) / steps
        self.last = None
        self.history = []

    def basis(self, steps):
        """Eliminate the last offset when a return to the starting shape is required."""
        return grid(self.opts.knots, steps)[:, :, : self.n]

    def endpoint(self, flat):
        if self.last is None or not np.array_equal(flat, self.last[0]):
            b = self.base
            x = flat.reshape(self.n, self.d)
            r, j = differential(self.inv.conn, self.inv.q0 + b[0] @ x, b[1] @ x, b)
            error = (self.goal.inv() * r).as_rotvec()
            self.last = flat.copy(), error, np.linalg.solve(right_jacobian(error), j)
        return self.last[1:]

    def corrected(self, x):
        b = self.fine
        for _ in range(8):
            q = self.inv.q0 + b[0] @ x
            v = b[1] @ x
            r = integrate(omega(self.inv.conn, q, v))
            e = (self.goal.inv() * r).as_rotvec()
            if np.linalg.norm(e) < 1.0e-10:
                break
            j = self.endpoint(x.ravel())[1]
            x = x - (np.linalg.pinv(j) @ e).reshape(x.shape)
        else:
            return None
        gap = self.check.penalty(x, b[0])[2]
        low, high = self.inv.rig.range
        margin = np.min(np.minimum(q - low, high - q) / self.span)
        if gap <= (0.006 if self.field else 0.009 if self.long else 0.012) or margin <= 0.0105:
            return None
        return x

    def short_path(self, rng, start=None):
        """Equality-constrained target, soft contact witnesses, box-bounded coefficients."""
        inv = self.inv
        end = inv.K @ self.goal.as_rotvec()
        if start is not None:
            x = start
        elif self.closed:
            x = rng.uniform(self.lo, self.hi, (self.n, self.d)) * 0.72
        elif self.key in ("rx78", "zaku"):
            x = np.linspace(end / self.n, end, self.n)
        else:
            last = np.clip(end, self.lo, self.hi)
            x = np.linspace(last * 0.15, last * 0.9, self.n)
            if self.opts.seed:
                x = 0.3 * x + rng.uniform(self.lo, self.hi, size=x.shape) * 0.65

        def objective(z):
            y = z.reshape(self.n, self.d)
            value, jac, _ = self.check.penalty(y, self.base[0])
            g = self.Q @ y @ self.P
            return (g * y).sum() * 0.5 + pen * value, (g + pen * jac).ravel()

        for pen in (80.0, 1200.0, 24000.0):
            r = minimize(
                objective,
                x.ravel(),
                method="SLSQP",
                jac=True,
                bounds=self.bounds,
                constraints=[
                    dict(type="eq", fun=lambda z: self.endpoint(z)[0], jac=lambda z: self.endpoint(z)[1])
                ],
                options=dict(ftol=1.0e-6, maxiter=95),
            )
            x = r.x.reshape(self.n, self.d)
            err = float(np.linalg.norm(self.endpoint(r.x)[0]))
            self.history.append(dict(angular_rad=err, penalty=pen, iterations=r.nit))
            if err > 0.025:
                break
            if err < 1.0e-5 and (candidate := self.corrected(x)) is not None:
                return candidate
        raise NoSolution("No feasible short spline")

    def long_path(self, rng, start=None):
        """Continuation toward an exact rotation with repeated changes of limb direction."""
        x = rng.uniform(self.lo, self.hi, (self.n, self.d)) if start is None else start

        def objective(flat):
            e, j = self.endpoint(flat)
            y = flat.reshape(self.n, self.d)
            value, grad = self.field.penalty(y, points, self.opts.guard) if self.field else (0.0, 0.0)
            g = self.Q @ y @ self.P
            return float(0.5 * (e @ e) + pen * value + 0.5 * lam * (g * y).sum()), e @ j + (
                pen * grad + lam * g
            ).ravel()

        stages = (
            [(1.6e-5, 0.003), (5.0e-7, 0.04), (3.0e-8, 0.15), (4.0e-9, 0.15)]
            if self.field
            else [(1.6e-5, 0.002), (5.0e-7, 0.025), (3.0e-8, 0.5)]
        )
        for i, (lam, pen) in enumerate(stages):
            points = self.basis(self.opts.knots * (8 if i < 2 else 18))[0]
            r = minimize(
                objective,
                x.ravel(),
                method="L-BFGS-B",
                jac=True,
                bounds=self.bounds,
                options=dict(
                    maxiter=175 if self.field else 135,
                    ftol=5.0e-13,
                    gtol=1.0e-8,
                    maxcor=22 if self.field else 23,
                ),
            )
            x = r.x.reshape(self.n, self.d)
            err = float(np.linalg.norm(self.endpoint(r.x)[0]))
            self.history.append(dict(angular_rad=err, penalty=pen, smoothing=lam, iterations=r.nit))
            if err < (0.004 if self.field else 0.003) and (candidate := self.corrected(x)) is not None:
                return candidate
        raise NoSolution("No feasible multi-stroke spline")

    def solve(self, start=None):
        if start is not None:
            start = np.asarray(start, dtype=float)
            if start.shape != (self.n, self.d) or not np.isfinite(start).all():
                raise ValueError("An initial guess must match the current shape basis")
            start = np.clip(start, self.lo, self.hi)
        rng = np.random.default_rng(self.opts.seed)
        keys = self.long_path(rng, start) if self.long else self.short_path(rng, start)
        if self.closed:
            keys = np.vstack((keys, np.zeros((1, self.d))))
        return Curve(self.inv, self.goal, keys)


def candidate(req, checkpoint, inv, *, recipe=None, field=None, start=None):
    """Solve once for the requested attitude in the local frame. Never drive the hull."""
    craft = req.craft
    x = checkpoint.x
    if (
        craft.name not in SETTINGS
        or craft.latched
        or craft.absent
        or craft.passive.any()
        or craft.right_hand is not None
        or craft.left_shield_kg
        or inv is None
        or not inv.rig.m.npair
        or checkpoint.T != 0.0
        or not np.allclose(craft.plant.q, x.q, atol=1e-12, rtol=0)
        or np.linalg.norm(x.vel) > 1.0e-10
    ):
        raise NoSolution("Spline search requires intact registered geometry at rest in the cruise frame")
    lo, hi = inv.rig.range
    required = max(0.01, req.bounds.get("min_margin", 0.0))
    if np.min(np.minimum(x.q - lo, hi - x.q) / (hi - lo)) < required - 1e-6:
        raise NoSolution("Inadequate joint margin at the start of the spline")
    config = recipe or (CLOSED if req.closed else SETTINGS)[craft.name]
    if recipe is None and config.interior < required:
        config = replace(config, interior=min(0.40, required + 0.005))
    target = x.R.inv() * req.target
    if target.magnitude() <= 1.0e-7:
        raise NoSolution("Use the standard hold strategy at the target")
    work = req.bounds.get("work_kJ")
    if req.cycles > 1:
        if not req.closed:
            raise NoSolution("Cannot repeat an open joint path")
        target = Rotation.from_rotvec(cycle_vector(target, req.cycles))
        if work is not None:
            work /= req.cycles
    search = Search(inv, target, config, field, closed=req.closed)
    motion = search.solve(start)
    schedule = retime(
        inv, motion, count=config.clock or max(18, round(config.knots * 1.5)), limit=config.limit
    )
    q = motion.shape(np.linspace(0, 1, 100 * config.knots + 1))[0]
    if np.min(np.minimum(q - lo, hi - q) / (hi - lo)) < required - 1e-6:
        raise NoSolution("Inadequate joint margin on the spline")
    gap = craft.plant.clearance(q)
    duration, estimates = dilation(inv, schedule, power=req.bounds.get("peak_power_kW"), work=work)
    path = schedule.path
    if req.cycles > 1:
        path = Repeat(path, target, req.cycles)
        estimates.update(
            cycles=req.cycles, cycle_s=duration, cycle_rotvec_rad=target.as_rotvec().tolist()
        )
        estimates["uncapped_s"] *= req.cycles
        estimates["planned_work_kJ"] *= req.cycles
        duration *= req.cycles
    detail = dict(
        stroke="spline-return" if req.closed else "spline",
        formulation="ambac.spline.1",
        recipe=asdict(config),
        offsets_rad=motion.controls.tolist(),
        clock_coefficients=schedule.path.c.tolist(),
        uniform_at_limit_s=schedule.uniform * req.cycles,
        **estimates,
        clearance_samples=len(q),
        clearance_m=float(gap),
        search_iterations=search.history,
        arm_field=search.field.inventory() if search.field else None,
    )
    return Candidate(
        "ambac-spline",
        inv.rig,
        Oriented(path, x.R, x.com),
        duration,
        0.0,
        True,
        12,
        detail,
    )
