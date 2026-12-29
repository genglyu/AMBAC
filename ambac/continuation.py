"""Free terminal postures with reach for the next flight.

The joint endpoints of a segment, not the base coordinates, are optimized.
An optional reserve box shrinks only the endpoint set. Every handover can use
the live MuJoCo state, including any numerical residual and the drifting COM.
"""

from dataclasses import dataclass, replace
from functools import lru_cache
from typing import ClassVar

import mujoco as mj
import numpy as np
from scipy.interpolate import BSpline
from scipy.optimize import lsq_linear
from scipy.spatial.transform import Rotation as Rot

from .constrained import Separation, Shooting
from .flight import fly
from .guidance import seed, size
from .mission import Candidate, Options
from .origin import LIFT, RANGE_DEG, READY, Layout, dexterous
from .simulate import clearance
from .spatial import IDENTITY, ZERO, Arc, Connection, grid, integrate, quaternion, rotation

LO, HI = np.deg2rad(RANGE_DEG.T)
WIDTHS = HI - LO
D = len(LO)
_LAYOUT = Layout()
_OPTS = Options(reset=False)
# Ten degree-five controls. Triple endpoint multiplicities of the control
# values ensure zero velocity and acceleration at both ends.
_SHAPE = BSpline(
    np.r_[np.zeros(5), np.linspace(0.0, 1.0, 6), np.ones(5)],
    np.eye(4)[[0, 0, 0, 1, 1, 2, 2, 3, 3, 3], 1:],
    5,
)


@lru_cache(maxsize=12)
def shape_spline(controls):
    if controls == 3:
        return _SHAPE
    if not 4 <= controls <= 24:
        raise ValueError("Use three to twenty-four shape controls")
    # Keep the two interior doubles for the compact archive only. A longer
    # transfer uses every interior control independently with simple knots.
    rows = np.r_[[0] * 3, np.arange(1, controls), [controls] * 3]
    return BSpline(
        np.r_[np.zeros(5), np.linspace(0.0, 1.0, controls + 1), np.ones(5)],
        np.eye(controls + 1)[rows, 1:],
        5,
    )


@lru_cache(maxsize=48)
def shape_basis(n, direct=False, controls=3):
    if direct:
        if controls != 3:
            raise ValueError("Direct transfers use three controls")
        b = np.zeros((3, n + 1, 3))
        b[:, :, 2] = grid(n)[:, :, 2]
        return b
    return np.stack([shape_spline(controls)(np.linspace(0, 1, n + 1), nu=i) for i in range(3)])


def trajectory(q0, k, n, direct):
    k = np.asarray(k).reshape(-1, D)
    x = shape_basis(n, direct, len(k)) @ (k - q0)
    x[0] += q0
    return x


@dataclass(frozen=True)
class Segment:
    name: str
    duration: float
    q0: tuple
    keys: tuple
    goal: tuple
    start: tuple = IDENTITY
    moment: tuple = ZERO
    direct: bool = False
    duty: float = 0.5
    cycles: int = 1
    spin: tuple = ZERO
    motion: ClassVar[str] = "spatial"

    def __post_init__(self):
        if (
            self.duration <= 0
            or self.cycles < 1
            or self.cycles != int(self.cycles)
            or not 0 < self.duty <= 0.5
        ):
            raise ValueError("Invalid timing")
        if (
            len(self.q0) != D
            or not 3 * D <= len(self.keys) <= 24 * D
            or len(self.keys) % D
            or (self.direct and len(self.keys) != 3 * D)
            or len(self.moment) != 3
            or len(self.spin) != 3
        ):
            raise ValueError("Invalid control vector")
        if not np.isfinite(self.spin).all() or (any(self.spin) and self.cycles != 1):
            raise ValueError("A spinning start requires a single segment")
        if not np.isfinite([*self.q0, *self.keys, *self.moment, self.duration]).all():
            raise ValueError("Nonfinite plan")
        if self.cycles != 1 and not self.closed:
            raise ValueError("An open segment must carry its endpoint into the next one")
        for q in (self.start, self.goal):
            if len(q) != 4 or not np.isclose(np.linalg.norm(q), 1.0, atol=1e-8, rtol=0):
                raise ValueError("Expected a unit quaternion")

    @property
    def closed(self):
        return np.array_equal(self.q0, self.keys[-D:])

    @property
    def mount(self):
        return "pods" if any(self.moment) or any(self.spin) else "off"

    def trajectory(self, n):
        return trajectory(np.array(self.q0), self.keys, n, self.direct)


def influence(conn, q):
    mat = conn.matrices(np.array(q)[None])[0]
    return -np.linalg.solve(mat[:, :3], mat[:, 3:])


def readiness(conn, q):
    """A local indicator, supplemented by real rest-to-rest successor flights.

    The symmetric ellipsoid of increments dq=diag(s)u, ||u||<=1 fits inside
    the mechanical limits. Its first-order attitude image contains a ball
    whose radius is the smallest singular value. Clearance is checked separately.
    """
    q = np.asarray(q)
    slack = np.minimum(q - LO, HI - q)
    rel = slack / WIDTHS
    matrix = influence(conn, q) * np.minimum(np.maximum(slack, 0), np.deg2rad(30.0))
    s = np.linalg.svd(matrix, compute_uv=False)
    pos = conn.m.qpos0.copy()
    pos[7:] = q
    return dict(
        slack_fraction=rel.min(),
        critical_joint=conn.m.actuator(int(rel.argmin())).name,
        min_slack_deg=np.rad2deg(slack.min()),
        local_radius_deg=np.rad2deg(s[-1]),
        final_clearance_m=clearance(conn.m, pos[None], 1),
    )


def arc_for(conn, q0, k, n, direct, duty):
    return Arc(conn, k, n, duty, trajectory=trajectory(q0, k, n, direct))


class JointProblem(Shooting):
    """Direct transfer, a curved transfer, or a repeatable shape loop."""

    def __init__(
        self,
        mission,
        *,
        direct=False,
        closed=False,
        hybrid=False,
        duty=0.5,
        cycles=1,
        n=20,
        finish=None,
        controls=3,
        active=None,
    ):
        self.controls = controls
        self.mission = mission
        self.conn = mission.conn
        self.opt = mission.options
        self.q0 = mission.q0.copy()
        self.direct = direct
        self.closed = closed
        self.finish = None if finish is None else np.array(finish)
        if self.finish is not None and (closed or direct or self.finish.shape != (D,)):
            raise ValueError("Explicit endpoints require one open curved transfer")
        self.cycles = cycles
        self.hybrid = hybrid
        self.open = False  # bounds on the B-spline convex hull enforce path limits
        self.duty = duty
        self.n = n
        self.goal = Rot.from_rotvec(mission.relative.as_rotvec() / cycles)
        if cycles != 1 and not closed:
            raise ValueError("A nonclosing transfer cannot be repeated verbatim")
        B = shape_basis(52 if direct else max(152, controls * 20), direct, controls)[0]
        self.separation = Separation(
            self.conn.m,
            margin=0.073,
            basis=B,
            offset=(1.0 - B.sum(axis=1, keepdims=True)) * self.q0,
            terminal=mission.gap + 0.033,
        )
        free = np.ones((controls, D), bool)
        if active is not None:
            free[:, :] = np.isin(np.arange(D), active)
        if direct:
            free[:2] = False
        if closed or self.finish is not None:
            free[-1] = False
        if self.opt.lock_bends:
            free[:, 3::4] = False
        if mission.lock_twist:
            free[:, 2::4] = False
        self.which = np.flatnonzero(free)
        self.shape_dim = len(self.which)
        self.limits = np.tile(np.column_stack([LO, HI]), (controls, 1))
        self.limits[:-D] += np.deg2rad([0.4, -0.4])
        self.limits[-D:] += WIDTHS[:, None] * mission.reserve * np.array([1.0, -1.0])
        self.bounds = [tuple(b) for b in self.limits[self.which]]
        if hybrid:
            self.bounds.extend([(-12.0, 12.0)] * 3)
        self.bounds.append((0.002, None))
        self.last = self.diff_at = None
        self.snapshots = []

    def decode(self, x):
        k = np.tile(self.q0, (self.controls, 1))
        if self.finish is not None:
            k[-1] = self.finish
        k.flat[self.which] = x[: self.shape_dim]
        moment = self.conn.initial @ x[-4:-1] if self.hybrid else np.zeros(3)
        return k, moment, x[-1] * 10.0

    def arc(self, k):
        return arc_for(self.conn, self.q0, k, self.n, self.direct, self.duty)

    def burn(self, arc, moment, period):
        cost, bounds = super().burn(arc, moment, period)
        # Optional seed regularizer for a contingency study. The reported
        # task loss remains the measured fuel, positive work and duration.
        if self.mission.bias:
            cost += self.mission.posture_cost(arc.keys[-1])
        return cost, bounds

    def guess(self, amplitude=1.0):
        if self.controls > 3:
            raise ValueError("Extra controls require a seed trajectory")
        k = np.tile(self.q0, (self.controls, 1))
        if self.finish is not None:
            k[-1] = self.finish
            k[0] = 0.75 * self.q0 + 0.25 * self.finish
            k[1] = 0.25 * self.q0 + 0.75 * self.finish
        elif not self.closed:
            A = influence(self.conn, self.q0)
            low, high = self.limits[-D:].T - self.q0
            # A small ridge and a preference for lighter joints reduce
            # end-stop proposals without changing the flight objective.
            reg = np.tile([0.022, 0.022, 0.024, 0.016], 4)
            k[-1] += lsq_linear(
                np.vstack([A, np.diag(reg)]),
                np.r_[self.goal.as_rotvec(), np.zeros(D)],
                bounds=(low, high),
                method="bvls",
            ).x * (0.60 if self.hybrid else 1.0)
            k[0] = 0.79 * self.q0 + 0.21 * k[-1]
            k[1] = 0.21 * self.q0 + 0.79 * k[-1]
        if not self.direct and amplitude:
            z = seed(self.goal)[:2]
            k[:2, LIFT] += amplitude * z
        if not self.direct and not self.closed and self.finish is None:
            k = self.q0 + 0.40 * (k - self.q0)
        return self.project(k)

    def project(self, k):
        x = np.tile(self.q0, self.controls)
        if self.finish is not None:
            x[-D:] = self.finish
        lo, hi = self.limits[self.which].T
        x[self.which] = np.clip(np.ravel(k)[self.which], lo, hi)
        return x.reshape(self.controls, D)

    def initial(self, shape):
        arc = self.arc(shape)
        x = shape.ravel()[self.which]
        moment = np.zeros(3)
        if self.hybrid:
            moment = arc.correction(self.goal)
            x = np.r_[x, np.linalg.solve(self.conn.initial, moment)]
        m = arc.measures(moment, fixed_axes=self.opt.fixed_axes)
        t = self.opt.weights.period(m, max(0.35, self.mission.floor(m)))
        return np.r_[x, t / 10.0]

    def correct(self, k):
        """Bounded correction in all unfrozen coordinates after grid refinement."""
        bounds = self.limits[self.which].T

        def end(u, n):
            q, v = trajectory(self.q0, u, n, self.direct)[:2]
            mat, link = self.conn.momentum(q, v)
            return integrate(np.linalg.solve(mat, -link[..., None])[..., 0])

        J = None
        for it in range(12):
            actual = end(k, 640)
            err = (actual.inv() * self.goal).as_rotvec()
            if np.linalg.norm(err) < 2e-10:
                return k
            if np.linalg.norm(err) > 0.2:
                raise ValueError("Shot too far from target")
            if J is None or it in (2, 6):
                inc = 1e-5
                nominal = end(k, 64)
                cols = []
                for ix in self.which:
                    test = k.copy()
                    test.flat[ix] += inc
                    cols.append((nominal.inv() * end(test, 64)).as_rotvec() / inc)
                J = np.array(cols).T
            x = k.ravel()[self.which]
            dx = lsq_linear(
                np.vstack([J, 1e-5 * np.eye(len(x))]),
                np.r_[err, np.zeros(len(x))],
                bounds=bounds - x,
                method="bvls",
            ).x
            k.flat[self.which] = np.clip(x + dx, *bounds)
        raise ValueError("Endpoint correction did not converge")

    def solve(self, shape, maxiter):
        for vector in self.optimize(self.project(shape), maxiter):
            try:
                k, moment, _ = self.decode(vector)
                if not self.hybrid:
                    if np.linalg.norm(self.evaluate(vector)[1:4]) > 0.03:
                        continue
                    k = self.correct(k)
                if self.separation.update(k)[0].min() < -0.04:
                    continue
                info = readiness(self.conn, k[-1])
                if (
                    info["final_clearance_m"] < self.mission.gap
                    or info["slack_fraction"] < self.mission.reserve - 1e-7
                ):
                    continue
                return self.mission.candidate(
                    k, self.direct, self.cycles, self.duty, self.hybrid, moment, n=160
                )
            except (ValueError, np.linalg.LinAlgError):
                continue
        raise ValueError("No solution passed attitude and separation checks")


class Transfer:
    """Plan from any stopped configuration and any inertial attitude."""

    def __init__(
        self,
        goal,
        start=None,
        q0=READY,
        *,
        layout=_LAYOUT,
        options=_OPTS,
        reserve=0.10,
        gap=0.12,
        lock_twist=False,
        plant=None,
        bias=0.0,
    ):
        if not 0 <= reserve < 0.5 or not 0 < gap < 0.29:
            raise ValueError("Invalid terminal margin")
        self.start = Rot.identity() if start is None else start
        self.goal = goal
        self.relative = self.start.inv() * goal
        self.q0 = np.asarray(q0, dtype=float).copy()
        if (
            self.q0.shape != (D,)
            or not np.isfinite(self.q0).all()
            or np.any(self.q0 < LO - 1e-6)
            or np.any(self.q0 > HI + 1e-6)
        ):
            raise ValueError("Invalid starting posture")
        self.options = options
        self.layout = layout
        self.reserve = reserve
        self.gap = gap
        self.lock_twist = lock_twist
        if not 0 <= bias or not np.isfinite(bias):
            raise ValueError("Invalid posture preference")
        self.bias = bias
        self.conn = Connection(dexterous(layout) if plant is None else plant)
        self.candidates = []
        self.rejections = []
        self.selected = None

    def posture_cost(self, end):
        return self.bias * np.sum(((np.asarray(end) - READY) / WIDTHS) ** 2)

    def score(self, c):
        return c.cost + self.posture_cost(c.plan.keys[-D:])

    def floor(self, m):
        o = self.options
        return max(
            np.sqrt(m["torque"] / o.cap),
            np.sqrt(m["force"] / o.pod_limit),
            m["rate"] / np.deg2rad(o.rate),
            np.cbrt(m["peak_power"] / o.power_limit) if o.power_limit else 0.0,
        )

    def candidate(self, k, direct, cycles, duty, hybrid, guess=None, n=640):
        o = self.options
        k = np.asarray(k).reshape(-1, D)
        arc = arc_for(self.conn, self.q0, k, n, direct, duty)
        goal = Rot.from_rotvec(self.relative.as_rotvec() / cycles)
        moment = arc.correction(goal, guess) if hybrid else ZERO
        error = (integrate(arc.omega(moment)).inv() * goal).magnitude()
        if n >= 640 and error > 5e-8:
            raise ValueError("Dense attitude mismatch")
        m = arc.measures(moment, fixed_axes=o.fixed_axes)
        floor = self.floor(m)
        t = o.weights.period(m, max(0.01, floor * 1.007))
        fuel, work = t**-1 * m["fuel"] * cycles, t**-2 * m["work"] * cycles
        still = np.all(k == self.q0)
        kind = ("jets" if still else "hybrid") if hybrid else ("idle" if still else "ambac")
        p = Segment(
            kind,
            t * cycles,
            tuple(self.q0),
            tuple(k.ravel()),
            quaternion(self.goal),
            quaternion(self.start),
            tuple(moment),
            direct,
            duty,
            cycles,
        )
        return Candidate(
            p,
            kind,
            float(cycles * floor),
            fuel,
            work,
            o.weights.loss(fuel, work, p.duration),
            "hold" if still else ("direct" if direct else "curve"),
        )

    def dense(self, c):
        p = c.plan
        return self.candidate(p.keys, p.direct, p.cycles, p.duty, p.mount == "pods", p.moment)

    def trial(self, *, amplitude=1.0, seed_keys=None, iterations=None, **kw):
        try:
            if seed_keys is not None:
                kw["controls"] = np.size(seed_keys) // D
            p = JointProblem(self, **kw)
            k = p.guess(amplitude) if seed_keys is None else np.array(seed_keys).reshape(-1, D)
            c = p.solve(k, iterations or self.options.refine or 45)
        except (ValueError, np.linalg.LinAlgError) as e:
            self.rejections.append(str(e))
            return None
        self.candidates.append(c)
        return c

    def search(self, quick=False):
        self.candidates.clear()
        self.rejections.clear()
        o = self.options
        still = np.tile(self.q0, (3, 1))
        if self.relative.magnitude() < 1.0e-11:
            self.candidates.append(self.candidate(still, True, 1, 0.5, False))
            return self.candidates
        if o.mode in ("auto", "jets"):
            for duty in (0.15, 0.3, 0.4, 0.5):
                self.candidates.append(self.candidate(still, True, 1, duty, True))
        if o.mode in ("auto", "ambac"):
            if not o.reset:
                self.trial(direct=True)
                if not quick or not any(c.kind == "ambac" for c in self.candidates):
                    for amp in (0.0, 0.48, 0.96) if o.multistart else (0.55,):
                        self.trial(amplitude=amp)
            if (
                o.reset
                or not any(c.kind == "ambac" for c in self.candidates)
                or (o.multistart and not quick)
            ):
                norm = size(self.relative)
                first = max(1, int(np.ceil(norm / 4.8)))
                last = max(first + 1, int(np.ceil(norm / 2.3)))
                for cycles in range(first, last + 1):
                    self.trial(cycles=cycles, closed=True)
                    if o.multistart:
                        self.trial(cycles=cycles, closed=True, amplitude=0.66)
                if not any(c.kind == "ambac" for c in self.candidates):
                    for cycles in range(last + 1, last + 10):
                        if self.trial(cycles=cycles, closed=True, amplitude=0.63):
                            break
        if o.mode in ("auto", "hybrid"):
            for duty in (0.3, 0.4, 0.5) if o.multistart else (0.5,):
                if not o.reset:
                    self.trial(hybrid=True, direct=True, duty=duty)
                if not quick or o.reset:
                    for amp in (0.20, 0.78) if o.multistart else (0.58,):
                        self.trial(hybrid=True, closed=o.reset, duty=duty, amplitude=amp)
        if not self.candidates:
            raise ValueError(f"No accepted trajectory. {self.rejections[-2:]}")
        self.candidates.sort(key=self.score)
        if not quick and o.refine >= 35:
            for c in self.candidates[: 2 if o.multistart else 1]:
                p = c.plan
                if c.kind != "jets":
                    self.trial(
                        hybrid=p.mount == "pods",
                        closed=p.closed,
                        duty=p.duty,
                        direct=p.direct,
                        seed_keys=p.keys,
                        n=40,
                        iterations=min(o.refine, 38),
                        cycles=p.cycles,
                    )
            self.candidates.sort(key=self.score)
        return self.candidates

    def verify(self, candidate, name="flight", steps=1600, dwell=2.0, state=None, *, execution=None):
        o = self.options
        plan = replace(candidate.plan, name=name)
        m = self.conn.m
        if state is not None:
            miss = (self.start.inv() * rotation(state.qpos[3:7])).magnitude()
            if miss > 1e-6 or np.max(np.abs(state.qpos[7:] - self.q0)) > 1e-6:
                raise ValueError("Handover cannot reset attitude or joints")
        result = fly(
            plan,
            o.cap,
            o.rate,
            steps=steps,
            dwell=dwell,
            plant=m,
            state=state,
            fixed_axes=o.fixed_axes,
            pod_limit=o.pod_limit,
            execution=execution,
        )
        s = result.stats
        if o.power_limit and s["stage_peak_power_W"] > o.power_limit * (1.0 + 1e-7):
            raise AssertionError("Exceeded mechanical power")
        q = result.data["qpos"][-1, 7:]
        slack = readiness(self.conn, q)
        if slack["slack_fraction"] < self.reserve - 1e-6 or slack["final_clearance_m"] < self.gap - 1e-6:
            raise AssertionError(f"Insufficient terminal freedom {slack}")
        if self.options.reset and not plan.closed:
            raise AssertionError("Did not reset")
        for active, offset in [(o.lock_bends, 3), (self.lock_twist, 2)]:
            if (
                active
                and np.max(np.abs(result.data["qpos"][:, 7 + offset :: 4] - self.q0[offset::4])) > 1e-6
            ):
                raise AssertionError("Motion on a locked hinge")
        terms = o.weights.terms(s["propellant_kg"], s["positive_work_J"], s["duration_s"])
        s.update(
            slack,
            mode=candidate.kind,
            source=candidate.source,
            closed=plan.closed,
            cycles=plan.cycles,
            duty=plan.duty,
            lock_bends=o.lock_bends,
            lock_twist=self.lock_twist,
            reserve=self.reserve,
            loss_fuel=terms[0],
            loss_work=terms[1],
            loss_time=terms[2],
            loss=sum(terms),
            predicted_loss=candidate.cost,
            posture_penalty=self.posture_cost(q),
            peak_twist_change_deg=np.rad2deg(
                np.max(np.abs(result.data["qpos"][:, 9::4] - self.q0[2::4]))
            ),
            peak_bend_change_deg=np.rad2deg(
                np.max(np.abs(result.data["qpos"][:, 10::4] - self.q0[3::4]))
            ),
        )
        self.selected = candidate
        return result

    def run(self, name="flight", steps=1600, dwell=2.0, *, state=None, quick=False):
        if not self.candidates:
            self.search(quick)
        m = self.conn.m
        # Try candidates on a copy. Commit the entire accepted MuJoCo state
        # including time, velocities, quaternion and COM drift to the caller.
        for c in sorted(self.candidates, key=self.score):
            stream = None
            if state is not None:
                stream = mj.MjData(m)
                mj.mj_copyData(stream, m, state)
            try:
                r = self.verify(self.dense(c), name, steps, dwell, stream)
            except (AssertionError, ValueError, np.linalg.LinAlgError) as e:
                self.rejections.append(str(e))
                continue
            if stream is not None:
                mj.mj_copyData(state, m, stream)
            return r
        raise ValueError(f"Forward verification rejected the proposals. {self.rejections[-2:]}")
