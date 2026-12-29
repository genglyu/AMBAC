"""Constrained selection over geometric, RCS and simultaneous flights."""

from copy import copy
from dataclasses import dataclass, replace

import numpy as np
from scipy.optimize import brentq, minimize
from scipy.spatial.transform import Rotation as Rot

from .dynamics import MAX_THRUST
from .flight import fly
from .guidance import STRAIGHT, correct, finish, finish_seed, loop, seed, size
from .simulate import clearance
from .spatial import HIGH, LOW, NQ, ZERO, Arc, Connection, Maneuver, path, quaternion

M_REF = 10.0  # kg
E_REF = 250_000.0  # J
T_REF = 10.0  # s
DUTIES = (0.15, 0.30, 0.4, 0.5)


@dataclass(frozen=True)
class Weights:
    fuel: float = 1.0
    work: float = 1.0
    time: float = 1.0

    def __post_init__(self):
        if (
            min(self.fuel, self.work) < 0
            or self.time <= 0
            or not np.isfinite([self.fuel, self.work, self.time]).all()
        ):
            raise ValueError("Use non-negative fuel and work weights and a positive time weight")

    def terms(self, fuel, work, seconds):
        return (self.fuel * fuel / M_REF, self.work * work / E_REF, self.time * seconds / T_REF)

    def loss(self, fuel, work, seconds):
        return sum(self.terms(fuel, work, seconds))

    def period(self, estimates, minimum):
        """For a fixed path, impulse scales as 1/T and work as 1/T²."""
        fuel, work, time = self.terms(estimates["fuel"], estimates["work"], 1.0)

        def derivative(t):
            return time - fuel / t**2 - 2.0 * work / t**3

        if derivative(minimum) >= 0:
            return minimum
        high = max(minimum, 1.0)
        while derivative(high) < 0:
            high *= 2
        return brentq(derivative, minimum, high)


@dataclass(frozen=True)
class Options:
    weights: Weights = Weights()
    mode: str = "auto"  # auto, ambac, jets, hybrid
    reset: bool = True  # False allows bent arms/legs at rest
    cap: float = 1.0e5  # N m per motor
    rate: float = 90.0  # deg/s per joint
    refine: int = 0  # optional shape descent iterations
    lock_bends: bool = False  # ablation, still servoed at zero by motors
    fixed_axes: bool = False  # 6 fixed valves per pod, sharing the same supply
    multistart: bool = False  # refine every single-cycle RCS seed
    pod_limit: float = MAX_THRUST  # N per cluster
    power_limit: float | None = None  # summed positive mechanical power, W

    def __post_init__(self):
        if self.mode not in ("auto", "ambac", "jets", "hybrid"):
            raise ValueError("Unknown maneuver mode")
        if not (0 < self.cap and 0 < self.rate and np.isfinite(self.rate + self.cap)):
            raise ValueError("Limits must be finite and positive")
        if not isinstance(self.refine, int) or self.refine < 0:
            raise ValueError("Invalid optimization effort")
        for limit in (self.pod_limit, self.power_limit):
            if limit is not None and (limit <= 0 or not np.isfinite(limit)):
                raise ValueError("Power and thrust limits must be positive and finite")


@dataclass
class Candidate:
    plan: Maneuver
    kind: str
    lower_bound: float | None
    fuel: float
    work: float
    cost: float
    source: str

    def info(self):
        return dict(
            mode=self.kind,
            source=self.source,
            closed=self.plan.closed,
            cycles=self.plan.cycles,
            duty=self.plan.duty,
            min_time_s=self.lower_bound,
            duration_s=self.plan.duration,
            predicted_kg=self.fuel,
            predicted_J=self.work,
            predicted_loss=self.cost,
        )


class Mission:
    def __init__(self, goal, start=None, options=Options(), *, vehicle=None, motor_caps=None):
        self.start = Rot.identity() if start is None else start
        self.goal = goal
        self.relative = self.start.inv() * goal
        self.options = options
        self.conn = Connection(vehicle)
        self.ratings = options.cap
        if motor_caps is not None:
            names = [self.conn.m.actuator(i).name for i in range(self.conn.m.nu)]
            if set(motor_caps) != set(names):
                raise ValueError("Supply one torque rating for every named motor")
            self.ratings = np.asarray([motor_caps[name] for name in names], dtype=float)
            if self.ratings.shape != (len(names),) or not np.all(
                np.isfinite(self.ratings) & (self.ratings > 0)
            ):
                raise ValueError("Motor ratings must be finite and positive")
        self.candidates = []
        self.rejections = []
        self.selected = None

    def candidate(self, keys, count, duty, kind, source, n=80, guess=None):
        """Predict effort, solve timing, and retain a verifiable physical plan."""
        opts = self.options
        if opts.lock_bends:
            keys = keys.copy()
            keys[:, 2::3] = 0.0
        arc = Arc(self.conn, keys, n, duty)
        if np.any(arc.q < LOW - 1.0e-7) or np.any(arc.q > HIGH + 1.0e-7):
            raise ValueError("Exceeds planning joint envelope")
        if kind in ("ambac", "idle"):
            moment = ZERO
        else:
            target = Rot.from_rotvec(self.relative.as_rotvec() / count)
            moment = arc.correction(target, guess=guess)
        est = arc.measures(moment, fixed_axes=opts.fixed_axes, ratings=self.ratings)
        # Include reserve for between-sample maxima and servo corrections.
        floor = max(
            np.sqrt(est["utilization"]),
            est["rate"] / np.deg2rad(opts.rate),
            np.sqrt(est["force"] / opts.pod_limit),
            np.cbrt(est["peak_power"] / opts.power_limit) if opts.power_limit else 0.0,
        )
        period = opts.weights.period(est, max(0.01, floor * 1.007))
        duration = period * count
        fuel = count * est["fuel"] / period
        work = count * est["work"] / period**2
        plan = Maneuver(
            kind,
            float(duration),
            tuple(keys.ravel().tolist()),
            tuple(map(float, moment)),
            quaternion(self.goal),
            quaternion(self.start),
            count,
            duty,
        )
        return Candidate(
            plan,
            kind,
            float(count * floor),
            float(fuel),
            float(work),
            float(opts.weights.loss(fuel, work, duration)),
            source,
        )

    def add(self, keys, count, kind, source):
        for duty in DUTIES if kind in ("hybrid", "jets") else (0.5,):
            try:
                self.candidates.append(self.candidate(keys, count, duty, kind, source))
            except (ValueError, np.linalg.LinAlgError) as e:
                self.rejections.append(str(e))

    def search(self):
        """Coarse search includes distinct end constraints and thrust profiles."""
        self.candidates.clear()
        self.rejections.clear()
        self.selected = None
        target = self.relative
        if target.magnitude() < 1.0e-12:
            self.add(STRAIGHT, 1, "idle", "hold")
            return self.candidates
        mode = self.options.mode
        if mode in ("auto", "jets"):
            self.add(STRAIGHT, 1, "jets", "fixed")
        if mode in ("auto", "ambac"):
            if not self.options.reset:
                try:
                    self.add(finish(self.conn, target, self.options.lock_bends), 1, "ambac", "bend")
                except ValueError as e:
                    self.rejections.append(str(e))
            try:
                keys, count = loop(self.conn, target, lock_bends=self.options.lock_bends)
            except ValueError as e:
                # Preserve any available one-way or RCS alternatives.
                self.rejections.append(str(e))
                keys, count = None, 0
            accepted = False
            for repeat in sorted(
                {
                    count,
                    count + 1,
                    *[int(np.ceil(size(target) / x)) for x in (1.7, 1.35, 1.0, 0.65, 0.4)],
                }
            ):
                if keys is None:
                    break
                if repeat < count or (accepted and repeat > count + 1):
                    continue
                if accepted and count == 1 and size(target) <= 0.9:
                    break
                try:
                    k = (
                        keys
                        if repeat == count
                        else loop(self.conn, target, cycles=repeat, lock_bends=self.options.lock_bends)[
                            0
                        ]
                    )
                    if self.safe(k):
                        self.add(k, repeat, "ambac", "network")
                        accepted = True
                    else:
                        self.rejections.append(f"Clearance insufficient at {repeat} cycles")
                except ValueError as e:
                    self.rejections.append(str(e))
            if self.options.refine:
                for closed in [True] if self.options.reset else [True, False]:
                    subset = [
                        c for c in self.candidates if c.kind == "ambac" and c.plan.closed == closed
                    ]
                    if subset:
                        self.polish_geometric(min(subset, key=lambda c: c.cost))
        if mode in ("auto", "hybrid"):
            # A geometric phase in the goal direction plus the full vector
            # correction (not the addition of yaw, pitch and roll angles).
            norm = size(target)
            maximum = min(0.97, 1.2 / norm)
            for factor in (0.16, 0.43, 0.72, 1.0):
                partial = Rot.from_rotvec(target.as_rotvec() * (factor * maximum))
                self.add(seed(partial), 1, "hybrid", "network+pods")
            if norm > 1.35:
                # Multi-cycle joint contribution trades thrust for time.
                cycles = max(2, int(np.ceil(norm / 1.35)))
                partial = Rot.from_rotvec(target.as_rotvec() * (0.86 / cycles))
                self.add(seed(partial), cycles, "hybrid", "repeat+pods")
            if not self.options.reset:
                for factor in (0.32, 0.65, 0.92, 1.0):
                    r = Rot.from_rotvec(target.as_rotvec() * factor)
                    self.add(finish_seed(self.conn, r), 1, "hybrid", "bend+pods")

        if self.options.refine and mode in ("auto", "hybrid"):
            for closed in [True] if self.options.reset else [True, False]:
                subset = [
                    c
                    for c in self.candidates
                    if c.kind == "hybrid" and c.plan.closed == closed and c.plan.cycles == 1
                ]
                if subset:
                    # Different initial arm/leg amplitudes and firing times
                    # can settle in distinct local minima of the same loss.
                    starts = sorted(subset, key=lambda c: c.cost)
                    for trial in starts if self.options.multistart else starts[:1]:
                        self.polish(trial)
        self.candidates.sort(key=lambda c: c.cost)
        if not self.candidates:
            raise ValueError("No feasible trajectory proposed")
        return self.candidates

    def safe(self, keys, margin=0.01):
        m = self.conn.m
        q = path(keys, 320)[0]
        positions = np.broadcast_to(m.qpos0, (321, m.nq)).copy()
        positions[:, 7:] = q
        return clearance(m, positions, 1) > margin

    def bounds(self, n):
        return [
            (0.0, 0.0) if self.options.lock_bends and i % 3 == 2 else (lo, hi)
            for i, (lo, hi) in enumerate(zip(LOW, HIGH, strict=True))
        ] * n

    def polish_geometric(self, candidate):
        """Improve pure AMBAC while retaining all three end constraints."""
        p = candidate.plan
        target = Rot.from_rotvec(self.relative.as_rotvec() / p.cycles)
        k = np.array(p.keys).reshape(3, NQ)
        which = slice(0, 2) if p.closed else slice(2, 3)
        n = 2 if p.closed else 1

        def objective(flat):
            k[which] = flat.reshape(n, NQ)
            return self.candidate(k, p.cycles, 0.5, "ambac", "local", 40).cost

        def equality(flat):
            k[which] = flat.reshape(n, NQ)
            return (target.inv() * self.conn.geometric(k, 40)).as_rotvec()

        x = k[which].ravel().copy()
        opt = minimize(
            objective,
            x,
            method="SLSQP",
            bounds=self.bounds(n),
            constraints=[dict(type="eq", fun=equality)],
            options=dict(maxiter=self.options.refine, ftol=1.0e-7, eps=2.0e-6),
        )
        for scale in (1.0, 0.85, 0.5):
            k[which] = (x + (opt.x - x) * scale).reshape(n, NQ)
            try:
                tuned = correct(
                    self.conn, k, target, closed=p.closed, lock_bends=self.options.lock_bends
                )
            except ValueError:
                continue
            if self.safe(tuned):
                self.add(tuned, p.cycles, "ambac", "local")
                break

    def polish(self, candidate):
        """Optional local shape improvement using the actual task loss."""
        p = candidate.plan
        k = np.array(p.keys).reshape(3, NQ)
        n = 2 if p.closed else 1
        chosen = slice(0, 2) if p.closed else slice(2, 3)

        def objective(flat):
            k[chosen] = flat.reshape(n, NQ)
            try:
                return self.candidate(k, 1, p.duty, "hybrid", "local", 40, p.moment).cost
            except (ValueError, np.linalg.LinAlgError):
                return 1.0e5

        opt = minimize(
            objective,
            k[chosen].ravel().copy(),
            bounds=self.bounds(n),
            method="L-BFGS-B",
            options=dict(maxiter=self.options.refine, eps=3.0e-6, ftol=1.0e-7, maxls=10),
        )
        initial = np.array(p.keys).reshape(3, NQ)[chosen]
        for scale in (1.0, 0.94, 0.83, 0.65, 0.5):
            k[chosen] = initial + (opt.x.reshape(n, NQ) - initial) * scale
            if self.safe(k):
                self.add(k, 1, "hybrid", "local")
                break

    def dense(self, c):
        p = c.plan
        return self.candidate(
            np.array(p.keys).reshape(3, NQ), p.cycles, p.duty, c.kind, c.source, 640, p.moment
        )

    def verify(
        self, candidate, name="custom", steps=1600, dwell=2.0, *, plant=None, state=None, execution=None
    ):
        """Forward dynamics is the acceptance test, including the no-control hold."""
        opts = self.options
        plan = replace(candidate.plan, name=name)
        result = fly(
            plan,
            self.ratings,
            opts.rate,
            steps=steps,
            dwell=dwell,
            plant=copy(self.conn.m) if plant is None else plant,
            state=state,
            fixed_axes=opts.fixed_axes,
            pod_limit=opts.pod_limit,
            execution=execution,
        )
        s = result.stats
        if opts.power_limit and s["stage_peak_power_W"] > opts.power_limit * (1 + 1e-6):
            raise AssertionError("Positive mechanical power limit exceeded")
        costs = opts.weights.terms(s["propellant_kg"], s["positive_work_J"], s["duration_s"])
        if opts.lock_bends and np.max(np.abs(result.data["joint_deg"][:, 2::3])) > 1.0e-4:
            raise AssertionError("Unexpected elbow/knee travel")
        s.update(
            mode=candidate.kind,
            source=candidate.source,
            closed=plan.closed,
            lock_bends=opts.lock_bends,
            cycles=plan.cycles,
            duty=plan.duty,
            min_time_s=candidate.lower_bound,
            weight_fuel=opts.weights.fuel,
            weight_work=opts.weights.work,
            weight_time=opts.weights.time,
            loss_fuel=costs[0],
            loss_work=costs[1],
            loss_time=costs[2],
            loss=sum(costs),
            predicted_loss=candidate.cost,
        )
        self.selected = candidate
        return result

    def run(self, name="custom", steps=1600, dwell=2.0):
        if not self.candidates:
            self.search()
        shortlist = []
        left = self.candidates.copy()
        for c in self.candidates:
            if shortlist and c.cost > min(d.cost for d in shortlist) * 1.012:
                break
            left.pop(0)
            try:
                shortlist.append(self.dense(c))
            except (ValueError, np.linalg.LinAlgError) as e:
                self.rejections.append(str(e))
        for c in sorted(shortlist, key=lambda x: x.cost):
            try:
                return self.verify(c, name, steps, dwell)
            except AssertionError as e:
                self.rejections.append(str(e))
        # If the first choice violates an unmodeled constraint, retain the
        # next verified solution instead of silently exporting a failed run.
        for c in left:
            try:
                return self.verify(self.dense(c), name, steps, dwell)
            except (AssertionError, ValueError, np.linalg.LinAlgError) as e:
                self.rejections.append(str(e))
        raise ValueError(f"No candidate passed forward dynamics. {self.rejections[-2:]}")
