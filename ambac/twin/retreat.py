"""A free-base lean-back, separation burn and continuous rearward departure.

World +X is the original heading. The turn may bank around the inertial
flight axis and crosses no Euler-angle singularity. Pitch, roll and moving
legs are reference trajectories only. No motion is imposed on the base.
"""

from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from .common import D2R, unit
from .effort import Vehicle
from .envelope import Envelope
from .flight import PERIOD as DT
from .flight import norm
from .path import Ref, ready
from .slew import step

# Symmetric design, with a large moment arm from soles to COM.
LEAN = 116.0
PUSH = D2R * np.array([-20, 24, 0, 30] * 2 + [8, 10, 0, 26, -3, 48] * 2)
AFT = np.array([-1.0, 0.0, 0.0])


def ray(deg):
    return Rotation.from_euler("y", deg, degrees=True).apply(AFT)


def trim(q=PUSH, angle=LEAN):
    """Balance both main and all eight sole nozzles with RCS valves shut."""
    plant = Vehicle("rx78", rcs_scale=0.0)
    e = Envelope(plant, q, 0.5)
    f, cmd = e.ray(ray(angle))
    levels = e.command(cmd)
    angles = plant.steering_axes.copy()
    return e.ids.copy(), angles, f / 60.0, levels


@dataclass
class Stage:
    seconds: float
    pitch: float
    roll: float
    stance: np.ndarray
    label: str
    gimbal: float = 1.0
    fold: tuple = ()


def angles(theta, phi):
    """R = Rx(bank) Ry(-lean), body angular velocity and derivative."""
    t, dt, ddt = theta.T
    r, dr, ddr = phi.T
    R = Rotation.from_euler("XY", np.column_stack([r, -t]))
    a = np.column_stack([np.cos(t), np.zeros_like(t), -np.sin(t)])
    w = dr[:, None] * a
    w[:, 1] -= dt
    alpha = ddr[:, None] * a - (dt * dr)[:, None] * np.column_stack(
        [np.sin(t), np.zeros_like(t), np.cos(t)]
    )
    alpha[:, 1] -= ddt
    return R, w, alpha


def flexion(parameters):
    tilt, hip, spread, knee, ankle, exponent = parameters
    u = np.polynomial.Polynomial([0.0, 1.0])
    peak = 3.0 / (3.0 + exponent)
    g = (u / peak) ** 3 * ((1.0 - u) / (1.0 - peak)) ** exponent
    x = D2R * np.array([tilt, 0.0, 0.0] + [0.0] * 8 + [hip, spread, 0.0, knee, 0.0, ankle] * 2)
    return g, x


class Plan:
    def __init__(self, stages, *, nozzles=None, vehicle="rx78"):
        self.stages = stages
        self.times = np.cumsum([0.0, *[s.seconds for s in stages]])
        self.T = self.times[-1]
        self.num = round(self.T / DT)
        hardware = vehicle if isinstance(vehicle, Vehicle) else Vehicle(vehicle)
        start = (
            D2R * np.asarray(hardware.data["reference_pose_deg"])
            if isinstance(vehicle, Vehicle)
            else ready()
        )
        self.initial = np.r_[0.0, 0.0, 0.0, start]
        self.targets = np.array(
            [self.initial, *[np.r_[s.pitch * D2R, s.roll * D2R, s.gimbal, s.stance] for s in stages]]
        )
        self.a = None
        if nozzles is None:
            nozzles = trim()
        self.ids, self.target, self.boost, self.levels = nozzles
        self.nominal = np.array([hardware.ports[i]["axis"] for i in self.ids])

    def motion(self, t):
        t = np.clip(np.atleast_1d(t), 0.0, self.T)
        i = np.clip(np.searchsorted(self.times, t, side="right") - 1, 0, len(self.stages) - 1)
        h = (self.times[i + 1] - self.times[i])[:, None]
        x = (t - self.times[i])[:, None] / h
        H, dh, d2h = step(x)
        diff = self.targets[i + 1] - self.targets[i]
        p, v, a = self.targets[i] + diff * H, diff * dh / h, diff * d2h / h**2
        for k, stage in enumerate(self.stages):
            if not stage.fold or not (i == k).any():
                continue
            mask = i == k
            pulse, shape = flexion(stage.fold)
            s = x[mask]
            p[mask] += pulse(s) * shape
            v[mask] += pulse.deriv()(s) * shape / h[mask]
            a[mask] += pulse.deriv(2)(s) * shape / h[mask] ** 2
        return p, v, a

    def directions(self, t):
        value = self.motion(t)[0][:, 2, None, None]
        return unit(self.nominal + value * (self.target - self.nominal))

    def basis(self, t):
        a, b, c = self.motion(t)
        theta, phi = np.stack([a[:, :2], b[:, :2], c[:, :2]], axis=-1).transpose(1, 0, 2)
        return (*angles(theta, phi), a[:, 3:], b[:, 3:], c[:, 3:])

    def sample(self, t, T):
        if abs(self.T - T) > 1.0e-7:
            raise ValueError("Mismatched clock")
        t = np.atleast_1d(t)
        idx = np.minimum(np.floor(t / DT + 1.0e-7).astype(int), self.num)
        h = (t - idx * DT)[:, None]
        a = self.a[idx]
        v = self.v[idx] + a * h
        p = self.p[idx] + 0.5 * h * (v + self.v[idx])
        return Ref(p, v, a, *self.basis(t))

    def integrate(self, a):
        self.a = np.vstack([a, np.zeros(3)])
        self.v = np.vstack([np.zeros(3), np.cumsum(a * DT, axis=0)])
        self.p = np.vstack([np.zeros(3), np.cumsum((self.v[:-1] + self.v[1:]) * (0.5 * DT), axis=0)])


class Exit(Plan):
    """Bend the flight path while banking. End velocity and thrust follow
    a new inertial bearing. Their alignment is a terminal constraint.
    """

    def __init__(
        self,
        azimuth,
        elevation,
        bank=10.0,
        over=16.0,
        *,
        direction=1.0,
        lean=8.0,
        open_s=0.8,
        tilt=LEAN,
        stance=PUSH,
        nozzles=None,
        vehicle="rx78",
        fold=None,
    ):
        self.azimuth = azimuth
        self.elevation = elevation
        self.over = over
        self.to_exit = Rotation.from_euler("ZY", [azimuth, elevation], degrees=True)
        self.exit_axis = self.to_exit.apply(AFT)
        super().__init__(
            [
                Stage(lean, tilt, 0.0, stance, "lean", fold=FOLD if fold is None else fold),
                Stage(open_s, tilt, 0.0, stance, "open"),
                Stage(bank, tilt, 180.0 * direction, stance, "curve"),
                Stage(2.0, tilt, 180.0 * direction, stance, "boost"),
            ],
            nozzles=nozzles,
            vehicle=vehicle,
        )

    def basis(self, t):
        R, w, alpha, *rest = super().basis(t)
        t = np.atleast_1d(t)
        length = self.stages[2].seconds
        u = np.clip((t - self.times[2]) / length, 0.0, 1.0)
        v = np.polynomial.Polynomial([0.0, 1.0])
        bump = 64.0 * v**3 * (1.0 - v) ** 3
        phase = step(u)
        extra = np.array([bump.deriv(i)(u) for i in range(3)])
        # Swing about the single world normal of the plane of the turn.
        # Turning a little past the exit direction lets the engines undo
        # the transverse component left by the initial rearward burn.
        angle = np.arccos(self.exit_axis @ AFT)
        if angle > 1.0e-8:
            normal = unit(np.cross(AFT, self.exit_axis))
            val = angle * phase + self.over * D2R * extra
            b = R.inv().apply(normal)
            spin = b * (val[1] / length)[:, None]
            alpha = alpha + b * (val[2] / length**2)[:, None] - np.cross(w, spin)
            w = w + spin
            R = Rotation.from_rotvec(val[0, :, None] * normal) * R
        return R, w, alpha, *rest


def horizon(
    plan,
    rig,
    *,
    reserve=0.92,
    distance=None,
    gate=None,
    limit=None,
    strict=False,
    terminal=True,
    no_advance=False,
    thrift=0.002,
    throttle=1.0,
    verbose=False,
    method="highs-ipm",
    entry_velocity=None,
    entry_state=None,
    mass_model=None,
    trimmed=False,
    infeasibility_check=None,
):
    """Optimize actual valve forces on a whole 25 Hz trajectory.

    Each time interval contributes linear rigid-body angular dynamics,
    supply limits and all motor effort inequalities. Translation remains
    free until constrained at entry, checkpoints and exit. No penalty acts
    as an actuator. The result is subsequently tracked by a new rollout.
    """
    from scipy.optimize import linprog
    from scipy.sparse import block_diag, csr_matrix, diags, eye, hstack, kron, vstack

    curved = isinstance(plan, Exit)
    exit_axis = plan.exit_axis if curved else AFT
    boost = plan.stages[-1].label == "boost"
    if boost and distance is not None:
        raise ValueError("A terminal acceleration cannot also stop")
    N = round(plan.times[-2] / DT) if boost else plan.num
    t = (np.arange(N) + 0.5) * DT
    active = rig.usable
    K = active.sum()
    r, w, alpha, q, v, a = plan.basis(t)
    rig.steering = plan
    G = []
    u = []
    M = []
    net = []
    mom = []
    bias = np.zeros((N, 3))
    for i, d in enumerate(plan.directions(t)):
        if mass_model is not None:
            # The reference point is the centre of the *initial* mass
            # distribution attached to the same moving links. Its acceleration
            # differs from force / current mass by a calculable kinematic term.
            bias[i] = r[i].apply(mass_model.advance(i, q[i], v[i], a[i], w[i], alpha[i]))
        rig.steering_axes = d
        x = rig.at(q[i], v[i], a[i], w[i], alpha[i])
        G.append(rig.M[6:, :3] @ x.n.T[:, active] / rig.mass - x.D[:, active])
        u.append(x.tau * 0.001)
        M.append(x.B[3:][:, active])
        net.append(x.B[:3][:, active] * (1000.0 / rig.mass))
        mom.append(x.w[3:] * 0.001)
    rig.steering_axes = None
    G, u, M, net, mom = map(np.array, (G, u, M, net, mom))
    force = r.as_matrix() @ net
    constant = rig.cap[active]
    bank = rig.bank * 0.001
    fractions = np.full(N, reserve)
    caps = fractions[:, None] * constant
    lower = np.zeros_like(caps)
    motors = rig.effort * 0.001 * reserve
    need = (abs(G) @ constant + abs(u) > motors).any(axis=0)

    def diagonal(blocks):
        return block_diag([csr_matrix(blocks[0]), *blocks[1:]], format="csr")

    B = diagonal(M)
    A = diagonal(force)
    U = eye(3 * N)
    J = diags(np.ones(3 * N - 3), -3, shape=U.shape)
    D = U - J
    # Unknowns are the kN valves, then end-of-step velocities and positions.
    eq = [
        hstack([B, csr_matrix((3 * N, 6 * N))]),
        hstack([-DT * A, D, csr_matrix(D.shape)]),
        hstack([csr_matrix(A.shape), -0.5 * DT * (U + J), D]),
    ]
    rhs = [mom.ravel(), DT * bias.ravel(), np.zeros(3 * N)]
    ub = kron(eye(N), rig.aux[active][None, :], format="csr")
    h = fractions * bank
    if np.any(need):
        L = diagonal(G[:, need, :])
        ub = vstack([ub, L, -L], format="csr")
        h = np.r_[h, (motors[need] - u[:, need]).ravel(), (motors[need] + u[:, need]).ravel()]
    ub = hstack([ub, csr_matrix((len(h), 6 * N))], format="csr")
    z = np.full((N, 3), np.inf)
    vl = -z.copy()
    vh = z.copy()
    pl = -z.copy()
    ph = z.copy()
    if strict:
        vl[:, 1:] = vh[:, 1:] = pl[:, 1:] = ph[:, 1:] = 0.0
    if no_advance:
        vh[:, 0] = -np.minimum(0.001, (t + DT) * 0.001)
    if limit is not None and not strict:
        pl[:, 1:] = -limit
        ph[:, 1:] = limit
    if curved:
        if distance is not None or gate is None or not terminal:
            raise ValueError("A curved departure needs a turn gate and terminal heading")
        jump = round(plan.times[gate[0]] / DT)
        # Until separation, remain in the corridor and remove cross-speed.
        vl[jump - 1, 1:] = vh[jump - 1, 1:] = 0.0
        pl[jump:, 1:] = -np.inf
        ph[jump:, 1:] = np.inf
        projection = plan.to_exit.as_matrix().T[1:]
        eq.append(hstack([csr_matrix((2, A.shape[1] + 3 * N - 3)), projection, csr_matrix((2, 3 * N))]))
        rhs.append(np.zeros(2))
    elif terminal:
        vl[-1, 1:] = vh[-1, 1:] = pl[-1, 1:] = ph[-1, 1:] = 0.0
    if gate is not None:
        index, m = gate
        j = round(plan.times[index] / DT) - 1
        ph[j, 0] = -m
    if entry_state is not None:
        if not curved or gate is None or entry_velocity is not None:
            raise ValueError(
                "An exact turn state requires a curved plan without a prescribed entry history"
            )
        p0, v0 = np.asarray(entry_state)
        if (
            p0.shape != (3,)
            or v0.shape != (3,)
            or not np.isfinite([p0, v0]).all()
            or (p0 < pl[j]).any()
            or (p0 > ph[j]).any()
            or (v0 < vl[j]).any()
            or (v0 > vh[j]).any()
        ):
            raise ValueError("Entry state violates turn gate")
        pl[j] = ph[j] = p0
        vl[j] = vh[j] = v0
    if entry_velocity is not None:
        # Fix the complete entry trajectory in the inertial frame. With a
        # shared start this fixes each interval's acceleration and position.
        vref = np.asarray(entry_velocity)
        if vref.ndim != 2 or vref.shape[1] != 3 or not len(vref) or len(vref) > N:
            raise ValueError("Expected one three-vector per prescribed interval")
        n = len(vref)
        if (
            not np.isfinite(vref).all()
            or np.any(vref < vl[:n] - 1.0e-7)
            or np.any(vref > vh[:n] + 1.0e-7)
        ):
            raise ValueError("Entry violates velocity limits")
        vl[:n] = vh[:n] = vref
    if distance is not None:
        vl[-1] = vh[-1] = 0.0
        if not isinstance(distance, str):
            pl[-1, 0] = ph[-1, 0] = -distance
    lo = np.concatenate([a.ravel() for a in [lower, vl, pl]])
    hi = np.concatenate([a.ravel() for a in [caps, vh, ph]])
    cost = np.r_[np.tile(rig.cost[active] * DT, N), np.zeros(6 * N)]
    if distance is None:
        cost *= thrift
        cost[-3 * N - 3 : -3 * N] = -exit_axis
        cost[-3] = 0.015
    elif isinstance(distance, str):
        cost *= 0.00001
        cost[-3] = 1.0 if distance == "maximum" else -1.0
    equality = vstack(eq, format="csr")
    rhs = np.concatenate(rhs)
    # An exactly fixed approach creates many degenerate rows. HiGHS'
    # interior-point solver can report an infeasible crossover even when
    # dual simplex satisfies the original, unchanged constraints.
    solvers = [method]
    if method == "highs-ipm" and (entry_velocity is not None or entry_state is not None):
        solvers.append("highs-ds")
    for solver in solvers:
        res = linprog(
            cost,
            A_ub=ub,
            b_ub=h,
            A_eq=equality,
            b_eq=rhs,
            bounds=np.c_[lo, hi],
            method=solver,
            options=dict(primal_feasibility_tolerance=1.0e-7, time_limit=12.0),
        )
        if res.success:
            err = max(
                abs(equality @ res.x - rhs).max(),
                (ub @ res.x - h).max(),
                (lo - res.x).max(),
                (res.x - hi).max(),
            )
            if err <= 1.0e-6:
                plan.solver = solver
                plan.max_violation = float(err)
                break
    else:
        if infeasibility_check is not None:
            # Bounds on every unknown, including unbounded LP columns.
            # The initial position and velocity are zero. Integrate an
            # absolute componentwise acceleration bound by the same time
            # grid. Cumulative right endpoints bound the trapezoids.
            a_max = np.abs(bias) + np.einsum("tij,tj->ti", np.abs(force), caps)
            v_max = np.cumsum(a_max, axis=0) * DT
            p_max = np.cumsum(v_max, axis=0) * DT
            extent = np.r_[caps.ravel(), v_max.ravel(), p_max.ravel()]
            infeasibility_check(equality, rhs, ub, h, lo, hi, extent)
        if not res.success:
            raise ValueError(str(res.message))
        raise ArithmeticError("Inaccurate thrust allocation")
    x = res.x[: N * K].reshape(N, K)
    acc = np.einsum("tij,tj->ti", force, x) + bias
    plan.commands = np.zeros((plan.num, rig.ng))
    plan.commands[:N, active] = x * 1000.0
    plan.minimum = {}
    if boost:
        f0 = np.where(rig.aux, 0.0, rig.caps) * throttle
        if trimmed:
            # The calibrated plant may be torque-limited before reaching
            # the rated thrust. Preserve caps and the full-power baseline.
            if (
                mass_model is not None
                or np.min(plan.levels) < 0
                or np.any(plan.levels[rig.aux])
                or np.max(plan.levels - rig.caps) > 0.0001
            ):
                raise ValueError("Invalid steady-state throttle")
            f0 = np.minimum(plan.levels, rig.caps) * throttle
            plan.sustained = f0.copy()
        elif norm(f0 - plan.levels * throttle) > 0.01:
            raise ValueError("Trim cannot support full power")
        actual = plan.basis([plan.T])[0][0].apply(ray(plan.stages[-1].pitch))
        if norm(exit_axis - actual) > 1.0e-7:
            raise ValueError("Bad boost attitude")
        plan.minimum = {j: f0 for j in range(N, plan.num)}
        plan.commands[N:] = f0
        if mass_model is None:
            sustain = np.tile(plan.boost * throttle * actual, (plan.num - N, 1))
        else:
            sustain = plan.full_acceleration[:, None] * throttle * actual
        acc = np.vstack([acc, sustain])
    plan.integrate(acc)
    if norm(res.x[-3:] - plan.p[N]) > 1.0e-4:
        raise ArithmeticError("Sparse trajectory constraint")
    if verbose:
        print(
            "pos,vel",
            plan.p[-1],
            plan.v[-1],
            "xs",
            plan.p[:, 0].max(),
            "side",
            norm(plan.p[:, 1:]).max(),
            "fuel",
            plan.commands.sum() * DT / 2157.0,
        )
    return plan


FOLD = (24, -24, 32, 36, -15, 3)
RESERVE = 0.935
CORRIDOR = 3.95
SETTLE = 1.6
DISTANCES = (10.0, 20.0, 25.0, 26.0, 27.0, 28.0, 29.0, 30.0, 31.0, 32.0, 35.0, 40.0, 60.0, 120.0)


def brake(stamps, fold=FOLD):
    a, b, c = stamps
    return Plan(
        [
            Stage(a, LEAN, 0.0, PUSH, "lean", fold=fold),
            Stage(b, LEAN - 180.0, 0.0, PUSH, "flip"),
            Stage(c, 0.0, 0.0, ready(), "recover", 0.0),
        ]
    )


def depart(name):
    a = 8.4 if name in ("plain", "matched") else 8.0
    moves = [Stage(a, LEAN, 0.0, PUSH, "lean", fold=() if name == "plain" else FOLD)]
    if name != "dash":
        moves.append(Stage(0.80, LEAN, 0.0, PUSH, "open"))
        if name in ("roll", "plain", "matched"):
            moves.append(Stage(8.0, LEAN, 180.0, PUSH, "roll"))
        elif name == "pitch":
            moves.extend([Stage(6.0, 180.0, 0.0, PUSH, "nose"), Stage(6.0, LEAN, 0.0, PUSH, "pitch")])
        else:
            raise ValueError(name)
    return Plan(moves + [Stage(2.0, LEAN, moves[-1].roll, PUSH, "boost")])


def stop_span(clock):
    values = []
    for key in ("minimum", "maximum"):
        try:
            a = horizon(
                brake(clock),
                Vehicle("rx78"),
                reserve=RESERVE,
                limit=CORRIDOR,
                distance=key,
                no_advance=True,
            )
        except (ValueError, ArithmeticError) as e:
            return dict(clock=clock, reason=str(e))
        values.append(float(-a.p[-1, 0]))
    return dict(clock=clock, minimum=values[0], maximum=values[1])


def clocks():
    return [
        (a, b, c)
        for a in (7.92, 8.0, 8.4, 8.8)
        for b in (5.2, 5.6, 6.0, 6.4, 7.2, 8.0)
        for c in (4.8, 5.2, 5.6, 6.0)
    ] + [(9.6, 8.0, 7.6), (10.0, 10.0, 8.0), (12.0, 12.0, 10.0)]


class Straight(Plan):
    """Optimistic upright benchmark with all nozzles, no other posture change.

    Spherical cone programs supply the two steady directions. Transition
    between them at a realizable gimbal rate. For those time-varying
    directions, the intersection of forward and reverse velocity envelopes
    provides the fastest straight transfer on the control grid.
    """

    def __init__(self, rig, T, parameters):
        ids, first, last, v1, v2 = parameters
        self.switch = round(T * v2 / (v1 + v2) / DT) * DT
        self.first = first
        self.last = last
        super().__init__(
            [
                Stage(self.switch, 0.0, 0.0, ready(), "direct", 0.0),
                Stage(T - self.switch, 0.0, 0.0, ready(), "brake", 0.0),
            ],
            nozzles=(ids, first, 0.0, np.zeros(rig.ng)),
        )

    def directions(self, t):
        t = np.atleast_1d(t)
        x = self.nominal.copy()[None]
        for start, duration, a, b in [
            (0.0, 1.0, self.nominal, self.first),
            (self.switch - 1.0, 2.0, self.first, self.last),
            (self.T - 1.0, 1.0, self.last, self.nominal),
        ]:
            x = x + step(np.clip((t - start) / duration, 0.0, 1.0))[0][:, None, None] * (b - a)
        return unit(x)


def straight(rig, distance, *, reserve=RESERVE):
    e = Envelope(rig, ready(), 0.5)
    powers = []
    axes = []
    for n in (AFT, -AFT):
        f, c = e.ray(n)
        powers.append(f * 1000.0 / rig.mass)
        e.command(c)
        axes.append(rig.steering_axes.copy())
    rig.steering_axes = None
    ideal = np.sqrt(2.0 * distance * np.sum(1.0 / np.array(powers)))
    T = np.ceil(ideal / np.sqrt(reserve) / DT) * DT
    rates = {}
    for _ in range(80):
        p = Straight(rig, T, (e.ids, *axes, *powers))
        rig.steering = p
        limits = []
        for d in p.directions((np.arange(p.num) + 0.5) * DT):
            key = d.round(10).tobytes()
            if key not in rates:
                rig.steering_axes = d
                rates[key] = [
                    reserve / rig.allocate(rig.at(ready(), accel=n), peak=True)[1] for n in (AFT, -AFT)
                ]
            limits.append(rates[key])
        rig.steering_axes = None
        lo, hi = np.asarray(limits).T
        v = np.minimum(np.r_[0.0, np.cumsum(lo) * DT], np.r_[np.cumsum(hi[::-1])[::-1] * DT, 0.0])
        if v.sum() * DT >= distance:
            low = 0.0
            high = v.max()
            for _ in range(56):
                mid = 0.5 * (low + high)
                if np.minimum(mid, v).sum() * DT >= distance:
                    high = mid
                else:
                    low = mid
            speed = np.minimum(high, v)
            p.integrate(np.diff(speed)[:, None] * AFT / DT)
            p.steady_caps = powers
            p.no_slew_s = float(ideal)
            return p
        T = round(T / DT + 1) * DT
    raise ArithmeticError("Unable to time upright retreat")
