"""Plan a deliberate one-off velocity change and/or turn by releasing mass.

Solve for joint *velocities*, never a fictitious impulse. Before release a
retrace along one shape coordinate returns the base to its initial attitude.
After release, integrate the actual floating inertia with its non-zero spin.
"""

from dataclasses import dataclass
from functools import cached_property

import numpy as np
from scipy.optimize import minimize, root
from scipy.spatial.transform import Rotation

from ..spatial import Connection
from .common import D2R
from .flight import norm
from .payload import freedom, motion


@dataclass
class Throw:
    plants: tuple
    q: np.ndarray
    sweep: float = 1.6
    wait: float = 1.6
    brake: float = 2.0
    margin: float = 0.07
    regularizer: float = 20000.0

    def __post_init__(self):
        rig, core, plate = self.plants
        K, r, R, E = freedom(rig, self.q)
        m = plate.body_mass.sum()
        h = rig.m.geom("shield").size
        inertia = R @ np.diag((h @ h - h * h) / 3.0) @ R.T
        self.delta = -m / core.mass * K[:3]
        # Angular momentum about the retained COM in kN m s.
        self.spin = -0.001 * m * (rig.mass / core.mass * np.cross(r, K[:3].T).T + inertia @ K[3:])
        self.E = E
        self.cost = E + np.eye(len(self.q)) * self.regularizer
        # f(s) = (s-1/2)[4s(1-s)]^3 has |f'|<=1.
        max_f = (6.0 / 7.0) ** 3 / np.sqrt(28.0)
        lo, hi = rig.range
        margin = np.minimum(self.q - lo, hi - self.q) - self.margin * (hi - lo)
        if np.min(margin) < -1.0e-9:
            raise ValueError("Initial pose has too little joint travel")
        self.bounds = np.minimum(0.965 * rig.speed, np.maximum(margin, 0.0) / (max_f * self.sweep))
        self.A = np.vstack([self.delta * 50.0, self.spin * 0.1])
        w = np.linalg.solve(self.cost, self.A.T)
        self.pinv = w @ np.linalg.inv(self.A @ w)

    @cached_property
    def connection(self):
        return Connection(self.plants[1].m)

    @cached_property
    def locked_inertia(self):
        return self.connection.matrices(self.q)[:, :3]

    def rates(self, velocity, H, bounded=True):
        """Minimize released-system kinetic energy plus a joint rate penalty."""
        goal = np.r_[np.asarray(velocity) * 50.0, H * 0.1]
        initial = self.pinv @ goal
        if bounded and (np.abs(initial) > self.bounds).any():
            Q = self.cost * 1.0e-5

            def objective(x):
                a = Q @ x
                return 0.5 * x @ a, a

            res = minimize(
                objective,
                initial,
                method="SLSQP",
                jac=True,
                bounds=np.c_[-self.bounds, self.bounds],
                constraints=dict(type="eq", fun=lambda x: self.A @ x - goal, jac=lambda x: self.A),
                options=dict(ftol=1.0e-10, maxiter=50),
            )
            if not res.success or norm(self.A @ res.x - goal) > 1.0e-7:
                raise ValueError("Requested release violates joint rate or travel limits")
            return res.x
        return initial

    @property
    def effective_s(self):
        return 0.5 * self.sweep + self.wait + 0.5 * self.brake

    def predict(self, rates, H, n=64):
        # R' = R [I(q)^(-1)(R^T H - B(q) q')]x. A pure moment changes
        # H linearly during braking. Use an RK4 integration on the unit
        # quaternion, and verify independently using held RCS commands.
        rest = self.wait + self.brake
        times = np.linspace(0.5 * self.sweep, self.sweep, 2 * n + 1)
        ref = motion(self.q, rates, times, 0.0, self.sweep)
        M, b = self.connection.momentum(ref.q, ref.dq)
        inv = np.linalg.inv(M)
        angular = -np.einsum("ijk,ik->ij", inv, b)
        idle = self.locked_inertia
        inv0 = np.linalg.inv(idle)
        zero = np.zeros(3)

        def deriv(q, I, w, h):
            x, y, z, r = q
            a, b, c = (
                I
                @ np.array(
                    [
                        (1 - 2 * (y * y + z * z)) * h[0]
                        + 2 * (x * y + r * z) * h[1]
                        + 2 * (x * z - r * y) * h[2],
                        2 * (x * y - r * z) * h[0]
                        + (1 - 2 * (x * x + z * z)) * h[1]
                        + 2 * (y * z + r * x) * h[2],
                        2 * (x * z + r * y) * h[0]
                        + 2 * (y * z - r * x) * h[1]
                        + (1 - 2 * (x * x + y * y)) * h[2],
                    ]
                )
                + w
            )
            return 0.5 * np.array(
                [
                    r * a + y * c - z * b,
                    r * b + z * a - x * c,
                    r * c + x * b - y * a,
                    -x * a - y * b - z * c,
                ]
            )

        rot = np.array([0.0, 0.0, 0.0, 1.0])
        # While joints hold, rescale time by the remaining angular momentum
        # fraction. This includes the wait plus half the braking time.
        for j in range(n + (n // 2 if rest else 0)):
            if j < n:

                def coeff(i, j=j):
                    return inv[2 * j + i], angular[2 * j + i]

                dt = 0.5 * self.sweep / n
            else:

                def coeff(i):
                    return inv0, zero

                dt = (self.wait + 0.5 * self.brake) / (n // 2)
            h = H * 1000.0
            a = deriv(rot, *coeff(0), h) * dt
            b = deriv(rot + 0.5 * a, *coeff(1), h) * dt
            c = deriv(rot + 0.5 * b, *coeff(1), h) * dt
            d = deriv(rot + c, *coeff(2), h) * dt
            rot += (a + 2 * b + 2 * c + d) / 6.0
            rot /= np.linalg.norm(rot)
        return Rotation.from_quat(rot)

    def plan(self, velocity, turn_deg=(0.0, 0.0, 0.0)):
        """A target rotation vector in degrees, not successive Euler turns."""
        target = Rotation.from_rotvec(np.asarray(turn_deg) * D2R)
        H0 = self.locked_inertia @ target.as_rotvec() * 0.001 / self.effective_s
        if norm(H0) > 0.0:
            if not self.brake > 0.0:
                raise ValueError("A nonzero turn requires braking to come to rest")

            def err(h):
                v = self.rates(velocity, h)
                return (target.inv() * self.predict(v, h)).as_rotvec()

            sol = root(err, H0, options=dict(xtol=1.0e-8))
            if norm(sol.fun) > 5.0e-7:
                raise ValueError("Cannot retarget turn")
            H = sol.x
        else:
            H = H0
        rates = self.rates(velocity, H)
        return rates, H


@dataclass
class KeepPath:
    """Coast between two opposite angular-acceleration pulses.

    For each attitude schedule, a sparse horizon LP freely redistributes
    translation over all valve intervals, matching both final displacement
    and velocity of the *retained* body. Joint angles are held throughout.
    """

    q: np.ndarray
    turn: np.ndarray
    pulse: float

    def rotational(self, t, T):
        t = np.atleast_1d(t)[:, None]
        b = self.pulse
        f = self.turn / (b * (T - b))
        a = np.minimum(t, b)
        c = np.maximum(0.0, np.minimum(t, T - b) - b)
        d = np.clip(t - (T - b), 0.0, b)
        angle = f * (0.5 * a * a + b * (c + d) - 0.5 * d * d)
        w = f * (a - d)
        alpha = f * ((t < b) * 1.0 - ((t >= T - b) & (t < T)) * 1.0)
        return Rotation.from_rotvec(angle), w, alpha

    def schedule(self, rig, velocity, goal, T, reserve=0.985):
        from scipy.optimize import linprog
        from scipy.sparse import csr_matrix, eye, kron, vstack

        from .flight import PERIOD as dt

        N = round(T / dt)
        xs = (np.arange(N) + 0.5) * dt
        R, w, alpha = self.rotational(xs, T)
        active = rig.usable
        cap = rig.cap[active] * reserve
        state = rig.at(self.q)
        B = state.B[:, active].copy()
        # Transformation from throttle kN to inertial acceleration.
        acc = R.as_matrix() @ B[:3] * (1000.0 / rig.mass)
        U = (acc * dt).transpose(1, 0, 2)
        M, Np = B.shape
        rotation = []
        loads = []
        for s, a in zip(w, alpha, strict=True):
            y = rig.at(self.q, omega=s, alpha=a)
            rotation.append(y.w[3:] * 0.001)
            loads.append(y.tau * 0.001)
        eq = vstack(
            [
                kron(eye(N), B[3:], format="csr"),
                csr_matrix(U.reshape(3, -1)),
                csr_matrix((U * (T - xs)[None, :, None]).reshape(3, -1)),
            ]
        )
        rhs = np.r_[np.ravel(rotation), velocity, goal]
        # Eliminate the translation acceleration from inverse dynamics.
        G = rig.M[6:, :3] @ B[:3] / rig.mass - state.D[:, active]
        limit = rig.effort * 0.001 * reserve
        loads = np.asarray(loads)
        rows = abs(G) @ cap + abs(loads).max(0) > limit
        C = np.vstack([rig.aux[active], G[rows], -G[rows]])
        ub = np.c_[
            np.full(N, rig.bank * 0.001 * reserve),
            limit[rows] - loads[:, rows],
            limit[rows] + loads[:, rows],
        ]
        response = linprog(
            np.tile(rig.cost[active], N),
            kron(eye(N), C, format="csr"),
            ub.ravel(),
            eq,
            rhs,
            bounds=np.column_stack([np.zeros(N * Np), np.tile(cap, N)]),
            method="highs",
        )
        if not response.success:
            raise ValueError(response.message)
        x = response.x.reshape(N, Np)
        f = self.a = np.einsum("tjk,tk->tj", acc, x)
        self.v = np.vstack([np.zeros(3), np.cumsum(f * dt, axis=0)])
        self.p = np.vstack([np.zeros(3), np.cumsum((self.v[:-1] + self.v[1:]) * (dt * 0.5), axis=0)])
        if max(norm(self.v[-1] - velocity), norm(self.p[-1] - goal)) > 1.0e-6:
            raise ArithmeticError("Translation constraints failed")
        return x.sum() * dt

    def sample(self, t, T):
        from .flight import PERIOD as dt
        from .path import Ref

        j = np.minimum(np.floor(np.atleast_1d(t) / dt + 1.0e-7).astype(int), len(self.a))
        delta = (t - j * dt)[:, None]
        a = np.vstack([self.a, np.zeros(3)])[j]
        v = self.v[j] + a * delta
        p = self.p[j] + 0.5 * delta * (self.v[j] + v)
        q = np.broadcast_to(self.q, (len(t), len(self.q)))
        return Ref(p, v, a, *self.rotational(t, T), q, q * 0.0, q * 0.0)


def keep_comparison(plants, q, velocity, turn_deg, seconds, *, sweep=1.6, resolution=5, selected=None):
    """Hold the shield, match linear/rotational targets and action time."""
    from .effort import Vehicle
    from .envelope import safe_limits
    from .flight import PERIOD, flight

    rig, core, plate = plants
    lim, _ = safe_limits(rig, q, 0.0)
    blocked = [rig.names[i] for i in np.flatnonzero(lim < 0.0)]
    full = Vehicle("rx78", model=rig.m, blocked=blocked, table=rig.table)
    T = seconds
    V = np.array(velocity, float)
    turn = np.array(turn_deg, float) * D2R
    # Prior to release the surviving subset COM is not the system COM.
    # Its arm is unchanged in the held-shield alternative. Match its
    # position after the maneuver as well as its inertial velocity.
    offset = -plate.body_mass.sum() / core.mass * freedom(rig, q)[1]
    position = V * (T - 0.5 * sweep)
    D = position + offset - Rotation.from_rotvec(turn).apply(offset)
    if selected:
        grid = [selected["pulse_s"]]
    elif np.any(turn):
        grid = [k * PERIOD for k in range(2, 1 + round(T / (2 * PERIOD)), 3)]
    else:
        grid = [T / 2]
    fits = []
    for b in grid:
        path = KeepPath(q, turn, b)
        try:
            cost = path.schedule(full, V, D, T)
        except ValueError:
            continue
        fits.append((float(cost), b, path))
    for impulse, b, path in sorted(fits):
        try:
            z, d = flight(full, path, T, resolution=resolution, settle=0.0, coast=4.0)
        except ValueError:
            continue
        R = Rotation.from_quat(z["qpos"][:, 3:7], scalar_first=True)
        omega = z["qvel"][:, 3:6]
        pos = z["com"] + R.apply(offset) - offset
        speed = z["velocity"] + R.apply(np.cross(omega, offset))
        cut = round(T / d["step_s"])
        err = norm(pos[cut] - position)
        vs = norm(speed[cut:] - V).max()
        theta = d["hold_error_deg"]
        if err > 1.0e-3 or vs > 1.0e-4 or max(theta, d["hold_rate_deg_s"]) > 0.005:
            continue
        info = {
            k: d[k]
            for k in (
                "fuel_kg",
                "work_kJ",
                "torque_frac",
                "jet_frac",
                "P_error_Ns",
                "H_error_Nms",
                "energy_error_J",
                "step_s",
                "hold_error_deg",
                "hold_rate_deg_s",
                "by_group",
            )
        }
        info.update(
            total_s=T,
            pulse_s=b,
            displacement_m=position.tolist(),
            position_error_m=err,
            velocity_error_m_s=vs,
            excluded=blocked,
            pass_count=len(fits),
            tests=len(grid),
            planned_kNs=impulse,
            passed=bool(
                max(d["energy_error_J"], d["P_error_Ns"], d["H_error_Nms"]) < 0.01
                and abs(z["qpos"][:, 7:] - q).max() < 1.0e-7
            ),
        )
        z["retained_displacement"] = pos
        z["retained_velocity"] = speed
        return z, info
    raise ValueError(f"No matched fixed-joint path ({len(fits)} feasible feedforward candidates)")
