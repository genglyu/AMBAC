"""Floating-base inverse dynamics and constrained, one-way jet allocation.

All public values are in SI, except the LP which uses kN/kN m. The 6-vector
is a body-frame force and a moment about the instantaneous system centre.
"""

from dataclasses import dataclass

import highspy
import mujoco as mj
import numpy as np

from .common import limits

ZERO = np.zeros(3)
REST = np.zeros(20)


class LP:
    """Reuse one single-threaded HiGHS instance for small dense problems."""

    def __init__(self):
        self.h = h = highspy.Highs()
        for name, value in [
            ("output_flag", False),
            ("small_matrix_value", 1.0e-11),
            ("threads", 1),
            ("presolve", "off"),
            ("solver", "simplex"),
            ("primal_feasibility_tolerance", 1.0e-9),
            ("dual_feasibility_tolerance", 1.0e-9),
            ("simplex_scale_strategy", 0),
        ]:
            h.setOptionValue(name, value)

    def solve(self, c, A, lo, hi, cap):
        m, n = A.shape
        i, j = np.nonzero(abs(A) > 1.0e-11)
        starts = np.r_[0, np.cumsum(np.bincount(i, minlength=m))].astype("i4")
        h = self.h
        code = h.passModel(
            n,
            m,
            len(j),
            2,
            1,
            0.0,
            np.asarray(c, float),
            np.zeros(n),
            np.asarray(cap, float),
            lo,
            hi,
            starts,
            j.astype("i4"),
            A[i, j],
            np.zeros(n, "i4"),
        )
        if code == highspy.HighsStatus.kError:
            raise RuntimeError("Invalid LP")
        h.run()
        if h.getModelStatus() != highspy.HighsModelStatus.kOptimal:
            raise ValueError("Infeasible jet demand")
        return np.asarray(h.getSolution().col_value)


@dataclass
class State:
    c: np.ndarray
    r: np.ndarray
    n: np.ndarray
    B: np.ndarray
    D: np.ndarray
    w: np.ndarray
    tau: np.ndarray


class Vehicle:
    def __init__(
        self,
        key,
        variant="native",
        blocked=(),
        rcs_scale=1.0,
        *,
        model=None,
        description=None,
        table=None,
    ):
        self.key = key
        if model is None and description is None and table is None:
            from .condition import assemble

            craft = assemble(key)
            model, description, table = craft.plant.model, craft.spec, craft.table
        if model is None or description is None or table is None:
            raise ValueError("A complete installation is required")
        self.data = description
        self.variant = variant
        self.blocked = tuple(blocked)
        self.m = m = model
        self.d = mj.MjData(m)
        self.ports = ports = self.data["ports"]
        self.names = [s["name"] for s in ports]
        self.ids = ids = np.array([m.site(v).id for v in self.names])
        self.bodies = m.site_bodyid[ids]
        self.ng = len(ports)
        self.mass = m.body_mass.sum()
        self.table = tree = table
        self.range, self.effort, self.speed = limits(tree)
        self.rest = np.zeros(m.nu)
        self.passive = np.zeros(m.nu, dtype=bool)
        if [m.joint(j + 1).name for j in range(m.nu)] != [j.name for j in tree]:
            raise ValueError("URDF joint order differs from actuator table")
        self.groups = groups = np.array([s["group"] for s in ports])
        self.aux = groups == "rcs"
        self.main = groups == "main"
        self.leg = ~(self.aux | self.main)
        self.caps = np.array([s["limit"] for s in ports], float)
        if variant not in ("native", "main", "rcs", "leg"):
            raise ValueError(f"Unsupported layout {key} / {variant}")
        if self.data.get("hand_vectoring"):
            self.aux &= ~np.isin(self.names, list(self.data["hand_vectoring"]))
        if variant in ("main", "rcs"):
            self.caps[self.leg] = 0
        if variant in ("leg", "rcs"):
            self.caps[self.main] = 0
        if rcs_scale < 0:
            raise ValueError("Invalid RCS multiplier")
        self.caps[self.aux] *= rcs_scale
        self.bank = self.data["budgets"]["rcs_total_N"] * rcs_scale
        if set(self.blocked) - set(self.names):
            raise ValueError(f"Unknown outlet on {key}")
        self.caps[np.isin(self.names, self.blocked)] = 0.0
        self.M = np.empty((m.nv, m.nv))
        self.ancestor = np.zeros((m.nu, len(ids)))
        idx = {m.jnt_bodyid[k + 1]: k for k in range(m.nu)}
        for col, b in enumerate(self.bodies):
            while b > 1:
                # Rigidly latched subassemblies retain inertia and sites but
                # no longer have a motor or an independent Jacobian row.
                if b in idx:
                    self.ancestor[idx[b], col] = 1
                b = m.body_parentid[b]
        self.lp = LP()
        self.zeros = np.zeros(3)
        self.cap = self.caps * 0.001
        self.usable = self.caps > 0
        self.cost = np.ones(len(ids))
        self.cost[self.aux] += 1.0e-5
        self.cost += np.arange(len(ids)) * 2.0e-8
        self.steering = None
        self.steering_axes = None
        self.swivel = None

    def points(self, d):
        """Current application points including displacement of a hinged bell."""
        loc = d.site_xpos[self.ids]
        if self.swivel is not None:
            idx = self.swivel.ids
            R = d.xmat[self.bodies[idx]].reshape(-1, 3, 3)
            shift = self.swivel.sites(self.steering_axes) - self.swivel.rest
            loc[idx] += (R @ shift[..., None])[..., 0]
        return loc

    def axes(self, d):
        """Return actual reaction axes, including any steering in the mounting link."""
        n = d.site_xmat[self.ids, 2::3]
        if self.steering_axes is not None:
            idx = self.steering.ids
            R = d.xmat[self.bodies[idx]].reshape(-1, 3, 3)
            n[idx] = (R @ self.steering_axes[..., None])[..., 0]
        return n

    def at(self, q, v=None, a=None, omega=ZERO, alpha=ZERO, accel=ZERO):
        m, d = self.m, self.d
        if v is None:
            v = self.rest
        if a is None:
            a = self.rest
        d.qpos[7:] = q
        d.qvel[3:6] = omega
        d.qvel[6:] = v
        mj.mj_fwdPosition(m, d)
        mj.mj_fwdVelocity(m, d)
        mj.mj_fullM(m, d, self.M)
        # The root translation acceleration follows from total linear force.
        F = self.mass * np.asarray(accel)
        rhs = d.qfrc_bias - d.qfrc_passive + self.M[:, 3:6] @ alpha + self.M[:, 6:] @ a
        rhs += self.M[:, :3] @ ((F - rhs[:3]) / self.mass)
        c = d.subtree_com[1].copy()
        w = np.concatenate([F, rhs[3:6] - np.cross(c, F)])
        r = self.points(d)
        n = self.axes(d)
        moment = np.cross(r - c, n)
        B = np.concatenate([n, moment], axis=1).T
        p, u = d.xanchor[1:], d.xaxis[1:]
        D = (u @ moment.T - np.cross(u, p - c) @ n.T) * self.ancestor
        return State(c, r, n, B, D, w, rhs[6:])

    def capacity(self, x, *, permitted=None):
        """Maximize the non-negative multiplier on a homogeneous wrench.

        This bounded primal formulation stays finite even if the signed
        authority along the ray is zero. The zero command is always feasible.
        Wrenches are in kN and kNm inside HiGHS.
        """
        if not np.isfinite(x.w).all() or np.linalg.norm(x.w) < 1e-9:
            raise ValueError("Expected a finite, nonzero direction")
        caps = self.cap if permitted is None else np.where(permitted, self.cap, 0.0)
        B = np.vstack([x.B, self.aux, -x.D])
        target = np.r_[-0.001 * x.w, 0.0, 0.001 * x.tau]
        A = np.column_stack((B, target))
        hi = np.r_[np.zeros(6), self.bank * 0.001, self.effort * 0.001]
        lo = np.r_[np.zeros(6), -np.inf, -self.effort * 0.001]
        result = self.lp.solve(np.r_[np.zeros(self.ng), -1.0], A, lo, hi, np.r_[caps, np.inf])
        amp = max(0.0, float(result[-1]))
        levels = np.maximum(result[:-1] * 1000.0, 0.0)
        tau = amp * x.tau - x.D @ levels
        if (
            not np.all(np.isfinite(result))
            or max(
                np.max(levels - 1000.0 * caps),
                levels[self.aux].sum() - self.bank,
                np.max(abs(tau) - self.effort, initial=0.0),
                np.max(abs(x.B @ levels - amp * x.w)),
            )
            > 1.0e-4
        ):
            raise ArithmeticError("Bounded ray residual")
        return levels, amp

    def allocate(self, x, *, peak=False, reserve=1.0, cost=None, permitted=None, minimum=None):
        """Minimize fuel at fixed supply, or the peak normalized valve load."""
        if not np.isfinite(x.w).all():
            raise ArithmeticError("Non-finite demand")
        if (
            minimum is None
            and np.linalg.norm(x.w) < 1.0e-9
            and (not peak or np.linalg.norm(x.tau) < 1.0e-9)
        ):
            if np.any(abs(x.tau) > self.effort * reserve):
                raise ValueError("Joint effort")
            return np.zeros(self.ng), 0.0
        B = x.B
        rhs = x.w * 0.001
        lo = hi = rhs
        c = self.cost if cost is None else cost
        ub = self.cap * reserve
        if permitted is not None:
            ub = np.where(permitted, ub, 0.0)
        bank = self.bank * 0.001 * reserve
        if peak:
            # Homogeneous in path acceleration. Include motor and bank peaks.
            A = np.column_stack(
                [
                    np.vstack([B, self.aux, np.eye(self.ng), -x.D, x.D]),
                    np.r_[np.zeros(6), -bank, -ub, -self.effort * 0.001, -self.effort * 0.001],
                ]
            )
            hi = np.r_[rhs, 0, np.zeros(self.ng), -x.tau * 0.001, x.tau * 0.001]
            lo = np.r_[rhs, np.full(len(hi) - 6, -np.inf)]
            c = np.r_[np.zeros(self.ng), 1.0]
            ub = np.r_[np.where(ub > 0.0, np.inf, 0), np.inf]
        else:
            # The omitted rows are proven redundant by the triangle inequality.
            need = abs(x.tau) + np.abs(x.D) @ self.caps * reserve >= self.effort
            A = np.vstack([B, self.aux, x.D[need]])
            hi = np.r_[rhs, bank, (x.tau[need] + self.effort[need]) * 0.001]
            lo = np.r_[rhs, -np.inf, (x.tau[need] - self.effort[need]) * 0.001]
        if minimum is not None:
            if peak:
                raise ValueError("Cannot fix minimum levels in a homogeneous allocation")
            base = np.asarray(minimum) * 0.001
            if base.shape != ub.shape or np.any((base < 0.0) | (base > ub + 1.0e-8)):
                raise ValueError("Requested plateau outside available supply")
            fixed = A @ base
            u = base + self.lp.solve(c, A, lo - fixed, hi - fixed, np.maximum(0.0, ub - base))
        else:
            u = self.lp.solve(c, A, lo, hi, ub)
        if peak:
            scale = u[-1]
            u = u[:-1]
        else:
            scale = 1.0
        u = np.maximum(0, u * 1.0e3)
        if (
            np.max(u - self.caps * scale * reserve) > 5.0e-4
            or u[self.aux].sum() > self.bank * reserve * scale + 5.0e-4
            or np.max(abs(B @ u - x.w)) > 5.0e-4 + np.linalg.norm(x.w) * 1.0e-7
            or np.max(abs(x.tau - x.D @ u) - self.effort * scale, initial=0.0) > 1.0e-3
        ):
            raise AssertionError(
                (
                    "Inconsistent allocation",
                    scale,
                    np.max(u - self.caps * scale * reserve),
                    u[self.aux].sum() - self.bank * reserve * scale,
                    np.max(abs(B @ u - x.w)),
                    np.max(abs(x.tau - x.D @ u) - self.effort * scale, initial=0.0),
                )
            )
        return u, scale

    def fire(self, d, levels):
        """Apply actual forces at the moving sites. No base actuator."""
        d.qfrc_applied.fill(0.0)
        loc = self.points(d)
        F = self.axes(d) * levels[:, None]
        for i in np.flatnonzero(levels):
            mj.mj_applyFT(self.m, d, F[i], self.zeros, loc[i], self.bodies[i], d.qfrc_applied)
        return loc, F
