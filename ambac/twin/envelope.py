"""Directional acceleration at constant body attitude and posture.

Static convex program in kN. Every movable jet is a single force in the
intersection of a circular cone and a ball. The other jets are one-way
segments. Sum of RCS throttles, holding moments and zero moment about the
actual combined COM are constrained. No mesh data enter the program.
"""

from itertools import product
from types import SimpleNamespace

import clarabel as cb
import fcl
import mujoco as mj
import numpy as np
from scipy.sparse import csc_matrix
from scipy.spatial import ConvexHull

from .authority import ForceSet
from .clearance import RADII, frames
from .common import D2R, unit
from .vector import Limits

DEFAULT_LIMITS = Limits()


def grid(level):
    """Nested icospheres with exact spherical face areas assigned to vertices."""
    t = (1.0 + np.sqrt(5.0)) * 0.5
    x = unit([np.roll([0.0, a, b * t], k) for a, b in product((-1, 1), repeat=2) for k in range(3)])
    for _ in range(level):
        tri = ConvexHull(x).simplices
        pairs = np.unique(
            np.sort(np.vstack([tri[:, [0, 1]], tri[:, [0, 2]], tri[:, [1, 2]]]), axis=1), axis=0
        )
        x = np.vstack([x, unit(x[pairs].sum(axis=1))])
    faces = ConvexHull(x).simplices
    a, b, c = x[faces].transpose(1, 0, 2)
    det = np.einsum("ij,ij->i", a, np.cross(b, c))
    reverse = det < 0
    faces[reverse] = faces[reverse][:, [0, 2, 1]]
    area = 2 * np.arctan2(abs(det), 1 + (a * b + b * c + c * a).sum(axis=1))
    w = np.bincount(faces.ravel(), np.repeat(area / 3.0, 3))
    if not np.isclose(w.sum(), 4.0 * np.pi, atol=1e-10, rtol=0):
        raise ArithmeticError("Ball quadrature is not normalized")
    return x, faces, w / (4.0 * np.pi)


def swept_cone(radius, half, angle=5.0, n=24):
    """Outer frustum of every 34 m plume in the allowed steering cap.

    Rotate all possible edge rays by the additional half angle. In an axial
    cross-section the shifted lower and upper endpoints and the supporting
    side line give a conservative outer bound, including the tilted exit.
    """
    a = angle * D2R
    d = half * D2R
    low = 0.032 * np.cos(d) - (radius + 0.032 * np.tan(a)) * np.sin(d)
    high = np.hypot(34.0, radius + 34.0 * np.tan(a))
    t = np.arange(n) * (2 * np.pi / n)
    lip = np.column_stack([np.cos(t), np.sin(t)]) / np.cos(np.pi / n)
    p = np.vstack(
        [
            np.column_stack(
                [lip * (radius * np.cos(a) / np.cos(a + d) + z * np.tan(a + d)), np.full(n, -z)]
            )
            for z in (low, high)
        ]
    )
    faces = [list(range(n)), list(reversed(range(n, 2 * n)))]
    for k in range(n):
        i = (k + 1) % n
        faces.append([k, n + k, n + i, i])
    encoded = [i for f in faces for i in (len(f), *f)]
    return fcl.CollisionObject(fcl.Convex(p, len(faces), encoded))


def safe_limits(rig, q, delay=0.5, limits=DEFAULT_LIMITS, *, debris=None):
    """Only use a cone whose full sweep clears the mechanical body boxes."""
    m = rig.m
    x = rig.at(q)
    basis = frames(x.n)
    boxes = []
    for i in range(m.ngeom):
        if m.geom_type[i] != mj.mjtGeom.mjGEOM_BOX:
            raise ValueError("Expected box plant")
        geom = fcl.CollisionObject(fcl.Box(*(2 * m.geom_size[i])))
        geom.setTransform(
            fcl.Transform(rig.d.geom_xmat[i].reshape(3, 3).copy(), rig.d.geom_xpos[i].copy())
        )
        boxes.append(geom)
    if debris is not None:
        p, R, size = debris
        obj = fcl.CollisionObject(fcl.Box(*size))
        obj.setTransform(fcl.Transform(R.copy(), p.copy()))
        boxes.append(obj)
    slew = np.where(rig.main, limits.main_deg_s, limits.leg_deg_s)
    desired = np.minimum(np.where(rig.main, limits.main_deg, limits.leg_deg), slew * delay)
    desired[~rig.usable | rig.aux] = 0.0
    if rig.data.get("prepared_main_deg"):
        # This ablation uses a fixed, pre-aimed main nozzle, not another
        # 15-degree gimbal around the shifted reference direction.
        desired[rig.main] = 0.0
    maximum = desired.copy()
    log = {}
    request = fcl.CollisionRequest(num_max_contacts=1, enable_contact=False)
    for i in np.flatnonzero(rig.usable):

        def obstacle(deg, i=i):
            radius = rig.ports[i].get("radius_m", RADII[rig.groups[i]])
            if "archive_sha256" in rig.data:
                # The independent in-flight audit uses a circumscribed
                # 16-gon. Bound its vertices at any roll, not just the
                # inscribed circle. Critical at the skirt of the MSN-02.
                sec = 1.0 / np.cos(np.pi / 16)
                cone = swept_cone(radius * sec, deg, angle=np.arctan(np.tan(5 * D2R) * sec) / D2R)
            else:
                cone = swept_cone(radius, deg)
            cone.setTransform(fcl.Transform(basis[i].copy(), x.r[i].copy()))
            for j, box in enumerate(boxes):
                if fcl.collide(box, cone, request, fcl.CollisionResult()):
                    return m.geom(j).name if j < m.ngeom else "free_shield"
            return None

        hit = obstacle(desired[i])
        if hit is None:
            continue
        if obstacle(0.0) is not None:
            maximum[i] = -1.0
        else:
            lo, hi = 0.0, desired[i]
            for _ in range(17):
                mid = (lo + hi) * 0.5
                if obstacle(mid):
                    hi = mid
                else:
                    lo = mid
            maximum[i] = np.floor(lo * 100.0) * 0.01
        log[rig.names[i]] = dict(obstacle=hit, wanted=float(desired[i]), limit=float(maximum[i]))
    return maximum, log


class Envelope:
    """Reusable SOCP with independent directional and support oracles."""

    radius = ForceSet.radius

    def __init__(self, rig, q, delay=0.5, limits=DEFAULT_LIMITS, *, debris=None):
        self.rig = rig
        self.q = q
        self.delay = delay
        self.half, self.obstructions = safe_limits(rig, q, delay, limits, debris=debris)
        fixed = self.locked = np.flatnonzero((self.half == 0) & rig.usable)
        swivel = self.ids = np.flatnonzero(self.half > 0)
        x = rig.at(q)
        self.nominal = x.n.copy()
        self.mount = rig.d.xmat[rig.bodies].reshape(-1, 3, 3).copy()
        self.lever = x.r - x.c
        self.axis = frames(x.n)
        # The movable controls are 3-D vectors in the chassis frame.
        source = np.r_[fixed, np.repeat(swivel, 3)]
        n = np.vstack([x.n[fixed], np.tile(np.eye(3), (len(swivel), 1))])
        self.N = len(n)
        M = np.cross(self.lever[source], n)
        u = rig.d.xaxis[1:]
        D = (u @ M.T - np.cross(u, rig.d.xanchor[1:] - x.c) @ n.T) * rig.ancestor[:, source]
        self.B = np.vstack([n.T, M.T])
        self.G = rig.M[6:, :3] @ n.T / rig.mass - D
        idx = np.eye(self.N)[: len(fixed)]
        side = np.vstack([-idx, idx, rig.aux[source], self.G, -self.G])
        h = np.r_[
            np.zeros(len(fixed)),
            rig.cap[fixed],
            rig.bank * 0.001,
            rig.effort * 0.001,
            rig.effort * 0.001,
        ]
        vectors = []
        rhs = []
        cones = []
        for j, i in enumerate(swivel):
            # slack = [cap, fx, fy, fz] in Q4 and [tan(half)*axial,
            # tangent1,tangent2] in Q3.
            V = np.eye(self.N)[len(fixed) + 3 * j : len(fixed) + 3 * j + 3]
            A = self.axis[i].T @ V
            vectors.append(-np.vstack([np.zeros(self.N), V, A[2] * np.tan(self.half[i] * D2R), A[:2]]))
            rhs.extend([rig.cap[i], 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
            cones.extend([cb.SecondOrderConeT(4), cb.SecondOrderConeT(3)])
        terms = np.vstack([self.B[3:], side, *vectors])
        bound = np.r_[np.zeros(3), h, rhs]
        self.inequalities = (terms[3:], bound[3:], len(h))
        nonzero = [cb.NonnegativeConeT(len(h)), *cones]
        settings = cb.DefaultSettings()
        settings.verbose = False
        settings.max_threads = 1
        settings.presolve_enable = False
        settings.tol_feas = 1.0e-9
        settings.tol_gap_abs = 1.0e-9
        settings.tol_gap_rel = 1.0e-9
        self.solver = cb.DefaultSolver(
            csc_matrix((self.N, self.N)),
            -self.B[0],
            csc_matrix(terms),
            bound,
            [cb.ZeroConeT(3), *nonzero],
            settings,
        )
        # The last three nonzero entries of the last column store -direction.
        K = np.pad(np.vstack([self.B[:3], terms]), ((0, 0), (0, 1)))
        K[:3, -1] = -1.0
        self.A = csc_matrix(K)
        self.ray_solver = cb.DefaultSolver(
            csc_matrix((self.N + 1, self.N + 1)),
            np.r_[np.zeros(self.N), -1.0],
            self.A,
            np.r_[np.zeros(3), bound],
            [cb.ZeroConeT(6), *nonzero],
            settings,
        )
        self.max_gap = 0.0
        self.almost = 0

    def solve(self, solver, scale=1.0):
        a = solver.solve()
        if a.status not in (cb.SolverStatus.AlmostSolved, cb.SolverStatus.Solved):
            raise ArithmeticError(f"SOCP status {a.status}")
        x = np.array(a.x)
        # A small objective gap does not imply absolute feasibility. On
        # large thrust budgets a nearly tangent ray can leave a significant
        # residual on a valve or its shared manifold. Retry a different
        # scaling before retaining the candidate. Units here are kN, kN m.
        if a.status == cb.SolverStatus.AlmostSolved or a.r_prim > 1.0e-10:
            matrix, bound, cut = self.inequalities
            slack = bound - matrix @ x[: self.N]
            cones = slack[cut:].reshape(-1, 7)
            if (
                np.min(slack[:cut]) < -1.0e-5
                or np.any(np.linalg.norm(cones[:, 1:4], axis=1) > cones[:, 0] + 1.0e-5)
                or np.any(np.linalg.norm(cones[:, 5:7], axis=1) > cones[:, 4] + 1.0e-5)
            ):
                raise ArithmeticError("Absolute cone residual too large")
        return (
            x,
            abs(a.obj_val - a.obj_val_dual) * scale,
            a.status == cb.SolverStatus.AlmostSolved,
        )

    def support(self, n):
        best = None
        for scale in (1.0, 0.3, 3.0, 0.75, 1.5, 5.0, 0.1, 10.0):
            self.solver.update(q=-(n @ self.B[:3]) / scale)
            try:
                v, gap, approx = self.solve(self.solver, scale)
            except ArithmeticError:
                continue
            if best is None or gap < best[0]:
                best = (gap, v, approx)
            if gap < 5.0e-6:
                break
        if best is None:
            raise ArithmeticError("No feasible support point")
        gap, v, approx = best
        self.max_gap = max(self.max_gap, gap)
        self.almost += int(approx)
        return self.B[:3] @ v, v

    def ray(self, n):
        # Directions nearly tangent to a control-cone edge can be poorly
        # conditioned. Rescale only the free scalar coordinate and keep the
        # solution with the tightest certified primal/dual gap.
        best = None
        for scale in (
            1.0,
            0.3,
            3.0,
            10.0,
            0.07,
            20.0,
            0.5,
            0.9,
            1.2,
            1.5,
            2.0,
            4.0,
            0.4,
            0.6,
            6.0,
            0.25,
            8.0,
            0.2,
            12.0,
            30.0,
        ):
            self.A.data[-3:] = -n * scale
            self.ray_solver.update(A=self.A.data)
            try:
                v, gap, approx = self.solve(self.ray_solver, scale)
            except ArithmeticError:
                continue
            v[-1] *= scale
            if best is None or gap < best[0]:
                best = (gap, v, approx)
            if gap < 5.0e-6 and (not approx or scale == 20.0):
                break
        if best is None:
            raise ArithmeticError("No feasible ray")
        gap, v, approx = best
        self.max_gap = max(self.max_gap, gap)
        self.almost += int(approx)
        return v[-1], v[:-1]

    def unpack(self, z):
        """Net jet vectors in kN, including zeros for disabled channels."""
        f = np.zeros((*z.shape[:-1], self.rig.ng, 3))
        f[..., self.locked, :] = z[..., : len(self.locked), None] * self.nominal[self.locked]
        f[..., self.ids, :] = z[..., len(self.locked) :].reshape(*z.shape[:-1], len(self.ids), 3)
        return f

    def command(self, v):
        """Realize the SOCP result using the same gimbal representation as flight."""
        f = self.unpack(v)
        u = 1000.0 * np.linalg.norm(f, axis=1)
        n = self.nominal.copy()
        active = u > 1.0e-3
        n[active] = 1000.0 * f[active] / u[active, None]
        rig = self.rig
        rig.steering = SimpleNamespace(ids=self.ids)
        rig.steering_axes = np.einsum("nji,nj->ni", self.mount[self.ids], n[self.ids])
        u[~active] = 0.0
        return u

    def check(self, n, values, z):
        f = self.unpack(z)
        r = self.rig
        u = np.linalg.norm(f, axis=-1)
        # Closed form nearest-axis cone inequalities also handle unlit jets.
        axial = (f * self.nominal).sum(axis=-1)
        off = np.linalg.norm(f - axial[..., None] * self.nominal, axis=-1)
        cone = off - axial * np.tan(np.maximum(0.0, self.half) * D2R)
        wrench = z @ self.B.T
        vals = dict(
            force_N=1000 * np.max(abs(f.sum(-2) - n * values[:, None])),
            moment_Nm=1000 * np.max(abs(np.cross(self.lever, f).sum(-2))),
            cone_N=1000 * max(0.0, np.max(cone), np.max(-axial)),
            cap_N=1000 * max(0.0, np.max(u - r.cap), np.max(u[:, r.aux].sum(1) - r.bank * 0.001)),
            torque_ratio=np.max(abs(z @ self.G.T) * 1000.0 / r.effort),
            dual_gap_N=1000 * self.max_gap,
            almost_solved=self.almost,
        )
        if (
            max(vals[k] for k in ("force_N", "moment_Nm", "cone_N", "cap_N", "dual_gap_N")) > 0.03
            or vals["torque_ratio"] > 1.000001
        ):
            raise ArithmeticError(vals)
        if not np.allclose(wrench[:, :3], f.sum(-2), atol=1e-9):
            raise AssertionError("Jet aggregation")
        return vals


def strongest(field, tolerance=0.005):
    """Bracket max ||F|| by inner points and intersecting support planes."""
    from scipy.spatial import HalfspaceIntersection

    lower = 0.0
    planes = []
    for n in np.vstack([np.eye(3), -np.eye(3)]):
        f, v = field.support(n)
        planes.append(np.r_[n, -n @ f])
        if np.linalg.norm(f) > lower:
            lower = np.linalg.norm(f)
            best = f.copy()
    for _ in range(1500):
        vertices = HalfspaceIntersection(np.array(planes), np.zeros(3)).intersections
        radii = np.linalg.norm(vertices, axis=1)
        upper = max(lower, float(max(radii)))
        if upper - lower < tolerance:
            break
        n = unit(vertices[radii.argmax()])
        f, v = field.support(n)
        planes.append(np.r_[n, -n @ f])
        if np.linalg.norm(f) > lower:
            lower = np.linalg.norm(f)
            best = f.copy()
    else:
        raise ArithmeticError("Maximum force hull iteration limit")
    return dict(lower_kN=lower, upper_kN=upper, direction=unit(best).tolist(), supports=len(planes))
