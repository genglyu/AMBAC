"""Shoulder side ports and the fixed-axis RCS of the O-20 free flyer.

Each column is a one-way valve. Its site z-axis denotes *reaction* force, not
exhaust. Inputs are kN and kN m in the LP, SI in the MuJoCo callback. The
main engines, soles and any former ideal 3-D gimbals are OFF in this mode.
"""

from dataclasses import dataclass
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.optimize import linprog
from scipy.spatial import ConvexHull

from .origin import num
from .origin_controls import DEST
from .simulate import clearance
from .soles import CAP, HOME, REFERENCE
from .soles import xml as soles_xml

OUT = DEST / "omni"
HALF_CONE = 5.0
GROUPS = ("back_l", "back_r", "calf_l", "calf_r", "shoulder_l", "shoulder_r")
SIDES = (("l", 1), ("r", -1))
NAMES = ("xp", "xm", "yp", "ym", "zp", "zm")
BASIS = np.repeat(np.eye(3), 2, axis=0) * np.tile([1, -1], 3)[:, None]


@dataclass(frozen=True)
class Valve:
    name: str
    group: int
    body: str
    outlet: tuple
    push: tuple


def valves(collar=False):
    """Paired axial outlets lie on the old RCS lines of action.

    On the backpack both feeds may serve the same lateral outlet. Forward
    exhaust uses a front hull port on the same line. The fixed shoulder
    alternative is a torso yoke at the neutral position of the moving nozzle.
    """
    for k, group in enumerate(GROUPS):
        tag, s = SIDES[k % 2]
        if k < 2:
            body = "trunk"
            center = (-2.53, s * 0.86, 2.70)
            ports = (-2.82, 1.42, -1.84, 1.84, 2.30, 5.57)
        elif k < 4:
            body = "shin_" + tag
            center = (-1.14, 0.0, -2.25)
            ports = (-1.26, 0.82, -0.12, 0.12, -2.37, -2.13)
        else:
            body = "trunk" if collar else "arm_" + tag
            point = (0.0, s * 3.70, 4.8) if collar else (0.0, s * 0.73, 0.0)
            yield Valve("side_" + tag, k, body, point, (0.0, float(-s), 0.0))
            continue
        for j, axis in enumerate(BASIS):
            pos = list(center)
            pos[j // 2] = ports[j]
            yield Valve(group + "_" + NAMES[j], k, body, tuple(pos), tuple(axis))


def xml(layout=REFERENCE, collar=False):
    root = ET.fromstring(soles_xml(layout, pitch=90))
    root.set("model", "O-20 shoulder verniers / " + ("collar" if collar else "arm"))
    for port in valves(collar):
        link = root.find(f".//body[@name='{port.body}']")
        ET.SubElement(
            link,
            "site",
            name="jet_" + port.name,
            pos=num(port.outlet),
            zaxis=num(port.push),
            size=".075",
        )
    ET.indent(root)
    return ET.tostring(root, encoding="unicode") + "\n"


def unit(vector):
    a = np.asarray(vector, float)
    if a.shape != (3,) or not np.all(np.isfinite(a)) or abs(a).max() == 0:
        raise ValueError("方向必须为三个有限分量，且不能全为零。")
    a = a / abs(a).max()
    return a / np.linalg.norm(a)


def lengths(v):
    return np.linalg.norm(v, axis=-1)


def separate(m, d, points, exhaust, *, degrees=HALF_CONE, extra=0.0, attempts=7):
    """Conservative separation of infinite exhaust cones and ALL convex covers.

    A unit normal n with n.e <= -sin(half_angle) bounds the entire cone by
    n.(x-p)<=0. Require the support interval of the cover along n to start
    strictly above that plane. Alternating projections merely suggest normals.
    Any unresolved pair vetoes the valve. No ray sampling or mount exclusion.
    """
    if not 0 <= degrees < 89:
        raise ValueError("Expected an exhaust half-angle in [0,89) degrees")
    if not np.allclose(lengths(exhaust), 1, atol=1.0e-10, rtol=0):
        raise ValueError("Invalid cone axis")
    a = np.deg2rad(degrees + 1.0e-6)
    sn, cs = np.sin(a), np.cos(a)
    kind = m.geom_type
    box = kind == mj.mjtGeom.mjGEOM_BOX
    cap = kind == mj.mjtGeom.mjGEOM_CAPSULE
    if not np.all(box | cap | (kind == mj.mjtGeom.mjGEOM_SPHERE)):
        raise ValueError("Unsupported collision shell")
    # Rows of R convert a local vector to world coordinates.
    R = d.geom_xmat.reshape(-1, 3, 3)
    centers = d.geom_xpos[None, :, :] - points[:, None, :]
    bound = np.full(centers.shape[:2], -np.inf)
    clearance_req = np.broadcast_to(extra, bound.shape)
    if np.any(clearance_req < 0):
        raise ValueError("A safety allowance must be nonnegative")
    j, g = np.indices(bound.shape).reshape(2, -1)
    y = centers[j, g]
    for _ in range(attempts):
        if not len(j):
            break
        e = exhaust[j]
        z = np.einsum("ij,ij->i", e, y)
        radial = y - z[:, None] * e
        radius = lengths(radial)
        line = z * cs + radius * sn
        w = radial / np.maximum(radius[:, None], 1.0e-30)
        n = cs * w - sn * e
        behind = line <= 0
        n[behind] = y[behind] / np.maximum(lengths(y[behind])[:, None], 1.0e-30)
        norm = lengths(n)
        good = (abs(norm - 1) < 1.0e-9) & (np.einsum("ij,ij->i", n, e) <= -np.sin(np.deg2rad(degrees)))
        center = centers[j, g]
        size = m.geom_size[g]
        axes = R[g]
        normal = np.einsum("ji,jik->jk", n, axes)
        h = np.where(
            box[g],
            (np.abs(normal) * size).sum(1),
            size[:, 0] * norm + np.where(cap[g], abs(normal[:, 2]) * size[:, 1], 0.0),
        )
        gap = np.einsum("ij,ij->i", n, center) - h
        bound[j, g] = np.maximum(bound[j, g], np.where(good, gap / np.maximum(norm, 1.0e-30), -np.inf))
        rest = bound[j, g] <= clearance_req[j, g] + 1.0e-8
        # A point on the cover is inside the cone, or its distance from the
        # cone is already within the requested buffer. No need to iterate it.
        proj = np.maximum(line, 0)[:, None] * (cs * e + sn * w)
        rest &= ((radius * cs > z * sn) | (z < 0)) & (lengths(y - proj) > clearance_req[j, g] + 1.0e-8)
        j, g = j[rest], g[rest]
        if not len(j):
            break
        off = proj[rest] - centers[j, g]
        local = np.einsum("ij,ijk->ik", off, R[g])
        size = m.geom_size[g]
        spine = np.zeros_like(local)
        spine[:, 2] = np.where(cap[g], np.clip(local[:, 2], -size[:, 1], size[:, 1]), 0)
        dst = local - spine
        near = spine + dst * np.minimum(1, size[:, 0] / np.maximum(lengths(dst), 1.0e-30))[:, None]
        near[box[g]] = np.clip(local[box[g]], -size[box[g]], size[box[g]])
        y = centers[j, g] + np.einsum("ijk,ik->ij", R[g], near)
    # A nearly grazing cone may converge slowly on a long, flat face.
    # Project the six face normals into the polar cone as additional tests.
    j, g = np.where((bound <= clearance_req + 1.0e-8) & box[None, :])
    if len(j):
        x = R[g] @ BASIS.T
        e = exhaust[j]
        z = np.einsum("ni,nik->nk", e, x)
        ortho = x - e[:, :, None] * z[:, None, :]
        w = ortho / np.maximum(1.0e-30, np.linalg.norm(ortho, axis=1)[:, None, :])
        n = np.where((z > -sn)[:, None, :], cs * w - sn * e[:, :, None], x)
        polar = np.einsum("ni,nik->nk", e, n) <= -np.sin(np.deg2rad(degrees))
        norms = np.linalg.norm(n, axis=1)
        good = (abs(norms - 1) < 1.0e-9) & polar
        h = (np.abs(R[g].transpose(0, 2, 1) @ n) * m.geom_size[g, :, None]).sum(1)
        delta = np.einsum("ni,nik->nk", centers[j, g], n) - h
        bound[j, g] = np.maximum(
            bound[j, g], np.max(np.where(good, delta / np.maximum(norms, 1.0e-30), -np.inf), axis=1)
        )
    return bound


@dataclass(frozen=True)
class Supply:
    shoulder: float = 1.0
    total: float = 4.0
    side: str = "both"

    def caps(self):
        if (
            self.side not in ("both", "left", "right")
            or not 0 <= self.shoulder <= 20
            or not 0 < self.total <= 44
        ):
            raise ValueError("Invalid valve supply limits")
        return np.r_[
            np.ones(4), self.shoulder * (self.side != "right"), self.shoulder * (self.side != "left")
        ]


class Bank:
    def __init__(self, m, collar=False):
        self.ports = tuple(valves(collar))
        self.sites = np.array([m.site("jet_" + p.name).id for p in self.ports], dtype=int)
        self.bodies = m.site_bodyid[self.sites].copy()
        self.groups = np.array([p.group for p in self.ports])
        self.hoses = (self.groups[None, :] == np.arange(6)[:, None]).astype(float)
        self.forces = np.zeros((len(self.sites), 3))
        self.base = m.body("trunk").id
        self.zero = np.zeros(3)
        self.collar = collar

    def axes(self, d):
        return d.site_xmat[self.sites, 2::3]

    def apply(self, m, d, u):
        d.qfrc_applied.fill(0.0)
        self.forces[:] = self.axes(d) * (u * 1000)[:, None]
        for j in np.flatnonzero(u):
            mj.mj_applyFT(
                m,
                d,
                self.forces[j],
                self.zero,
                d.site_xpos[self.sites[j]],
                self.bodies[j],
                d.qfrc_applied,
            )
        return 1000.0 * u.sum()


class Rig:
    def __init__(self, layout=REFERENCE, collar=False):
        self.layout = layout
        self.m = m = mj.MjModel.from_xml_string(xml(layout, collar))
        self.d = mj.MjData(m)
        self.bank = Bank(m, collar)
        self.mass = m.body_mass.sum()
        self.inertia = np.empty((m.nv, m.nv))

    def pose(self, q=HOME):
        m, d = self.m, self.d
        d.qpos[7:] = q
        d.qvel.fill(0.0)
        d.qfrc_applied.fill(0.0)
        mj.mj_fwdPosition(m, d)
        mj.mj_fwdVelocity(m, d)
        return d

    def gap(self, q):
        return clearance(self.m, self.pose(q).qpos[None], 1)

    def reserve(self, q):
        lo, hi = self.m.jnt_range[1:].T
        return np.min(np.minimum(q - lo, hi - q) / (hi - lo))

    def geometry(self, q=HOME, *, extra=0.0, degrees=HALF_CONE):
        d = self.pose(q)
        jets = self.bank
        positions = d.site_xpos[jets.sites]
        axes = jets.axes(d)
        force = axes.T
        moment = np.cross(positions - d.subtree_com[1], axes).T
        limits = separate(self.m, d, positions, -axes, degrees=degrees, extra=extra)
        # Generalized loads due to 1 kN per valve. Eliminate free acceleration
        # to obtain the actual holding torque required from each motor.
        mj.mj_fullM(self.m, d, self.inertia)
        loads = np.zeros((len(positions), self.m.nv))
        for i, b in enumerate(jets.bodies):
            mj.mj_applyFT(self.m, d, axes[i], jets.zero, positions[i], b, loads[i])
        compensation = (
            self.inertia[6:, :6] @ np.linalg.solve(self.inertia[:6, :6], loads[:, :6].T) - loads[:, 6:].T
        )
        return Geometry(
            force,
            moment,
            compensation,
            positions,
            d.subtree_com[1].copy(),
            limits - np.asarray(extra),
            jets,
        )


@dataclass
class Geometry:
    force: np.ndarray
    moment: np.ndarray
    holding: np.ndarray
    positions: np.ndarray
    center: np.ndarray
    clearance: np.ndarray
    bank: Bank

    @property
    def clear(self):
        return np.all(self.clearance > 1.0e-8, axis=1)

    def allocator(self, supply=Supply()):
        return Allocator(self, supply)


class Allocator:
    """Lossless conversion from valve levels to a wrench at the instantaneous COM."""

    def __init__(self, geom, supply):
        caps = supply.caps()
        self.geom = geom
        self.supply = supply
        self.ids = ids = np.flatnonzero(geom.clear & (caps[geom.bank.groups] > 0))
        self.W = np.vstack([geom.force, geom.moment])[:, ids]
        self.Q = geom.holding[:, ids]
        A = geom.bank.hoses[:, ids]
        groups = np.any(A, axis=1)
        self.A = A[groups]
        self.b = caps[groups]
        if self.b.sum() > supply.total:
            self.A = np.vstack([self.A, np.ones(len(ids))])
            self.b = np.r_[self.b, supply.total]
        # Skip only provably redundant holding constraints.
        motor = np.max(abs(self.Q), axis=1) * min(supply.total, self.b.sum()) > CAP / 1000
        if motor.any():
            Q = self.Q[motor]
            self.A = np.vstack([self.A, Q, -Q])
            self.b = np.r_[self.b, np.full(2 * len(Q), CAP / 1000.0)]

    def expand(self, x):
        levels = np.zeros(len(self.geom.bank.ports))
        levels[self.ids] = x
        return levels

    def solve(self, wrench, *, maximum=False):
        w = np.asarray(wrench, float)
        if w.shape != (6,) or not np.isfinite(w).all() or (maximum and not np.any(w)):
            raise ValueError("Invalid force/moment")
        if maximum:
            opt = linprog(
                np.r_[np.zeros(len(self.ids)), -1.0],
                np.pad(self.A, ((0, 0), (0, 1))),
                self.b,
                np.column_stack([self.W, -w]),
                np.zeros(6),
            )
            if not opt.success:
                raise ValueError(opt.message)
            return opt.x[-1], self.expand(opt.x[:-1])
        opt = linprog(np.ones(len(self.ids)), self.A, self.b, self.W, w)
        if not opt.success:
            raise ValueError("所需合力与合力矩超出当前姿势和供给的可行域。")
        return self.expand(opt.x)

    def radial(self, axis, torque=False):
        v = unit(axis)
        return self.solve(np.r_[np.zeros(3), v] if torque else np.r_[v, np.zeros(3)], maximum=True)

    def ball(self, torque=False, *, tolerance=1.0e-7, trace=False):
        """Bracket the origin-centered inradius of a 3-D projected polytope.

        Inner hull vertices have feasible valve allocations. A support LP in
        the nearest face normal gives a global upper bound. Stop when both
        bounds agree, including at the origin of a one-sided feasible set.
        """
        value, zero = (self.W[3:], self.W[:3]) if torque else (self.W[:3], self.W[3:])
        vertices = [np.zeros(3)]
        commands = [np.zeros(len(self.ids))]
        high = np.inf
        limiting = None
        dual = None

        def support(axis):
            nonlocal high, limiting, dual
            lp = linprog(
                -(axis @ value),
                self.A,
                self.b,
                zero,
                np.zeros(3),
                options={"dual_feasibility_tolerance": 1.0e-9, "primal_feasibility_tolerance": 1.0e-9},
            )
            if not lp.success:
                raise ArithmeticError(lp.message)
            vertices.append(value @ lp.x)
            commands.append(lp.x)
            if -lp.fun < high:
                high = -lp.fun
                limiting = axis.copy()
                dual = -np.r_[lp.ineqlin.marginals, lp.eqlin.marginals]

        for v in BASIS:
            support(v)
        for _ in range(300):
            v = np.array(vertices)
            if np.linalg.matrix_rank(v, tol=1.0e-8) < 3:
                normal = np.linalg.svd(v, full_matrices=False)[-1][-1]
                support(normal)
                support(-normal)
                low = 0.0
            else:
                faces = ConvexHull(v).equations
                closest = faces[faces[:, 3].argmax()]
                low = max(0.0, -closest[3])
                if high > low + tolerance:
                    support(closest[:3])
            if high <= low + tolerance:
                break
        else:
            raise ArithmeticError("Inradius failed to converge")
        if not np.isfinite(high) or high < low - 2.0e-7:
            raise ArithmeticError("Inconsistent radius interval")
        out = dict(
            lower=float(low),
            upper=float(max(high, low)),
            direction=limiting.tolist(),
            calls=len(commands) - 1,
        )
        if trace:
            out.update(allocations=[self.expand(u).tolist() for u in commands], dual=dual.tolist())
        return out
