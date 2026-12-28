"""A local controllability certificate at READY for the ideal O-16 mechanism.

The integer intervals below enclose the exact real calculation with the
compiled model's binary64 entries treated as input constants. Only the choice
of a separating normal uses a floating-point proximity query. We subsequently
verify the normal, unit bound and separation by interval projection.
"""

from dataclasses import dataclass
from math import factorial

import mujoco as mj
import numpy as np

from .origin import READY, dexterous
from .origin_controls import DEST
from .origin_study import write_json
from .simulate import shell_pairs

SCALE = 10**46
GROUPS = {
    name: (k, k + 1, k + 3)
    for k, name in zip(range(0, 16, 4), ("left_arm", "right_arm", "left_leg", "right_leg"), strict=True)
}


@dataclass(frozen=True, slots=True)
class Interval:
    lo: int
    hi: int

    def __post_init__(self):
        if type(self.lo) is not int or type(self.hi) is not int or self.lo > self.hi:
            raise ValueError("Incorrect integer bounds")

    def __add__(self, other):
        if isinstance(other, np.ndarray):
            return NotImplemented
        b = exact(other)
        return Interval(self.lo + b.lo, self.hi + b.hi)

    __radd__ = __add__

    def __neg__(self):
        return Interval(-self.hi, -self.lo)

    def __sub__(self, other):
        if isinstance(other, np.ndarray):
            return NotImplemented
        return self + (-exact(other))

    def __rsub__(self, other):
        return -self + other

    def __mul__(self, other):
        if isinstance(other, np.ndarray):
            return NotImplemented
        b = exact(other)
        ends = self.lo * b.lo, self.lo * b.hi, self.hi * b.lo, self.hi * b.hi
        return Interval(min(ends) // SCALE, -((-max(ends)) // SCALE))

    __rmul__ = __mul__

    def reciprocal(self):
        if self.lo <= 0 <= self.hi:
            raise ZeroDivisionError("Interval contains zero")
        return Interval(SCALE**2 // self.hi, -((-(SCALE**2)) // self.lo))

    def __abs__(self):
        return Interval(max(0, self.lo, -self.hi), max(self.hi, -self.lo))

    def __float__(self):
        return (self.lo + self.hi) / (2 * SCALE)

    def bounds(self):
        # Decimal strings, so reading the JSON cannot lose endpoint precision.
        return [str(self.lo), str(self.hi)]


def exact(value):
    if isinstance(value, Interval):
        return value
    if isinstance(value, (int, np.integer)):
        n, d = int(value), 1
    else:
        n, d = float(value).as_integer_ratio()
    return Interval(n * SCALE // d, -((-n * SCALE) // d))


def vec(values):
    return np.array([exact(v) for v in values], dtype=object)


def zero():
    return vec([0, 0, 0])


EYE = np.diag(vec([1, 1, 1]))


def cross(a, b):
    return np.array(
        [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]], dtype=object
    )


def skew(u):
    return np.stack([cross(u, e) for e in EYE], axis=1)


def det(M):
    return M[0] @ cross(M[1], M[2])


def inv(M):
    cols = np.stack([cross(M[i], M[(i + 1) % 3]) for i in (1, 2, 0)], axis=1)
    return cols * det(M).reciprocal()


def trig(angle):
    """Enclose sin and cos via order 38 Taylor polynomials on [-1,1]."""
    x = exact(angle)
    if abs(x).hi > SCALE:
        raise ValueError("Angle outside the Taylor remainder bound")
    term = exact(1)
    terms = [term]
    for k in range(1, 39):
        term = term * x * exact(k).reciprocal()
        terms.append(term)
    r = (SCALE + factorial(39) - 1) // factorial(39)
    err = Interval(-r, r)
    return tuple(sum(terms[j::4]) - sum(terms[j + 2 :: 4]) + err for j in (1, 0))


def turn(axis, angle):
    S = skew(axis)
    s, c = trig(angle)
    return EYE + S * s + (S @ S) * (1 - c)


def attitude(q):
    w, *v = vec(q)
    S = skew(v)
    # The normalized rotation is rational even with unnormalized inputs.
    return EYE + (S * w + S @ S) * (2 * (vec(q) @ vec(q)).reciprocal())


def configuration(m):
    """Body frames, joint screw axes, and body inertias in trunk axes."""
    if not (
        m.nu == 16
        and m.nv == 22
        and m.njnt == 17
        and m.jnt_type[0] == mj.mjtJoint.mjJNT_FREE
        and m.jnt_bodyid[0] == 1
        and np.all(m.body_mass[1:] > 0)
        and np.all(m.body_inertia[1:] > 0)
        and np.all(m.dof_armature[:6] == 0)
        and np.all(m.dof_armature[6:] > 0)
        and np.all(m.actuator_ctrlrange[:, 0] < 0)
        and np.all(m.actuator_ctrlrange[:, 1] > 0)
        and m.neq == 0
        and m.ntendon == 0
        and m.opt.density == 0
        and m.opt.viscosity == 0
        and np.all(m.jnt_type[1:] == mj.mjtJoint.mjJNT_HINGE)
        and np.all(m.jnt_pos[1:] == 0)
        and np.all(m.qpos0[7:] == 0)
        and np.all(m.body_quat == [1, 0, 0, 0])
        and np.all(m.geom_quat == [1, 0, 0, 0])
        and np.all(m.dof_damping == 0)
        and np.all(m.dof_frictionloss == 0)
        and np.all(m.jnt_stiffness == 0)
        and np.all(m.opt.gravity == 0)
    ):
        raise ValueError("Certificate applies to the free rigid O-16 at READY only")
    poses = {0: (zero(), EYE, {})}
    solids = []
    for b in range(1, m.nbody):
        x, P, parents = poses[m.body_parentid[b]]
        x = x + P @ vec(m.body_pos[b])
        screws = parents.copy()
        for j in np.flatnonzero(m.jnt_bodyid == b):
            if j == 0:
                continue
            axis = vec(m.jnt_axis[j])
            if (axis @ axis) != exact(1):
                raise ValueError("Expected a unit hinge axis")
            screws[j - 1] = (x, P @ axis)
            P = P @ turn(axis, READY[j - 1])
        poses[b] = (x, P, screws)
        C = x + P @ vec(m.body_ipos[b])
        Q = P @ attitude(m.body_iquat[b])
        J = Q @ np.diag(vec(m.body_inertia[b])) @ Q.T
        solids.append((exact(m.body_mass[b]), C, J, screws))
    return poses, solids


def safety(m, poses):
    """Independently certify a strict interior point of the allowed shape set."""
    limits = []
    for q, (lo, hi) in zip(READY, m.jnt_range[1:], strict=True):
        limits.extend([(exact(q) - exact(lo)).lo, (exact(hi) - exact(q)).lo])
    gposes = []
    for g in range(m.ngeom):
        x, P, _ = poses[m.geom_bodyid[g]]
        gposes.append((x + P @ vec(m.geom_pos[g]), P, vec(m.geom_size[g])))

    def radius(g, u):
        _, P, size = gposes[g]
        match int(m.geom_type[g]):
            case mj.mjtGeom.mjGEOM_BOX:
                return abs(P.T @ u) @ size
            case mj.mjtGeom.mjGEOM_SPHERE:
                return size[0]
            case mj.mjtGeom.mjGEOM_CAPSULE:
                return size[0] + size[1] * abs(P[:, 2] @ u)
            case _:
                raise ValueError("Unsupported shape")

    d = mj.MjData(m)
    d.qpos[7:] = READY
    mj.mj_fwdPosition(m, d)
    segment = np.empty(6)
    witnesses = []
    for a, b in shell_pairs(m):
        mj.mj_geomDistance(m, d, a, b, 100.0, segment)
        v = segment[3:] - segment[:3]
        # Use dyadic direction coordinates. Their length must be at most one.
        scale = 1 << 26
        nums = np.trunc(v / np.linalg.norm(v) * scale).astype(int)
        u = vec(nums / scale)
        if (u @ u).hi > SCALE:
            raise ArithmeticError("Invalid separation direction")
        gap = (gposes[b][0] - gposes[a][0]) @ u - radius(a, u) - radius(b, u)
        if gap.lo <= 0:
            raise ArithmeticError(f"Insufficient gap between {m.geom(a).name} and {m.geom(b).name}")
        witnesses.append(dict(pair=[int(a), int(b)], normal=nums.tolist(), lower=str(gap.lo)))
    lower = min(int(w["lower"]) for w in witnesses)
    if min(limits) <= 0:
        raise ArithmeticError("Ready shape at or beyond a joint limit")
    return dict(
        limit_lower=str(min(limits)),
        gap_lower=str(lower),
        pair_count=len(witnesses),
        normal_denominator=scale,
        witnesses=witnesses,
    )


def curvature(solids, ids):
    """Three horizontal lifts and the angular parts of their commutators.

    In a horizontal motion each rigid body has angular velocity W and velocity
    U relative to system COM. The exterior derivative of its angular momentum
    on two lifts is (tr(J)E - 2J)(Wi x Wj) + 2m(Ui x Uj).
    """
    mass = sum(b[0] for b in solids)
    c = sum((p * m for m, p, _, _ in solids), zero()) * mass.reciprocal()
    I = np.full((3, 3), exact(0))
    B = np.full((3, 3), exact(0))
    v0 = np.full((3, 3), exact(0))
    bodies = []
    for m, p, J, screws in solids:
        r = p - c
        I += J + (EYE * (r @ r) - np.outer(r, r)) * m
        S, V = [], []
        for i in ids:
            origin, axis = screws.get(i, (zero(), zero()))
            S.append(axis)
            V.append(cross(axis, p - origin))
        S = np.stack(S, axis=1)
        V = np.stack(V, axis=1)
        B += J @ S + (skew(r) @ V) * m
        v0 += V * m
        bodies.append((m, r, J, S, V))
    inverse = inv(I)
    A = -(inverse @ B)
    v0 *= mass.reciprocal()
    dH = np.full((3, 3), exact(0))
    for m, r, J, S, V in bodies:
        W = S + A
        U = V - v0 - skew(r) @ A
        for i, j in ((0, 1), (1, 2), (2, 0)):
            dH[:, i] += (EYE * J.trace() - 2 * J) @ cross(W[:, i], W[:, j]) + cross(U[:, i], U[:, j]) * (
                2 * m
            )
    return I, B, A, -(inverse @ dH)


def certify():
    m = dexterous()
    poses, solids = configuration(m)
    data = dict(scale=str(SCALE), ready_rad=READY.tolist(), safety=safety(m, poses), groups={})
    # Store all inputs that vary between compiled models. JSON float repr
    # round-trips to binary64, which the interval evaluator converts exactly.
    fields = (
        "body_parentid",
        "body_pos",
        "body_mass",
        "body_ipos",
        "body_iquat",
        "body_inertia",
        "jnt_bodyid",
        "jnt_axis",
        "jnt_range",
        "dof_armature",
        "geom_bodyid",
        "geom_group",
        "geom_type",
        "geom_pos",
        "geom_size",
    )
    data["compiled"] = {k: getattr(m, k).tolist() for k in fields}
    data["compiled"]["geom_name"] = [m.geom(i).name for i in range(m.ngeom)]
    for name, ids in GROUPS.items():
        I, B, A, F = curvature(solids, ids)
        vol = det(F)
        if vol.lo <= 0 <= vol.hi:
            raise ArithmeticError(f"Nonzero determinant unconfirmed for {name}")
        data["groups"][name] = dict(
            coordinates=[m.actuator(i).name for i in ids],
            connection=A.astype(float).tolist(),
            curvature=[[e.bounds() for e in row] for row in F],
            determinant=vol.bounds(),
            singular_values=np.linalg.svd(F.astype(float), compute_uv=False).tolist(),
        )
    return data


def main():
    data = certify()
    s = data["safety"]
    print(s["pair_count"], "shell pairs, lower bound", int(s["gap_lower"]) / SCALE, "m")
    for name, g in data["groups"].items():
        print(name, g["coordinates"], g["determinant"])
    write_json(DEST / "mobility" / "access.json", data)


if __name__ == "__main__":
    main()
