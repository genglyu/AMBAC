"""Look for a nearby arm posture that unblocks one-sided jet authority.

For a fixed posture and strictly positive valve ratings, positive spanning of
the available six-wrenches is equivalent to rank six and a strictly positive
null vector. The LP test is local to zero wrench. It does not certify a
finite acceleration or replace a subsequent controlled forward simulation.
"""

from itertools import product

import numpy as np

from .common import D2R


def certificate(r, state, live):
    ids = np.flatnonzero(live)
    columns = state.B[:, ids]
    rank = int(np.linalg.matrix_rank(columns)) if len(ids) else 0
    result = dict(rank=rank, positive=False, margin=0.0, ports=[r.names[i] for i in ids])
    n = len(ids)
    if rank < 6 or n < 7:
        return result
    # Normalize sum(weights) = n. Maximize the smallest positive weight
    # in a self-equilibrating firing. Hardware caps can scale it down.
    eq = np.zeros((7, n + 1))
    eq[:6, :n] = columns
    eq[6, :n] = 1.0
    gap = np.column_stack((-np.eye(n), np.ones(n)))
    rhs = np.r_[np.zeros(6), n]
    try:
        solution = r.lp.solve(
            np.r_[np.zeros(n), -1.0],
            np.vstack([eq, gap]),
            np.r_[rhs, np.full(n, -np.inf)],
            np.r_[rhs, np.zeros(n)],
            np.r_[np.full(n, n), 1.0],
        )
    except ValueError:
        return result
    if solution[-1] > 1e-6:
        residual = float(np.max(abs(eq @ solution - rhs)))
        if residual > 1e-6 or min(solution[:-1]) < solution[-1] - 1e-7:
            raise ArithmeticError("Invalid positive-spanning certificate")
        result.update(
            positive=True, margin=float(solution[-1]), weights=solution[:-1].tolist(), residual=residual
        )
    return result


def seek(c, r, geo, enabled, inner, *, retain=True, start=None, paired=False):
    """Try pitch and abduction on one surviving assembly at a time.

    Filter the nominal endpoint and a local neighbourhood. Probe a
    straight interpolation for collisions. The closed loop still checks
    current and predicted motion and may depart from this straight line.
    """
    start = c.q if start is None else np.asarray(start)

    def assess(q):
        x = r.at(q)
        if r.d.ncon:
            return None
        available = enabled & ~geo.shadow(r.d, enabled)
        return certificate(r, x, available)

    before = assess(start)
    names = [j.name for j in c.table]
    note = dict(before=before, checked=0, target_deg={}, retained_deg={})

    def complete(plan):
        # The certificate was computed with *all* the joints in a
        # specific configuration. A drifting elbow or the other arm can
        # block a different jet, destroying the positive spanning set.
        # Reference those other active axes softly if the reserve allows
        # a clear endpoint. A failed motor is never given a target.
        if not retain or before is None or (plan is None and not before["positive"]):
            return plan, note
        ids = np.flatnonzero(~r.passive)
        if not len(ids):
            return plan, note
        goal = start.copy()
        goal[ids] = np.clip(goal, *inner)[ids]
        if plan is not None:
            goal[plan[0]] = plan[1]
        endpoint = assess(goal)
        if (
            not endpoint
            or not endpoint["positive"]
            or any(geo.update(t).ncon for t in np.linspace(start, goal, 41))
        ):
            return plan, note
        note.update(
            retained_deg={
                names[i]: float(goal[i] / D2R) for i in ids if names[i] not in note["target_deg"]
            },
            after=endpoint,
            exposed=sorted(set(endpoint["ports"]) - set(before["ports"])),
        )
        return (ids, goal[ids]), note

    if before is None or before["positive"]:
        return complete(None)
    candidates = []
    lo, hi = r.range
    for first, second in (
        ("pitch", "spread"),
        ("shoulder_pitch", "shoulder_out"),
        ("drum_pitch", "spread"),
    ):
        for side in ("l", "r"):
            if not all(label + "_" + side in names for label in (first, second)):
                continue
            idx = np.array([names.index(label + "_" + side) for label in (first, second)])
            if r.passive[idx].any():
                continue
            samples = list(
                product([0.12, 0.27, 0.4, 0.57, 0.72, 0.83, 0.88], [0.16, 0.3, 0.46, 0.63, 0.8])
            )
            if geo.collar is not None:
                # Near-vertical sweep, in fractions of shoulder travel.
                samples.extend(product(np.arange(0.83, 0.861, 0.005), np.arange(0.22, 0.26, 0.005)))
            for pitch, spread in samples:
                selected = lo[idx] + np.array([pitch, spread]) * (hi - lo)[idx]
                if np.any(selected < inner[0][idx]) or np.any(selected > inner[1][idx]):
                    continue
                time = np.max(abs(selected - start[idx]) / r.speed[idx])
                candidates.append((time, idx, selected))

    def check(idx, selected):
        note["checked"] += 1
        q = start.copy()
        q[idx] = selected
        after = assess(q)
        if after is None or not after["positive"]:
            return None
        radius = 0.5 if geo.collar is not None else 2.0
        if not all(
            (v := assess(q + np.eye(len(q))[idx].T @ np.array(delta) * D2R)) and v["positive"]
            for delta in product([-radius, radius], repeat=len(idx))
        ):
            return None
        if any(geo.update(t).ncon for t in np.linspace(start, q, 41)):
            return None
        return after, radius

    # Only the bracket trial has the two matching, independently occluded
    # lower supply lines. With two live shoulders, consider moving both
    # through the same angular grid. The minimum normalized null-vector
    # weight is a tie-breaker for valve balance, not an acceleration bound.
    symmetric = []
    axes = ("pitch_l", "spread_l", "pitch_r", "spread_r")
    if paired and c.name == "ball_ms_bracket" and set(axes) <= set(names):
        both = np.array([names.index(name) for name in axes])
        if not r.passive[both].any():
            for _, idx, selected in candidates:
                if not np.array_equal(idx, both[:2]):
                    continue
                dual = np.tile(selected, 2)
                travel = np.max(abs(dual - start[both]) / r.speed[both])
                symmetric.append((travel, both, dual))
    for transit, idx, selected in sorted(candidates, key=lambda item: item[0]):
        result = check(idx, selected)
        if not result:
            continue
        after, radius = result
        if symmetric:
            note["single_margin"] = after["margin"]
            # Bound extra travel time to 50 percent. Count all four independent
            # signs in the perturbation check, not only mirror-symmetric errors.
            for duration, both, dual in sorted(symmetric, key=lambda item: item[0]):
                if duration > 1.5 * transit:
                    break
                endpoint = start.copy()
                endpoint[both] = dual
                note["checked"] += 1
                quality = assess(endpoint)
                if not quality or quality["margin"] <= after["margin"] + 1.0e-6:
                    continue
                alternative = check(both, dual)
                if alternative:
                    idx, selected = both, dual
                    after, radius = alternative
                    note["paired"] = True
                    break
        q = start.copy()
        q[idx] = selected
        note.update(
            perturbation_deg=radius,
            target_deg={names[i]: float(q[i] / D2R) for i in idx},
            after=after,
            exposed=sorted(set(after["ports"]) - set(before["ports"])),
        )
        return complete((idx, selected))
    return None, note


def drive(plan, q, dq, speed, desire):
    """Damped, synchronized reference. These are QP costs, not state edits."""
    idx, target = plan
    error = target - q[idx]
    vel = 1.65 * error
    vel /= max(1.0, np.max(abs(vel) / (0.35 * speed[idx])))
    desire[idx] = 6.0 * (vel - dq[idx])


class Collars:
    """Extra plume shadows at the two previously assumed lower ports.

    The contact boxes need not represent the shoulder's rear protrusion.
    This fitted axisymmetric shield is local to the posture-search mode.
    """

    def __init__(self, c, r):
        import fcl

        from .clearance import funnel

        self.checks = []
        self.nozzle = funnel(0.035, 5.0, n=32, solid=True)
        self.request = fcl.CollisionRequest()
        for side, details in c.plant.scan["collars"].items():
            rings = details["rings"]
            name = "upper_" + side
            if name in c.absent:
                continue
            n = 16
            angle = 2 * np.pi * np.arange(n) / n
            vertices = np.vstack(
                [
                    np.column_stack(
                        [
                            np.full(n, x),
                            (radius + 0.002) * np.cos(angle),
                            (radius + 0.002) * np.sin(angle),
                        ]
                    )
                    for x, radius in rings
                ]
            )
            faces = [list(reversed(range(n))), list(range(2 * n, 3 * n))]
            for h in range(2):
                for i in range(n):
                    a = h * n + i
                    b = h * n + (i + 1) % n
                    faces.append([a, b, b + n, a + n])
            shell = fcl.Convex(vertices, len(faces), [i for f in faces for i in (len(f), *f)])
            jet = r.names.index("rcs_aux_29" if side == "l" else "rcs_aux_28")
            self.checks.append((jet, r.ids[jet], r.m.body(name).id, fcl.CollisionObject(shell)))

    def apply(self, data, which, blocked):
        import fcl

        for i, site, link, shape in self.checks:
            if not which[i] or blocked[i]:
                continue
            shape.setTransform(
                fcl.Transform(data.xmat[link].reshape(3, 3).copy(), data.xpos[link].copy())
            )
            self.nozzle.setTransform(
                fcl.Transform(data.site_xmat[site].reshape(3, 3).copy(), data.site_xpos[site].copy())
            )
            blocked[i] = bool(fcl.collide(shape, self.nozzle, self.request, fcl.CollisionResult()))
