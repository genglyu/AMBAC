"""Single-tick controller for an observed free base, limbs and surviving jets.

The QP selects limb accelerations and unilateral forces simultaneously.
Six unactuated base equations are eliminated analytically. No six-axis
virtual actuator is injected into the simulation.
"""

from dataclasses import dataclass, replace
from itertools import combinations
from time import perf_counter

import clarabel as cb
import fcl
import mujoco as mj
import numpy as np
from scipy.sparse import csc_matrix

from .clearance import RADII, frames, funnel
from .common import D2R
from .condition import number
from .control.model import NoSolution, Request, Snapshot
from .passive_control import HingeMomentum
from .plume import CORE_DEG, Budget

# Numerical complementarity leaves micro-newton commands even on nominally
# shut valves. Apply this deadband *before* torque reconstruction and RK4,
# never by discarding inconvenient intervals in the subsequent mesh audit.
VALVE_FLOOR_N = 1.0e-3


@dataclass
class Command:
    levels: np.ndarray
    ddq: np.ndarray
    torque: np.ndarray
    alpha: np.ndarray
    accel_body: np.ndarray
    shadow: np.ndarray
    ms: float
    iterations: int


def limited(value, maximum):
    return value * min(1.0, maximum / max(np.linalg.norm(value), 1e-15))


class Geometry:
    """With the hull pose factored out, check matter and exhaust in body axes."""

    def __init__(self, craft, r):
        self.m = m = r.m
        self.data = mj.MjData(m)
        self.r = r
        self.adjacent = craft.plant.adjacent_links()
        self.pairs = []
        self.collar = None
        for i, j in combinations(range(m.ngeom), 2):
            a, b = m.geom_bodyid[[i, j]]
            if a != b and frozenset((m.body(a).name, m.body(b).name)) not in self.adjacent:
                self.pairs.append((i, j, a, b))
        self.boxes = [fcl.CollisionObject(fcl.Box(*(2 * s))) for s in m.geom_size]
        self.radius = np.linalg.norm(m.geom_size, axis=1)
        # The one requested rendering/flight exception applies to the
        # stowed rifle only. It remains a collidable mass for every pose.
        rack = r.data.get("stowed", {})
        self.waist = []
        if rack.get("ignore_plume") and rack["item"] == "rifle" and r.key == "rx78":
            self.waist = [
                m.geom(f"collision_hull_{i}").id
                for i in range(rack["first"], rack["first"] + rack["count"])
            ]
        self.nozzle = np.array([p.get("radius_m", RADII[p["group"]]) for p in r.ports])
        self.basis = frames([p["axis"] for p in r.ports])
        self.frusta = {a: funnel(a, 5.0, solid=True) for a in set(self.nozzle)}
        self.core = {a: funnel(a, CORE_DEG, solid=True) for a in set(self.nozzle)}
        self.request = fcl.CollisionRequest(num_max_contacts=1, enable_contact=False)
        self.slope = np.tan(5 * D2R)
        self.circumference = 1 / np.cos(np.pi / 16)
        self.surfaces = None
        if r.data.get("installation"):
            from .surfaces import SurfaceGate, available

            if available(craft.plant):
                self.surfaces = SurfaceGate(craft, r)

    def update(self, q):
        self.data.qpos[7:] = q
        mj.mj_fwdPosition(self.m, self.data)
        return self.data

    def proximity(self, d, lookahead=1.2):
        m = self.m
        corners = np.empty(6)
        ja = np.empty((3, m.nv))
        jb = np.empty_like(ja)
        rows = []
        for i, j, a, b in self.pairs:
            gap = mj.mj_geomDistance(m, d, i, j, lookahead, corners)
            if gap >= lookahead - 1.0e-9:
                continue
            if gap <= 0:
                raise NoSolution("Link contact during feedback")
            mj.mj_jac(m, d, ja, None, corners[:3], a)
            mj.mj_jac(m, d, jb, None, corners[3:], b)
            direction = (corners[3:] - corners[:3]) / gap
            derivative = direction @ (jb - ja)[:, 6:]
            if np.linalg.norm(derivative) > 1e-11:
                rows.append((gap, derivative))
        return rows

    def shadow(self, d, which, *, core=False):
        r = self.r
        blocked = np.zeros(r.ng, bool)
        idx = np.flatnonzero(which)
        if len(idx) == 0:
            return blocked
        points = r.points(d)[idx] if r.swivel else d.site_xpos[r.ids[idx]]
        axes = r.axes(d)[idx] if r.swivel else d.site_xmat[r.ids[idx], 2::3]
        diff = points[:, None, :] - d.geom_xpos
        height = np.einsum("ijk,ik->ij", diff, axes)
        lateral = np.einsum("ijk,ijk->ij", diff, diff) - height**2
        R = self.radius
        width = (
            R + (self.nozzle[idx, None] + np.maximum(0, height + R) * self.slope) * self.circumference
        )
        near = (height + R >= 0.032) & (height - R <= 34) & (lateral <= width**2)
        if self.waist:
            near[np.ix_(r.main[idx], self.waist)] = False
        if self.surfaces and r.data["hand_vectoring"]:
            # The coarse forearm box closes the louvres. Intersect their
            # actual oblique volumes with all the measured triangles below.
            near[np.isin(np.array(r.names)[idx], list(r.data["hand_vectoring"]))] = False
        p, b = np.nonzero(near)
        rotation = d.xmat[r.bodies].reshape(-1, 3, 3) @ self.basis
        if r.swivel:
            ix = r.swivel.ids
            rotation[ix] = d.xmat[r.bodies[ix]].reshape(-1, 3, 3) @ frames(r.steering_axes)
        for j in np.unique(b):
            self.boxes[j].setTransform(
                fcl.Transform(d.geom_xmat[j].reshape(3, 3).copy(), d.geom_xpos[j].copy())
            )
        previous = -1
        for local, j in zip(p, b, strict=True):
            i = idx[local]
            if blocked[i]:
                continue
            nozzle = (self.core if core else self.frusta)[self.nozzle[i]]
            if i != previous:
                nozzle.setTransform(fcl.Transform(rotation[i].copy(), points[local].copy()))
                previous = i
            if fcl.collide(self.boxes[j], nozzle, self.request, fcl.CollisionResult()):
                blocked[i] = True
        if self.collar is not None:
            self.collar.apply(d, which, blocked)
        if self.surfaces and np.any(which & ~blocked):
            blocked |= self.surfaces.shadow(d, which & ~blocked)
        return blocked

    def release(self, d, touches):
        """A velocity damper for pairs which actually touched. Do not
        introduce a pre-impact force or predict a velocity reset.
        """
        m = self.m
        current = {tuple(sorted(map(int, c.geom))): c for c in d.contact}
        touched = set(current)
        for x, y in touches:
            touched.add(tuple(sorted((m.geom(x).id, m.geom(y).id))))
        if not touched:
            return []
        ja = np.empty((3, m.nv))
        jb = np.empty_like(ja)
        corners = np.empty(6)
        rows = []
        for i, j in sorted(touched):
            if (i, j) in current:
                c = current[i, j]
                gap = c.dist
                normal = c.frame[:3] if c.geom1 == i else -c.frame[:3]
                a = b = c.pos
            else:
                gap = mj.mj_geomDistance(m, d, i, j, 0.10, corners)
                if not 1e-10 < gap < 0.10 - 1e-9:
                    continue
                a, b = corners[:3], corners[3:]
                normal = (b - a) / gap
            mj.mj_jac(m, d, ja, None, a, m.geom_bodyid[i])
            mj.mj_jac(m, d, jb, None, b, m.geom_bodyid[j])
            derivative = normal @ (jb - ja)[:, 6:]
            if np.linalg.norm(derivative) > 1e-8:
                rows.append((gap, derivative))
        return rows


class Feedback:
    """A reusable controller for one topology. Optional gimbals remember their endpoints.
    Positions in metres, rates in radians/s. Rotation maps body to world.
    """

    def __init__(self, request, *, period=None):
        self.req = req = request if isinstance(request, Request) else Request.parse(request, online=True)
        self.craft = c = req.craft
        self.rig = r = c.vehicle(req.supply)
        if req.nozzle_axes is not None:
            from .ms_vector import MainDrive

            MainDrive(r, req.nozzle_axes, req.rear_deploy)
        self.geometry = Geometry(c, r)
        self.budget = Budget(req.plume_used) if req.plume == "brief" else None
        self.grazing = np.zeros(r.ng, bool)
        self.edge_cap = 0.0
        self.period = (
            req.control_ms / 1000.0 if period is None else number(period, "period", 0.0001, 0.1)
        )
        self.start = Snapshot.start(req, r)
        self.settings = s = cb.DefaultSettings()
        s.verbose = False
        s.max_threads = 1
        s.tol_feas = 1e-9
        s.tol_gap_abs = 1e-10
        s.tol_gap_rel = 1e-9
        s.max_iter = 65
        self.enabled = r.usable.copy() if req.mode != "ambac" else np.zeros(r.ng, bool)
        self.joint_control = req.mode != "rcs"
        self.coast_passive = req.passive_policy == "coast" and r.passive.any()
        self.hinge = HingeMomentum(r) if req.passive_policy == "momentum" and r.passive.any() else None
        # Keep some stroke for a second manoeuvre. There is no obligation
        # to return to the reference posture in an open recovery.
        lo, hi = r.range
        extra = min(0.5, req.bounds.get("min_margin", 0.09) + 0.01)
        self.inner = (lo + extra * (hi - lo), hi - extra * (hi - lo))
        self.raw_calls = 0
        self.reserve_retries = 0
        self.stance = None
        self.stance_report = None
        if req.posture != "free":
            from .stance import Collars, seek

            start = perf_counter()
            if c.name == "ball_ms":
                self.geometry.collar = Collars(c, r)
            self.stance, self.stance_report = seek(
                c,
                r,
                self.geometry,
                self.enabled,
                self.inner,
                retain=req.posture != "unmask_one",
                paired=req.posture == "balanced",
            )
            self.stance_report["search_ms"] = (perf_counter() - start) * 1000
            if req.posture in ("replan", "balanced"):
                self.guidance_mask = self.enabled.copy()
                self.stance_report["updates"] = []

    def reconsider(self, q, permitted):
        """Recheck the planned pose when the observed valve mask changes.

        Geometry and the LP touch the rig scratch buffers. Run this before
        forming the QP with the measured velocity and angular momentum.
        """
        from .stance import certificate, seek

        start = perf_counter()
        r = self.rig
        self.guidance_mask = permitted.copy()
        goal = q.copy()
        if self.stance is not None:
            goal[self.stance[0]] = self.stance[1]
        x = r.at(goal)
        current = certificate(r, x, permitted & ~self.geometry.shadow(r.d, permitted))
        update = dict(
            disabled=[r.names[i] for i in np.flatnonzero(self.enabled & ~permitted)],
            prior=current,
            measured_deg=(q / D2R).tolist(),
            changed=False,
        )
        if not current["positive"] or r.d.ncon:
            plan, report = seek(
                self.craft,
                r,
                self.geometry,
                permitted,
                self.inner,
                start=q,
                paired=self.req.posture == "balanced",
            )
            update["search"] = report
            if plan is not None and report.get("after", {}).get("positive"):
                self.stance = plan
                update["changed"] = True
        update["ms"] = (perf_counter() - start) * 1000
        self.stance_report["updates"].append(update)

    def step(self, q, dq, R, omega, velocity, *, goal=None, cruise=None, disabled=(), touches=()):
        """Return one held valve command and a continuously tracked joint
        acceleration. All state variables must be current measurements.
        """
        drive = self.rig.swivel
        if drive:
            previous = drive.start, drive.end, self.rig.steering_axes
        try:
            return self._step(
                q, dq, R, omega, velocity, goal=goal, cruise=cruise, disabled=disabled, touches=touches
            )
        except Exception:
            # A rejected command has consumed no actuator time. Retrying
            # the very same sensor frame must not advance the gimbals.
            if drive:
                drive.start, drive.end, self.rig.steering_axes = previous
            raise

    def _step(self, q, dq, R, omega, velocity, *, goal, cruise, disabled, touches):
        start = perf_counter()
        r = self.rig
        dt = self.period
        goal = self.req.target if goal is None else goal
        cruise = self.req.cruise if cruise is None else cruise
        q = np.asarray(q, dtype=float)
        dq = np.asarray(dq, dtype=float)
        velocity = np.asarray(velocity, dtype=float)
        omega = np.asarray(omega, dtype=float)
        if (
            q.shape != (r.m.nu,)
            or dq.shape != q.shape
            or omega.shape != (3,)
            or velocity.shape != (3,)
            or not np.isfinite(np.r_[q, dq, omega, velocity]).all()
        ):
            raise ValueError("Invalid sensor vector")
        guard = 0.02 if self.req.self_contact == "allow" else 1e-7
        if (
            np.any(q < r.range[0] - guard)
            or np.any(q > r.range[1] + guard)
            or (not self.req.emergency and np.any(abs(dq) > r.speed + 1.0e-6))
        ):
            raise NoSolution("Sensor state lies beyond the active joint limits")
        error = (R.inv() * goal).as_rotvec()
        v = R.inv().apply(velocity - cruise)
        permitted = self.enabled.copy()
        for name in disabled:
            permitted[r.names.index(name)] = False
        if self.req.posture in ("replan", "balanced") and not np.array_equal(
            permitted, self.guidance_mask
        ):
            self.reconsider(q, permitted)
        drive = r.swivel
        if drive:
            drive.start = drive.end.copy()
            drive.set_at(0.0)
        x = r.at(q, dq, omega=omega)
        A = r.M[3:, 3:] - r.M[3:, :3] @ np.linalg.solve(r.M[:3, :3], r.M[:3, 3:])
        if not permitted.any():
            if np.linalg.norm(v) > 1.0e-5:
                raise NoSolution("Changing linear momentum (COM velocity) requires an external impulse")
            locked_rate = omega + np.linalg.solve(A[:3, :3], A[:3, 3:] @ dq)
            if np.linalg.norm(locked_rate) > 0.001 * D2R:
                raise NoSolution("Residual angular momentum requires an external torque")
        if np.max(abs(np.r_[v, error, omega, dq])) < 1e-12 and (
            not self.req.closed or np.max(abs(q - self.craft.q), initial=0.0) < 1e-12
        ):
            return Command(
                np.zeros(r.ng),
                np.zeros_like(q),
                x.tau,
                np.zeros(3),
                np.zeros(3),
                self.geometry.shadow(r.d, permitted),
                (perf_counter() - start) * 1000,
                0,
            )
        self.grazing.fill(False)
        self.edge_cap = self.budget.available(dt) if self.budget else 0.0

        def mask(data, which):
            edge = self.geometry.shadow(data, which)
            if self.edge_cap <= 1.0e-7 or not edge.any():
                return edge
            inner = self.geometry.shadow(data, edge, core=True)
            self.grazing[:] |= edge & ~inner
            return inner

        shadow = mask(r.d, permitted)
        if drive:
            # The aiming pass is allowed to point a cold bell through an
            # obstructed sector, never to use it there. The following QP
            # recomputes the moving moment arm and allocates real valves.
            aim = permitted & (~shadow | drive.moving)
            velocity_request = limited(-1.75 * v, 0.85 * r.caps[r.main].sum() / r.mass)
            rotation_request = limited(3.2 * (limited(1.65 * error, 0.22) - omega), 0.34)
            demand = np.r_[r.mass * velocity_request, A[:3, :3] @ rotation_request + x.w[3:]]
            drive.aim(x, demand, aim, dt)
            x = r.at(q, dq, omega=omega)
            shadow |= mask(r.d, permitted)
            shadow[drive.ids] |= ~drive.enabled()
        if self.req.self_contact == "avoid":
            near = self.geometry.proximity(r.d)
        elif self.req.contact_response == "natural":
            near = []
        else:
            near = self.geometry.release(r.d, touches)
        for _ in range(7 if self.budget else 4):
            priced = self.grazing.copy()
            try:
                cmd = self.allocate(q, dq, omega, v, error, x, A, near, permitted & ~shadow)
            except NoSolution:
                if not near or self.req.self_contact != "allow":
                    raise
                # Releasing pressure is secondary to feasible motor loads.
                # The contact solver remains active even without this damper.
                cmd = self.allocate(q, dq, omega, v, error, x, A, [], permitted & ~shadow)
            clear = True
            # Disable the whole valve tick if a moving limb crosses an exhaust.
            for h in (dt * 0.5, dt):
                if drive:
                    drive.set_at(h / dt)
                pred = self.geometry.update(q + h * dq + 0.5 * h * h * cmd.ddq)
                blocked = mask(pred, cmd.levels > 1.0e-7)
                if blocked.any():
                    shadow |= blocked
                    clear = False
            if drive:
                drive.set_at(0.5)
            if np.any(self.grazing & ~priced):
                continue
            if clear and self.budget and not self.budget.commit(dt, self.grazing, cmd.levels, r.caps):
                # The budget is shared. Resolve without the suspect group
                # when several valves together would spend the remainder.
                shadow |= self.grazing
                continue
            if clear:
                cmd.shadow = shadow
                cmd.ms = (perf_counter() - start) * 1000
                return cmd
        raise NoSolution("No clear valve allocation for the entire tick")

    def allocate(self, q, dq, w, v, e, x, M, near, enabled, *, protect=True):
        r = self.rig
        dt = self.period
        live = np.flatnonzero(enabled)
        nb = len(live)
        nj = len(q)
        n = nj + nb
        if n == 0:
            raise NoSolution("No working actuator")
        # y=(joint accelerations, fractions of available valve forces)
        eye = np.eye(n)
        D = eye[:nj]
        U = eye[nj:] * r.caps[live, None]
        A = x.B[:3, live] @ U / r.mass
        moments = x.B[3:, live] @ U
        I, C = M[:3, :3], M[:3, 3:]
        inv = np.linalg.inv(I)
        F = inv @ (moments - C @ D)
        f = -inv @ x.w[3:]
        # Lost and latched link masses enter I, C, COM, torque limits and D.
        B = M[3:, :3] @ F + M[3:, 3:] @ D + r.M[6:, :3] @ A - x.D[:, live] @ U
        b = x.tau + M[3:, :3] @ f
        # Saturate the requests, not the computed valve solution. Excessive
        # commands can push joints to their stops before the body slows down.
        angular = limited(3.2 * (limited(1.65 * e, 0.22) - w), 0.34)
        cap = 0.4
        if self.req.supply == "native" and np.linalg.norm(v) > 0.24 and np.any(enabled & ~r.aux):
            # Estimate the pure translational authority at the current shape.
            # This only sizes a tracking request. The QP below uses the full
            # velocity-dependent dynamics, current limb motion and valve mask.
            direction = -v / np.linalg.norm(v)
            ray = replace(x, w=np.r_[r.mass * direction, np.zeros(3)], tau=r.M[6:, :3] @ direction)
            try:
                if self.req.allocation == "legacy":
                    _, load = r.allocate(ray, peak=True, permitted=enabled)
                    cap = max(cap, 0.75 / load)
                else:
                    _, magnitude = r.capacity(ray, permitted=enabled)
                    cap = max(cap, 0.75 * magnitude)
            except ValueError:
                pass
        drift = limited(-1.75 * v, cap)
        # The body must not be parked by storing growing momentum in limbs.
        # H_body = I w + C dq. Only external torque can change H_world.
        h = w + inv @ (C @ dq)
        bias = limited(-2.25 * h, 0.36)
        # A strongly asymmetric survivor can spend nearly all its torque
        # authority compensating the off-centre braking jets. Prioritize
        # despin, then smoothly restore the weight on translational braking.
        braking = 1.35 + 3.15 * max(0.0, 1.0 - np.linalg.norm(h) / 0.10) ** 2
        J = [A * braking, F * 3.2, inv @ moments * 3.0]
        b0 = [-drift * braking, (f - angular) * 3.2, -bias * 3.0]
        if not nb:
            # Normalize the three axes of the mechanical connection. Otherwise
            # a small but usable singular value can take minutes to exploit.
            metric = np.linalg.cholesky(F @ F.T + 1e-6 * np.eye(3))
            J[1] = 1.8 * np.linalg.solve(metric, F)
            b0[1] = 1.8 * np.linalg.solve(metric, f - angular)
        if nj:
            damping = 3.6
            desire = -damping * dq
            motion_cost = 0.68
            if self.req.closed:
                desire = -5.0 * dq - 7.0 * (q - self.craft.q)
                motion_cost = 1.6
            elif self.joint_control:
                desire += 5.0 * (np.clip(q, *self.inner) - q)
            if self.stance is not None:
                from .stance import drive

                drive(self.stance, q, dq, r.speed, desire)
            if self.coast_passive or self.hinge:
                # Permit a failed bearing to swing onto its mechanical stop.
                # No artificial brake torque, no velocity clamp or pose reset.
                motion_cost = np.full(nj, motion_cost)
                motion_cost[r.passive] = 0.02
                desire[r.passive] = -1.3 * dq[r.passive]
                regularization = motion_cost[:, None] * D
            else:
                regularization = D * motion_cost
            J.extend([regularization, (B / r.effort[:, None]) * 0.12])
            b0.extend([-desire * motion_cost, b / r.effort * 0.12])
            if self.hinge:
                for row, offset in self.hinge.terms(q, dq, w, v, A, F, f, D, x.D[:, live] @ U):
                    J.append(row[None])
                    b0.append(np.array([offset]))
        if nb:
            J.append(eye[nj:] * 0.025)
            b0.append(np.zeros(nb))
        J = np.vstack(J)
        b0 = np.concatenate(b0)
        P = J.T @ J
        coeff = J.T @ b0
        if nb:
            # The scalar impulse penalty shrinks towards the target to avoid
            # a dead zone where small residual angular rates are left unbraked.
            scale = min(1.0, 4.0 * np.linalg.norm(np.r_[v, e, w, dq]))
            coeff += scale * 0.04 * U.sum(axis=0) / max(r.bank, 1.0)
        rows = []
        rhs = []
        if nb:
            limits = np.where(self.grazing[live], self.edge_cap, 0.94)
            if self.grazing[live].any():
                # A clear valve is preferred for the same wrench.
                coeff[nj:] += self.grazing[live] * scale * 0.002
            rows.extend(
                [-eye[nj:], eye[nj:], U[r.aux[live]].sum(axis=0, keepdims=True) / max(1.0, r.bank)]
            )
            rhs.extend([np.zeros(nb), limits, np.array([0.94])])
        if nj:
            lo, hi = r.range
            # Rate boxes and a position-dependent braking margin, in rad/s.
            safe_rate = r.speed * 0.96
            if self.req.emergency:
                safe_rate = np.maximum(safe_rate, 0.90 * abs(dq))
            lower = np.maximum(-safe_rate, 2.85 * (lo - q))
            upper = np.minimum(safe_rate, 2.85 * (hi - q))
            if protect and self.joint_control and not self.req.closed:
                # An incoming limb may already be moving through the reserve.
                # Let it brake instead of requiring velocity to jump to zero.
                low, high = self.inner
                lower = np.maximum(lower, np.minimum(2.85 * (low - q), np.minimum(0.0, 0.82 * dq)))
                upper = np.minimum(upper, np.maximum(2.85 * (high - q), np.maximum(0.0, 0.82 * dq)))
            if self.coast_passive:
                lower[r.passive] = -safe_rate[r.passive]
                upper[r.passive] = safe_rate[r.passive]
            if not self.joint_control:
                target = np.clip(
                    -dq / dt, -r.effort / np.diag(M[3:, 3:]) * 0.72, r.effort / np.diag(M[3:, 3:]) * 0.72
                )
                upper = np.where(r.passive, upper, np.minimum(upper, dq + target * dt + 1.0e-11))
                lower = np.where(r.passive, lower, np.maximum(lower, dq + target * dt - 1.0e-11))
            rows.extend([B / r.effort[:, None], -B / r.effort[:, None], D * dt, -D * dt])
            rhs.extend([0.73 - b / r.effort, 0.73 + b / r.effort, upper - dq, dq - lower])
            for gap, j in near:
                if self.coast_passive and np.linalg.norm(j[r.passive]) > 1e-7:
                    continue
                # Velocity damper against the measured nearest-point normal.
                rows.append((-j @ D * dt)[None])
                bound = j @ dq + max(0.0, gap - 0.03) * 3.0
                if self.req.self_contact == "allow":
                    bound = max(-0.12 * min(1.0, np.linalg.norm(j)), j @ dq + 3.0 * (gap - 0.025))
                rhs.append(np.array([bound]))
        G = np.vstack(rows)
        bounds = np.concatenate(rhs)
        cones = [cb.NonnegativeConeT(len(bounds))]
        if r.passive.any():
            # A disabled motor can move and transmit load but provides exactly
            # zero generalized torque. Its acceleration is a dependent result.
            row_norm = np.maximum(1.0, np.linalg.norm(B[r.passive], axis=1))
            G = np.vstack([G, B[r.passive] / row_norm[:, None]])
            bounds = np.r_[bounds, -b[r.passive] / row_norm]
            cones.append(cb.ZeroConeT(int(r.passive.sum())))
        model = cb.DefaultSolver(
            csc_matrix(np.triu(P)),
            coeff,
            csc_matrix(G),
            bounds,
            cones,
            self.settings,
        )
        answer = model.solve()
        self.raw_calls += 1
        if (
            self.req.allocation == "bounded"
            and protect
            and self.joint_control
            and not self.req.closed
            and str(answer.status) in ("PrimalInfeasible", "AlmostPrimalInfeasible")
        ):
            # Don't demand an abrupt brake to protect *discretionary* stroke
            # on a heavy moving arm. Keep all motor/rate, physical stop,
            # contact, valve, plume and passive constraints. The quadratic
            # target still restores the reserve as soon as possible.
            self.reserve_retries += 1
            return self.allocate(q, dq, w, v, e, x, M, near, enabled, protect=False)
        if str(answer.status) not in ("Solved", "AlmostSolved"):
            raise NoSolution(f"Local allocation {answer.status}")
        y = np.array(answer.x)
        if nb:
            y[nj:] = np.clip(y[nj:], 0.0, limits)
            if (r.swivel or self.budget) and not r.passive.any():
                candidate = y.copy()
                candidate[nj:][y[nj:] * r.caps[live] < VALVE_FLOOR_N] = 0.0
                if np.max(G @ candidate - bounds, initial=0.0) <= 2.0e-6:
                    y = candidate
        if np.max(G @ y - bounds, initial=0.0) > 2.0e-6:
            raise NoSolution("Local allocation exceeded a hard bound")
        levels = np.zeros(r.ng)
        levels[live] = U @ y
        torque = B @ y + b
        if np.max(abs(torque[r.passive]), initial=0) > 0.001:
            raise NoSolution("Residual torque at an unpowered hinge")
        torque[r.passive] = 0.0
        return Command(
            levels,
            y[:nj].copy(),
            torque,
            F @ y + f,
            A @ y,
            np.zeros(r.ng, bool),
            0.0,
            answer.iterations,
        )


def command(job):
    """One command from a user-facing snapshot. Reuse Feedback.step for
    repeated updates to avoid rebuilding a plant and collision pairs.
    """
    from .control.model import measured_momentum

    ctl = Feedback(job)
    x = ctl.start
    req = ctl.req
    r = ctl.rig
    u = ctl.step(x.q, x.dq, x.R, x.w, req.velocity)
    return dict(
        vehicle=req.craft.name,
        **(
            dict(
                installation=r.data["installation"],
                urdf_sha256=r.data["urdf_sha256"],
                mesh_checked=ctl.geometry.surfaces is not None,
            )
            if "installation" in r.data
            else {}
        ),
        period_s=ctl.period,
        solve_ms=u.ms,
        posture_search=ctl.stance_report,
        self_contact=req.self_contact,
        **({"plume_used": ctl.budget.export()} if ctl.budget else {}),
        iterations=u.iterations,
        momentum=measured_momentum(r, x),
        mass_kg=float(r.mass),
        **(
            {"nozzle_axes_end": r.swivel.export(), "nozzle_axes_mid": r.swivel.export(r.steering_axes)}
            if r.swivel
            else {}
        ),
        base_alpha_body_deg_s2=(u.alpha / D2R).tolist(),
        com_acceleration_world_m_s2=x.R.apply(u.accel_body).tolist(),
        joints={
            j.name: dict(
                angle_deg=float(x.q[i] / D2R),
                rate_deg_s=float(x.dq[i] / D2R),
                passive=bool(r.passive[i]),
                torque_Nm=float(u.torque[i]),
                ddq_deg_s2=float(u.ddq[i] / D2R),
            )
            for i, j in enumerate(req.craft.table)
        },
        ports={
            name: dict(
                thrust_N=float(u.levels[i]), capacity_N=float(r.caps[i]), blocked=bool(u.shadow[i])
            )
            for i, name in enumerate(r.names)
        },
    )


def request_template(key):
    request = Request.parse(dict(state=dict(vehicle=key)), online=True)
    data = request.export()
    data["state"]["ports"] = {s.name: 1.0 for s in request.craft.plant.ports}
    return data


def main():
    import argparse
    import json
    from pathlib import Path

    from .condition import AVAILABLE

    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument(
        "--template", choices=sorted(AVAILABLE), help="Emit a full editable sensor request"
    )
    source.add_argument("--request", type=Path, help="Calculate one instantaneous command")
    parser.add_argument("--output", type=Path, help="Write JSON instead of printing")
    args = parser.parse_args()
    try:
        if args.template:
            data = request_template(args.template)
        else:
            data = command(json.loads(args.request.read_text()))
    except (ArithmeticError, ValueError) as exc:
        parser.error(str(exc))
    text = json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text + "\n")
    else:
        print(text)


if __name__ == "__main__":
    main()
