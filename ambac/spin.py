"""Brake a nonzero incoming total angular momentum with physical jets.

At zero initial momentum an entire maneuver can be retimed analytically.
An incoming spin breaks that scaling, so shoot the end quaternion again
at each physical duration and optimize over feasible durations directly.
"""

import numpy as np
from scipy.optimize import minimize_scalar
from scipy.spatial.transform import Rotation as Rot

from .dynamics import MAX_THRUST
from .guidance import STRAIGHT, finish_seed, seed, size
from .mission import DUTIES, Candidate, Mission, Options
from .spatial import ZERO, Arc, Maneuver, quaternion


class SpinningMission(Mission):
    def __init__(self, goal, start, options, spin):
        super().__init__(goal, start, options)
        if options.mode == "ambac":
            raise ValueError(
                "初始总角动量非零。关节和机身都要停转时，需要外力矩或其他储存角动量的部件。"
            )
        self.spin = tuple(float(v) for v in spin)
        self.h0 = self.conn.initial @ np.deg2rad(spin)

    def evaluate(self, arc, duration, kind, source, guess=None):
        opts = self.options
        arc.incoming(self.h0 * duration)
        moment = arc.correction(self.relative, guess)
        e = arc.measures(moment, fixed_axes=opts.fixed_axes)
        ratio = (
            max(
                np.sqrt(e["torque"] / opts.cap),
                np.sqrt(e["force"] / MAX_THRUST),
                e["rate"] / np.deg2rad(opts.rate),
            )
            / duration
        )
        fuel, work = e["fuel"] / duration, e["work"] / duration**2
        plan = Maneuver(
            kind,
            float(duration),
            tuple(arc.keys.ravel().tolist()),
            tuple(moment.tolist()),
            quaternion(self.goal),
            quaternion(self.start),
            1,
            arc.duty,
            self.spin,
        )
        # This instantaneous constraint ratio does not define a scalable
        # time bound for incoming spin. Do not report one as a minimum.
        c = Candidate(
            plan,
            kind,
            None,
            float(fuel),
            float(work),
            float(opts.weights.loss(fuel, work, duration)),
            source,
        )
        return c, ratio

    def search(self):
        self.candidates.clear()
        self.rejections.clear()
        self.selected = None
        options = self.options
        shapes = []
        if options.mode in ("auto", "jets"):
            shapes.append((STRAIGHT.copy(), "jets", "brake"))
        if options.mode in ("auto", "hybrid"):
            direction = self.relative.as_rotvec()
            if self.relative.magnitude() < 1.0e-8:
                direction = -self.h0 / np.linalg.norm(self.h0) * 0.1
            for factor in (0.2, 0.6, 1.0):
                part = Rot.from_rotvec(direction * factor / max(size(self.relative), 1.0))
                shapes.append((seed(part), "hybrid", "network+brake"))
                if not options.reset:
                    shapes.append((finish_seed(self.conn, part), "hybrid", "bend+brake"))
        for shape, kind, source in shapes:
            if options.lock_bends:
                shape[:, 2::3] = 0.0
            if kind != "jets" and not self.safe(shape):
                continue
            for duty in DUTIES:
                self._time_search(shape, duty, kind, source)
        if not self.candidates:
            raise ValueError("未找到满足推力与关节上限的单段制动动作。")
        self.candidates.sort(key=lambda c: c.cost)
        return self.candidates

    def _time_search(self, shape, duty, kind, source):
        arc = Arc(self.conn, shape, 80, duty)
        try:
            from_rest = self.candidate(shape, 1, duty, kind, source)
        except (ValueError, np.linalg.LinAlgError):
            return
        reference = max(from_rest.plan.duration, np.linalg.norm(self.h0) / (12 * MAX_THRUST), 0.02)
        times = reference * np.geomspace(0.25, 5.0, 17)
        accepted = []

        def evaluate(t):
            try:
                c, ratio = self.evaluate(arc, t, kind, source)
                if ratio <= 0.991:
                    accepted.append(c)
                    return c.cost
                return c.cost + 1.0e3 * (ratio - 0.991)
            except (ValueError, np.linalg.LinAlgError):
                return 1.0e9

        scores = [evaluate(t) for t in times]
        if self.options.refine > 0:
            j = int(np.argmin(scores))
            lo, hi = times[max(0, j - 1)], times[min(len(times) - 1, j + 1)]
            minimize_scalar(
                evaluate,
                bounds=(lo, hi),
                method="bounded",
                options=dict(maxiter=self.options.refine, xatol=0.0001),
            )
        if accepted:
            self.candidates.append(min(accepted, key=lambda c: c.cost))

    def dense(self, c):
        p = c.plan
        arc = Arc(self.conn, p.keys, 640, p.duty)
        for ratio in (1.0, 1.015, 1.05, 1.1):
            out, usage = self.evaluate(arc, p.duration * ratio, c.kind, c.source, p.moment)
            if usage < 0.996:
                return out
        raise ValueError("精确积分后制动动作超过执行器上限")


def mission_for(goal, start=None, options=None, spin=ZERO):
    if options is None:
        options = Options()
    if np.shape(spin) != (3,) or not np.isfinite(spin).all():
        raise ValueError("请输入机体系 X、Y、Z 三个角速度，单位为度每秒")
    if any(spin):
        return SpinningMission(goal, start, options, spin)
    return Mission(goal, start, options)
