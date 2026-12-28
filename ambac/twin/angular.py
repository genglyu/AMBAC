"""Instantaneous angular acceleration at rest with held joints and neutral nozzles.

Solve a pure roll/pitch/yaw angular acceleration while either constraining the
COM force to zero or reporting the translation as a cost. The base equations,
including COM offset, are checked independently by forward dynamics.
"""

import mujoco as mj
import numpy as np

from .build import write
from .common import D2R
from .envelope import safe_limits
from .mobility import table
from .morphology import DIRECTORY, Prototype


def acceleration(p, q, axis, hold):
    test = p.rig()
    h, _ = safe_limits(test, q, 0.0)
    blocked = [test.names[i] for i in np.flatnonzero(h < 0.0)]
    r = p.rig(blocked=blocked)
    x = r.at(q)
    free = np.linalg.solve(r.M[:6, :6], np.vstack([x.n.T, np.cross(x.r, x.n).T]))
    motors = r.M[6:, :6] @ free - x.D
    # Unknowns in kN, accelerations in deg/s^2.
    angular = free[3:] * 1000.0 / D2R
    eq = angular[np.arange(3) != axis]
    if hold:
        eq = np.vstack([eq, x.n.T])
    A = np.vstack([eq, r.aux, motors])
    zeros = np.zeros(len(eq))
    lo = np.r_[zeros, -np.inf, -r.effort * 0.001]
    hi = np.r_[zeros, r.bank * 0.001, r.effort * 0.001]
    f = 1000.0 * r.lp.solve(-angular[axis], A, lo, hi, r.cap)
    if np.any(f < -1.0e-4):
        raise ArithmeticError("Nonphysical throttle")
    f = np.maximum(f, 0.0)
    a = x.n.T @ f / r.mass
    angular = free[3:] @ f / D2R
    d = mj.MjData(r.m)
    d.qpos[7:] = q
    mj.mj_fwdPosition(r.m, d)
    r.fire(d, f)
    d.ctrl[:] = motors @ f
    mj.mj_forward(r.m, d)
    pred = np.r_[free @ f, np.zeros(r.m.nu)]
    error = np.max(abs(d.qacc - pred))
    if (
        error > 1.0e-6
        or np.max(abs(angular[np.arange(3) != axis])) > 1.0e-6
        or (hold and np.linalg.norm(a) > 1.0e-6)
    ):
        raise ArithmeticError((error, angular, a))
    return dict(
        angular_deg_s2=float(angular[axis]),
        translation_m_s2=np.linalg.norm(a),
        accel=a.tolist(),
        levels_N=f.tolist(),
        peak_torque=float(np.max(abs(d.ctrl) / r.effort)),
        error=error,
        blocked=blocked,
    )


def scan():
    p = Prototype("oggo").compile()
    rows = []
    for tilt in np.arange(0.0, 91.0, 5.0):
        for mode, angles in [
            ("coupled", [tilt, tilt]),
            ("opposed", [tilt, -tilt]),
            ("single", [0.0, tilt]),
        ]:
            q = p.q.copy()
            q[[0, 3]] = np.deg2rad(angles)
            for i, axis in enumerate(("roll", "pitch", "yaw")):
                for hold in (True, False):
                    rows.append(
                        dict(
                            mode=mode,
                            angle_deg=float(tilt),
                            axis=axis,
                            hold=hold,
                            **acceleration(p, q, i, hold),
                        )
                    )
    write(DIRECTORY / "angular.json", rows)
    table(DIRECTORY / "angular.csv", rows)
    for row in rows:
        if row["mode"] == "opposed" and row["axis"] == "roll" and row["angle_deg"] in (0.0, 45.0, 90.0):
            print(row["angle_deg"], row["hold"], row["angular_deg_s2"], row["translation_m_s2"])


if __name__ == "__main__":
    scan()
