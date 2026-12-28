"""Post-impulse free flight. Estimate the surviving plant, brake, reacquire
the prescribed attitude, then disconnect all actuation for two seconds.
The impact and fragment dynamics precede the initial state of this test.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from .build import write
from .common import D2R
from .condition import assemble
from .design import FOLDER as PROFILES
from .design_data import ORDER
from .flight import PERIOD, AllocationError, flight
from .mobility import table
from .morph_turn import DiscreteTurn
from .path import Ref
from .profile_attitude import euler
from .slew import step

OUT = PROFILES / "recovery"
W = np.array([6.0, -8.0, 10.0]) * D2R
V = np.array([2.0, -2.0, 1.0])
INITIAL = euler((20.0, -15.0, 10.0))
GOAL = Rotation.identity()
FAULTS = ("intact", "latched", "lost")
CASES = [(k, case) for k in ORDER for case in FAULTS] + [("rx78", "leg"), ("zaku", "leg")]


@lru_cache(maxsize=24)
def survivor(key, case):
    """Lock a whole branch at the ready posture or physically remove it.
    Do not move the original hull origin or redistribute lost mass.
    """
    if (key, case) not in CASES:
        raise ValueError((key, case))
    part = "left_leg" if case == "leg" else "left_pod" if key == "oggo" else "left_arm"
    status = "locked" if case == "latched" else "missing"
    craft = assemble(key, limbs={} if case == "intact" else {part: status})
    rig = craft.vehicle(q=craft.q)
    info = craft.info(rig, craft.q)
    info.update(case=case, branch=part if case != "intact" else None)
    return craft.plant, craft.q, rig, info


def ramp(t, T):
    """Exact integral and derivatives of a piecewise-linear unit speed decay.
    Samples at the existing command ticks. Endpoint rates are exactly zero.
    """
    n = round(T / PERIOD)
    speed = 1 - step(np.linspace(0, 1, n + 1))[0]
    acc = np.r_[np.diff(speed) / PERIOD, 0]
    dist = np.r_[0, np.cumsum((speed[:-1] + speed[1:]) * PERIOD * 0.5)]
    j = np.clip(np.floor(t / PERIOD + 1e-9).astype(int), 0, n)
    h = np.clip(t - j * PERIOD, 0, PERIOD)
    return (
        dist[j] + h * (speed[j] + h * acc[j] * 0.5) + np.minimum(t, 0),
        speed[j] + h * acc[j],
        np.where(t >= 0, acc[j], 0),
    )


class Recovery:
    """Despin first, then shortest reacquisition. Translational braking
    runs either alongside both phases or after them. No origin return.
    """

    def __init__(
        self, q, despin, align, brake, parallel, *, omega=W, velocity=V, initial=INITIAL, target=GOAL
    ):
        self.q = q
        self.despin = despin
        self.align = align
        self.brake = brake
        self.at = 0 if parallel else despin + align
        self.T = max(despin + align, self.at + brake)
        self.omega = omega
        self.v = velocity
        self.initial = initial
        self.end = initial * Rotation.from_rotvec(0.5 * despin * omega)
        self.turn = DiscreteTurn(q, (self.end.inv() * target).as_rotvec())

    def sample(self, t, T):
        if abs(T - self.T) > 1e-7:
            raise ValueError(T)
        x, v, a = ramp(t - self.at, self.brake)
        w, slope, der = ramp(t, self.despin)
        remain = self.turn.sample(np.maximum(t - self.despin, 0.0), self.align)
        body = self.initial * Rotation.from_rotvec(w[:, None] * self.omega) * remain.R
        alpha = der[:, None] * self.omega + remain.alpha * (t[:, None] >= self.despin)
        return Ref(
            (x + self.at)[:, None] * self.v,
            v[:, None] * self.v,
            a[:, None] * self.v,
            body,
            slope[:, None] * self.omega + remain.w,
            alpha,
            remain.q,
            remain.dq,
            remain.ddq,
        )

    def preload(self, m, d):
        d.qvel[3:6] = self.omega
        mj.mj_fwdPosition(m, d)
        mj.mj_fwdVelocity(m, d)
        mj.mj_subtreeVel(m, d)
        d.qvel[:3] += self.v - d.subtree_linvel[1]


def peak(rig, q, plan, times):
    ref = plan.sample(np.asarray(times), plan.T)
    return max(
        rig.allocate(rig.at(q, omega=w, alpha=alpha, accel=a), peak=True)[1]
        for w, alpha, a in zip(ref.w, ref.alpha, ref.R.inv().apply(ref.a), strict=True)
    )


def choose(rig, q, parallel, *, omega=W, velocity=V, initial=INITIAL, target=GOAL):
    """Discrete, deliberately conservative sizing; common 80% planning target.
    A successful LP at the probes is only a candidate for nonlinear rollout.
    """
    from functools import partial

    make = partial(Recovery, q, omega=omega, velocity=velocity, initial=initial, target=target)
    for d in np.arange(2.0, 20.1, 0.4):
        d = round(d, 2)
        plan = make(d, 10.0, 20.0, False)
        if peak(rig, q, plan, np.linspace(0, d - 0.02, 21)) < 0.80:
            break
    else:
        raise ArithmeticError("despin")
    plan = make(d, 8.0, 20.0, False)
    stretch = peak(rig, q, plan, d + np.linspace(0.02, 7.98, 41))
    a = 0.4 * max(4, int(np.ceil(20 * np.sqrt(stretch / 0.80))))
    impulse = rig.allocate(rig.at(q, accel=-target.inv().apply(velocity)), peak=True)[1]
    v = 0.4 * max(5, int(np.ceil(1.875 * impulse / 0.80 / 0.4)))
    for gain in np.arange(0, 51):
        # Keep the same attitude solution for the serial test if needed.
        extra = 0.4 * gain
        plan = make(d + (extra * 0.5), a + extra, v + extra, parallel)
        times = np.arange(0.02, plan.T, 0.20)
        if peak(rig, q, plan, times) < 0.86:
            return plan
    raise ArithmeticError("No candidate within planning envelope")


def validate(key, case, parallel, plan, res, settle, *, save=False):
    p, q, r, info = survivor(key, case)
    z, s = flight(r, plan, plan.T, resolution=res, settle=settle, preload=plan.preload, reserve=0.92)
    if np.linalg.norm(z["velocity"][0] - V) > 1e-8 or np.linalg.norm(z["qvel"][0, 3:6] - W) > 1e-12:
        raise AssertionError("Initial state")
    if z["u"][:, ~r.aux].any() or not s["hold_pass"]:
        raise ArithmeticError(("hold", s["hold_error_deg"], s["hold_rate_deg_s"], s["hold_speed_m_s"]))
    if max(s["P_error_Ns"], s["H_error_Nms"]) > 0.002:
        raise ArithmeticError(("balance", s["P_error_Ns"], s["H_error_Nms"]))
    method = "parallel" if parallel else "serial"
    tag = f"{key}_{case}_{method}"
    cut = round(s["total_s"] / s["step_s"])
    error = Rotation.from_quat(z["qpos"][cut:, 3:7], scalar_first=True).magnitude() / D2R
    speed = np.linalg.norm(z["velocity"], axis=1)
    spin = np.linalg.norm(z["qvel"][:, 3:6], axis=1) / D2R
    if error.max() > 0.001 or s["joint_error_deg"] > 0.0001:
        raise ArithmeticError("target")
    if save:
        np.savez_compressed(
            OUT / "records" / (tag + ".npz"),
            **{
                k: z[k][:: res * 4].copy()
                for k in (
                    "t",
                    "qpos",
                    "qvel",
                    "com",
                    "velocity",
                    "tau",
                    "u",
                    "integrals",
                    "H",
                    "force",
                    "moment",
                )
            },
        )
    imp = z["integrals"][-1, :3] + r.mass * V
    angular = z["integrals"][-1, 3:6] + z["H"][0]
    time_stop = np.flatnonzero(spin <= 0.05)[0] * s["step_s"]
    speed_stop = np.flatnonzero(speed <= 0.01)[0] * s["step_s"]
    return dict(
        id=tag,
        key=key,
        case=case,
        mode=method,
        resolution=res,
        despin_s=plan.despin,
        align_s=plan.align,
        brake_s=plan.brake,
        settle_s=settle,
        first_spin_below_005_s=float(time_stop),
        first_speed_below_001_s=float(speed_stop),
        max_displacement_m=float(np.linalg.norm(z["com"], axis=1).max()),
        peak_speed_m_s=float(speed.max()),
        peak_spin_deg_s=float(spin.max()),
        reacquire_deg=float(np.linalg.norm(plan.turn.rv) / D2R),
        final_error_deg=float(error.max()),
        linear_residual_Ns=float(np.linalg.norm(imp)),
        angular_residual_Nms=float(np.linalg.norm(angular)),
        initial_H_Nms=float(np.linalg.norm(z["H"][0])),
        passed=True,
        **{
            k: s[k]
            for k in (
                "route_s",
                "total_s",
                "drift_s",
                "fuel_kg",
                "work_kJ",
                "torque_frac",
                "jet_frac",
                "hold_error_deg",
                "hold_rate_deg_s",
                "hold_speed_m_s",
                "hold_error_m",
                "joint_drift_deg",
                "joint_error_deg",
                "P_error_Ns",
                "H_error_Nms",
                "energy_error_J",
            )
        },
    )


def branch(job, *, save=True):
    key, case, parallel = job
    p, q, r, info = survivor(key, case)
    plan = choose(r, q, parallel)
    for settle in (1.6, 2.4, 3.2):
        try:
            row = validate(key, case, parallel, plan, 1, settle, save=save)
            fine = validate(key, case, parallel, plan, 2, settle)
        except AllocationError:
            raise
        except ArithmeticError:
            if settle >= 3.2:
                raise
        else:
            print(
                row["id"],
                round(row["total_s"], 2),
                round(row["fuel_kg"], 2),
                round(row["max_displacement_m"], 2),
                flush=True,
            )
            return row, fine


def run(workers=8):
    (OUT / "records").mkdir(parents=True, exist_ok=True)
    (OUT / "plants").mkdir(parents=True, exist_ok=True)
    info = []
    for k, c in CASES:
        p, q, r, s = survivor(k, c)
        info.append(s)
        (OUT / "plants" / f"{k}_{c}.xml").write_text(p.xml)
    write(OUT / "plants.json", info)
    jobs = [(k, c, par) for k, c in CASES for par in (True, False)]
    with ProcessPoolExecutor(workers) as pool:
        results = list(pool.map(branch, jobs))
    rows, fine = zip(*results, strict=True)
    write(
        OUT / "summary.json",
        dict(
            rows=rows,
            refined=fine,
            omega_body_deg_s=(W / D2R).tolist(),
            velocity_m_s=V.tolist(),
            initial_wxyz=INITIAL.as_quat(scalar_first=True).tolist(),
            target_wxyz=GOAL.as_quat(scalar_first=True).tolist(),
        ),
    )
    table(OUT / "rows.csv", rows)
    table(OUT / "refined.csv", fine)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--workers", type=int, default=8)
    run(cli.parse_args().workers)
