"""Unpowered high-rate self-impact experiment.

Free evolution on the same MuJoCo model, once with active body contact and
once with body contact suppressed to measure the transferred motion. Hard
joint limits remain physical in both cases. The latter is a diagnostic only.
"""

import argparse
import json
from dataclasses import dataclass
from pathlib import Path

import mujoco as mj
import numpy as np

from ..simulate import _CALLBACK_LOCK
from .build import write
from .common import D2R
from .condition import number
from .contact import Ledger
from .controller import Request, Snapshot, record_state
from .fleet import save_reference
from .mobility import table
from .transmission import Transmission, differences


@dataclass
class Coast:
    report: dict
    series: dict
    xml: str

    def save(self, folder):
        folder = Path(folder)
        folder.mkdir(exist_ok=True, parents=True)
        save_reference(folder, self.report["input"], self.xml)
        write(folder / "impact.json", self.report)
        write(folder / "next_state.json", self.report["next_state"])
        write(folder / "input.json", self.report["input"])
        table(folder / "transmission.csv", self.report["transfer"]["links"])
        np.savez_compressed(folder / "coast.npz", **self.series)


def release(job, duration=0.08, *, resolution=1, contact=True, verify=True):
    """No actuator or base loads. The callback only reads stage wrenches.
    A separate pass with no callback verifies that observation is passive.
    """
    duration = number(duration, "duration", 1e-6)
    if type(resolution) is not int or resolution <= 0:
        raise ValueError("resolution must be a positive integer")
    options = dict(self_contact="allow", emergency=True)
    if "contact_law" in job.get("options", {}):
        options["contact_law"] = job["options"]["contact_law"]
    req = Request.parse(dict(state=job["state"], options=options))
    r = req.craft.vehicle()
    m = r.m
    if not contact:
        m.opt.disableflags |= int(mj.mjtDisableBit.mjDSBL_CONTACT)
    start = Snapshot.start(req, r)
    d = mj.MjData(m)
    start.load(m, d)
    track = Ledger(r)
    steps = max(1, int(np.ceil(12800 * duration - 1e-10))) * resolution * track.scale
    m.opt.timestep = dt = duration / steps
    n = steps + 1
    series = {
        k: np.zeros((n, nc))
        for k, nc in (("qpos", m.nq), ("qvel", m.nv), ("H", 3), ("com", 3), ("velocity", 3))
    }
    series.update(
        t=np.arange(n) * dt,
        energy=np.zeros(n),
        contact_work_J=np.zeros(n),
        contact_Ns=np.zeros(n),
        max_depth_m=np.zeros(n),
    )
    weights = np.array([1.0, 2.0, 2.0, 1.0]) * dt / 6
    stage = 0
    bearing = 0.0
    series["bearing_work_J"] = np.zeros(n)
    transfer = Transmission(m, start, n, series)

    def sense(m, d):
        nonlocal stage, bearing
        bearing += weights[stage] * float(d.qfrc_passive @ d.qvel)
        mj.mj_fwdActuation(m, d)
        mj.mj_fwdAcceleration(m, d)
        mj.mj_fwdConstraint(m, d)
        if d.nefc:
            track.collect(d, weights[stage])
        transfer.collect(d, weights[stage])
        stage += 1

    with _CALLBACK_LOCK:
        old = mj.get_mjcb_control()
        try:
            mj.set_mjcb_control(sense)
            for i in range(n):
                mj.mj_fwdPosition(m, d)
                mj.mj_fwdVelocity(m, d)
                mj.mj_subtreeVel(m, d)
                transfer.sample(d, track, i)
                mj.mj_fullM(m, d, r.M)
                series["qpos"][i] = d.qpos
                series["qvel"][i] = d.qvel
                series["H"][i] = d.subtree_angmom[1]
                series["com"][i] = d.subtree_com[1]
                series["velocity"][i] = d.subtree_linvel[1]
                series["energy"][i] = 0.5 * d.qvel @ r.M @ d.qvel
                series["contact_work_J"][i] = track.work
                series["contact_Ns"][i] = track.normal
                series["bearing_work_J"][i] = bearing
                series["max_depth_m"][i] = track.depth
                if i == steps:
                    break
                stage = 0
                mj.mj_step(m, d)
                if stage != 4 or d.ctrl.any() or d.qfrc_applied.any() or d.xfrc_applied.any():
                    raise AssertionError("Coast must have no applied load")
            if d.warning.number.any():
                raise ArithmeticError("MuJoCo warning on free coast")
            replay = None
            if verify:
                mj.set_mjcb_control(None)
                other = mj.MjData(m)
                start.load(m, other)
                mj.mj_step(m, other, nstep=steps)
                replay = max(
                    float(np.max(abs(other.qpos - d.qpos))), float(np.max(abs(other.qvel - d.qvel)))
                )
                if replay > 1.0e-9 or other.warning.number.any():
                    raise AssertionError(f"Contact instrumentation changed physical outcome: {replay}")
        finally:
            mj.set_mjcb_control(old)
    if not all(np.isfinite(v).all() for v in series.values()):
        raise ArithmeticError("Nonfinite impact")
    delta = series["energy"] - series["energy"][0]
    P = float(np.linalg.norm(r.mass * (series["velocity"] - start.v), axis=1).max())
    H = float(np.linalg.norm(series["H"] - start.H, axis=1).max())
    error = float(np.max(abs(delta - series["contact_work_J"] - series["bearing_work_J"])))
    if max(P, H) > 0.002:
        raise ArithmeticError(f"Unpowered momentum balance {P, H}")
    report = dict(
        input=job,
        contact_enabled=contact,
        duration_s=duration,
        step_s=dt,
        contact=track.summary(),
        transfer=transfer.report(),
        P_error_Ns=P,
        H_error_Nms=H,
        energy_error_J=error,
        energy_change_J=float(delta[-1]),
        bearing_work_J=bearing,
        initial_energy_J=float(series["energy"][0]),
        initial_H_Nms=start.H.tolist(),
        final_body_rate_deg_s=(d.qvel[3:6] / D2R).tolist(),
        peak_speed_frac=float(np.max(abs(series["qvel"][:, 6:]) / r.speed, initial=0)),
        actuator_impulse_Ns=0.0,
        unobserved_replay_error=replay,
        next_state=record_state(req.craft, series, -1),
    )
    return Coast(report, series, req.craft.plant.xml)


def compare(job, duration=0.08, *, resolution=1):
    actual = release(job, duration, resolution=resolution)
    ghost = release(job, duration, resolution=resolution, contact=False)
    differences(actual, ghost)
    a = actual.series
    drift = a["qvel"] - ghost.series["qvel"]
    a["base_no_contact"] = ghost.series["qvel"][:, :6]
    a["joint_no_contact"] = ghost.series["qvel"][:, 6:]
    actual.report.update(
        no_contact_energy_change_J=ghost.report["energy_change_J"],
        body_spin_effect_deg_s=float(np.linalg.norm(drift[-1, 3:6]) / D2R),
        peak_body_spin_effect_deg_s=float(np.linalg.norm(drift[:, 3:6], axis=1).max() / D2R),
        peak_hinge_effect_deg_s=float(np.max(abs(drift[:, 6:]), initial=0.0) / D2R),
        body_velocity_effect_m_s=float(np.linalg.norm(drift[-1, :3])),
    )
    return actual


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("request", type=Path)
    parser.add_argument("--duration", type=float, default=0.08)
    parser.add_argument("--resolution", type=int, default=1)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = compare(json.loads(args.request.read_text()), args.duration, resolution=args.resolution)
    result.save(args.output)
    print(
        json.dumps(
            {k: v for k, v in result.report.items() if isinstance(v, (bool, int, float))}, indent=2
        )
    )


if __name__ == "__main__":
    main()
