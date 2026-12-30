"""Fault injection inside the last servo interval, not an admissible new control tick."""

import argparse
import json
from copy import copy
from dataclasses import replace
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from ambac.twin.build import write
from ambac.twin.control.gate import digest, file_digest
from ambac.twin.control.spline_clock import Curve
from ambac.twin.control.tracking import Candidate, Oriented, evaluate
from ambac.twin.ms_ambac import initial
from ambac.twin.ms_comparison import TARGET
from ambac.twin.pace import Timed
from scripts.conference.media import OUT, pack
from scripts.documentary.pack import clip


def drift(m, q, v, dt, seconds):
    model = copy(m)
    model.opt.timestep = dt
    if mj.get_mjcb_control() is not None:
        raise ValueError("External controller would contaminate an undriven test")
    d = mj.MjData(model)
    d.qpos[:] = q
    d.qvel[:] = v
    states = []
    optical = []
    stride = round(0.0025 / dt)
    for i in range(round(seconds / dt) + 1):
        if i:
            mj.mj_step(model, d)
        if d.ncon or d.ctrl.any() or d.xfrc_applied.any() or d.qfrc_applied.any():
            raise ValueError("Contact or force during coast")
        states.append(np.r_[d.qpos[3:7], np.linalg.norm(d.qvel[3:6]), np.max(abs(d.qpos[7:] - q[7:]))])
        if not i % stride:
            mj.mj_fwdPosition(model, d)
            optical.append((d.qpos.copy(), d.qvel.copy(), d.subtree_com[1].copy()))
    return np.stack(states), optical


def measurements(m, z, cut, step, *, replay=None):
    i = round(cut / step)
    if abs(z["t"][i] - cut) > 1e-7:
        raise ValueError("Different cut time")
    coast, samples = drift(m, z["qpos"][i], z["qvel"][i], step, 2)
    if replay is not None:
        stride = round(0.0025 / step)
        if i % stride or len(samples) != 801:
            raise ArithmeticError("Different capture rate")
        arrays = {
            key: np.vstack([z[key][:i:stride], coast_values])
            for key, coast_values in zip(
                ("qpos", "qvel", "com"), zip(*samples, strict=True), strict=True
            )
        }
        arrays["t"] = np.arange(len(arrays["qpos"])) * 0.0025
        info = dict(time=cut, vehicle="rx78", id=replay.stem, fault=replay.stem == "early")
        pack(replay, clip(arrays, info, index=np.arange(len(arrays["t"]))))
    err = (TARGET.inv() * Rotation.from_quat(coast[:, :4], scalar_first=True)).magnitude()
    table = np.rad2deg(np.column_stack([err, coast[:, 4:]]))
    angle, spin, travel = table.max(0)
    stride = round(0.01 / step)
    return dict(
        cut_s=cut,
        step_s=step,
        initial_error_deg=table[0, 0],
        initial_spin_deg_s=table[0, 1],
        max_error_deg=angle,
        max_spin_deg_s=spin,
        max_joint_drift_deg=travel,
        passed=bool(max(angle, spin, travel) <= 0.001),
        at_s=(step * np.arange(0, len(table), stride)).tolist(),
        track=table[::stride].tolist(),
    )


def compare(source, out):
    result = json.loads(source.read_text())["vehicles"]["rx78"]
    prior = result["trials"]["rated"]
    coeff = result["controls"]
    if digest(coeff) != prior["planned_shape"]:
        raise ValueError("Different action")
    req, rig, ch, inv = initial("rx78_ms_grille")
    req = replace(req, target=TARGET, search="spline")
    shape = Curve(inv, TARGET, coeff["offsets_rad"])
    path = Oriented(Timed(shape, coeff["clock_coefficients"]), ch.x.R, ch.x.com)
    T = prior["refined"]["time_s"]
    c = Candidate("ambac-spline", rig, path, T, 0, True, 12, {})
    trials = []
    for fine in (False, True):
        row, z = evaluate(req, ch, c, fine=fine)
        for cut in (T, T - 0.0025):
            name = "early" if cut < T else "on-time"
            replay = out.parent.parent / "replay" / (name + ".json") if fine else None
            a = measurements(rig.m, z, cut, row["step_s"], replay=replay)
            if a["initial_error_deg"] > 0.001 or a["passed"] != (cut == T):
                raise ArithmeticError(a)
            if cut == T:
                values = ["target_error_deg", "hold_rate_deg_s", "joint_drift_deg"]
                fresh = [a["max_error_deg"], a["max_spin_deg_s"], a["max_joint_drift_deg"]]
                np.testing.assert_allclose(fresh, [row[k] for k in values], atol=1e-8, rtol=1e-6)
            elif a["initial_spin_deg_s"] <= 0.001:
                raise ArithmeticError("Expected a rotating hull")
            print(
                fine,
                cut,
                a["initial_error_deg"],
                a["initial_spin_deg_s"],
                a["max_error_deg"],
                a["max_joint_drift_deg"],
            )
            trials.append(a)
    write(
        out,
        dict(
            method=file_digest(Path(__file__)),
            source=file_digest(source),
            columns=["error_deg", "rate_deg_s", "joint_drift_deg"],
            trials=trials,
        ),
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--source", type=Path, default=OUT / "data/maneuvers.json")
    p.add_argument("--output", type=Path, default=OUT / "data/coast.json")
    a = p.parse_args()
    compare(a.source, a.output)
