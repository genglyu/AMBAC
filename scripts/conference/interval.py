"""Independent separating-axis test and local substepping of a missed box contact.

Replay the recorded torque from a command boundary. Collision tests run on
kinematics only. No contact impulse is introduced into this free prediction.
"""

import argparse
from pathlib import Path

import mujoco as mj
import numpy as np

from ambac.twin.control.gate import file_digest
from scripts.conference.media import OUT, pack, read


def separation(model, data, pair):
    """Largest signed separation along all nondegenerate candidate OBB axes."""
    i, j = pair
    R, S = data.geom_xmat[[i, j]].reshape(2, 3, 3).transpose(0, 2, 1)
    cross = np.cross(R[:, None], S[None]).reshape(9, 3)
    basis = np.vstack((R, S, cross[np.linalg.norm(cross, axis=1) > 1e-12]))
    basis /= np.linalg.norm(basis, axis=1)[:, None]
    center = data.geom_xpos[i] - data.geom_xpos[j]
    gaps = (
        abs(basis @ center)
        - abs(basis @ R.T) @ model.geom_size[i]
        - abs(basis @ S.T) @ model.geom_size[j]
    )
    return float(gaps.max())


def replay(folder, names, step, start=4.76, width=0.02):
    path = folder / "trace.npz"
    model = mj.MjModel.from_xml_path(str(folder / "plant.xml"))
    model.opt.timestep = step
    d = mj.MjData(model)
    pair = [model.geom(name).id for name in names]
    if not np.all(model.geom_type[pair] == mj.mjtGeom.mjGEOM_BOX):
        raise ValueError("Expected collision boxes")
    with np.load(path, allow_pickle=False) as data:
        t = data["t"]
        k = int(np.argmin(abs(t - start)))
        stop = int(np.argmin(abs(t - start - width)))
        if abs(t[k] - start) > 1e-8 or abs(t[stop] - start - width) > 1e-8:
            raise ValueError("Clock mismatch")
        torques = data["tau"][k:stop]
        if not (torques == torques[0]).all():
            raise ValueError("Changing torque in check interval")
        d.qpos[:] = data["qpos"][k]
        d.qvel[:] = data["qvel"][k]
        d.time = t[k]
        d.ctrl[:] = torques[0]
        expected = data["qpos"][k : stop + 1]
        base = t[1]
    sat = []
    mjdist = []
    poses = []
    for k in range(round(width / step) + 1):
        if k:
            mj.mj_step(model, d)
        mj.mj_fwdPosition(model, d)
        sat.append(separation(model, d, pair) * 1000)
        mjdist.append(mj.mj_geomDistance(model, d, *pair, 0.1, None) * 1000)
        poses.append(d.qpos.copy())
    dates = np.arange(len(sat)) * step + start
    bad = np.flatnonzero(np.array(sat) < 0)
    qerr = float(np.max(np.abs(np.array(poses)[:: round(base / step)] - expected)))
    if qerr > 1.0e-6 or not np.array_equal(np.sign(sat), np.sign(mjdist)):
        raise ValueError("Independent replay disagrees with trajectory or contact sign")
    return dict(
        dt_s=step,
        source_step_s=base,
        source=file_digest(path),
        plant=file_digest(folder / "plant.xml"),
        max_pose_component_error=qerr,
        t_s=dates.round(9).tolist(),
        sat_mm=sat,
        engine_mm=mjdist,
        first_last_s=dates[bad[[0, -1]]].tolist() if len(bad) else [],
        inside_steps=len(bad),
        minimum_mm=min(sat),
        minimum_s=float(dates[np.argmin(sat)]),
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("--output", type=Path, default=OUT / "data/interval.json")
    a = p.parse_args()
    names = ["collision_hull_10", "collision_fore_r_1"]
    rows = []
    for step in (5000, 2500):
        folder = a.root / "panel" / ("017-" + str(step) + "-sparse")
        assert read(folder / "readings.json")["vehicle"] == "zeong"
        for us in (step, 125, 25):
            row = replay(folder, names, us * 1e-6)
            print(
                step,
                us,
                row["first_last_s"],
                round(row["minimum_mm"], 6),
                row["max_pose_component_error"],
            )
            rows.append(row)
    pack(a.output, dict(names=names, results=rows))


if __name__ == "__main__":
    main()
