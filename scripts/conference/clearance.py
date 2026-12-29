"""Recompute the Zeong planning field and measure box clearances on the final path."""

import argparse
from pathlib import Path
from types import SimpleNamespace

import fcl
import mujoco as mj
import numpy as np

from ambac.twin.build import write
from ambac.twin.control.gate import file_digest
from ambac.twin.control.spline_clearance import Field
from ambac.twin.control.spline_clock import clamped
from ambac.twin.ms_ambac import initial
from ambac.twin.pace import Timed
from scripts.conference.media import OUT, read


def distances(m, poses):
    """Keep the name of the pair attaining each sample's minimum."""
    d = mj.MjData(m)
    objects = [fcl.CollisionObject(fcl.Box(*(2 * s))) for s in m.geom_size]
    pairs = list(zip(m.pair_geom1, m.pair_geom2, strict=True))
    if not pairs or any(a != mj.mjtGeom.mjGEOM_BOX for a in m.geom_type):
        raise ValueError("Unregistered box model")
    names = [[m.geom(i).name, m.geom(j).name] for i, j in pairs]
    values = []
    ids = []
    for q in poses:
        d.qpos[7:] = q
        mj.mj_fwdPosition(m, d)
        for obj, x, r in zip(objects, d.geom_xpos, d.geom_xmat, strict=True):
            obj.setTransform(fcl.Transform(r.reshape(3, 3).copy(), x.copy()))
        distance = [
            fcl.distance(objects[i], objects[j], fcl.DistanceRequest(), fcl.DistanceResult())
            for i, j in pairs
        ]
        j = int(np.argmin(distance))
        ids.append(j)
        values.append(float(distance[j]))
    return names, ids, values


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    a = p.parse_args()
    src = OUT / "data/maneuvers.json"
    results = read(src)["vehicles"]["zeong"]
    control = results["controls"]
    measured = results["trials"]["rated"]["refined"]
    req, _, _, inv = initial("zeong_ms_wire")
    field = Field.build(inv)
    if field.inventory() != measured["arm_field"]:
        raise ValueError("Different registration or initial state")
    controls = np.array(control["offsets_rad"])
    phase = np.linspace(0, 1, 1 + 100 * len(controls))
    points = inv.q0 + clamped(controls)(phase)
    clock = Timed(
        SimpleNamespace(key="zeong", course=None, gates=np.arange(2)), control["clock_coefficients"]
    )
    seconds = clock.stamp(phase) * measured["time_s"]
    names, ids, gaps = distances(req.craft.plant.model, points)
    i = int(np.argmin(gaps))
    if len(gaps) != measured["clearance_samples"] or abs(min(gaps) - measured["clearance_m"]) > 1e-9:
        raise ValueError("Unexpected minimum clearance")
    print(seconds[i], min(gaps), names[ids[i]], max(gaps), flush=True)
    for j in range(3):
        print(field.grid[j][[0, -1]], np.sum(field.connected, axis=j).max())
    write(
        a.output,
        dict(
            method=file_digest(Path(__file__)),
            source=file_digest(src),
            field=field.inventory(),
            grid_deg=[a.tolist() for a in field.grid],
            pitch_spread_free=field.allowed.sum(axis=2).tolist(),
            pitch_spread_connected=field.connected.sum(axis=2).tolist(),
            pairs=names,
            index=i,
            ids=ids,
            gap_m=gaps,
            seconds=seconds.tolist(),
        ),
    )


if __name__ == "__main__":
    main()
