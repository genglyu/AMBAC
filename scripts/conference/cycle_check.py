"""Reproduce the half-turn sensitivity example from proposals alone."""

import argparse
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from ambac.twin.build import write
from ambac.twin.control.gate import file_digest
from ambac.twin.control.spline_clock import Curve, Repeat
from ambac.twin.control.tracking import Candidate, Oriented, evaluate
from ambac.twin.controller import Request
from ambac.twin.ms_ambac import initial
from ambac.twin.pace import Timed
from scripts.conference.media import OUT, read


def examine(row):
    if row["cycles"] != 6:
        raise ValueError("Expected a half turn")
    name = row["vehicle"]
    req = Request.parse(row["job"])
    _, rig, ch, inv = initial(req.craft.name)
    coeff = row["controls"]
    goal = Rotation.from_rotvec(row["nominal"]["cycle_rotvec_rad"])
    net = goal**6
    if (net.inv() * req.target).magnitude() > 1e-10 or np.any(coeff["offsets_rad"][-1]):
        raise ValueError("Incorrect goal or end conditions")
    stroke = Curve(inv, goal, coeff["offsets_rad"])
    timed = Timed(stroke, np.array(coeff["clock_coefficients"]))
    path = Oriented(Repeat(timed, goal, 6), ch.x.R, ch.x.com)
    length = timed.seconds() * 6
    if abs(length - row["nominal"]["time_s"]) > 1e-9:
        raise ValueError("Different clock")
    c = Candidate("ambac-spline", rig, path, length, 0, True, 12, {})
    difference = {}
    for fine in (False, True):
        stats, track = evaluate(req, ch, c, fine=fine)
        if np.any(track["u"]) or np.any(track["tau"][track["t"] >= length - 1e-8]):
            raise ValueError("Unexpected actuation")
        for k in (
            "target_error_deg",
            "hold_rate_deg_s",
            "work_kJ",
            "peak_power_kW",
            "peak_rate",
            "path_margin",
            "joint_drift_deg",
            "peak_torque",
            "max_P_error_Ns",
            "max_H_error_Nms",
        ):
            prior = row["refined" if fine else "nominal"][k]
            if not np.isclose(prior, stats[k], atol=1e-8, rtol=1e-7):
                raise ValueError("Different measurement: " + k)
            difference[k] = max(abs(stats[k] - prior), difference.get(k, 0))
    print(name, length, max(difference.values()), flush=True)
    return dict(vehicle=name, time_s=length, maximum_differences=difference)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    args = p.parse_args()
    result = {}
    for name in ("half_angle", "repeat"):
        src = OUT / f"data/{name}.json"
        selected = [r for r in read(src)["trials"] if r["cycles"] == 6]
        result[name] = dict(source=file_digest(src), rows=[examine(r) for r in selected])
    write(args.output, dict(method=file_digest(Path(__file__)), checks=result))


if __name__ == "__main__":
    main()
