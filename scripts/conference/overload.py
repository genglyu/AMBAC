"""Diagnose a rejected 18 s transfer by slowing it down with the same rating.

No increase of the physical torque or speed limit, no target relaxation.
"""

import argparse
from dataclasses import replace
from pathlib import Path

import numpy as np

from ambac.twin.build import write
from ambac.twin.control.gate import digest, file_digest
from scripts.conference.distribution import design, fixed_path, measure
from scripts.conference.media import OUT, read


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    args = p.parse_args()
    source = OUT / "data/distribution.json"
    (item,) = [
        r
        for r in read(source)["results"]
        if r["original"].get("reason") == "Torque, speed or valve limit"
    ]
    k = item["vehicle"]
    params = read(OUT / "data/shapes.json")["trajectories"][f"{k}-08"]
    params.pop("index")
    if digest(params) != item["original_controls"]:
        raise ValueError("Changed path")
    job, ch, inv = design(k, item["shift"])
    motion, end = fixed_path(inv, ch, params)
    duration = 24.0
    slower = measure(job, ch, replace(motion, T=duration), end)
    ratio = duration / motion.T
    prediction = {}
    for step in ("nominal", "refined"):
        actual = slower[step]
        prediction[step] = dict(
            relative_rate=actual["peak_rate"] * ratio,
            relative_torque=actual["peak_torque"] * ratio**2,
            predicted_error_deg=float(np.rad2deg((job.target.inv() * end).magnitude())),
        )
    record = dict(
        method=file_digest(Path(__file__)),
        source=file_digest(source),
        controls=digest(params),
        vehicle=k,
        shift=item["shift"],
        measured=slower,
        estimated_at_18s=prediction,
    )
    write(args.output, record)
    print(prediction)


if __name__ == "__main__":
    main()
