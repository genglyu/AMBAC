"""Generate independent sensor histories and bounded teacher forecasts for AMBAC."""

import argparse
import json
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from pathlib import Path

import numpy as np

from ambac.twin.build import write
from ambac.twin.control.adaptive.execution import adapt, parse
from ambac.twin.control.adaptive.identify import reconstruct
from ambac.twin.control.adaptive.policy import proposal, repertoire
from ambac.twin.control.adaptive.rehearse import attempt
from ambac.twin.control.adaptive.sensors import Picture, estimate_state
from ambac.twin.control.gate import ControlError, digest, file_digest, record_rejection
from ambac.twin.control.records import fingerprint
from scripts.study.adaptive_control import FAMILIES, example


def tasks(seed, count, *, vehicle="rx78", wider=False):
    """One fresh object and goal per draw. Repeated methods never cross a split."""
    rng = np.random.default_rng(seed)
    for i in range(count):
        for family in FAMILIES:
            case = example(rng, family, i, False)
            job, scene = case["job"], case["scene"]
            job["state"]["vehicle"] = vehicle
            if rng.random() >= 0.25 or wider:
                heading = rng.standard_normal(3)
                degrees = rng.uniform(8, 11) if wider else rng.uniform(0.8, 7.5)
                job["goal"]["relative_rotvec_deg"] = (
                    heading * (degrees / np.linalg.norm(heading))
                ).tolist()
            obj = scene.get("attachment")
            if obj and family in ("push", "cable"):
                if i % 3:
                    obj["damping_Ns_m"] = float(rng.uniform(350, 1850))
                if (i // 2) % 3 == 1:
                    obj.pop("speed_m_s")
                if i % 5 != 0:
                    job["goal"]["force_N"] = float(rng.uniform(1100, 2400))
            noise = [0, 1, 10][int(rng.integers(3))]
            case["noise"] = (
                dict(angle_rad=noise * 1e-6, position_m=noise * 1e-5, accel_m_s2=noise * 2e-5)
                if noise
                else {}
            )
            case.update(group=digest(dict(job=job, scene=scene)), factor=noise, missing="limbs" in scene)
            yield case


def actions(contact):
    """Existing six alternatives and twelve grid samples for the continuous proposer."""
    basic = list(repertoire(contact))
    extra = []
    for ticks in [16, 20, 24] if contact else [24, 30, 36]:
        for percent in (0, 25, 50, 75, 100, None):
            option = proposal(contact, ticks, percent or 0, margin=percent is None)
            if option not in basic:
                extra.append(option)
    return basic + extra


def readout(job, observations):
    """No scene, force truth, planned commands or future measurements enter this function."""
    inferred = reconstruct(observations)
    body = inferred.body
    pictures = [Picture.restore(r) for r in observations["frames"]]
    x = estimate_state(
        pictures, inferred.indices, contact=body.fixture.contact, smooth=bool(body.fixture.damping_Ns_m)
    )
    vehicle, _, target, force = parse(job)
    if body.craft.name != vehicle:
        raise ValueError("Inconsistent calibration")
    return body, x, target, force


def labels(job, observations, original):
    # The new alternatives are advisory only. Check the reproduced state before
    # reusing the six predictions from the supervised baseline run.
    b, state, target, force = readout(job, observations)
    view = original["snapshot"]
    if (
        view["observations"] != digest(observations)
        or view["model_xml_sha256"] != fingerprint(b.xml.encode())
        or not np.array_equal(state.q, view["q"])
        or not np.array_equal(state.v, view["v"])
        or not np.array_equal(target.as_quat(scalar_first=True), view["target_wxyz"])
        or force != view["force_N"]
    ):
        raise ValueError("Teacher must use the same initial observation")
    table = []
    for i, c in enumerate(actions(b.fixture.contact)):
        if i < 6:
            row = original["predictions"][i]
            if row["candidate"] != c.name:
                raise ValueError("Expected complete baseline search")
        else:
            row = attempt(b, state, target, c, force)
        table.append(
            dict(
                action=c.name,
                outcome=row["outcome"],
                failed=row.get("failed", [row.get("reason")]),
                cost=row.get("cost"),
                work_J=row.get("metrics", {}).get("positive_work_J"),
                torque_frac=row.get("metrics", {}).get("torque_frac"),
                series_sha256=row.get("series_sha256"),
            )
        )
    return table


def collect(entry, *, root):
    index, c = entry
    dest = root / f"trial-{index:05d}"
    key = dict(index=index, group=c["group"], family=c["family"], seed=c["seed"])
    try:
        r = adapt(c["job"], c["scene"], noise=c["noise"], seed=c["seed"])
    except ControlError as exc:
        if not hasattr(exc, "execution"):
            raise
        record_rejection(dest, exc, c["job"])
        return key | dict(outcome="unknown", reason=str(exc), run=exc.execution.summary["run"])
    r.save(dest)
    s = r.report["weftlark"]
    table = labels(c["job"], r.observations, r.plan)
    write(dest / "labels.json", table)
    return key | dict(
        outcome=s["outcome"],
        reason=s["assessment"]["failed"],
        run=s["run"],
        observations=digest(r.observations),
        labels=digest(table),
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    p.add_argument("--seed", type=int, required=True)
    p.add_argument("--count", type=int, required=True, help="Number per family")
    p.add_argument("--workers", type=int, default=1)
    args = p.parse_args()
    if min(args.count, args.workers) <= 0:
        p.error("Need positive counts")
    plan = list(tasks(args.seed, args.count))
    if len({c["group"] for c in plan}) != len(plan):
        raise ValueError("Duplicate robot or object task")
    args.output.mkdir(parents=True)
    write(
        args.output / "plan.json",
        dict(seed=args.seed, method=file_digest(Path(__file__)), conditions=plan),
    )
    with ProcessPoolExecutor(args.workers) as jobs:
        rows = []
        for row in jobs.map(partial(collect, root=args.output), enumerate(plan)):
            rows.append(row)
            if len(rows) % 50 == 0:
                print(len(rows), len(plan), flush=True)
    write(args.output / "runs.json", rows)
    counts = dict(Counter(r["outcome"] for r in rows))
    print(json.dumps(counts, indent=2))


if __name__ == "__main__":
    main()
