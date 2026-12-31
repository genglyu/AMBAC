"""Post-hoc additional basis functions on difficult orientation requests.

Preserve all the earlier failures. The last four directions were chosen
while the previous batch was still running, so one already has a witness.
"""

import argparse
import json
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from ambac.twin.build import write
from ambac.twin.control.gate import file_digest
from ambac.twin.fleet import catalogue_digest
from scripts.conference.sphere import trial

WIDTHS = {"zeong": (64,), "ball": (16, 26), "oggo": (54, 64)}
FINAL = [1, 10, 11, 18]
SEEDS = [1, 0, 2]


def inputs(base, retries):
    sphere = json.loads(base.read_text())
    trials = sphere["results"]
    practice = json.loads(retries.read_text())
    if any(r.get("catalogue_sha256") != catalogue_digest() for r in (sphere, practice)):
        raise ValueError("Different installed models")
    if practice["source"] != file_digest(base):
        raise ValueError("Retry records and original search do not match")
    combined = trials + practice["results"]
    solved = {(r["vehicle"], r["axis"]) for r in combined if r["passed"]}
    remaining = [(r["vehicle"], r["axis"]) for r in trials if (r["vehicle"], r["axis"]) not in solved]
    if len(trials) != 130 or len(practice["results"]) != 198 or len(remaining) != 17:
        raise ValueError("The follow-up design assumes the archived first two rounds")
    third = [(k, i, n, seed) for seed in SEEDS for k, i in remaining for n in WIDTHS[k]]
    fourth = [("zeong", i, 84, seed) for seed in SEEDS for i in FINAL]
    return combined, third + fourth


def run(job):
    dest, (key, i, n, seed) = job
    folder = dest / f"{n}-{seed}"
    folder.mkdir(parents=True, exist_ok=True)
    return trial((folder, key, i, None, seed), knots=n)


def report(folder, base, practice, rows):
    earlier, requested = inputs(base, practice)
    if requested != [(r["vehicle"], r["axis"], r["recipe"]["knots"], r["recipe"]["seed"]) for r in rows]:
        raise ValueError("Changed additional search design")
    archive = earlier + rows
    stages = []
    for end in [130, 328, 400, len(archive)]:
        viable = {}
        for j, r in enumerate(archive[:end]):
            if not r["passed"]:
                continue
            if r["on_time"] != (r["time_s"] <= 18 + 1e-8):
                raise ValueError("Inconsistent deadline")
            pair = r["vehicle"], r["axis"]
            if pair not in viable or r["time_s"] < archive[viable[pair]]["time_s"]:
                viable[pair] = j
        stages.append(
            dict(
                attempts=end,
                solved=len(viable),
                on_time=sum(archive[j]["on_time"] for j in viable.values()),
                count_by_vehicle=dict(Counter(r["vehicle"] for r in archive[:end])),
                witness={f"{k}-{i:02d}": j for (k, i), j in sorted(viable.items())},
            )
        )
    result = dict(
        catalogue_sha256=catalogue_digest(),
        method=file_digest(Path(__file__)),
        sphere=file_digest(base),
        practice=file_digest(practice),
        stages=stages,
        results=rows,
    )
    write(folder / "expanded.json", result)
    print([(r["attempts"], r["solved"], r["on_time"]) for r in stages])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    p.add_argument("--sphere", type=Path, required=True)
    p.add_argument("--practice", type=Path, required=True)
    p.add_argument("--workers", type=int, default=1)
    a = p.parse_args()
    _, requests = inputs(a.sphere, a.practice)
    a.output.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(a.workers) as pool:
        rows = list(pool.map(run, [(a.output, row) for row in requests]))
    report(a.output, a.sphere, a.practice, rows)


if __name__ == "__main__":
    main()
