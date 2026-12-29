"""Recheck timing against archived observations, reconstructed commands and decisions."""

import argparse
import gzip
import json
from collections import Counter
from pathlib import Path

import numpy as np

from ambac.twin.control.gate import digest, file_digest
from scripts.conference import optical_summary, recovery_summary, servo_time
from scripts.conference.media import pack, read

SCHEMA = "ambac.servo/1"
INVENTORY = "cb71e4a8dd4e0610b30885d71cf84edc7c0b04f615cb65e4a8e3e84f6f1d87ed"
DATA = recovery_summary.DATA


def timings(rows):
    def elapsed(key):
        y = values[:, key]
        return dict(ms=optical_summary.distribution(y), late=int((y > 40).sum()))

    values = np.array([p["ns"] for p in rows]) * 1e-6
    old, new = values.T
    return dict(
        n=len(rows),
        first=sum(q["first"] == 0 for q in rows),
        all_gradients=elapsed(0),
        filtered=elapsed(1),
        faster=int((new < old).sum()),
        both_late=int(((old > 40) & (new > 40)).sum()),
        saved=optical_summary.distribution(1 - new / old),
    )


def report(record):
    head = {k: v for k, v in record.items() if k != "results"}
    if head["seed"] != servo_time.SEED or (
        head["inputs"] != servo_time.source() and digest(head["inputs"]) != INVENTORY
    ):
        raise ValueError("Different prediction or sensor study")
    key = digest(head)
    count = Counter()
    total = 0
    entries = []
    for (suite, source), row in zip(servo_time.tasks(), record["results"], strict=True):
        if {k: v for k, v in row.items() if k != "paired"} != servo_time.item(suite, source) | dict(
            setup=key
        ):
            raise ValueError("Unmatched recording")
        count[suite] += 1
        total += row["writes"]
        order = np.random.default_rng(row["seed"]).integers(2, size=row["writes"])
        for q, r in zip(row["paired"], source["previews"], strict=True):
            # Six probe ticks and one passive tick precede action index zero.
            reference = {k: v for k, v in r.items() if k != "wall_ms"}
            i = q["tick"]
            if (
                type(i) is not int
                or not 0 <= i < len(order)
                or abs((i + 7) * 0.04 - r["at_s"]) > 1e-7
                or q["review"] != digest(reference)
                or q["first"] != order[i]
                or len(q["ns"]) != 2
                or not all(type(t) is int and t > 0 for t in q["ns"])
            ):
                raise ValueError("Invalid timing or revision")
            entries.append(
                q
                | dict(
                    suite=suite,
                    step=source["step_us"],
                    remaining=r["remaining"],
                    kept=r.get("kept", "applied"),
                )
            )
    return dict(
        workers=head["workers"],
        recordings=len(record["results"]),
        suites=dict(count),
        writes=total,
        decisions=dict(Counter(q["kept"] for q in entries)),
        all=timings(entries),
        by_remaining={
            str(k): timings([q for q in entries if q["remaining"] == k])
            for k in sorted({q["remaining"] for q in entries}, reverse=True)
        },
        by_suite={
            k: {
                str(us): timings([q for q in entries if q["suite"] == k and q["step"] == us])
                for us in (5000, 2500)
            }
            for k in servo_time.MODES
        },
    )


def read_record(base=DATA):
    path = base / "servo/timing.json.gz"
    ref = read(base / "servo.json")
    if ref["schema"] != SCHEMA or file_digest(path) != ref["sha256"]:
        raise ValueError("Unexpected replay table")
    return json.loads(gzip.decompress(path.read_bytes()))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("--output", type=Path, default=DATA)
    args = p.parse_args()
    raw = read(args.root / "study.json")
    result = report(raw)
    b = json.dumps(raw, allow_nan=False, separators=(",", ":")).encode()
    path = args.output / "servo/timing.json.gz"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(gzip.compress(b, mtime=0))
    pack(args.output / "servo.json", dict(schema=SCHEMA, sha256=file_digest(path), **result))
    print(result["all"])


if __name__ == "__main__":
    main()
