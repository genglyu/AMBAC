"""Check all survey variants, preserve trial-level evidence, and count matched outcomes."""

import argparse
import gzip
import json
from collections import Counter
from hashlib import sha256
from pathlib import Path

import numpy as np

from ambac.twin.control.gate import digest, file_digest
from scripts.conference import optical
from scripts.conference.media import OUT, ROOT, pack, read

DATA = OUT / "data"
SCHEMA = "ambac.optical/1"
# Full source vector from a0a257a. Library, sensor and task checks below
# still apply to archived trajectories when the live predictor evolves.
ARCHIVED_CODE = "94b023185c01ac243f992bff4e5dc8cc40a77d7befb058d6b7af9d68266681be"


def cases(name, record):
    """Yield the same physical task at both time steps. Reject a partial panel."""
    rows = record["results"]
    meta = {k: v for k, v in record.items() if k != "results"}
    expected = {
        "suite": name,
        "seed": optical.FRESH.get(name, optical.SEED),
        "sensors": file_digest(optical.NOISE),
        "method": file_digest(Path(optical.__file__)),
        "library": file_digest(optical.BOOK),
        "strokes": None if name == "trim" else file_digest(optical.STROKES),
        "inputs": {
            s: file_digest(ROOT / "ambac/twin/control/adaptive" / (s + ".py")) for s in optical.SOURCES
        },
    }
    if digest(meta["inputs"]) == ARCHIVED_CODE:
        expected["inputs"] = meta["inputs"]
    if any(meta[k] != v for k, v in expected.items()) or len(set(meta["peers"])) != 3:
        raise ValueError("Unexpected sensor, planner, protocol or library")
    batch = digest(meta)
    groups = {}
    checks = set()
    for entry, task in zip(rows, optical.tasks(name), strict=True):
        if entry["inputs"] != batch or any(entry[k] != v for k, v in task.items()):
            raise ValueError("Stale task or wrong order")
        if entry["run"] in checks or len(entry["log"]) != 64 or entry["writes"] < 1:
            raise ValueError("Missing or duplicate evidence")
        checks.add(entry["run"])
        ok = entry["outcome"] == "success"
        if entry["outcome"] in ("success", "failure"):
            if not entry["rebuilt"] or not entry["channels"] or bool(entry["failed"]) == ok:
                raise ValueError("Missing reconstruction or inconsistent outcome")
            if entry["within_18s"] != (ok and entry["measurements"]["cutoff_s"] <= 18 + 1e-8):
                raise ValueError("Inconsistent deadline")
        elif entry["outcome"] != "unknown" or not entry.get("reason") or entry["within_18s"]:
            raise ValueError("Invalid or unexplained rejection")
        groups.setdefault((task["case"], task["mode"]), {})[task["step_us"]] = entry
    return [(a[5000], a[2500]) for a in groups.values()]


def outcome(pair):
    labels = {r["outcome"] for r in pair}
    if labels == {"success"}:
        return "success"
    return "failure" if "failure" in labels else "unknown"


def timed(pair):
    return all(r["within_18s"] for r in pair)


def distribution(a):
    a = list(a)
    if not a:
        return None
    return dict(
        n=len(a), median=float(np.median(a)), p95=float(np.percentile(a, 95)), maximum=float(max(a))
    )


def count(pairs):
    rows = [r for pair in pairs for r in pair]
    good = [p for p in pairs if outcome(p) == "success"]
    fine = [p[1] for p in pairs if p[1]["outcome"] != "unknown"]
    completed = [r for r in rows if r["outcome"] != "unknown"]
    estimation = [r for r in fine if "loss" in r["scene"]]
    rigid = [r for r in fine if "attachment" in r["scene"]]
    counts = Counter(map(outcome, pairs))
    return dict(
        tasks=len(pairs),
        success=counts["success"],
        unknown=counts["unknown"],
        failure=counts["failure"],
        within_18s=sum(map(timed, pairs)),
        periodic_passed=sum(all(x["periodic"] for x in p) for p in good),
        missed_pair_count=sum(a["outcome"] != b["outcome"] for a, b in pairs),
        steps=dict(Counter(r["outcome"] for r in rows)),
        reasons=dict(Counter(r["reason"] for r in rows if "reason" in r)),
        writes=sum(r["writes"] for r in rows),
        reconstructed=len(completed),
        verified_writes=sum(r["writes"] for r in completed),
        events=sum(r["events"] for r in rows),
        simulated_s=distribution(p[1]["measurements"]["cutoff_s"] for p in good),
        fine=dict(
            completed=len(fine),
            identified=sum(r["part"] == r["scene"]["loss"]["body"] for r in estimation),
            abs_loss_error=distribution(
                abs(r["inferred_loss"] - r["scene"]["loss"]["fraction"]) for r in estimation
            ),
            abs_load_error_kg=distribution(
                abs(r["payload_kg"] - r["scene"]["attachment"]["mass_kg"]) for r in rigid
            ),
            before_trim_deg=distribution(r["at_trim_deg"] for r in fine if r["used_shape"]),
            decision_ms=distribution(r["decision_ms"] for r in fine),
            fit_ms=distribution(r["fit_ms"] for r in fine),
            proposal_ms=distribution(r["proposal_ms"] for r in fine),
            forecast_ms=distribution(r["forecast_ms"] for r in fine),
            min_gap_m=min((r["measurements"]["box_gap_capped_m"] for r in fine), default=None),
        ),
    )


def matched(pairs, left, right):
    a = {x[0]["case"]: x for x in pairs if x[0]["mode"] == left}
    b = {x[0]["case"]: x for x in pairs if x[0]["mode"] == right}
    if a.keys() != b.keys():
        raise ValueError("Incomplete contrast")

    def compare(test):
        c = Counter((test(a[k]), test(b[k])) for k in a)
        return dict(
            both=c[True, True], left=c[True, False], right=c[False, True], neither=c[False, False]
        )

    return dict(passed=compare(lambda p: outcome(p) == "success"), timely=compare(timed))


def report(name, record):
    pairs = cases(name, record)
    modes = sorted({p[0]["mode"] for p in pairs})
    contrasts = (
        ("repair", "predict"),
        ("practice", "angle"),
        ("angle", "anticipate"),
        ("practice", "anticipate"),
        ("local", "frozen"),
        ("frozen", "repair"),
        ("unguarded", "sparse"),
        ("sparse", "repair"),
        ("repair", "practice"),
    )
    return dict(
        runs=len(record["results"]),
        factors={m: count([p for p in pairs if p[0]["mode"] == m]) for m in modes},
        comparisons={
            a + "-" + b: matched(pairs, a, b) for a, b in contrasts if a in modes and b in modes
        },
    )


def archive(root, out):
    studies = {}
    for name in optical.SUITES:
        record = read(root / name / "study.json")
        summary = report(name, record)
        data = json.dumps(record, ensure_ascii=False, separators=(",", ":"), allow_nan=False).encode()
        blob = gzip.compress(data, mtime=0)
        path = out / "optical" / (name + ".json.gz")
        path.parent.mkdir(exist_ok=True, parents=True)
        path.write_bytes(blob)
        studies[name] = dict(**summary, sha256=sha256(blob).hexdigest())
        print(
            name, len(blob), {m: (z["success"], z["within_18s"]) for m, z in summary["factors"].items()}
        )
    pack(out / "optical.json", dict(schema=SCHEMA, studies=studies))


def read_record(name, base=DATA):
    p = base / "optical" / (name + ".json.gz")
    listing = read(base / "optical.json")
    if listing["schema"] != SCHEMA or file_digest(p) != listing["studies"][name]["sha256"]:
        raise ValueError("Untrusted trial record")
    return json.loads(gzip.decompress(p.read_bytes()))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("--output", type=Path, default=DATA)
    args = p.parse_args()
    archive(args.root, args.output)


if __name__ == "__main__":
    main()
