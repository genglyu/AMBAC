"""Count each task once and measure paired wall times at each integration resolution."""

from scripts.conference import optical_summary, recovery_summary, rollouts, sampling_summary

SCHEMA = "ambac.rollouts/1"
TAG = "rollouts"


def match(pairs, left, right):
    records = {(r["case"], r["step_us"], r["mode"]): r for p in pairs for r in p}
    return {
        str(us): [
            (r, records[i, step, right])
            for (i, step, m), r in records.items()
            if step == us and m == left
        ]
        for us in (5000, 2500)
    }


def comparison(rows, key):
    a = [r[key] for r, _ in rows]
    b = [r[key] for _, r in rows]
    if any(t <= 0 for t in a + b):
        raise ValueError("Timing must be positive")
    distribution = optical_summary.distribution
    return dict(
        left=distribution(a),
        right=distribution(b),
        fraction_saved=distribution(1 - y / x for x, y in zip(a, b, strict=True)),
        faster=sum(y < x for x, y in zip(a, b, strict=True)),
    )


def timing(pairs):
    complete = [(l, r) for l, r in pairs if l["outcome"] == r["outcome"] == "success"]
    return dict(
        wall_s=comparison(pairs, "wall_s"), frame_to_advice_ms=comparison(complete, "frame_to_advice_ms")
    )


def clean(row):
    # A suggestion summary includes the selected implementation identity.
    # Check actual starts, every trajectory digest, controls, decisions,
    # measurements, and vetoes before comparing times.
    skip = {
        "run",
        "log",
        "mode",
        "method_sha256",
        "suggestion",
        "wall_s",
        "proposal_ms",
        "decision_ms",
        "fit_ms",
        "frame_to_advice_ms",
        "forecast_ms",
        "unique_shapes",
        "reused",
        "lookups",
        "previews",
    }
    data = {k: v for k, v in row.items() if k not in skip}
    for field, omit in (("lookups", "suggestion"), ("previews", "wall_ms")):
        data[field] = [{k: v for k, v in u.items() if k != omit} for u in row.get(field, [])]
    return data


def report(name, record):
    pairs = recovery_summary.checked_pairs(rollouts, name, record)
    contrast = recovery_summary.contrast(pairs, "checked", "shared")
    by_step = match(pairs, "checked", "shared")
    stats = {}
    for step, rows in by_step.items():
        for l, r in rows:
            if clean(l) != clean(r):
                raise ValueError("Sharing changed a decision or a measured outcome")
            if r["outcome"] == "success":
                trials = {m["candidate"] for lookup in r["lookups"] for m in lookup["reviews"]}
                if (
                    r["selection"] not in r["reused"]
                    or not set(r["reused"]) <= trials
                    or len(trials) != r["unique_shapes"]
                ):
                    raise ValueError("Inconsistent numerical review count")
        stats[step] = timing(rows) | dict(
            reused=sum(len(r.get("reused", ())) for _, r in rows),
            unique=sum(r.get("unique_shapes", 0) for _, r in rows),
        )
    return dict(runs=len(record["results"]), comparison=contrast, timing=stats)


def read_record(name, base=recovery_summary.DATA):
    return recovery_summary.read_record(name, base, tag=TAG, schema=SCHEMA)


if __name__ == "__main__":
    sampling_summary.aggregate(__doc__, rollouts, SCHEMA, TAG, report)
