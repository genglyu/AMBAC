"""Paired evidence for single-arm retrieval, including the targets still unsolved."""

import argparse
import gzip
import json
from collections import Counter
from pathlib import Path

from ambac.twin.control.gate import digest, file_digest
from scripts.conference import optical_summary as prior
from scripts.conference import recovery
from scripts.conference.media import pack, read

DATA = prior.DATA
SCHEMA = "ambac.recovery/1"
ARCHIVED_INPUTS = {
    "ranking": "217029afb13c3413c47610e2878eef1b9a51b78831fe5123e0e8734df874fc89",
    "rollouts": "60b8582b3d6b8eed2f1152292018daf62aa6f5fab6768b4c0764eeabf403082b",
    "sampling": "98b584dfda54d5f56926d299899ec9047568ad426b05c2d2a5ac1528595294d9",
    # Exact whole source/data inventory for the archived pre-interpolation trials.
    "recovery": "e7a4c3202b5ab85d3ee0d5c3c71c2674793d7290587e33a6462fee3e84d0a5bf",
}


def checked_pairs(study, name, record):
    """Validate input identities and the order of randomization before pairing."""
    header = {k: v for k, v in record.items() if k != "results"}
    expected = study.context(name, header["peers"])
    if digest(header["inputs"]) == ARCHIVED_INPUTS.get(study.__name__.split(".")[-1]):
        expected["inputs"] = header["inputs"]
    # Preserve the original library versions when reading on another host.
    expected.update(engine=header["engine"], numpy=header["numpy"])
    if (
        header != expected
        or len(set(header["peers"])) != 3
        or not header["engine"]
        or not header["numpy"]
    ):
        raise ValueError("Unrecognized study inputs")
    batch = digest(header)
    ordered = {}
    seen = set()
    for r, t in zip(record["results"], study.tasks(name), strict=True):
        if r["inputs"] != batch or any(r[k] != v for k, v in t.items()):
            raise ValueError("Different input or method ordering")
        if r["run"] in seen or len(r["log"]) != 64 or r["writes"] < 1 or r["events"] <= r["writes"]:
            raise ValueError("Missing or duplicate receipt")
        seen.add(r["run"])
        if r["outcome"] in ("success", "failure"):
            ok = r["outcome"] == "success"
            if not r["channels"] or not r["rebuilt"] or bool(r["failed"]) == ok:
                raise ValueError("Incomplete decision evidence")
            if r["within_18s"] != (ok and r["measurements"]["cutoff_s"] <= 18 + 1e-8):
                raise ValueError("Inconsistent cutoff")
            lookups = r["lookups"]
            if len(lookups) > 5 or len({x["direction"] for x in lookups}) != len(lookups):
                raise ValueError("Invalid or duplicated template")
            if r["mode"] in ("anticipate", "interior") and lookups:
                raise ValueError("Unexpected search branch")
            if lookups and r["used_shape"]:
                if not any(
                    q["outcome"] == "success" and q["candidate"] == r["selection"]
                    for q in lookups[-1]["reviews"]
                ):
                    raise ValueError("Failed or different terminal proposal")
        elif r["outcome"] != "unknown" or not r["reason"] or r["within_18s"] or r["rebuilt"]:
            raise ValueError("Unexplained rejection")
        ordered.setdefault((t["case"], t["mode"]), {})[t["step_us"]] = r
    return [(p[5000], p[2500]) for p in ordered.values()]


def contrast(pairs, left, right):
    """Stop on a changed request, scene, clock or noise stream, even at rejection."""
    a = {p[0]["case"]: p for p in pairs if p[0]["mode"] == left}
    b = {p[0]["case"]: p for p in pairs if p[0]["mode"] == right}
    matched = prior.matched(pairs, left, right)
    identity = ("request", "scene", "noise", "vehicle", "group", "case", "seed", "step_us")
    for i in a:
        for u, v in zip(a[i], b[i], strict=True):
            if any(u[k] != v[k] for k in identity):
                raise ValueError("Unmatched physical task")
            if "survey" in u and "survey" in v and u["survey"] != v["survey"]:
                raise ValueError("Unmatched pre-decision sensors")
    common = [i for i in a if prior.outcome(a[i]) == prior.outcome(b[i]) == "success"]
    gain = [i for i in a if prior.outcome(a[i]) != "success" and prior.outcome(b[i]) == "success"]
    lost = [i for i in a if prior.outcome(a[i]) == "success" and prior.outcome(b[i]) != "success"]

    def detail(s):
        return dict(
            tasks=len(s),
            vehicles=dict(Counter(q["vehicle"] for q in s)),
            groups=dict(Counter(q["group"] for q in s)),
            simulated_s=prior.distribution(q["measurements"]["cutoff_s"] for q in s),
            frame_to_advice_ms=prior.distribution(q["frame_to_advice_ms"] for q in s),
            additional_shapes=dict(Counter(str(max(0, len(q.get("lookups", ())) - 1)) for q in s)),
        )

    return dict(
        matched,
        left=left,
        right=right,
        identical=sum(
            all(x["rebuilt"] == y["rebuilt"] for x, y in zip(a[i], b[i], strict=True)) for i in common
        ),
        gains=gain,
        losses=lost,
        new=detail([b[i][0] for i in gain]),
        previous=detail([a[i][0] for i in common]),
        retained=detail([b[i][0] for i in common]),
        left_counts=prior.count(list(a.values())),
        right_counts=prior.count(list(b.values())),
    )


def report(name, record):
    pairs = checked_pairs(recovery, name, record)
    if name == "retry":
        fresh = prior.read_record("fresh")
        if fresh["peers"] != record["peers"]:
            raise ValueError("Different protocol implementations")
        pairs.extend(p for p in prior.cases("fresh", fresh) if p[0]["mode"] == "anticipate")
    return dict(runs=len(record["results"]), comparison=contrast(pairs, "anticipate", "neighbours"))


def archive(root, out, *, study=recovery, tag="recovery", evaluate=report, schema=SCHEMA):
    studies = {}
    for name in study.SUITES:
        record = read(root / name / "study.json")
        summary = evaluate(name, record)
        data = json.dumps(record, ensure_ascii=False, separators=(",", ":"), allow_nan=False).encode()
        p = out / tag / (name + ".json.gz")
        p.parent.mkdir(exist_ok=True, parents=True)
        p.write_bytes(gzip.compress(data, mtime=0))
        studies[name] = summary | dict(sha256=file_digest(p))
        print(name, len(record["results"]), summary["comparison"]["passed"])
    pack(out / (tag + ".json"), dict(schema=schema, studies=studies))


def read_record(name, base=DATA, *, tag="recovery", schema=SCHEMA):
    p = base / tag / (name + ".json.gz")
    listing = read(base / (tag + ".json"))
    if listing["schema"] != schema or file_digest(p) != listing["studies"][name]["sha256"]:
        raise ValueError("Unexpected compressed record")
    return json.loads(gzip.decompress(p.read_bytes()))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("--output", type=Path, default=DATA)
    args = p.parse_args()
    archive(args.root, args.output)


if __name__ == "__main__":
    main()
