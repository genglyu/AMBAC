"""Verify two independent follow-up batches against their pre-run design and compute paired summaries."""

import argparse
import csv
from collections import Counter
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from ambac.twin.control import screened
from ambac.twin.control.adaptive.path import Motion
from ambac.twin.control.gate import digest, file_digest
from ambac.twin.control.learning.short import FeedbackPrior
from ambac.twin.control.retained import load_bank, repertoire
from scripts.conference.deadline_summary import paired
from scripts.conference.learning import archive, crossed, evaluate, runner, screen, summary
from scripts.conference.media import OUT, pack, read

MODULES = dict(crossed=(crossed, "local", crossed.MODES), screen=(screen, "large", screened.MODES))
SCHEMA = "ambac.learning.replication/1"
RESAMPLE = 20310408
DRAWS = 20000


def evidence_at(folder, t, row, bank):
    data = archive.metadata(folder, row, bank)
    if t["scope"] == "large":
        a = runner.read(folder / "adaptation.json")["adviser"]
        if a["variant"] != row["mode"] or a["vehicle"] != t["request"]["state"]["vehicle"]:
            raise ValueError("Foreign screening adviser")
        # The lookup returns a path. The independent planner can accept its
        # reserve clock even if the lookup exhausted both slots on two shapes.
        f = runner.read(folder / "forecast.json")
        snap = f["snapshot"]
        method = f["method"]
        primary = Motion(
            np.asarray(a["offsets_rad"]),
            np.asarray(a["clock_coefficients"]),
            a["ticks"],
            protect=a["trim_clearance"],
            dense=a["dense"],
            anticipate=a.get("anticipate", False),
            keep_inertia=a.get("keep_inertia", False),
            interleave=a.get("interleave", False),
        )
        alt = primary.slower(SimpleNamespace(t=snap["history_s"]))
        reserve = alt.name if alt else None
        if (
            snap["adviser"] != a
            or digest(a["offsets_rad"]) != data["path"]
            or a["candidate"] != primary.name
            or f["suggested"] != primary.name
            or method["reserve_clock"] != reserve
            or method["shape_ticks"] != primary.count
            or f["selected"] != row["first"]
            or row["scores"]
            != [
                dict(action=p["candidate"], cost=p.get("cost"), outcome=p["outcome"])
                for p in f["predictions"]
            ]
        ):
            raise ValueError("Changed independent rehearsal")
        log = a["lookups"]
        initial = a["origin"]
        source = initial if initial is not None else log[0]["reviews"][0]["origin"]
        data.update(
            origin=source,
            search=log,
            lookup_success=initial is not None,
            reserve=reserve,
            used_reserve=row["first"] != primary.name,
        )
    return data


def screen_evidence(t, row, bank):
    log = row["search"]
    if (
        row["lookups"] != [r["direction"] for r in log]
        or len(set(row["lookups"])) != len(log)
        or not 1 <= len(log) <= 5
        or any(len(q["reviews"]) > 2 for q in log)
        or row["source"] != log[-1 if row["lookup_success"] else 0]["direction"]
    ):
        raise ValueError("Invalid directional search")
    passed = [
        (q["direction"], v["origin"], v["candidate"])
        for q in log
        for v in q["reviews"]
        if v["outcome"] == "success"
    ]
    if row["lookup_success"]:
        if (
            passed != [(row["source"], row["origin"], row["first"])]
            or log[-1]["reviews"][-1]["outcome"] != "success"
        ):
            raise ValueError("Unverified recommendation")
    else:
        # With no successful search, Screened returns the primary shape
        # from the first direction to the separate planning stage.
        first = log[0]["reviews"][0]
        if (
            passed
            or first["candidate"] != row["candidate"]
            or first["origin"] != row["origin"]
            or not row["used_reserve"]
            or first["outcome"] == "success"
            or len(log) != 5
        ):
            raise ValueError("Wrong fallback path")
    selected = log[-1 if row["lookup_success"] else 0]["shapes"][row["origin"]]
    scores = row["scores"]
    expected = [row["candidate"]] + ([row["reserve"]] if row["used_reserve"] else [])
    if (
        not row["candidate"].startswith(f"shape.{selected['ticks']}.")
        or None in expected
        or [s["action"] for s in scores] != expected
        or [s["action"] for s in scores if s["outcome"] == "success"] != [row["first"]]
        or scores[-1]["action"] != row["first"]
        or row["first"] != row["last"]
        or row["forecasts"] != len(scores)
    ):
        raise ValueError("Inconsistent independent reserve clock")
    name = t["request"]["state"]["vehicle"]
    options = [r for r in bank.entries if r["name"] == name]
    for entry in log:
        shapes = entry["shapes"]
        if "practice" in shapes:
            source = options[entry["example"]]
            if (
                row["mode"] == "catalogue"
                or source["side"] != row["missing"][0]
                or source["direction"] != entry["direction"]
                or digest(source["coefficients"]) != shapes["practice"]["before"]
            ):
                raise ValueError("Unknown practice source")
        if "catalogue" in shapes and "practice" in shapes and row["mode"] != "screen":
            raise ValueError("Dual correction without screening")
        if any(r["origin"] not in shapes for r in entry["reviews"]):
            raise ValueError("Unidentified proposal")
    if selected["before"] != row["before"]:
        raise ValueError("Different seed selected")


def check_packet(kind, packet, bank):
    m, _, modes = MODULES[kind]
    plan = packet["plan"]
    cases = m.design()
    rows = packet["items"]
    if (
        packet["schema"] != SCHEMA
        or packet["name"] != kind
        or plan["practice"] != bank.export()["identity"]
        or plan["sequence"] != digest([m.schedule(c) for c in cases])
        or plan["tasks"] != digest(cases)
        or plan["schemes"] != list(modes)
        or plan["cases"] != len(rows)
        or len(cases) != len(rows)
        or plan["pairing"] != file_digest(Path(evaluate.__file__))
        or plan["runner" if kind == "screen" else "design"] != file_digest(Path(m.__file__))
    ):
        raise ValueError("Different policy or registered experiment")
    if kind == "crossed" and (
        plan["seed"] != crossed.SEED
        or plan["order"] != crossed.ORDER
        or plan["steps"] != list(archive.STEPS)
    ):
        raise ValueError("Unregistered crossed trial")
    if kind == "screen" and (
        plan["seeds"] != screen.SEEDS
        or plan["order"] != screen.ORDER
        or plan["executions_per_request"] != len(modes) * len(archive.STEPS)
        or plan["algorithm"] != file_digest(Path(screened.__file__))
    ):
        raise ValueError("Different path screening code")
    runs, files = set(), set()
    definition = digest(plan["inputs"])
    for item, c in zip(rows, cases, strict=True):
        if c != item["task"] or set(item["runs"]) != set(modes):
            raise ValueError("Incomplete matched block")
        for key, pair in item["runs"].items():
            archive.times(pair)
            for r in pair:
                archive.check(r, c, definition)
                if key != r["mode"] or r["run"] in runs or r["evidence"] in files:
                    raise ValueError("Reused or swapped execution")
                if r["rebuilt"] and kind == "screen":
                    screen_evidence(c, r, bank)
                runs.add(r["run"])
                files.add(r["evidence"])
        for step in zip(*item["runs"].values(), strict=True):
            evaluate.same_input(step)


def collect(kind, root):
    m, scope, methods = MODULES[kind]
    bank = load_bank(scope)
    plan = runner.read(root / f"{kind}-plan.json")
    if plan != m.plan(bank):
        raise ValueError("The archived design and inputs disagree")
    prior = FeedbackPrior.build(bank.entries) if scope == "local" else None
    items = []
    for case in m.design():
        records = {}
        for key in m.schedule(case):
            if key not in methods:
                raise ValueError("Unregistered adviser")
            adviser = (
                screened.prepare(repertoire(), bank, case["request"], variant=key)
                if scope == "large"
                else evaluate.prepare(bank, case, key, prior)
            )
            steps = records[key] = []
            for step in archive.STEPS:
                folder = runner.folder_at(root, case, step, key)
                proof = runner.read(folder / "proof.json")
                dest = folder if proof["rebuilt"] else folder / "rejected" / proof["run"]
                expected = digest(adviser.record()) if adviser else None
                if (
                    proof["adviser_sha"] != expected
                    or proof["step_us"] != step
                    or proof["evidence"] != file_digest(dest / "weftlark.jsonl.gz")
                ):
                    raise ValueError("Incomplete or substituted evidence")
                if proof["rebuilt"]:
                    proof.update(evidence_at(folder, case, proof, bank))
                steps.append(proof)
        items.append(dict(task=case, runs=records))
        if len(items) % 30 == 0:
            print(kind, len(items), flush=True)
    packet = dict(schema=SCHEMA, name=kind, plan=plan, items=items)
    check_packet(kind, packet, bank)
    return packet


def cell(task):
    if task["scope"] == "local":
        return crossed.stratum(task)
    g = task["request"]["goal"]["relative_rotvec_deg"]
    return task["suite"], task["request"]["state"]["vehicle"], task["family"], np.linalg.norm(g) > 30


def bootstrap(values, labels):
    """Keep all observations belonging to a task paired across every resample."""
    groups = {}
    for value, label in zip(values, labels, strict=True):
        groups.setdefault(label, []).append(float(value))
    if not groups:
        return dict(n=0)
    rng = np.random.default_rng(RESAMPLE)
    draws = np.zeros(DRAWS)
    for k in sorted(groups):
        part = groups[k]
        draws += rng.choice(part, size=(DRAWS, len(part)), replace=True).sum(axis=1)
    x = np.asarray(values)
    return dict(
        n=len(x),
        mean=float(np.mean(x)),
        median=float(np.median(x)),
        total=float(np.sum(x)),
        increased=int(np.sum(x > 1e-9)),
        decreased=int(np.sum(x < -1e-9)),
        percentile95=(np.percentile(draws, [2.5, 97.5]) / len(x)).tolist(),
        strata=len(groups),
        seed=RESAMPLE,
        draws=DRAWS,
    )


def contrast(items, source, target):
    timely, success, labels, good = [], [], [], []
    left, right = [], []
    for item in items:
        a, b = [item["runs"][mode] for mode in (source, target)]
        at, bt = map(archive.times, (a, b))
        tag = cell(item["task"])
        labels.append(tag)
        timely.append(int(bt is not None and bt <= 18) - int(at is not None and at <= 18))
        success.append(int(bt is not None) - int(at is not None))
        if at is not None and bt is not None:
            good.append(tag)
            for group, t, pair in ((left, at, a), (right, bt, b)):
                f = pair[-1]
                u = f["metrics"]
                group.append(
                    dict(
                        seconds=t,
                        cost=summary.executed_cost(f),
                        work_kJ=u["positive_work_J"] / 1000,
                        travel_rad=u["joint_travel_rad"],
                        peak_fraction=u["torque_frac"],
                    )
                )
    comparison = {}
    for k in left[0] if left else ():
        x, y = np.array([r[k] for r in left]), np.array([r[k] for r in right])
        comparison[k] = dict(
            before=float(sum(x)),
            after=float(sum(y)),
            ratio=float(sum(y) / sum(x)) if sum(x) else None,
            delta=bootstrap(y - x, good),
        )
    return dict(
        before=source,
        after=target,
        success=paired(success, labels),
        within_18=paired(timely, labels),
        common=len(left),
        measured=comparison,
    )


def effort(items, mode):
    f = [r["runs"][mode][-1] for r in items if all(v["rebuilt"] for v in r["runs"][mode])]
    n = sum(r["origin"] == "practice" for r in f)
    return dict(
        n=len(f),
        borrowed=n,
        used_reserve=sum(r["used_reserve"] for r in f),
        reserve_after_exhaustion=sum(not r["lookup_success"] for r in f),
        corrections=sum(len(q["shapes"]) for r in f for q in r["search"]),
        compared=sum(len(q["shapes"]) > 1 for r in f for q in r["search"]),
        lookups=sum(len(r["search"]) for r in f),
        tests=sum(len(q["reviews"]) for r in f for q in r["search"]),
        evaluations=sum(r["forecasts"] for r in f),
    )


def summarize(kind, packet):
    _, scope, modes = MODULES[kind]
    check_packet(kind, packet, load_bank(scope))
    rows = packet["items"]
    records = list(archive.entries(rows))
    result = dict(
        schema=SCHEMA,
        design=digest(packet["plan"]),
        primary=packet["plan"]["primary"],
        n=len(rows),
        runs=len(records),
        writes=sum(r["writes"] for r in records),
        events=sum(r["events"] for r in records),
        rebuilt=sum(r["rebuilt"] for r in records),
        paired_observations=sum(all(r["rebuilt"] for p in v["runs"].values() for r in p) for v in rows),
        physical=dict(Counter(r["receipt"] for r in records)),
        methods={m: summary.profile(rows, m) for m in modes},
        effects={m: contrast(rows, m, modes[-1]) for m in modes[:-1]},
        groups={},
    )
    for field in ("family", "suite", "vehicle"):

        def group(r, field=field):
            return summary.group_key(r)[0] if field == "vehicle" else r["task"][field]

        for label in sorted({group(r) for r in rows}):
            part = [r for r in rows if group(r) == label]
            result["groups"][label] = {m: summary.profile(part, m) for m in modes}
    if scope == "large":
        result["effort"] = {m: effort(rows, m) for m in modes}
    else:
        result["ranking"] = {m: summary.ordered(rows, m) for m in modes[1:]}
        result["acquisition"] = summary.inference(rows)
    return result


def report(kind, root=None):
    journal = summary.LEARNING / f"{kind}.json.gz"
    doc = OUT / "data" / f"{kind}.json"
    csv_path = OUT / f"{kind}.csv"
    if root is not None:
        archive.store(journal, collect(kind, root))
    packet = archive.unpack(journal)
    result = summarize(kind, packet)
    rows = list(summary.spreadsheet(packet["items"]))
    if root is not None:
        with csv_path.open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=rows[0].keys(), lineterminator="\n")
            writer.writeheader()
            writer.writerows(rows)
    else:
        with csv_path.open(newline="") as f:
            for raw, expected in zip(csv.DictReader(f), rows, strict=True):
                if raw != {k: "" if v is None else str(v) for k, v in expected.items()}:
                    raise ValueError("Different export")
    result["archive"] = file_digest(journal)
    result["table"] = file_digest(csv_path)
    if root is not None:
        pack(doc, result)
    elif result != read(doc):
        raise ValueError("Published values do not match the trial records")
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("kind", choices=tuple(MODULES))
    parser.add_argument("--root", type=Path)
    a = parser.parse_args()
    r = report(a.kind, a.root)
    print(r["n"], r["runs"], r["physical"])
