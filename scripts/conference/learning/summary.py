"""Evaluate held-out learning without mixing physical outcomes, scoring and rehearsal."""

import argparse
import csv
from collections import Counter
from pathlib import Path

import numpy as np

from ambac.twin.control.gate import digest, file_digest
from ambac.twin.control.learning.bank import Bank
from ambac.twin.control.learning.short import RIDGE, WIDTH, FeedbackPrior
from scripts.conference.deadline_summary import paired
from scripts.conference.learning import archive, evaluate, tasks
from scripts.conference.learning.archive import outcomes, times
from scripts.conference.media import OUT, pack, read

DEST = OUT / "data"
LEARNING = DEST / "learning"
TABLE = OUT / "learning.csv"
MEASURES = DEST / "learning.json"
BOOTSTRAP = 20310225


def stats(values):
    x = np.asarray(list(values), dtype=float)
    if not len(x):
        return dict(n=0)
    if not np.isfinite(x).all():
        raise ValueError("Nonfinite metric")
    return dict(
        n=len(x),
        median=float(np.median(x)),
        p95=float(np.percentile(x, 95)),
        maximum=float(max(x)),
        minimum=float(min(x)),
        mean=float(x.mean()),
        total=float(x.sum()),
    )


def executed_cost(row):
    """Post-hoc value on the scored trace, including exercise and replans."""
    m = row["metrics"]
    return m["cutoff_s"] + m["positive_work_J"] / 20000 + m["torque_frac"] + 0.1 * m["joint_travel_rad"]


def profile(items, name):
    pairs = [r["runs"][name] for r in items]
    states = Counter(map(outcomes, pairs))
    elapsed = [v for p in pairs if (v := times(p)) is not None]
    complete = [p[-1] for p in pairs if all(r["rebuilt"] for r in p)]
    successful = [p[-1] for p in pairs if outcomes(p) == "success"]
    return dict(
        n=len(items),
        success=states["success"],
        unknown=states["unknown"],
        failure=states["failure"],
        disagreement=sum(p[0]["outcome"] != p[1]["outcome"] for p in pairs),
        within_18=sum(t <= 18 for t in elapsed),
        seconds=stats(elapsed),
        failure_causes=dict(
            Counter(reason for p in pairs for reason in set(a for r in p for a in r.get("failed", [])))
        ),
        rejections=dict(Counter(r["reason"] for p in pairs for r in p if not r["rebuilt"])),
        forecasts=stats(r["forecasts"] for r in complete),
        lookups=stats(len(r["lookups"]) for r in complete if r["lookups"]),
        actual_rollouts=stats(r["unique_shapes"] for r in complete if r["unique_shapes"] is not None),
        wall_ms=stats(r["total_ms"] for r in complete),
        revised=sum(bool(r["revisions"]) for r in complete),
        updates=sum(r["updates"] for r in complete),
        work_kJ=stats(r["metrics"]["positive_work_J"] / 1000 for r in successful),
        travel_rad=stats(r["metrics"]["joint_travel_rad"] for r in successful),
        peak_fraction=stats(r["metrics"]["torque_frac"] for r in successful),
        executed_cost=stats(executed_cost(r) for r in successful),
    )


def group_key(row):
    t = row["task"]
    return t["request"]["state"]["vehicle"], t["family"]


def effect(items, left, right):
    pairs = [(times(r["runs"][left]), times(r["runs"][right])) for r in items]
    strata = [group_key(r) for r in items]
    common = [b - a for a, b in pairs if a is not None and b is not None]
    success = [int(b is not None) - int(a is not None) for a, b in pairs]
    timely = [int(b is not None and b <= 18) - int(a is not None and a <= 18) for a, b in pairs]
    return dict(
        success=paired(success, strata),
        within_18=paired(timely, strata),
        common_time_delta_s=stats(common),
        faster=sum(x < -1e-6 for x in common),
        slower=sum(x > 1e-6 for x in common),
    )


def ordered(items, name):
    """Compare a shortcut to exhaustive rehearsal, never to unobserved action outcomes."""
    data = []
    for row in items:
        fine = row["runs"][name][-1]
        ref = row["runs"]["six"][-1]
        if not all(r["rebuilt"] for r in (fine, ref)):
            continue
        alternatives = {r["action"]: r for r in ref["scores"]}
        if len(alternatives) != 6 or fine["first"] not in alternatives:
            raise ValueError("Inconsistent strategy set")
        selected = alternatives[fine["first"]]
        cost = next(r for r in fine["scores"] if r["action"] == fine["first"])["cost"]
        if selected["cost"] != cost or selected["outcome"] != "success":
            raise ValueError("A repeated forecast was different")
        regret = cost - alternatives[ref["first"]]["cost"]
        if regret < -1e-10:
            raise ValueError("Not the minimum passing cost")
        data.append((fine["first"] == ref["first"], regret, fine["candidate"] == ref["first"]))
    return dict(
        agreed=sum(d[0] for d in data),
        regret=stats(d[1] for d in data),
        proposed=sum(d[2] for d in data),
    )


def learning_effect(items, *, executed=False):
    """Paired bootstrap of mean surrogate regret, resampling within pushing and towing."""
    per = {}
    for row in items:
        label = row["task"]["family"]
        if label not in ("push", "cable"):
            raise ValueError("Contact-only contrast")
        if any(not row["runs"][k][-1]["rebuilt"] for k in ("six", "local", "transfer")):
            continue
        delta = [ordered([row], name)["regret"]["total"] for name in ("local", "transfer")]
        if executed:
            if any(outcomes(row["runs"][k]) != "success" for k in ("local", "transfer")):
                continue
            delta = [executed_cost(row["runs"][k][-1]) for k in ("local", "transfer")]
        per.setdefault(label, []).append(delta[1] - delta[0])
    rng = np.random.default_rng(BOOTSTRAP)
    samples = np.zeros(20000)
    n = sum(len(v) for v in per.values())
    for k in sorted(per):
        values = np.asarray(per[k])
        samples += rng.choice(values, size=(len(samples), len(values)), replace=True).sum(1)
    vals = np.concatenate(list(per.values()))
    return dict(
        n=n,
        difference=sum(map(sum, per.values())) / n,
        seed=BOOTSTRAP,
        draws=len(samples),
        percentile95=(np.percentile(samples, [2.5, 97.5]) / n).tolist(),
        better=int(np.sum(vals < -1e-10)),
        worse=int(np.sum(vals > 1e-10)),
    )


def inference(items):
    """The estimator never sees the labels used here. One vote per query and successful acquisition."""
    errors = []
    for row in items:
        scene = row["task"]["scene"]
        p = row["runs"]["transfer"]
        if not all(r["rebuilt"] for r in p):
            continue
        r = p[-1]
        obj = scene.get("attachment", {})
        missing = sorted(scene.get("limbs", {}))
        item = dict(
            com_mm=r["com_error_mm"],
            frames=r["survey_frames"],
            correct_limbs=sorted(r["missing"]) == missing,
            correct_interaction=r["interaction"] == obj.get("kind", "free"),
            correct_segment=r["part"] == scene.get("loss", {}).get("body"),
        )
        if "loss" in scene:
            item.update(loss_pp=100 * abs(scene["loss"]["fraction"] - r["loss_fraction"]))
        if obj:
            mass = obj["mass_kg"]
            item.update(
                mass_error_pct=100 * abs(r["estimate_kg"] / mass - 1),
                last_error_pct=100 * abs(r["latest"]["payload_kg"] / mass - 1),
            )
        if "stiffness_N_m" in obj:
            item.update(
                stiffness_error_pct=100 * abs(r["stiffness"] / obj["stiffness_N_m"] - 1),
                damping_error_Ns_m=abs(r["damping"] - obj.get("damping_Ns_m", 0)),
                force_residual_pct=100
                * r["metrics"]["force_error_N"]
                / row["task"]["request"]["goal"]["force_N"],
            )
        errors.append(item)
    return dict(
        n=len(items),
        observed=len(errors),
        **{k: stats(r[k] for r in errors if k in r) for k in sorted(set().union(*errors))},
    )


def borrowed(items, bank):
    accepted = 0
    present = 0
    modified = 0
    solved = 0
    shapes = 0
    origin = 0
    for item in items:
        task = item["task"]
        pair = item["runs"]["transfer"]
        r = pair[-1]
        if not r["rebuilt"]:
            continue
        accepted += 1
        matches = {m["direction"]: m["example"] for m in (r["ranking"] or {}).get("matches", [])}
        present += int(bool(matches))
        if r["source"] in matches and r.get("periodic") and r["first"].startswith("shape."):
            rows = [e for e in bank.entries if e["name"] == task["request"]["state"]["vehicle"]]
            retrieved = rows[matches[r["source"]]]
            if (
                digest(retrieved["coefficients"]) != r["before"]
                or retrieved["side"] != r["missing"][0]
                or retrieved["direction"] != r["source"]
            ):
                raise ValueError("Untraceable warm start")
            origin += 1
            if outcomes(pair) == "success":
                solved += 1
            if not r["corrections"]:
                raise ValueError("Missing forward correction")
            # A distinct final path must differ from the initial expanded path.
            if r["offset_change_rad"] > 1e-8:
                modified += 1
        shapes += int(r["first"].startswith("shape."))
    return dict(
        complete=accepted, nearby=present, used=origin, corrected=modified, passed=solved, shapes=shapes
    )


def suite(items, bank):
    scope = bank.scope
    methods = evaluate.METHODS[scope]
    contact = [r for r in items if r["task"]["family"] in {"push", "cable"}]
    result = dict(
        states={m: profile(items, m) for m in methods},
        effects={m: effect(items, m, "transfer") for m in methods[:-1]},
        acquisition=inference(items),
        paired_observations=sum(
            all(r["rebuilt"] for p in row["runs"].values() for r in p) for row in items
        ),
    )
    for field in ["family", "vehicle"]:
        key = (lambda r: r["task"]["family"]) if field == "family" else (lambda r: group_key(r)[0])
        groups = sorted(set(map(key, items)))
        result[field] = {}
        for group in groups:
            part = [r for r in items if key(r) == group]
            result[field][group] = dict(
                states={m: profile(part, m) for m in methods}, acquisition=inference(part)
            )
    if scope == "local":
        result["contact"] = dict(
            states={m: profile(contact, m) for m in methods},
            acquisition=inference(contact),
            ranking={m: ordered(contact, m) for m in ("local", "transfer")},
            effect=learning_effect(contact),
            executed=learning_effect(contact, executed=True),
        )
        result["ranking"] = {m: ordered(items, m) for m in ("local", "transfer")}
    else:
        result["transfer"] = borrowed(items, bank)
        result["order_effect"] = effect(items, "closest", "recall")
        result["timing_effect"] = effect(items, "closest", "clock")
    return result


def practice(items, bank):
    result = dict(states=profile(items, "practice"), retained=len(bank.entries))
    if len(items) != len(bank.history):
        raise ValueError("Incomplete feedback")
    scores = []
    for item, proof in zip(items, bank.history, strict=True):
        p = item["runs"]["practice"]
        if (
            [r["evidence"] for r in p] != proof["sources"]
            or proof["trial"] != digest(item["task"])
            or ("entry" in proof and outcomes(p) != "success")
        ):
            raise ValueError("Inconsistent training evidence")
        if bank.scope == "local" and "chosen" in proof:
            y = [s["cost"] for s in p[-1]["scores"]]
            if np.argmin(y) != proof["chosen"]:
                raise ValueError("Different first choice")
            scores.append((proof, np.asarray(y) - min(y)))
    if bank.scope == "local":
        result["model"] = dict(
            width=WIDTH,
            ridge=RIDGE,
            identity=FeedbackPrior.build(bank.entries).identity,
        )
        result["agreement"] = {
            mode: dict(
                hits=sum(row[mode] == row["chosen"] for row, _ in scores),
                regret=stats(d[row[mode]] for row, d in scores),
                contact_hits=sum(row[mode] == row["chosen"] for row, _ in scores if "entry" in row),
            )
            for mode in ("cold", "proposed")
        }
    else:
        result["by_vehicle"] = dict(Counter(e["name"] for e in bank.entries))
    return result


def aggregate(packet, state):
    bank = Bank.read(state)
    items = packet["items"]
    expected = [v for v in tasks.design().values() if v["scope"] == bank.scope]
    archive.verify(items, expected, digest(packet["inputs"]))
    setup = packet["setup"]
    if (
        packet["schema"] != archive.SCHEMA
        or setup["model"] != state["identity"]
        or setup["branches"] != list(evaluate.METHODS[bank.scope])
        or setup["script"] != file_digest(Path(evaluate.__file__))
        or setup["inputs"] != digest(packet["inputs"])
    ):
        raise ValueError("Unexpected evaluation input")
    rows = list(archive.entries(items))
    result = dict(
        count=len(rows),
        events=sum(r["events"] for r in rows),
        writes=sum(r["writes"] for r in rows),
        rebuilt=sum(r["rebuilt"] for r in rows),
        memory=state["identity"],
        physical=dict(Counter(r["receipt"] for r in rows)),
    )
    for name in sorted({r["task"]["suite"] for r in items}):
        subset = [r for r in items if r["task"]["suite"] == name]
        result[name] = practice(subset, bank) if name == "drill" else suite(subset, bank)
    if bank.scope == "large":
        new = [row for row in items if row["task"]["suite"] != "drill"]
        result["combined"] = suite(new, bank)
    return result


def spreadsheet(items):
    for item in items:
        t = item["task"]
        goal = t["request"]["goal"]
        for mode, group in sorted(item["runs"].items()):
            r = group[-1]
            seconds = times(group)
            v = r.get("metrics", {})
            obj = t["scene"].get("attachment", {})
            yield dict(
                suite=t["suite"],
                scope=t["scope"],
                task=t["index"],
                vehicle=group_key(item)[0],
                scenario=t["family"],
                seed=t["seed"],
                missing_side=next(iter(t["scene"].get("limbs", {})), None),
                damping_Ns_m=obj.get("damping_Ns_m", 0) if t["family"] in ("push", "cable") else None,
                noise_rad=t["noise"].get("angle_rad", 0),
                target_force_N=goal.get("force_N"),
                angle_deg=round(np.linalg.norm(goal["relative_rotvec_deg"]), 6),
                mode=mode,
                step_5000=group[0]["outcome"],
                step_2500=r["outcome"],
                decision=outcomes(group),
                cutoff_s=seconds,
                within_18=int(seconds is not None and seconds <= 18),
                action_at_2500=r.get("first"),
                rollouts_at_2500=r.get("unique_shapes"),
                forecasts_at_2500=r.get("forecasts"),
                com_error_mm_at_2500=r.get("com_error_mm"),
                estimated_kg_at_2500=r.get("estimate_kg"),
                correction_rad_at_2500=r.get("offset_change_rad"),
                rejection_at_2500=r.get("reason"),
                failure_at_2500="|".join(r.get("failed", [])),
                simulated_time_5000=group[0].get("metrics", {}).get("cutoff_s"),
                simulated_time_2500=v.get("cutoff_s"),
                positive_work_J_at_2500=v.get("positive_work_J"),
                travel_rad_at_2500=v.get("joint_travel_rad"),
                peak_torque_fraction_at_2500=v.get("torque_frac"),
                executed_cost_at_2500=executed_cost(r) if seconds is not None else None,
                host_decision_ms_at_2500=r.get("total_ms"),
                selected_source_at_2500=r.get("source"),
                path_origin_at_2500=r.get("origin"),
                forecast_update_count_at_2500=r.get("revisions"),
                load_update_count_at_2500=r.get("updates"),
                trial=r["trial"],
                log_5000=group[0]["evidence"],
                log_2500=r["evidence"],
            )


def report(create):
    packets = {k: archive.unpack(LEARNING / f"{k}.json.gz") for k in evaluate.METHODS}
    if packets["local"]["inputs"] != packets["large"]["inputs"]:
        raise ValueError("Mixed physical models")
    summary = dict(schema=archive.SCHEMA, design=tasks.SEEDS, order=tasks.ORDER_SEED)
    summary["inputs"] = packets["local"]["inputs"]
    records = []
    seen = set()
    files = {}
    for k, data in packets.items():
        state = archive.unpack(LEARNING / f"bank-{k}.json.gz")
        for part in [k, f"bank-{k}"]:
            path = LEARNING / f"{part}.json.gz"
            files[path.name] = file_digest(path)
        out = aggregate(data, state)
        print(k, out["count"], out["rebuilt"])
        summary[k] = out
        for r in archive.entries(data["items"]):
            if r["run"] in seen:
                raise ValueError("Duplicate execution")
            seen.add(r["run"])
        records.extend(spreadsheet(data["items"]))
    summary["archives"] = files
    if create:
        with TABLE.open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(records[0]), lineterminator="\n")
            writer.writeheader()
            writer.writerows(records)
    else:
        with TABLE.open(newline="") as f:
            for raw, expected in zip(csv.DictReader(f), records, strict=True):
                if raw != {k: "" if v is None else str(v) for k, v in expected.items()}:
                    raise ValueError("Changed table")
    summary["table"] = file_digest(TABLE)
    if create:
        pack(MEASURES, summary)
    elif digest(read(MEASURES)) != digest(summary):
        raise ValueError("Different summary")
    return summary


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    parser.add_argument("--export", choices=tuple(evaluate.METHODS))
    parser.add_argument("--root", type=Path)
    args = parser.parse_args()
    if args.export:
        if not args.root or args.check:
            parser.error("--export requires --root and must precede --check")
        archive.export(args.root, DEST, args.export)
    else:
        report(not args.check)
