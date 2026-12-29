"""Blind AMBAC practice and paired simulation comparisons, with a frozen holdout."""

import argparse
import json
from collections import Counter
from pathlib import Path
from time import perf_counter

import numpy as np

from ambac.twin.build import write
from ambac.twin.control.adaptive.body import PERIOD, scene_body
from ambac.twin.control.adaptive.execution import adapt, parse
from ambac.twin.control.adaptive.experience import practice
from ambac.twin.control.adaptive.identify import reconstruct
from ambac.twin.control.adaptive.load_track import recheck
from ambac.twin.control.gate import ControlError, digest, file_digest, record_rejection, replay
from ambac.twin.control.records import verify

METHODS = ("nominal", "cold", "memory")
FAMILIES = ("limb", "partial", "rigid", "push", "cable")
CRITERIA = dict(
    both_completed=True,
    max_extra_work_fraction=0.30,
    allowance_J=20.0,
    max_additional_duration_s=0.48,
    max_forecasts=6,
    min_reduction_fraction=0.25,
)


def example(rng, family, index, training):
    """Neither the object nor the damage parameters appear in the request."""

    def uniform(a, b):
        return float(rng.uniform(a, b))

    noisy = not training and index % 2 == 1
    incomplete = index % 2 == 0
    job = dict(
        state=dict(vehicle="rx78", attitude_zyx_deg=rng.uniform(-30, 30, 3).tolist()),
        goal=dict(relative_rotvec_deg=[uniform(1.1, 2.15), uniform(-1.15, -0.4), uniform(0.6, 1.35)]),
    )
    scene = dict(loss=dict(body="hull", fraction=uniform(0.04, 0.14)))
    if incomplete:
        scene["limbs"] = {"left_arm": "missing"}
    if family == "partial":
        scene["loss"] = dict(body="shin_l", fraction=uniform(0.21, 0.58))
    elif family != "limb":
        attachment = dict(kind=family, mass_kg=uniform(4700, 7300) if training else uniform(3900, 9000))
        if family == "rigid":
            attachment.update(offset_m=[uniform(-1.0, 1.0), uniform(-1.0, 1.0), uniform(-4, -1.5)])
        else:
            sign = 1 if family == "cable" else -1
            extension = sign * uniform(0.25, 0.43)
            distance = uniform(2.8, 3.6)
            attachment.update(
                stiffness_N_m=uniform(2400, 3900),
                length_m=distance - extension,
                direction=[-1.0, uniform(-0.4, 0.4), uniform(-0.4, 0.4)],
                extension_m=extension,
                speed_m_s=sign * uniform(0.36, 0.54),
            )
            if index % 4 in (1, 2):
                job["goal"]["force_N"] = uniform(1200, 2300)
        scene["attachment"] = attachment
    noise = dict(angle_rad=1e-6, position_m=1e-5, accel_m_s2=2e-5) if noisy else {}
    data = dict(family=family, job=job, scene=scene, seed=int(rng.integers(1, 2**31)), noise=noise)
    return dict(**data, group=digest(dict(job=job, scene=scene)))


def cases(seed, practices, held):
    rng = np.random.default_rng(seed)
    return {
        label: [
            example(rng, family, i, label == "practice") for family in FAMILIES for i in range(count)
        ]
        for label, count in (("practice", practices), ("holdout", held))
    }


def measure(
    case,
    method,
    folder,
    peers,
    *,
    memory=None,
    step=0.005,
    pool=None,
    adviser=None,
    probe_profile="standard",
):
    job, scene = case["job"], case["scene"]
    attrs = dict(
        group=case["group"],
        family=case["family"],
        method=method,
        noisy=bool(case["noise"]),
        step_s=step,
        force_task="force_N" in job["goal"],
    )
    start = perf_counter()
    try:
        trial = adapt(
            job,
            scene,
            memory=memory,
            step=step,
            seed=case["seed"],
            noise=case["noise"],
            reference=method == "nominal",
            fixed_probes=method == "fixed",
            probe_profile=probe_profile,
            pool=pool,
            adviser=adviser,
        )
    except ControlError as exc:
        if not hasattr(exc, "execution"):
            raise
        path = record_rejection(folder, exc, job)
        s = exc.execution.summary
        if (
            s["physical_outcome"] != "unknown"
            or s["outcome"] != "unknown"
            or s["uncertain"]
            or s["writes"] != s["acknowledgements"]
        ):
            raise ValueError("Unexpected rejection evidence") from exc
        for peer in peers:
            if replay(path, peer) != s:
                raise ValueError("Weftlark rejection mismatch") from exc
        return None, dict(
            **attrs,
            outcome="unknown",
            reason=str(exc),
            run=s["run"],
            writes=s["writes"],
            events=s["events"],
            evidence=file_digest(path / "weftlark.jsonl.gz"),
        )
    elapsed = 1000 * (perf_counter() - start)
    trial.save(folder)
    r = trial.report
    s = r["weftlark"]
    e = r["estimate"]
    f = s["assessment"]
    for peer in peers:
        if replay(folder, peer) != s:
            raise ValueError("Weftlark decision mismatch")
    rebuilt = reconstruct(json.loads((folder / "observations.json").read_text())).record
    if any(rebuilt[k] != v for k, v in e.items() if k != "fit_ms"):
        raise ValueError("Sensor-only reconstruction mismatch")
    if (
        r["load_reviews"]
        and recheck(
            json.loads((folder / "observations.json").read_text()),
            json.loads((folder / "feedback.json").read_text()),
        )
        != r["load_reviews"]
    ):
        raise ValueError("Optical transfer reconstruction mismatch")
    # The held-out scene and series are used only here, after the execution.
    name, R, _, _ = parse(job)
    truth = scene_body(name, R, scene, step=step)
    readout = round(len(trial.observations["pulses"]) * PERIOD / step)
    com_error = float(np.linalg.norm(trial.series["com"][readout] - e["system_com_world_m"]))
    if s["writes"] != s["acknowledgements"] or s["physical_outcome"] != "unknown":
        raise ValueError("Unexpected receipt or scope")
    model_correct = e["interaction"] == truth.fixture.kind and sorted(e["missing"]) == sorted(
        scene.get("limbs", {})
    )
    applied_mass = e["payload_kg"]
    applied_stiffness = e["stiffness_N_m"]
    for check in r["load_reviews"]:
        if check["updated"]:
            applied_mass = check["payload_kg"]
        if check.get("contact", {}).get("updated"):
            applied_stiffness = check["contact"]["stiffness_N_m"]
    return trial, dict(
        **attrs,
        run=s["run"],
        evidence=file_digest(folder / "weftlark.jsonl.gz"),
        outcome=s["outcome"],
        reason=f["failed"] + f["missing"],
        events=s["events"],
        writes=s["writes"],
        model_correct=model_correct,
        robot_error_kg=abs(e["robot_mass_kg"] - truth.mass + truth.payload),
        mass_error_kg=abs(truth.payload - e["payload_kg"]),
        mass_error_fraction=abs(truth.payload - e["payload_kg"]) / max(truth.payload, 1),
        final_mass_error_fraction=abs(truth.payload - applied_mass) / max(truth.payload, 1),
        final_stiffness_error_fraction=abs(truth.fixture.stiffness_N_m - applied_stiffness)
        / max(truth.fixture.stiffness_N_m, 1),
        mass_updates=sum(r["updated"] for r in r["load_reviews"]),
        contact_updates=sum(r.get("contact", {}).get("updated", False) for r in r["load_reviews"]),
        com_error_m=com_error,
        chosen=r["selected"],
        prior=e["prior_accepted"],
        forecasts=r["forecasts"],
        fit_ms=e["fit_ms"],
        forecast_ms=r["forecast_ms"],
        decision_ms=r["decision_ms"],
        wall_ms=elapsed,
        metrics=f["metrics"],
    )


def finding(cold, warm):
    if "failure" in (cold["outcome"], warm["outcome"]):
        return "fail"
    if cold["outcome"] != "success" or warm["outcome"] != "success":
        return "unknown"
    a, b = cold["metrics"], warm["metrics"]
    limit = (1 + CRITERIA["max_extra_work_fraction"]) * a["positive_work_J"] + CRITERIA["allowance_J"]
    return (
        "pass"
        if (
            warm["model_correct"]
            and warm["forecasts"] <= CRITERIA["max_forecasts"]
            and b["positive_work_J"] <= limit
            and b["end_s"] - a["end_s"] <= CRITERIA["max_additional_duration_s"] + 1e-8
        )
        else "fail"
    )


def review(plan, base, candidate, practice_rows, runs):
    """Offline Learning 1 selection exercise. No change of the installed default."""

    def observation(r):
        return dict(run=r["run"], evidence=r["evidence"])

    domain = digest(dict(profile=base["contract"], world="simulation", task="adapt", families=FAMILIES))
    fixed = dict(learning="1", kind="selection", subject="ambac.rx78", world="simulation", domain=domain)
    seed = dict(
        **fixed,
        previous=None,
        action="seed",
        release_id=digest(base),
        review=None,
        actor="simulation.loader",
        reason=digest("cold"),
    )
    change = dict(
        learning="1",
        kind="change",
        parent=digest(seed),
        candidate=digest(candidate),
        part="memory",
        author="practice",
        method=plan["method"],
        plan=digest(plan),
        practice=[
            dict(group=r["group"], **observation(r)) for r in practice_rows if r["outcome"] == "success"
        ],
        holdout=[case["group"] for case in plan["conditions"]["holdout"]],
    )
    trials = []
    for group in change["holdout"]:
        pair = {r["method"]: r for r in runs if r["group"] == group}
        a, b = pair["cold"], pair["memory"]
        trials.append(
            dict(group=group, before=observation(a), after=observation(b), finding=finding(a, b))
        )
    review = dict(
        learning="1",
        kind="review",
        change=digest(change),
        reviewer="simulation.verifier",
        report=digest(runs),
        trials=trials,
    )
    choice = dict(
        **fixed,
        previous=digest(seed),
        action="promote",
        release_id=digest(candidate),
        review=digest(review),
        actor="simulation.loader",
        reason=digest(CRITERIA),
    )
    return dict(
        history=[seed], selection=choice, base=base, candidate=candidate, change=change, review=review
    )


def profile(rows):
    valid = [r for r in rows if "metrics" in r]
    out = dict(
        count=len(rows),
        outcomes=dict(Counter(r["outcome"] for r in rows)),
        events=sum(r["events"] for r in rows),
        writes=sum(r["writes"] for r in rows),
    )
    if not valid:
        return out
    out.update(
        completed=len(valid),
        branches=sum(r["forecasts"] for r in valid),
        correct=sum(r["model_correct"] for r in valid),
        shortlist=sum(r["forecasts"] < 6 for r in valid),
        single=sum(r["forecasts"] == 1 for r in valid),
    )
    for name in (
        "fit_ms",
        "forecast_ms",
        "decision_ms",
        "wall_ms",
        "robot_error_kg",
        "mass_error_kg",
        "mass_error_fraction",
        "com_error_m",
    ):
        out[name] = np.percentile([r[name] for r in valid], [50, 95, 100]).tolist()
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    p.add_argument("--seed", type=int, default=20261229)
    p.add_argument("--practices", type=int, default=4)
    p.add_argument("--held", type=int, default=8)
    p.add_argument("--refine", action="store_true")
    p.add_argument("--peer", type=Path, action="append", default=[])
    args = p.parse_args()
    out = args.output
    out.mkdir(parents=True)
    split = cases(args.seed, args.practices, args.held)
    plan = dict(
        seed=args.seed,
        conditions=split,
        criteria=CRITERIA,
        methods=METHODS,
        method=digest(
            [
                file_digest(Path(__file__)),
                file_digest(
                    Path(__file__).resolve().parents[2] / "ambac/twin/control/adaptive/experience.py"
                ),
            ]
        ),
    )
    write(out / "plan.json", plan)
    training = []
    memory = None
    for i, case in enumerate(split["practice"]):
        res, row = measure(case, "practice", out / f"practice-{i:03d}", args.peer)
        training.append(row)
        if row["outcome"] == "success":
            memory = practice(memory, res)
    write(out / "training.json", training)
    write(out / "candidate.json", memory)
    if not memory:
        raise ValueError("Empty simulation memory")
    print("practice", profile(training), flush=True)
    runs = []
    fine = []
    releases = {}
    for i, case in enumerate(split["holdout"]):
        for method in METHODS:
            res, row = measure(
                case,
                method,
                out / f"held-{i:03d}-{method}",
                args.peer,
                memory=memory if method == "memory" else None,
            )
            if res:
                release = res.execution.manifest["simulation_preflight"]["release"]
                if releases.setdefault(method, release) != release:
                    raise ValueError("Behavior changed within the comparison")
            runs.append(row)
        print(i, case["family"], *(r["outcome"] for r in runs[-3:]), finding(*runs[-2:]), flush=True)
        if args.refine:
            _, row = measure(
                case, "refined", out / f"held-{i:03d}-refined", args.peer, memory=memory, step=0.0025
            )
            fine.append(row)
    write(out / "runs.json", runs)
    write(out / "refined.json", fine)
    record = review(plan, releases["cold"], releases["memory"], training, runs)
    write(out / "review.json", record)
    profiles = {method: profile([r for r in runs if r["method"] == method]) for method in METHODS}
    if fine:
        profiles["refined"] = profile(fine)
    counts = Counter(t["finding"] for t in record["review"]["trials"])
    eligible = counts["pass"] == len(split["holdout"]) and profiles["memory"]["branches"] <= profiles[
        "cold"
    ]["branches"] * (1 - CRITERIA["min_reduction_fraction"])
    decision = verify("learn", record) if eligible else None
    result = dict(
        methods=profiles,
        findings=dict(counts),
        simulation_selection_check=decision,
        active_default_changed=False,
        peers=[str(p) for p in args.peer],
    )
    write(out / "result.json", result)
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
