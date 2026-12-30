"""Compare the same fresh observations across four registered actuator programs.

One vote per vehicle and axis. Failed and missing attempts remain in denominators.
The sole impulse contrast uses common two-resolution successes at a fixed cutoff.
"""

import argparse
import csv
import hashlib
import json
from collections import Counter
from functools import lru_cache
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from ambac.twin.control.coupled.command import Program
from ambac.twin.control.economy.plant import TICKS, assemble
from ambac.twin.control.economy.shoot import validate
from ambac.twin.control.evidence import LIMITS
from ambac.twin.control.gate import digest, file_digest, runtime
from ambac.twin.control.revision import models, steering
from ambac.twin.design_data import ORDER
from scripts.conference.deadline_summary import paired
from scripts.conference.direct_records import case
from scripts.conference.learning.archive import store, unpack
from scripts.conference.media import OUT, ROOT, pack, read
from scripts.conference.revision import audit
from scripts.conference.revision import experiment as ex
from viewer.orbit import measure

DATA = OUT / "data" / "revision"
SUMMARY = OUT / "data" / "revision.json"
TABLE = OUT / "revision.csv"
SCHEMA = "ambac.flight.revision/1"
MODES = ex.MODES
need = audit.need


def seed(k, i):
    return int.from_bytes(
        hashlib.sha256(json.dumps([20311112, k, i], separators=(",", ":")).encode()).digest()[:4], "big"
    )


@lru_cache(maxsize=1)
def used_seeds():
    return {item["seed"] for k in ORDER for dev in (False, True) for _, item in measure.design(k, dev)}


def observations(k, i, raw):
    need(
        raw["name"] == k
        and raw["axis"] == i
        and raw["seed"] == seed(k, i)
        and raw["seed"] not in used_seeds(),
        "Wrong or reused sensor seed",
    )
    settings = raw["settings"]
    files = [
        "scripts/conference/revision/probes.mjs",
        *["viewer/orbit/" + x + ".js" for x in ("survey", "mechanics", "valves")],
    ]
    need(
        settings["files"] == {f: file_digest(ROOT / f) for f in files}
        and len(settings["calibration"]) == 64,
        "Sensor implementation changed",
    )
    rows = raw["sensors"]
    need(len(rows) == 4, "Expected three probes and one untouched confirmation")
    for packet, truth in zip(rows, raw["estimate"]["observed"], strict=True):
        optical = np.asarray(packet["optical_xyzw"])
        acc = np.asarray(packet["accel_m_s2"])
        need(
            optical.shape == (3, 4)
            and max(abs(np.linalg.norm(optical, axis=1) - 1)) < 1e-8
            and acc.shape == (144, 3)
            and np.isfinite(acc).all(),
            "Wrong probe packet",
        )
        g = Rotation.from_quat(optical)
        phi = ((g[0].inv() * g[1]).as_rotvec() + (g[2].inv() * g[1]).as_rotvec()) / 2
        a = (acc.reshape(4, 36, 3).mean(1) * np.array([1, -1, -1, 1])[:, None]).mean(0)
        need(
            max(abs(phi - truth["radians"])) < 1e-10 and max(abs(a - truth["acceleration"])) < 1e-10,
            "Changed accelerometer or optical response",
        )
    need(raw["estimate"]["choice"] is not None, "Expected a supported sensor fit")
    return measure.probe(k, dict(kind="light", seed=raw["seed"]), raw)


def history(r, proof, md, clock, impulse, guide):
    state = r["state"]
    need(
        state["world"] == "simulation"
        and state["physical_outcome"] == "unknown"
        and state["skill"] == "revision-" + md
        and state["task"] == "attitude"
        and state["protocol"] == "0.2"
        and state["scope"] == "1"
        and state["generation"] == 1
        and not state["uncertain"]
        and r["elapsed_wall_s"] > 0
        and r["hz"] == clock
        and len(r["journal"]) == 64
        and proof["sha256"] == r["journal"]
        and proof["events"] == state["events"],
        "Changed delegation or runtime",
    )
    if r["interruption"]:
        need(
            not proof["checked"] and state["outcome"] != "success" and state["cause"] != "finished",
            "Interrupted motion cannot count as success",
        )
        return "unknown", None
    need(
        proof["checked"]
        and proof["writes"] == 450
        and proof["series_sha256"] == state["series_sha256"]
        and len(state["series_sha256"]) == 64
        and state["cause"] == "finished"
        and state["phase"] == "closed"
        and state["writes"] == state["acknowledgements"] == state["samples"] == 450
        and state["events"] == 2257,
        "Incomplete or unbound simulation",
    )
    f = state["assessment"]
    v = f["metrics"]
    need(
        v["time_s"] == 18
        and v["drift_s"] == 2
        and v["step_s"] == 0.01 / (clock // 100)
        and v["unpowered"]
        and v["coast_samples"] == 2 * clock + 1
        and not f["missing"]
        and np.isfinite(list(v.values())).all()
        and abs(v["scalar_Ns"] - impulse) < 1e-5
        and min(v["scalar_Ns"], v["peak_power_kW"], v["work_kJ"]) >= 0,
        "Unobserved coast, incompatible valve schedule or missing measurement",
    )
    need(
        f["outcome"] == state["outcome"] == ("failure" if f["failed"] else "success")
        and set(f["grades"]) == set(LIMITS),
        "Inconsistent scoring",
    )
    flags = set(f["failed"])
    for group, limits in LIMITS.items():
        failed = any(v.startswith(group + ".") for v in flags)
        need(f["grades"][group] == ("fail" if failed else "pass"), "Mismatched verdict")
        for key, limit in limits.items():
            passes = v[key] < limit if key in ("P_error_Ns", "H_error_Nms") else v[key] <= limit
            need(
                v[key] >= 0 and passes == (group + "." + key not in flags), "Unreported limit violation"
            )
    checks = {
        "target.joint_return": v["return_deg"] <= 0.001,
        "constraints.rest": v["rest_deg_s"] <= 0.001,
        "history.peak_torque": v["torque_frac"] <= 1.000001,
        "history.peak_speed": v["speed_frac"] <= 1.000001,
        "history.supply": v["jet_frac"] <= 0.990001,
        "history.range": v["range_excess"] <= 1e-7 and v["reserve"] >= 0.01 - 1e-6,
        "history.force_couple": v["path_error_m"] <= 1e-4,
        "history.held_posture": md != "fixed" or v["sweep_deg"] <= 0.001,
    }
    for test, passes in checks.items():
        need(passes == (test not in flags), "Unreported " + test)
    need(v["wheel_torque_use"] <= v["torque_frac"] + 1e-10, "Clipped wheel record")
    need((guide is not None) == (md in ("guided", "fixed")), "Different feedback law")
    schedule = [(325, 416), (416, 436), (436, 450)] if guide else []
    for item, (u, t) in zip(r["review"], schedule, strict=True):
        need((item["tick"], item["end"]) == (u, t), "Changed terminal clock")
        angle, rate, offset = [np.asarray(item[x]) for x in ("angle_deg", "rate_deg_s", "offset_rad")]
        rel = angle + 0.6 * (t - u) * 0.04 * rate
        bound = 0.10 * guide.acceleration * ((t - u) * 0.04) ** 2 / (10 / np.sqrt(3))
        req = -guide.K @ np.deg2rad(rel)
        need(
            offset.shape == (3,)
            and np.allclose(offset, np.clip(req, -bound, bound), rtol=1e-9, atol=1e-10),
            "Terminal change not derived from measurement",
        )
    return f["outcome"], v


def arm(source, raw, mode, pair, base, record, review):
    k, i = raw["name"], raw["axis"]
    evidence = review["evidence"]
    need(
        record["axis"] == i
        and record["key"] == k
        and record["mode"] == mode
        and record["source"] == review["inputs"] == digest(source)
        and record["sensors"] == digest(raw["sensors"])
        and record["inputs"] == digest(raw)
        and record["programs"] == digest(pair)
        and review["binding"] == digest(record)
        and review["audit"] == file_digest(Path(audit.__file__))
        and len(review["summary"]) == 64,
        "Broken flight binding",
    )
    original = pair["locked" if mode == "fixed" else "active"]
    a = record["proposal"]
    flights = record["runs"]
    wall = a["planning_wall_s"]
    row = dict(
        planning_wall_s=wall,
        forecast=digest({k: v for k, v in a.items() if k not in ("mode", "planning_wall_s")}),
    )
    need(wall > 0, "Missing solve time")
    if "deferred" in a:
        need(not flights and not evidence and a["deferred"], "Executed after refusal")
        return row | dict(
            status="unknown", coarse="unknown", fine="unknown", reasons=a["deferred"], metrics=None
        )
    expected = 0 if mode == "memory" else raw["estimate"]["choice"]["kg"]
    body = models.changed(base, expected)
    need(
        a["nominal_sha256"] == digest(original)
        and a["mode"] == mode
        and abs(a["mass_kg"] - body.rig.mass) < 1e-7,
        "Unexpected planner input",
    )
    prg = Program.read(a["program"])
    need(np.array_equal(prg.ticks, TICKS) and prg.seconds == 18.0, "Changed clock")
    validate(body, prg, mode == "fixed")
    if mode == "memory":
        need(a["program"] == original and not a["shooting"], "Blind baseline changed")
    else:
        need(a["shooting"] and np.isfinite(a["shooting"]).all(), "Missing solver residuals")
        old = Program.read(original)
        if mode != "fixed" and not old.levels.any():
            need(
                not prg.levels.any() and np.array_equal(old.ddq[:-3], prg.ddq[:-3]),
                "Unfired program changed its limb path",
            )
    estimate = np.asarray(a["forecast"])
    goal = base.request.target.as_quat(scalar_first=True)
    need(
        estimate.shape == (13, 19)
        and np.isfinite(estimate).all()
        and np.max(abs(np.linalg.norm(estimate[:4], axis=0) - 1)) <= 1e-6
        and max(abs(estimate[:4, -1] - goal)) < 1e-5
        and max(abs(estimate[4:7, -1])) < 1e-5,
        "Missing or malformed forecast",
    )
    impulse = float(0.04 * (prg.levels @ prg.ticks).sum())
    guide = steering.Terminal(body, estimate) if mode in ("fixed", "guided") else None
    outcomes = []
    failed = set()
    for h, r, proof in zip((1200, 2400), flights, evidence, strict=True):
        outcome, metrics = history(r, proof, mode, h, impulse, guide)
        outcomes.append(outcome)
        if r["interruption"]:
            failed.add(r["interruption"])
        else:
            failed.update(r["state"]["assessment"]["failed"])
            trace = proof.get("trace")
            if i == 8 and h == 2400:
                need(
                    all(len(y) == 501 and np.isfinite(y).all() for y in trace.values())
                    and trace["time_s"] == (np.arange(501) / 25).tolist()
                    and abs(trace["target_error_deg"][0] - 30) < 1e-9
                    and max(trace["target_error_deg"][450:]) <= metrics["target_error_deg"] + 1e-8
                    and abs(trace["impulse_Ns"][-1] - metrics["scalar_Ns"]) < 1e-6
                    and abs(trace["positive_kJ"][-1] - metrics["work_kJ"]) < 1e-7,
                    "Invalid figure trace",
                )
            else:
                need(trace is None, "Unregistered illustration")
    status = "failure" if "failure" in outcomes else "unknown" if "unknown" in outcomes else "success"
    return row | dict(
        status=status,
        coarse=outcomes[0],
        fine=outcomes[1],
        reasons=" ".join(sorted(failed)),
        metrics=metrics,
    )


def verify(source, k, i, block):
    raw = block["survey"]
    fit = observations(k, i, raw)
    body = assemble(case(k, i))
    pair = ex.retrieval(k, i)
    programs = block["programs"]
    need(set(programs) == set(MODES), "Missing strategy")
    states = {m: arm(source, raw, m, pair, body, *programs[m]) for m in MODES}
    need(
        states["fitted"]["forecast"] == states["guided"]["forecast"],
        "Feedback must start from the identical fitted program",
    )
    if all(states[m]["metrics"] for m in ("guided", "fitted")):
        need(
            abs(states["fitted"]["metrics"]["scalar_Ns"] - states["guided"]["metrics"]["scalar_Ns"])
            < 1e-6,
            "Wheel feedback changed total impulse",
        )
    return dict(
        vehicle=k,
        axis=i,
        seed=raw["seed"],
        probe=fit,
        actual_kg=raw["truth"]["total_kg"],
        estimate_kg=raw["estimate"]["choice"]["mass"],
        programs=states,
    )


def collect(folder, k, i, source):
    name = f"{k}-{i:02}"
    block = dict(survey=ex.survey(folder, k, i), programs={})
    for m in MODES:
        path = folder / "flight" / name / m
        record = read(path / "summary.json")
        proof = read(folder / "audit" / name / (m + ".json"))
        need(audit.bind(path, record, source).items() <= proof.items(), "Invalid local audit")
        block["programs"][m] = [record, proof]
    return block


def sheet(items):
    for e in items:
        for md in MODES:
            arm = e["programs"][md]
            met = arm["metrics"] or {}
            row = {
                "vehicle": e["vehicle"],
                "axis": e["axis"],
                "seed": e["seed"],
                "method": md,
                "true_kg": e["actual_kg"],
                "estimated_kg": e["estimate_kg"],
                "center_error_mm": e["probe"]["center_mm"],
                "probe_s": 4.8,
                "planning_wall_s": arm["planning_wall_s"],
                "hz1200": arm["coarse"],
                "hz2400": arm["fine"],
                "verdict": arm["status"],
                "verified_cutoff_s": 18.0 if arm["status"] == "success" else None,
                "reasons": arm["reasons"],
            }
            for key in (
                "time_s",
                "drift_s",
                "scalar_Ns",
                "work_kJ",
                "peak_power_kW",
                "target_error_deg",
                "return_deg",
                "rest_deg_s",
                "torque_frac",
                "hold_rate_deg_s",
                "wheel_use",
                "wheel_torque_use",
                "sweep_deg",
            ):
                row[key + "_hz2400"] = met.get(key)
            yield row


def spread(values):
    if not values:
        return None
    z = np.array(values, dtype=float)
    need(np.isfinite(z).all(), "Nonfinite measurement")
    return dict(
        n=len(values), median=float(np.median(z)), p95=float(np.quantile(z, 0.95)), maximum=float(max(z))
    )


def describe(trials):
    def profile(md):
        p = [r["programs"][md] for r in trials]
        met = [r["metrics"] for r in p if r["metrics"]]
        ok = [r["metrics"] for r in p if r["status"] == "success"]
        return dict(
            success=len(ok),
            failure=sum(a["status"] == "failure" for a in p),
            unknown=sum(a["status"] == "unknown" for a in p),
            disagreements=sum(a["fine"] != a["coarse"] for a in p),
            errors=dict(Counter(z for t in p for z in t["reasons"].split())),
            target_error_deg=spread([a["target_error_deg"] for a in met]),
            planning_wall_s=spread([a["planning_wall_s"] for a in p]),
            successes_no_firing=sum(r["scalar_Ns"] == 0 for r in ok),
        )

    def effect(m):
        vals = [
            int(x["programs"]["guided"]["status"] == "success")
            - int(x["programs"][m]["status"] == "success")
            for x in trials
        ]
        return paired(vals, [t["vehicle"] for t in trials])

    both = [
        x["programs"]
        for x in trials
        if all(x["programs"][k]["status"] == "success" for k in ("fixed", "guided"))
    ]
    totals = {
        m: {k: sum(t[m]["metrics"][k] for t in both) for k in ("scalar_Ns", "work_kJ")}
        for m in ("fixed", "guided")
    }

    def lower(a, b, field, tol):
        return sum(r[a]["metrics"][field] + tol < r[b]["metrics"][field] for r in both)

    a, b = [totals[m]["scalar_Ns"] for m in ("fixed", "guided")]
    return dict(
        n=len(trials),
        estimation_kg=spread([r["probe"]["mass_kg"] for r in trials]),
        relative_pct=spread([100 * r["probe"]["mass_kg"] / r["actual_kg"] for r in trials]),
        center_mm=spread([r["probe"]["center_mm"] for r in trials]),
        loss_pct=spread(
            [
                100
                * (sum(measure.frames(r["vehicle"])[0]) - r["actual_kg"])
                / measure.frames(r["vehicle"])[0][0]
                for r in trials
            ]
        ),
        modes={m: profile(m) for m in MODES},
        guided_minus={m: effect(m) for m in MODES if m != "guided"},
        common=dict(
            n=len(both),
            totals=totals,
            saving_pct=100 * (1 - b / a) if a else None,
            less_gas=lower("guided", "fixed", "scalar_Ns", 0.01),
            more_gas=lower("fixed", "guided", "scalar_Ns", 0.01),
            more_work=lower("fixed", "guided", "work_kJ", 1e-5),
            more_peak=lower("fixed", "guided", "peak_power_kW", 1e-5),
        ),
    )


def build(folder=None):
    prior = read(SUMMARY) if folder is None else None
    receiver = file_digest(Path(runtime())) if folder else prior["receiver"]
    source = ex.sources() | dict(receiver=receiver)
    hashes = {}
    items = []
    runs = set()
    files = set()
    seeds = set()
    receipts = Counter()
    events = writes = observations = rechecked = 0
    for k in ORDER:
        dest = DATA / (k + ".json.gz")
        if folder:
            cases = [collect(folder, k, i, source) for i in range(26)]
            store(dest, dict(schema=SCHEMA, vehicle=k, source=source, items=cases))
        doc = unpack(dest)
        hashes[k] = file_digest(dest)
        need(
            doc["schema"] == SCHEMA
            and doc["source"] == source
            and doc["vehicle"] == k
            and len(doc["items"]) == 26,
            "Wrong source, vehicle or experiment size",
        )
        settings = doc["items"][0]["survey"]["settings"]
        for i, c in enumerate(doc["items"]):
            result = verify(source, k, i, c)
            need(
                c["survey"]["settings"] == settings and result["seed"] not in seeds,
                "Repeated sensor inputs",
            )
            seeds.add(result["seed"])
            items.append(result)
            for arm, proof in c["programs"].values():
                rechecked += sum(r["checked"] for r in proof["evidence"])
                for r in arm["runs"]:
                    state = r["state"]
                    need(
                        state["run"] not in runs and r["journal"] not in files,
                        "An execution or sequence was reused",
                    )
                    runs.add(state["run"])
                    files.add(r["journal"])
                    receipts[state["physical_outcome"]] += 1
                    events += state["events"]
                    writes += state["writes"]
                    observations += state["samples"]
    rows = list(sheet(items))
    if folder:
        with TABLE.open("w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
            w.writeheader()
            w.writerows(rows)
    with TABLE.open(newline="") as f:
        for r, x in zip(csv.DictReader(f), rows, strict=True):
            need(r == {k: "" if v is None else str(v) for k, v in x.items()}, "CSV differs from replay")
    ans = dict(
        schema=SCHEMA,
        receiver=receiver,
        source=source,
        files=hashes,
        csv=file_digest(TABLE),
        runs=len(runs),
        rechecked=rechecked,
        receipts=dict(receipts),
        events=events,
        writes=writes,
        observations=observations,
        paired=describe(items),
        by_vehicle={k: describe([r for r in items if r["vehicle"] == k]) for k in ORDER},
    )
    if folder:
        pack(SUMMARY, ans)
    else:
        need(prior == ans, "Summary changed")
    return ans


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--create", type=Path)
    a = p.parse_args()
    r = build(a.create)
    print(r["runs"], r["rechecked"], r["events"], r["receipts"])
    print({m: v["success"] for m, v in r["paired"]["modes"].items()})
    print(r["paired"]["common"])
