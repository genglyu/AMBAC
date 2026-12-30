"""Condense completed installed-flight checks. Keep trajectories and meshes local."""

import argparse
import hashlib
import json
from pathlib import Path
from statistics import median

from .comparison import compile_turns, read
from .qualify import COMPONENTS, FLEET, HERE, PARTS, sha


def subset(row, fields):
    return {k: row[k] for k in fields.split()}


def controls(folder):
    output = {}
    for k in FLEET:
        data = read(folder / "controls" / (k + ".json"))
        assert data["vehicle"] == k and data["dt_s"] == 1 / 120
        assert [
            len(data[section]) for section in ("axes", "chords", "turns", "stops", "pure", "reversal")
        ] == [30, 13, 8, 5, 3, 2]
        assert all(r["onset_s"] > 0 and r["gain_m_s"] > 0 for r in data["axes"])
        assert all(r["settled_s"] > 0 for r in data["stops"])
        assert all(not r["bad_cone_ticks"] and r["peak_lead_deg"] <= 45 + 1e-7 for r in data["chords"])
        assert all(
            r["max_dv_m_s"] == r["max_dH_Nms"] == r["impulse_Ns"] == 0 and r["max_error_m"] < 1e-8
            for r in data["pure"]
        )
        output[k] = dict(
            axes=[
                subset(
                    x,
                    "code boost tolerance onset_s t90_s add_1m_s_s gain_m_s added_lateral_m_s drift_ratio boost_unavailable max_attitude_deg work_J equivalent_kg concurrent_s",
                )
                for x in data["axes"]
            ],
            reversal=[
                dict(
                    fast=r["fast"],
                    before_m_s=r["segments"][1]["initial_velocity_m_s"],
                    **subset(r["segments"][1], "onset_s t90_s velocity_reversal_s"),
                    **subset(r, "extended_s extended_reversal_s"),
                )
                for r in data["reversal"]
            ],
            stops=data["stops"],
            chords=data["chords"],
            pure=data["pure"],
            settings=[
                subset(
                    r,
                    "name bias fast budget within settled_s off_axis_deg concurrent_s impulse_Ns positive_J",
                )
                for r in data["turns"]
            ],
        )
    flat = [row for v in output.values() for row in v["axes"]]

    def drift(limit):
        rows = [r for r in flat if r["boost"] and r["tolerance"] == limit]
        fallback = [r for r in rows if r["boost_unavailable"]]
        assert len(rows) == 30 and all(r["drift_ratio"] <= limit + 1e-7 or r in fallback for r in rows)
        return dict(
            ratio=limit, requested=len(rows), direct=len(rows) - len(fallback), nearest=len(fallback)
        )

    return dict(
        criteria=data["criteria"], drift=[drift(x) for x in (0.05, 0.2, 0.5, 2)], vehicles=output
    )


def independent(folder):
    samples = read(folder / "reciprocal/audit.json")
    known = [r for r in samples if r["kind"] != "twin"]
    unknown = [r for r in samples if r["kind"] == "twin"]
    errors = [abs(r["error_kg"]) for r in known if r["guess"] == r["kind"]]
    assert len(known) == 360 and len(unknown) == 60
    dynamics = read(folder / "dynamics/audit.json")
    paths = read(folder / "paths/audit.json")
    pulses = [r for k in FLEET for r in read(folder / "pulses" / (k + ".json"))]
    interrupted = [r for k in FLEET for r in read(folder / "interrupt" / (k + ".json"))]
    random = read(folder / "random.json")
    limits = [d for r in random for branch in r["deviations"] for d in branch]
    assert len(dynamics) == 40 and all(not r["collisions"] for r in paths.values())
    assert len(random) == 20 and all(d["within_limits"] for d in limits)
    assert len(interrupted) == 240 and not any(r["violations"] for r in interrupted)
    assert all(r["ok"] and r["entry_s"] > 0 for r in pulses)

    def interruptions(test):
        g = [x for x in interrupted if x["test"] == test]
        assert len(g) == 40
        return dict(
            tested=len(g),
            prior_budget_ok=sum(x["within"] for x in g),
            completed=sum(x["settled_s"] is not None for x in g) if test in ("steer", "stop") else None,
        )

    return dict(
        probe=dict(
            seeds=[36972, 36983],
            known=len(known),
            identified=len(errors),
            median_absolute_error_kg=median(errors),
            max_absolute_error_kg=max(errors),
            double_load=len(unknown),
            rejected=sum(r["guess"] is None for r in unknown),
        ),
        dynamics=dict(
            trials=len(dynamics),
            checks=[
                dict(
                    dt_s=1 / (120 * (i + 1)),
                    max_error={
                        k: max(v[i][k] for v in dynamics.values())
                        for k in next(iter(dynamics.values()))[i]
                        if k not in ("steps", "mass_kg")
                    },
                )
                for i in range(2)
            ],
        ),
        geometry=dict(
            paths=len(paths),
            frames=sum(r["frames"] for r in paths.values()),
            max_error_m=max(r["max_error"] for r in paths.values()),
            collisions=0,
        ),
        pulses=dict(
            programs=len(pulses) // 3,
            plays=len(pulses),
            accepted=sum(r["ok"] for r in pulses),
            peak_fraction={k: max(r[k] for r in pulses) for k in ("power", "rate", "acc")},
        ),
        interruption={
            name: interruptions(name) for name in ("steer", "drive", "roll", "free", "pure", "stop")
        },
        random=dict(
            seed=579025,
            seconds=64,
            branches=2,
            sets=len(random),
            ticks=len(random) * 64 * 120 * 2,
            intervals=len(limits),
            inside=sum(r["within_limits"] for r in limits),
            max_roll_lead_deg=max(r["rollmax"] for r in random),
            limit_violations=sum(s["bad"] for r in random for s in r["line"]),
        ),
    )


def provenance(folder):
    built = read(folder / "logs/build.json")
    for name in PARTS:
        log = read(folder / "logs" / (name + ".json"))
        for key in ("model", "release", "source"):
            assert log[key] == built[key]
    assert sha(folder / "orbit.html") == built["release"]
    assert sha(folder / "installed.json") == built["model"]
    for name, digest in built["source"].items():
        assert sha(HERE / name) == digest, name
    counts = {}
    for g in ("browser", "strategy", "monitor", "paired", "restore"):
        passed = (folder / "logs" / ("replay-" + g + ".log")).read_text().count("matched")
        assert passed == len(list((folder / g).glob("*.json"))) > 0
        counts[g] = passed
    return dict(
        release_sha256=built["release"],
        browser_replays=counts,
        libraries_sha256={s: built["source"][s + ".json"] for s in COMPONENTS},
    )


def summarize(folder):
    models = read(folder / "installed.json")
    checks = read(folder / "installed-checks.json")
    mounts = read(folder / "mounts.json")
    exchange = read(folder / "exchange/audit.json")
    assert checks["version"] == models["version"] == "ambac.installation.2"
    assert checks["mujoco"] == models["mujoco"]
    fleet = models["vehicles"]
    assert set(fleet) == mounts.keys() == checks["drills"].keys() == checks["demos"].keys()
    assert len(exchange) == 24 and all(not x["collisions"] for x in exchange.values())
    keys = ("short", "cross", "demo", "lateral", "slow", "rolling")
    station = dict(
        dt_s=1 / 120,
        ticks=18000,
        terminal_hold_s=10,
        distance_m=0.25,
        speed_m_s=0.05,
        count=0,
        accepted=0,
        trials={},
    )
    survey = {}
    for key, src in fleet.items():
        batch = read(folder / "station" / (key + ".json"))
        assert batch["vehicle"] == key and batch["urdf"] == src["urdfHash"]
        assert (batch["dt_s"], batch["ticks"]) == (station["dt_s"], station["ticks"])
        assert [r["task"] for r in batch["tests"]] == list(keys)
        station["trials"][key] = {}
        for case in batch["tests"]:
            case.pop("trace_s_m_mps_dps")
            task = case.pop("task")
            assert case["accepted"] == (case["entry_s"] is not None or case["stayed_within"])
            if case["accepted"]:
                if case["stayed_within"]:
                    assert (
                        case["entry_s"] is None
                        and case["initially_within"]
                        and case["confirmed_s"] == 10
                    )
                else:
                    assert 0 < case["entry_s"] <= 140 and case["confirmed_s"] == case["entry_s"] + 10
                assert case["last_m"] <= 0.25 and case["last_m_s"] <= 0.05
            station["trials"][key][task] = case
            station["count"] += 1
            station["accepted"] += int(case["accepted"])
        rows = mounts[key]
        ports = [x["name"] for x in src["ports"]]
        assert all(set(row["residual"]) == set(ports) for row in rows)
        survey[key] = dict(
            urdf=src["urdfHash"],
            power=subset(src["motors"], "generator_W combined_W joint_W ramp_rad"),
            propellant=src["propellant"],
            skin=src["skinHash"],
            survey=src["survey"],
            ports=ports,
            poses=len(rows),
            vertices=sum(r["n"] for r in rows),
            firing_ports_sampled=sum(r["on"] for r in rows),
            max_marker_m=max(r["peak"] for r in rows),
            max_attachment_error_m=max(r["mount"] for r in rows),
        )
        if key == "zaku":
            survey[key]["shoulder_m"] = {r["phase"]: r["shoulder"] for r in rows if r["shoulder"]}
    turns, details = compile_turns(folder, fleet)
    return dict(
        version="ambac.orbit.3",
        build=provenance(folder),
        controls=controls(folder),
        turns=turns,
        independent=independent(folder),
        calibration_sha256=hashlib.sha256((folder / "installed.json").read_bytes()).hexdigest(),
        checks=checks,
        render=survey,
        exchange=dict(frames=sum(x["frames"] for x in exchange.values()), segments=exchange),
        station=station,
    ), details


def dashboard(report, details, output):
    """Embed measurements for pairing and plotting, excluding actuator tapes."""
    view = HERE / "analysis"
    html = (view / "index.html").read_text()
    data = dict(
        fleet=FLEET,
        turns=details,
        controls=report["controls"],
        models=report["render"],
        signature=report["build"]["release_sha256"],
    )
    for tag, value in (
        ("STYLE", (view / "plot.css").read_text()),
        ("SCRIPT", (view / "plot.js").read_text()),
        ("DATA", json.dumps(data, separators=(",", ":"), allow_nan=False).replace("<", "\\u003c")),
    ):
        block = "__" + tag + "__"
        assert html.count(block) == 1
        html = html.replace(block, value)
    output.write_text(html)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--dashboard", type=Path)
    args = parser.parse_args()
    report, details = summarize(args.folder)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    if args.dashboard:
        dashboard(report, details, args.dashboard)
    print(report["exchange"]["frames"], report["station"]["accepted"], report["station"]["count"])
