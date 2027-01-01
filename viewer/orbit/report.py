"""Condense completed installed-flight checks. Keep trajectories and meshes local."""

import argparse
import hashlib
import json
from pathlib import Path
from statistics import mean, median

from .comparison import CUBE, compile_turns, overview, read
from .qualify import COMPONENTS, FLEET, HERE, PARTS, PREFERENCES, sha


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
            braking=data.get("braking", []),
            chords=data["chords"],
            pure=data["pure"],
            settings=[
                subset(
                    r,
                    "name bias fast budget within angular_entry_s settled_s off_axis_deg concurrent_s impulse_Ns positive_J",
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
    schedule = read(folder / "schedule.json")
    assert len(schedule["rows"]) == len(FLEET) + 5
    limits = [d for r in random for branch in r["deviations"] for d in branch]
    changing = read(folder / "turn-poses/audit.json")
    assert len(changing) == 2 * (4 * (3 * 26 + 3 * 24) + 2 * (2 * 26 + 24) + len(PREFERENCES) * 26)
    assert len(dynamics) == 62
    valves = read(folder / "dynamics/valves.json")
    assert valves.keys() == dynamics.keys()
    assert all(not r["collisions"] for r in (*paths.values(), *changing.values()))
    assert len(random) == 20 and all(d["within_limits"] for d in limits)
    assert len(interrupted) == 240 and not any(r["violations"] for r in interrupted)
    assert all(r["ok"] and not r["interference"] and r["entry_s"] > 0 for r in pulses)

    def interruptions(test):
        g = [x for x in interrupted if x["test"] == test]
        assert len(g) == 40
        return dict(
            tested=len(g),
            prior_budget_ok=sum(x["within"] for x in g),
            completed=sum(x["settled_s"] is not None for x in g) if test in ("steer", "stop") else None,
        )

    return dict(
        scheduling=schedule,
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
            valve_checks=dict(
                above_rated=sum(x["used_s"] > 0 for x in valves.values()),
                load=max(x["maximum"] for x in valves.values()),
                slew_fraction=max(x["slew_fraction"] for x in valves.values()),
                bell_tilt_deg=max(x["tilt_deg"] for x in valves.values()),
                firing_bell_samples=sum(x["active_bells"] for x in valves.values()),
            ),
            checks=[
                dict(
                    dt_s=1 / (120 * (i + 1)),
                    fixed_port_return_coast_dt_s=1 / (480 * (i + 1)),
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
            separate_contacts=read(folder / "paths/contact-check.json"),
            operational_paths=len(changing),
            operational_poses=sum(r["frames"] for r in changing.values()),
            max_error_m=max(r["max_error"] for r in (*paths.values(), *changing.values())),
            collisions=0,
        ),
        pulses=dict(
            programs=len(pulses) // 3,
            plays=len(pulses),
            library_by_angle={
                str(angle): dict(
                    programs=len(runs) // 3,
                    with_simultaneous_actuation=sum(r["overlap_s"] > 0 and r["pace"] == 1 for r in runs),
                    longer_than_assigned_window=sum(not r["fits_window"] for r in runs),
                )
                for angle in (30, 60, 90)
                if (runs := [r for r in pulses if int(r["sample"].split("-")[1]) == angle])
            },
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
    for g in ("browser", "strategy", "monitor", "paired", "restore", "mobile"):
        passed = (folder / "logs" / ("replay-" + g + ".log")).read_text().count("matched")
        assert passed == len(list((folder / g).glob("*.json"))) > 0
        counts[g] = passed
    # The controls UI accepts arbitrary axes and observation windows.
    # Compare real browser exports against four independent headless
    # runs for the same request, including nulls in the locked branch.
    matched = 0
    for group, key, index in (("held", "zaku", 12), ("long", "ball", 21)):
        tape = read(folder / "strategy" / (group + ".json"))
        assert tape["vehicle"] == key and len(tape["comparison"]) == 4
        for result in tape["comparison"]:
            mode = "fast" if result["fast"] else "normal"
            raw = read(folder / group / f"{key}-{result['mode']}-{mode}.json")
            trial = raw["trials"][index]
            assert tape["turn_axis"] == trial["axis"]
            assert tape["turn_angle_deg"] == raw["degrees"]
            assert tape["turn_window_s"] * 120 == raw["ticks"]
            fields = "angular_entry_s settled_s off_axis_deg concurrent_s positive_J equivalent_kg overloads peak_m peak_m_s dv_m_s"
            assert subset(result, fields) == subset(trial, fields)
            matched += 1
    braking = read(folder / "strategy/braking.json")
    assert braking["vehicle"] == "ball" and braking["initial_bias"] == [0, 0, 100, 0]
    trial = read(folder / "weights/ball-work.json")["trials"][21]
    assert braking["turn_axis"] == trial["axis"]
    observed = braking["comparison"][0]
    assert subset(observed, fields) == subset(trial, fields)
    assert observed["angular_entry_s"] < observed["settled_s"]
    return dict(
        matched_browser_branches=matched + 1,
        release_sha256=built["release"],
        browser_replays=counts,
        libraries_sha256={s: built["source"][s + ".json"] for s in COMPONENTS},
    )


def forecast_trials(folder):
    trials = []
    for i in range(4):
        run = read(folder / f"interpolation/{i}.json")
        assert run["vehicle"] == "zeong" and run["seed"] == 23109157 + i
        assert run["dt_s"] == 1 / 120 and run["window_s"] == 60 and run["exact"] == 208
        assert len(run["trials"]) == 32
        trials.extend((run["seed"], row) for row in run["trials"])
    assert len({tuple(r["axis"]) for _, r in trials}) == len(trials)
    return trials


def forecasts(folder):
    records = forecast_trials(folder)
    trials = [row for _, row in records]
    actual = [r for r in trials if r["pure"]["settled_s"] is not None]
    joint = [r for r in trials if r["fast"]["settled_s"] and r["normal"]["settled_s"]]
    assert all(r["pure"]["impulse_Ns"] == 0 for r in trials)
    errors = {}
    for k in ("nearest_s", "interpolated_s"):
        diff = [abs(r[k] - r["pure"]["settled_s"]) for r in actual]
        errors[k] = dict(mean=mean(diff), median=median(diff), maximum=max(diff))
    delta = [r["fast"]["settled_s"] - r["normal"]["settled_s"] for r in joint]
    return dict(
        vehicle="zeong",
        seeds=sorted({s for s, _ in records}),
        angle_deg=[22.5, 45, 75, "uniform [15,90)"],
        axis="uniform sphere",
        ticks=7200,
        attempts=len(trials),
        matched_reference_points=208,
        pure_settled=len(actual),
        absolute_error_s=errors,
        normal_settled=sum(r["normal"]["settled_s"] is not None for r in trials),
        fast_settled=sum(r["fast"]["settled_s"] is not None for r in trials),
        paired=len(delta),
        fast_earlier=sum(d < 0 for d in delta),
        same=sum(d == 0 for d in delta),
        fast_later=sum(d > 0 for d in delta),
        max_fast_minus_normal_s=max(delta),
        mean_normal_s=mean(r["normal"]["settled_s"] for r in joint),
        mean_fast_s=mean(r["fast"]["settled_s"] for r in joint),
    )


def paired_commands(folder):
    """Compare actuator commands every tick, and states modulo uniform translation."""
    columns = ["dq_rad_s", "thrust_N", "servo_rad", "position_m", "velocity_m_s", "spin_rad_s"]
    inertial, fast = [], []
    for key in FLEET:
        record = read(folder / f"objectives/{key}.json")
        assert key == record["vehicle"] and record["columns"] == columns
        assert record["initial_m_s"] == [7.5, -3, 2.25]
        assert [t["axis"] for t in record["trials"]] == CUBE
        assert len({tuple(t["keys"]) for t in record["translations"]}) == 10
        for t in record["trials"]:
            a, b, c, d = t["arrival"]
            assert a == b > 0 and c == d > 0
            inertial.append(t["inertial"])
        fast.extend(t["fast"] for t in record["trials"] + record["translations"])

    def max_error(samples):
        return dict(zip(columns, map(max, zip(*samples, strict=True)), strict=True))

    assert not any(any(row) for row in fast)
    assert all(0 <= x < 1e-8 and (i in (3, 4) or x == 0) for row in inertial for i, x in enumerate(row))
    return dict(
        shift=dict(
            preferences=[[50, 20, 15, 15], [0, 0, 0, 100]],
            turns=len(inertial),
            translations_and_chords=len(fast) - len(inertial),
            peak_difference=max_error(fast),
        ),
        coast=dict(
            initial_m_s=[7.5, -3, 2.25],
            turns=len(inertial),
            peak_difference=max_error(inertial),
        ),
    )


def practiced_actions(folder):
    bank = read(HERE / "actions.json")
    assert bank["schema"] == "ambac.actions.1"
    results = {}
    for k in FLEET:
        records = read(folder / "actions" / (k + ".json"))
        assert len(records) == len({r["key"] for r in records}) == 52
        actions = bank["vehicles"][k]["actions"]
        hits = [r for r in records if r["task"] != "miss"]
        assert set(actions) == {r["key"] for r in hits}
        for r in hits:
            assert r["passed"] and r["task"] == actions[r["key"]]["task"]
            assert r["along"] > 0 and 0 < r["onset"] <= 12 and 0 < r["t90"] <= 12
            assert r["off"] <= (0.2 if r["task"] == "requested" else 2)
        results[k] = dict(
            requested=sum(r["task"] == "requested" for r in hits),
            projected=sum(r["task"] == "projected" for r in hits),
            missing=[r["key"] for r in records if r["task"] == "miss"],
            measured=[subset(r, "key task along off peak spin onset t90 axial") for r in hits],
        )
    return dict(
        duration_s=12,
        velocity_m_s=[-7, 5, 2.5],
        rotation_axis=[1, 2, -1],
        rotation_rad=0.83,
        reviews_sha256=bank["reviews"],
        reader_sha256=bank["reader"],
        vehicles=results,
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
        version="ambac.orbit.4",
        build=provenance(folder),
        controls=controls(folder),
        actions=practiced_actions(folder),
        paired_commands=paired_commands(folder),
        forecast=forecasts(folder),
        turns=turns,
        overview=overview(details),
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
