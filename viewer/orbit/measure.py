"""Check the wheel probe, selection and held-out decisions without running the renderer.

The JS code evolves a tree of spatial moments. Here the altered body is evaluated
directly from MuJoCo's individual mass frames, keeping the cargo a separate solid.
"""

import argparse
import csv
import gzip
import hashlib
import itertools
import json
import shutil
from functools import lru_cache
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from ambac.twin.control.economy.plant import assemble
from ambac.twin.control.gate import file_digest
from ambac.twin.design_data import ORDER
from scripts.conference.direct_records import case
from scripts.conference.media import OUT, pack, read

HERE = Path(__file__).parent
DATA = OUT / "data" / "survey"
TABLE = OUT / "survey.csv"
PRIOR = OUT / "data" / "flight_prior.json"
SUMMARY = OUT / "data" / "flight_survey.json"
BASES = ("conventional", "active", "nominal")
STRATEGIES = ("observed", "reviewAll", "forecastOnly", "equalCount", "learned")
PULSES = np.array([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [0.67, -0.82, 0.53]])
AXES = [list(a) for a in itertools.product((-1, 0, 1), repeat=3) if any(a)]
DEADLINES = (6, 10, 18)


def checked(ok, reason):
    if not ok:
        raise ValueError(reason)


def uniform(seed):
    while True:
        seed = (1664525 * seed + 1013904223) % 2**32
        yield (seed + 0.5) / 2**32


def design(key, training):
    kinds = ["intact", "light"]
    if key not in ("rx78", "zaku"):
        kinds += ["left", "right"]
    kinds += ["supplyL", "supplyR", "twin"]
    for k, kind in enumerate(kinds):
        for i in range(26 if training else 20):
            if training:
                seed = 20310509 + ORDER.index(key) * 100000 + k * 1000 + i
                axis = AXES[i]
                angle = 30
            else:
                source = json.dumps([20310510, key, kind, i], separators=(",", ":")).encode()
                b = hashlib.sha256(source).digest()
                seed = int.from_bytes(b[4:8], "big")
                u = uniform(int.from_bytes(b[:4], "big"))
                z = next(u) * 2 - 1
                phi = 2 * np.pi * next(u)
                axis = [np.sqrt(1 - z * z) * np.cos(phi), np.sqrt(1 - z * z) * np.sin(phi), z]
                angle = (32 if i % 2 else 20) + 8 * next(u)
            for d in (18,) if kind == "twin" else DEADLINES:
                yield (
                    f"{kind}-{i:02}-{d}",
                    dict(kind=kind, seed=seed, axis=axis, angle=angle, deadline=d),
                )


@lru_cache(maxsize=5)
def frames(key):
    a = assemble(case(key, 8))
    m = a.original.m
    d = mj.MjData(m)
    d.qpos[7:] = a.start[: a.n]
    mj.mj_fwdPosition(m, d)
    I = d.ximat[1:].reshape(-1, 3, 3)
    K = I @ np.array([np.diag(j) for j in m.body_inertia[1:]]) @ I.transpose((0, 2, 1))
    fixtures = {}
    for side in ["l", "r"]:
        i = m.body("fore_" + side).id
        fixtures[side] = d.xpos[i] + d.xmat[i].reshape(3, 3) @ (1.94 * m.body_ipos[i])
    return m.body_mass[1:].copy(), d.xipos[1:].copy(), K, fixtures, a.rig.effort[-3:]


def tensor(key, kind, kg):
    nominal, p0, K, loads, cap = frames(key)
    mass = nominal.copy()
    p = p0.copy()
    J = K.copy()
    if kind in ("light", "left", "right"):
        mass[0] += kg
        J[0] *= mass[0] / nominal[0]
        if kind != "light":
            gone = slice(1, 4) if kind == "left" else slice(4, 7)
            mass[gone] = 0
            J[gone] = 0
    elif kind != "intact":
        for side in "lr" if kind == "twin" else kind[-1].lower():
            mass = np.r_[mass, kg]
            p = np.vstack([p, loads[side]])
            J = np.concatenate([J, (0.4 * kg * 0.78**2 * np.eye(3))[None]])
    C = mass @ p / sum(mass)
    r = p - C
    H = r.T @ (mass[:, None] * r)
    I = np.sum(J, axis=0) + np.trace(H) * np.eye(3) - H
    alpha = -np.linalg.solve(I, (0.92 * PULSES * cap).T).T
    return sum(mass), C, alpha * 0.3**2, -np.cross(alpha, C)


def chi_square(key, entry, readings):
    mass, center, dphi, acc = tensor(key, entry["kind"], entry["kg"])
    dp = dphi - np.array([v["radians"] for v in readings])
    da = acc - np.array([v["acceleration"] for v in readings])
    chi = np.sum(dp**2 / 1.5e-12 + da**2 * 144 / 4e-10, axis=1)
    return mass, center, chi


def probe(key, request, row):
    t = row["truth"]
    kind = request["kind"]
    rng = uniform(request["seed"])
    next(rng)
    next(rng)
    expected = (
        0
        if kind == "intact"
        else -frames(key)[0][0] * (0.04 + 0.15 * next(rng))
        if kind in ("light", "left", "right")
        else 300 + 2450 * next(rng)
    )
    checked(t["kind"] == kind and abs(t["kg"] - expected) < 1e-7, "Changed hidden condition")
    a = row["estimate"]
    checked(len(a["observed"]) == 4, "Missing sensor window")
    mass, C, chi = chi_square(key, t, a["observed"])
    checked(
        abs(mass - t["total_kg"]) < 1e-7 and np.max(abs(C - t["com"])) < 1e-9, "Centre of mass mismatch"
    )
    checked(len(chi) == 4 and max(chi) < 90, "Unexplained simulated survey")
    candidates = a["scores"]
    family = ["intact", "light", "supplyL", "supplyR"]
    if key not in ("rx78", "zaku"):
        family += ["left", "right"]
    checked(sorted(x["kind"] for x in candidates) == sorted(family), "Changed model family")
    for item in candidates:
        kg = item["kg"]
        valid = (
            kg == 0
            if item["kind"] == "intact"
            else 1 <= kg <= 3200
            if item["kind"].startswith("supply")
            else -0.25 * frames(key)[0][0] <= kg <= 0
        )
        checked(valid, "Outside fitted parameter interval")
    original = next(e for e in candidates if e["kind"] == "intact")
    best = candidates[0]
    if original["train"] < 46 and original["train"] - best["train"] < 16:
        best = original
    checked(
        all(x["train"] <= y["train"] for x, y in itertools.pairwise(candidates)), "Inconsistent ranking"
    )
    for r in candidates:
        _, _, v = chi_square(key, r, a["observed"])
        checked(
            np.isclose(v[:3].sum(), r["train"], rtol=1e-8, atol=1e-6),
            "Estimation disagrees with mass frames",
        )
    m, c, v = chi_square(key, best, a["observed"])
    checked(abs(v[3] - a["validation"]) < 1e-6 + 1e-9 * v[3], "Independent fourth probe changed")
    reason = (
        "fit"
        if best["train"] > 64
        else "confirmation"
        if v[3] > 32
        else "ambiguity"
        if best != original and candidates[1]["train"] - candidates[0]["train"] < 16
        else None
    )
    checked(reason == a["reason"], "Wrong evidence decision")
    pred = a["choice"]
    if not pred:
        checked(
            reason is not None and not row["branches"] and not row["selection"] and not row["ticks"],
            "Decision without evidence",
        )
        return dict(fit=reason)
    checked(
        reason is None
        and pred["kind"] == best["kind"]
        and pred["kg"] == best["kg"]
        and abs(m - pred["mass"]) < 1e-7
        and np.max(abs(c - pred["com"])) < 1e-8,
        "Selected mass or centre mismatch",
    )
    return dict(
        fit=pred["kind"],
        parameter_kg=abs(expected - pred["kg"]),
        mass_kg=abs(m - mass),
        center_mm=float(np.linalg.norm(c - C) * 1000),
    )


def raw(directory, key, row):
    path = directory / key / (row["name"] + ".json.gz")
    checked(file_digest(path) == row["source"], "Changed source file")
    with gzip.open(path) as f:
        doc = json.load(f)
    points = doc.pop("trace_20Hz")
    sensor = doc.pop("sensors")
    checked(
        doc == {k: v for k, v in row.items() if k not in ("id", "name", "survey", "source")},
        "Wrong summary",
    )
    checked(len(points) * 6 == row["ticks"] and len(sensor) == 4, "Truncated record")
    for n, r in enumerate(sensor):
        optical = np.array(r["optical_xyzw"])
        checked(
            optical.shape == (3, 4) and max(abs(np.linalg.norm(optical, axis=1) - 1)) < 1e-8,
            "Unexpected optical packet",
        )
        g = Rotation.from_quat(optical)
        phi = ((g[0].inv() * g[1]).as_rotvec() + (g[2].inv() * g[1]).as_rotvec()) / 2
        acc = np.array(r["accel_m_s2"])
        checked(acc.shape == (144, 3), "Incomplete acceleration history")
        a = (acc.reshape((4, 36, 3)).mean(1) * np.array([1, -1, -1, 1])[:, None]).mean(0)
        o = doc["estimate"]["observed"][n]
        checked(
            max(abs(a - o["acceleration"])) < 1e-10 and max(abs(phi - o["radians"])) < 1e-10,
            "Sensor values not reproducible",
        )
    if not points:
        return
    t = np.arange(1, len(points) + 1) * 6
    checked([z[0] for z in points] == t.tolist(), "Discontinuous execution")
    request = row["request"]
    axis = np.array(request["axis"])
    target = Rotation.from_rotvec(axis / np.linalg.norm(axis) * np.deg2rad(request["angle"]))
    for j, k in enumerate(BASES, 1):
        m = row["branches"][k]["measured"]
        xx = [p[j] for p in points]
        if not m:
            checked(not any(xx), "Unexpected trajectory")
            continue
        q = Rotation.from_quat([z["rotation_xyzw"] for z in xx])
        angle = np.rad2deg((q.inv() * target).magnitude())
        speed = np.array([z["spin_deg_s"] for z in xx])
        J = np.array([z["impulse_Ns"] for z in xx])
        checked(
            np.max(abs(angle - [z["angle_deg"] for z in xx])) < 1e-7 and np.min(np.diff(J)) >= 0,
            "Angle or impulse inconsistent with trace",
        )
        checked(
            max(abs(angle[-1] - m["angle"]), abs(speed[-1] - m["spin"]), abs(J[-1] - m["impulse_Ns"]))
            < 1e-7,
            "Incorrect terminal record",
        )
        if m["within"]:
            holds = t >= int(round(m["settled_s"] * 120))
            checked(
                np.max(angle[holds]) <= 0.5 and np.max(speed[holds]) <= 0.5,
                "Trace contradicts the declared final hold",
            )


def feature(key, row):
    r = row["request"]
    b = row["branches"]
    selected = row["review"]["baseline"]
    n = b["nominal"]["selected"]
    a = b[selected]["selected"]
    p = row["estimate"]["choice"]
    m0, c0, *_ = tensor(key, "intact", 0)
    d = np.array(p["com"]) - c0
    u = np.array(r["axis"]) / np.linalg.norm(r["axis"])
    k = p["kind"]
    cap = r["deadline"]
    ratio = n["impulse_Ns"] / max(a["impulse_Ns"], 1e-6)
    f = [
        *[int(v == key) for v in ORDER],
        *[int(v == k) for v in ["light", "left", "right", "supplyL", "supplyR"]],
        p["kg"] / m0,
        p["mass"] / m0,
        *d,
        np.linalg.norm(d),
        *u,
        *abs(u),
        cap,
        int(selected == "conventional"),
        a["ramp"],
        n["ramp"],
        a["settled_s"] / cap,
        n["settled_s"] / cap,
        a["reserve"],
        n["reserve"],
        n["reserve"] - a["reserve"],
        n["settled_s"] - a["settled_s"],
        ratio,
        abs(1 - ratio),
        a["impulse_Ns"] / m0,
        n["impulse_Ns"] / m0,
    ]
    return f


def forecast(x, model):
    checked(len(x) == model["width"] and np.isfinite(x).all(), "Bad predictors")
    result = model["mean"]
    for node in model["trees"]:
        while isinstance(node, list):
            node = node[2 if x[node[0]] < node[1] else 3]
        result += model["step"] * node
    return result


def reading(v, deadline):
    passed = v["within"]
    elapsed = v["settled_s"]
    checked(
        all(np.isfinite(v[k]) and v[k] >= 0 for k in ("spin", "angle", "impulse_Ns")),
        "Invalid flight measurement",
    )
    checked(
        (elapsed is not None) == passed
        and (
            not passed
            or (
                0 < elapsed <= 17.5
                and abs(elapsed * 120 - round(elapsed * 120)) < 1e-7
                and max(v["angle"], v["spin"]) <= 0.5
            )
        ),
        "Invalid duration or hold",
    )
    return passed and elapsed <= deadline


def verify(key, row, model):
    b = row["branches"]
    deadline = row["request"]["deadline"]
    checked(set(b) == set(BASES), "Incomplete branches")
    found = {}
    for k, entry in b.items():
        checked([z["ramp"] for z in entry["proposals"]] == [0, 6, 12], "Different rehearsal budget")
        feasible = [z for z in entry["proposals"] if reading(z, deadline)]
        winner = min(feasible, key=lambda z: (z["impulse_Ns"], z["settled_s"]), default=None)
        action = entry["measured"]
        checked(
            winner == entry["selected"] and bool(action) == bool(winner), "Different primary selection"
        )
        if winner:
            found[k] = winner
            checked(
                action["ramp"] == winner["ramp"]
                and action["on_time"] == reading(action, deadline)
                and action["peak_N"] <= 2e-6
                and action["peak_wheel"] <= 1 + 1e-7
                and (k != "conventional" or action["travel_rad"] == 0),
                "Unmatched actuator or execution",
            )
    checked(row["ticks"] == (2160 if found else 0), "Unexpected run length")
    first = min((k for k in BASES[:2] if k in found), key=lambda k: found[k]["impulse_Ns"], default=None)
    if not model:
        checked(row["selection"] == first, "Different practice decision")
        return
    p = row["review"]
    checked(
        row["model"] == model["id"] and row["audit"] and p["baseline"] == first,
        "Unidentified learned controller",
    )
    intact = row["estimate"]["choice"]["kind"] == "intact"
    why = (
        "unavailable"
        if "nominal" not in found
        else "unchanged"
        if intact
        else "only"
        if not first
        else "comparable"
    )
    checked(
        p["why"] == why and bool(p["check"]) == (why in ("comparable", "only")),
        "Inconsistent audit budget",
    )
    if why == "comparable":
        x = feature(key, row)
        score = forecast(x, model)
        checked(
            abs(score - p["predicted"]) < 1e-10 and abs(x[32] - p["ratio"]) < 1e-8,
            "Different learned score",
        )
        ask = score >= model["cutoff"]
    else:
        ask = why == "only"
    checked(ask == p["ask"], "Inconsistent request for rehearsal")
    if p["check"]:
        checked(p["check"]["ramp"] == found["nominal"]["ramp"], "Wrong reserve motion")
        reading(p["check"], deadline)
    checked(strategy(row, ask) == row["selection"], "Unverified change of controller")


def strategy(row, ask):
    p = row["review"]
    base = p["baseline"]
    if ask:
        check = p["check"]
        compare = row["branches"][base]["selected"]["impulse_Ns"] if base else np.inf
        if reading(check, row["request"]["deadline"]) and check["impulse_Ns"] < 0.995 * compare:
            return "nominal"
    return base


def decisions(rows):
    optional = [r for r in rows if r["review"]["why"] == "comparable"]
    n = sum(r["review"]["ask"] for r in optional)
    # Match numbers of voluntary rechecks per deadline using the forecast-only ranking.
    picks = {r["survey"] for r in sorted(optional, key=lambda x: x["review"]["ratio"])[:n]}
    for r in rows:
        p = r["review"]
        only = p["why"] == "only"
        extra = p["why"] == "comparable"
        requests = [
            False,
            only or extra,
            only or extra and p["ratio"] < 1,
            only or r["survey"] in picks,
            p["ask"],
        ]
        r["policy"] = {
            k: dict(probe=ask, which=strategy(r, ask))
            for k, ask in zip(STRATEGIES, requests, strict=True)
        }


def measure(row, k):
    if k in STRATEGIES:
        k = row["policy"][k]["which"]
    return row["branches"][k]["measured"] if k else None


def aggregate(rows, training):
    keys = BASES if training else BASES + STRATEGIES
    result = dict(n=len(rows), methods={}, paired={})
    for key in keys:
        ok = [m for r in rows if (m := measure(r, key))]
        s = [m["settled_s"] for m in ok if m["on_time"]]
        counts = dict(
            attempts=len(ok),
            on_time=len(s),
            deferred=len(rows) - len(ok),
            late=sum(m["within"] for m in ok) - len(s),
            unsettled=sum(not m["within"] for m in ok),
            median_s=float(np.median(s)) if s else None,
            allocation_failures=sum(m["failed_allocations"] for m in ok),
        )
        if key in STRATEGIES:
            counts.update(
                extra=sum(r["policy"][key]["probe"] for r in rows),
                backup=sum(r["policy"][key]["which"] == "nominal" for r in rows),
            )
        result["methods"][key] = counts
    baselines = [("conventional", "active"), ("nominal", "active")]
    if not training:
        baselines += [
            (k, "learned")
            for k in ["observed", "conventional", "reviewAll", "forecastOnly", "equalCount", "nominal"]
        ]

    def yes(r, k):
        return bool((measure(r, k) or {}).get("on_time"))

    for i, j in baselines:
        pairs = [r for r in rows if yes(r, i) and yes(r, j)]
        a, b = [sum(measure(r, k)["impulse_Ns"] for r in pairs) for k in [i, j]]
        result["paired"][i + "_" + j] = dict(
            common=len(pairs),
            gained=sum(yes(r, j) and not yes(r, i) for r in rows),
            lost=sum(yes(r, i) and not yes(r, j) for r in rows),
            first_Ns=a,
            second_Ns=b,
            saving_pct=100 * (1 - b / a) if a else None,
        )
    return result


def overview(rows, training):
    primary = [r for r in rows if r["request"]["kind"] != "twin"]
    outside = [r for r in rows if r["request"]["kind"] == "twin"]
    samples = [r for r in primary if r["request"]["deadline"] == 18]
    checked(
        len({r["survey"] for r in samples + outside}) == len(samples) + len(outside),
        "Repeated sensor packet",
    )
    results = dict(
        tasks=len(samples),
        requests=len(primary),
        out_of_scope=len(outside),
        outside_deferred=sum(not r["estimate"]["choice"] for r in outside),
        correctly_identified=sum(r["fit"]["fit"] == r["request"]["kind"] for r in samples),
        errors={},
        deadlines={},
    )
    for quantity in ["center_mm", "mass_kg", "parameter_kg"]:
        a = [
            r["fit"][quantity]
            for r in samples
            if r["request"]["kind"] != "intact" and quantity in r["fit"]
        ]
        results["errors"][quantity] = dict(
            count=len(a), median=float(np.median(a)), p95=float(np.percentile(a, 95)), maximum=max(a)
        )
    for d in DEADLINES:
        trials = [r for r in primary if r["request"]["deadline"] == d]
        if not training:
            decisions(trials)
        results["deadlines"][str(d)] = aggregate(trials, training)
    return results


def check_data(paths, model, training, source=None):
    rows = []
    for key in ORDER:
        path = paths / (key + ".json.gz")
        with gzip.open(path) as f:
            packet = json.load(f)
        info = packet["inputs"]
        checked(
            info["version"] == ("ambac.orbit.sample.1" if training else "ambac.orbit.generalization.1"),
            "Incorrect study",
        )
        expected = {"experiments.mjs"} if training else {"challenge.mjs", "review.js"}
        checked(
            set(info["files"]) == expected | {"mechanics.js", "response.js", "survey.js", "valves.js"},
            "Unexpected code",
        )
        for name, sha in info["files"].items():
            checked(file_digest(HERE / name) == sha, "Changed " + name)
        if training:
            checked(file_digest(path) == model["sources"][path.name], "Different training summary")
        else:
            with gzip.open(paths.parent / "train" / path.name) as training_record:
                source_info = json.load(training_record)["inputs"]
            checked(
                info["model"] == model["id"]
                and info["calibration"] == source_info["calibration"]
                and info["seed"] == 20310510
                and info["per_condition"] == 20
                and info["controls"] == list(STRATEGIES),
                "Different model or control group",
            )
        prior = {}
        for row, (name, r) in zip(packet["samples"], design(key, training), strict=True):
            t = row["request"]
            checked(
                row["vehicle"] == key
                and row["name"] == name
                and row["id"] == int(name.split("-")[1])
                and t["seed"] == r["seed"]
                and t["kind"] == r["kind"]
                and t["deadline"] == r["deadline"]
                and abs(t["angle"] - r["angle"]) < 1e-9
                and np.max(abs(np.subtract(t["axis"], r["axis"]))) < 1e-8,
                "Incomplete design",
            )
            checked(
                row["dt_s"] == 1 / 120 and row["probe_ticks"] == 576 and len(row["survey"]) == 64,
                "Different sensor clock",
            )
            if source:
                raw(source, key, row)
            pair = (row["id"], t["kind"])
            signature = (row["survey"], row["estimate"], row["truth"])
            checked(
                prior.setdefault(pair, signature) == signature, "Changed observations under new deadline"
            )
            row["fit"] = probe(key, t, row)
            if row["estimate"]["choice"]:
                verify(key, row, None if training else model)
            rows.append(row)
        print(paths.name, key, len(packet["samples"]), flush=True)
    return rows


def table(rows):
    for r in rows:
        a = r["request"]
        data = dict(
            vehicle=r["vehicle"],
            kind=a["kind"],
            sample=r["id"],
            angle_deg=a["angle"],
            seed=a["seed"],
            limit_s=a["deadline"],
            identified=r["fit"]["fit"],
            mass_error_kg=r["fit"].get("mass_kg"),
            com_error_mm=r["fit"].get("center_mm"),
            reviewed=(r["review"] or {}).get("ask"),
            selected=r["selection"],
        )
        for name in BASES + STRATEGIES:
            field = measure(r, name) if r["branches"] else None
            data[name + "_s"] = field and field["settled_s"]
            data[name + "_Ns"] = field and field["impulse_Ns"]
        yield data | dict(packet=r["survey"], source=r["source"])


def analyze(folder=None):
    model = read(PRIOR)
    for name in ["review.js", "practice.mjs"]:
        checked(model["sources"][name] == file_digest(HERE / name), "Changed learning method")
    result = dict(schema="ambac.orbit.study.1", model=file_digest(PRIOR), sources={})
    seen = set()
    for part in ["train", "test"]:
        training = part == "train"
        paths = (folder or DATA) / part
        rows = check_data(paths, model, training, paths if folder else None)
        if folder:
            (DATA / part).mkdir(parents=True, exist_ok=True)
            for key in ORDER:
                shutil.copyfile(paths / (key + ".json.gz"), DATA / part / (key + ".json.gz"))
        if not training:
            checked(
                not seen.intersection({r["request"]["seed"] for r in rows}),
                "Overlapping practice and evaluation seeds",
            )
        seen.update(r["request"]["seed"] for r in rows)
        result[part] = overview(rows, training)
        result["sources"][part] = {k: file_digest(paths / (k + ".json.gz")) for k in ORDER}
    full = list(table(rows))
    if folder:
        with TABLE.open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=full[0].keys(), lineterminator="\n")
            writer.writeheader()
            writer.writerows(full)
    with TABLE.open(newline="") as f:
        for expected, actual in zip(full, csv.DictReader(f), strict=True):
            checked(
                actual == {k: "" if v is None else str(v) for k, v in expected.items()},
                "Published table changed",
            )
    result.update(script=file_digest(Path(__file__)), csv=file_digest(TABLE))
    if folder:
        pack(SUMMARY, result)
    checked(result == read(SUMMARY), "Published study changed")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--create", type=Path)
    data = analyze(parser.parse_args().create)
    print(
        json.dumps({k: v["methods"]["learned"] for k, v in data["test"]["deadlines"].items()}, indent=2)
    )


if __name__ == "__main__":
    main()
