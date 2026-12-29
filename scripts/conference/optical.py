"""Paired optical/accelerometer trials with independently checked commands.

A book supplies geometry. The controller cannot read the private scene. Every
mode uses an independent plant, survey, estimate, forecast, and command lease.
"""

import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from functools import lru_cache
from pathlib import Path
from time import perf_counter

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from ambac.twin.authority import DIRECTIONS
from ambac.twin.build import write
from ambac.twin.control.adaptive.execution import adapt
from ambac.twin.control.adaptive.path import PathBook
from ambac.twin.control.gate import ControlError, digest, file_digest, record_rejection, replay
from ambac.twin.design_data import ORDER
from ambac.twin.ms_trim import FLIGHT
from scripts.conference.media import OUT, ROOT, read
from scripts.study.adaptive_reconstruction import audit

SEED = 20271123
SUITES = ("trim", "panel", "novel", "directions", "cargo", "solo", "blind", "fresh")
STROKES = OUT / "data/strokes.json"
FRESH = {"solo": 20271230, "blind": 20271231, "fresh": 20280110}
BOOK = OUT / "data/shapes.json"
NOISE = ROOT / "examples/weftlark/sensors.json"
SOURCES = (
    "execution",
    "adviser",
    "path",
    "deform",
    "preview",
    "rehearse",
    "policy",
    "body",
    "sensors",
    "identify",
    "reconstruction",
    "audit",
)


@lru_cache(maxsize=8)
def guide(mode):
    if mode == "local":
        return None
    if mode not in (
        "frozen",
        "repair",
        "unguarded",
        "sparse",
        "practice",
        "anticipate",
        "angle",
        "predict",
    ):
        raise ValueError("Unknown comparison")
    return replace(
        PathBook.read(
            BOOK,
            deform=mode != "frozen",
            strokes=STROKES if mode in ("practice", "anticipate", "angle") else None,
            anticipate=mode in ("anticipate", "angle", "predict"),
            keep_inertia=mode == "angle",
        ),
        protect=mode != "unguarded",
        dense=mode not in ("sparse", "unguarded"),
        travel=mode not in ("sparse", "unguarded"),
    )


def scenarios(suite):
    """Systematic target perturbations are held out from shape optimization."""
    rng = np.random.default_rng(FRESH.get(suite, SEED))
    turn = DIRECTIONS[8]
    for k in ORDER:
        vehicle = k + FLIGHT[k][0]
        if suite == "fresh":
            if k not in ("oggo", "zeong", "ball"):
                continue
            for side in ("left_arm", "right_arm", "loaded"):
                for _ in range(16 if side == "loaded" else 32):
                    u = rng.normal(size=3)
                    if side == "loaded":
                        scene = dict(
                            limbs={"left_arm": "missing"},
                            attachment=dict(kind="rigid", mass_kg=float(rng.uniform(200, 2800))),
                        )
                    else:
                        scene = dict(
                            limbs={side: "missing"},
                            loss=dict(body="hull", fraction=float(rng.uniform(0.04, 0.19))),
                        )
                    yield k, vehicle, int(rng.integers(2**30)), u / np.linalg.norm(u), side, scene
        elif suite == "solo":
            if k not in ("oggo", "zeong", "ball"):
                continue
            for side in ("left_arm", "right_arm"):
                for u in DIRECTIONS:
                    v = rng.normal(size=3)
                    v -= u * (v @ u)
                    angle = np.deg2rad(rng.uniform(0.5, 2.5))
                    axis = u * np.cos(angle) + v / np.linalg.norm(v) * np.sin(angle)
                    fraction = float(rng.uniform(0.04, 0.19))
                    scene = dict(limbs={side: "missing"}, loss=dict(body="hull", fraction=fraction))
                    yield k, vehicle, int(rng.integers(2**30)), axis, side, scene
        elif suite == "blind":
            for category in ("hull", "fore_l", "fore_r", "left_arm", "right_arm", "payload"):
                for _ in range(4):
                    u = rng.normal(size=3)
                    if category == "payload":
                        scene = dict(
                            attachment=dict(kind="rigid", mass_kg=float(rng.uniform(200, 2800)))
                        )
                    else:
                        missing = category.endswith("arm")
                        scene = dict(
                            loss=dict(
                                body="hull" if missing else category,
                                fraction=float(rng.uniform(0.04, 0.19)),
                            )
                        )
                        if missing:
                            scene["limbs"] = {category: "missing"}
                    yield k, vehicle, int(rng.integers(2**30)), u / np.linalg.norm(u), category, scene
        elif suite == "trim":
            if k == "ball":
                for seed in [100, *range(410001, 410065)]:
                    yield k, vehicle, seed, turn, "fore_l", dict(loss=dict(body="fore_l", fraction=0.10))
        elif suite == "panel":
            for piece in ("intact", "hull", "fore_l", "fore_r", "missing"):
                scene = {}
                if piece == "missing":
                    scene["limbs"] = dict(left_arm="missing")
                if piece != "intact":
                    scene["loss"] = dict(body="hull" if piece == "missing" else piece, fraction=0.10)
                yield k, vehicle, 100, turn, piece, scene
        elif suite == "cargo":
            for i in range(8):
                mass = float(rng.uniform(200, 2800))
                scene = dict(attachment=dict(kind="rigid", mass_kg=mass))
                if i % 2:
                    scene["limbs"] = dict(left_arm="missing")
                yield k, vehicle, int(rng.integers(2**30)), turn, "loaded" if i % 2 else "carried", scene
        else:
            for piece in ("hull", "fore_l", "fore_r", "missing"):
                axes = rng.choice(np.delete(np.arange(26), 8), 4, replace=False)
                for index in axes:
                    u = DIRECTIONS[index]
                    v = rng.normal(size=3)
                    v -= u * (u @ v)
                    delta = np.deg2rad(rng.uniform(0.5, 2.5))
                    new = u * np.cos(delta) + (v / np.linalg.norm(v)) * np.sin(delta)
                    fraction = float(rng.uniform(0.04, 0.19))
                    scene = dict(
                        loss=dict(body="hull" if piece == "missing" else piece, fraction=fraction)
                    )
                    if piece == "missing":
                        scene["limbs"] = dict(left_arm="missing")
                    direction = turn if suite == "novel" else new
                    yield k, vehicle, int(rng.integers(2**30)), direction, piece, scene


def tasks(suite):
    noise = read(NOISE)
    modes = {
        "trim": ("unguarded", "sparse", "repair", "predict"),
        "solo": ("repair", "practice", "angle", "anticipate"),
        "cargo": ("local", "frozen", "sparse", "repair", "practice", "predict", "anticipate"),
        "blind": ("local", "frozen", "repair", "practice", "angle", "anticipate"),
        "fresh": ("practice", "angle", "anticipate"),
    }.get(suite, ("local", "frozen", "sparse", "repair", "practice", "anticipate"))
    for i, (k, vehicle, seed, direction, family, scene) in enumerate(scenarios(suite)):
        job = dict(state=dict(vehicle=vehicle), goal=dict(relative_rotvec_deg=(30 * direction).tolist()))
        for step in (5000, 2500):
            for mode in modes:
                yield dict(
                    suite=suite,
                    case=i,
                    vehicle=k,
                    group=family,
                    request=job,
                    scene=scene,
                    mode=mode,
                    step_us=step,
                    seed=seed,
                    noise=noise,
                )


def describe(error):
    return [
        dict(candidate=r["candidate"], reason=r.get("reason", r.get("failed")))
        for r in getattr(error, "trials", [])
    ]


def complete(trial):
    report = trial.report
    plan = trial.plan
    proof = report["weftlark"]
    turn = report.get("adviser") or {}
    correction = turn.get("corrections") or []
    metrics = proof["assessment"]["metrics"]
    shape = report["selected"].startswith("shape.")
    end = {}
    if shape:
        times = trial.series["t"]
        prediction = next(x for x in plan["predictions"] if x["candidate"] == report["selected"])
        start = prediction["handoff"]["time_s"]
        ticks = int(report["selected"].split(".")[1])
        index = int(np.argmin(abs(times - (start + 0.04 * ticks))))
        if abs(times[index] - (start + 0.04 * ticks)) > 1.0e-8:
            raise ValueError("Unexpected trim boundary")
        pose = Rotation.from_quat(trial.series["qpos"][index, 3:7], scalar_first=True)
        target = Rotation.from_quat(plan["snapshot"]["target_wxyz"], scalar_first=True)
        end = dict(
            slower=ticks != turn["ticks"] or report["selected"] != turn["candidate"],
            forecast_gap_m=prediction["metrics"]["box_gap_capped_m"],
            interleaved_m=prediction["metrics"].get("interleaved_gap_capped_m"),
            trim_s=float(times[index]),
            at_trim_deg=float(np.rad2deg((target.inv() * pose).magnitude())),
        )
    a = report["estimate"]
    return dict(
        survey=digest(trial.observations),
        previews=[
            r["preview"] | dict(wall_ms=r["preview_ms"]) for r in trial.feedback if "preview" in r
        ],
        part=a["part"],
        missing=a["missing"],
        inferred_loss=a["loss_fraction"],
        payload_kg=a["payload_kg"],
        selection=report["selected"],
        used_shape=shape,
        periodic=turn.get("periodic"),
        method_sha256=digest(plan["method"]),
        direction=turn.get("direction"),
        suggestion=digest(turn),
        advice=report["suggested"],
        measurements=metrics,
        failed=proof["assessment"]["failed"],
        prediction_count=report["forecasts"],
        proposal_ms=report["proposal_ms"],
        decision_ms=report["total_decision_ms"],
        fit_ms=a["fit_ms"],
        frame_to_advice_ms=report["frame_to_advice_ms"],
        forecast_ms=report["forecast_ms"],
        adjustment_steps=max(0, len(correction) - 1),
        **end,
        within_18s=proof["outcome"] == "success" and metrics["cutoff_s"] <= 18 + 1.0e-8,
    )


def evaluate(task):
    dest, peers, inputs, row = task
    tag = "{case:03d}-{step_us}-{mode}".format(**row)
    folder = dest / tag
    result = folder / "readings.json"
    if result.exists():
        saved = read(result)
        if any(saved.get(k) != v for k, v in (row | dict(inputs=inputs)).items()):
            raise ValueError("Stale case or incompatible input version")
        return saved
    adviser = guide(row["mode"])
    start = perf_counter()
    try:
        trial = adapt(
            row["request"],
            row["scene"],
            seed=row["seed"],
            noise=row["noise"],
            adviser=adviser,
            step=row["step_us"] * 1.0e-6,
        )
    except ControlError as exc:
        if not hasattr(exc, "execution"):
            raise
        path = record_rejection(folder, exc, row["request"])
        proof = exc.execution.summary
        if proof["outcome"] != "unknown":
            raise ValueError("Acceptance without complete execution") from exc
        data = dict(reason=str(exc), rejections=describe(exc), within_18s=False)
    else:
        trial.save(folder)
        path = folder
        proof = trial.report["weftlark"]
        data = complete(trial)
    elapsed = perf_counter() - start
    if proof["physical_outcome"] != "unknown" or proof["writes"] != proof["acknowledgements"]:
        raise ValueError("Unexpected execution receipt")
    for peer in peers:
        if replay(path, peer) != proof:
            raise ValueError("Disagreement on replay")
    run = proof["run"]
    log = file_digest(path / "weftlark.jsonl.gz")
    status = dict(method=row["mode"], run=run, outcome=proof["outcome"], evidence=log)
    rebuilt = audit((folder, status), memory=None, adviser=adviser)
    if rebuilt["reconstructed"] != (proof["outcome"] != "unknown"):
        raise ValueError("Unverified proposal")
    item = dict(
        **row,
        **data,
        inputs=inputs,
        events=proof["events"],
        writes=proof["writes"],
        outcome=proof["outcome"],
        run=run,
        wall_s=elapsed,
        log=log,
        rebuilt=rebuilt.get("derived_sha256"),
        channels=rebuilt.get("raw_sha256"),
    )
    write(result, item)
    print(
        tag,
        row["vehicle"],
        row["group"],
        item["outcome"],
        data.get("reason", data.get("failed")),
        flush=True,
    )
    return item


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("destination", type=Path)
    p.add_argument("--suite", choices=SUITES, required=True)
    p.add_argument("--workers", type=int, default=1)
    p.add_argument("--peer", type=Path, action="append", default=[])
    p.add_argument("--limit", type=int)
    args = p.parse_args()
    root = args.destination / args.suite
    root.mkdir(parents=True, exist_ok=True)
    sources = [ROOT / "ambac/twin/control/adaptive" / (s + ".py") for s in SOURCES]
    context = dict(
        suite=args.suite,
        engine=mj.__version__,
        numpy=np.__version__,
        method=file_digest(Path(__file__)),
        library=file_digest(BOOK),
        seed=FRESH.get(args.suite, SEED),
        strokes=file_digest(STROKES) if args.suite != "trim" else None,
        inputs={s.stem: file_digest(s) for s in sources},
        sensors=file_digest(NOISE),
        peers=[file_digest(peer) for peer in args.peer],
    )
    samples = list(tasks(args.suite))[: args.limit]
    with ProcessPoolExecutor(args.workers) as pool:
        rows = list(pool.map(evaluate, [(root, args.peer, digest(context), q) for q in samples]))
    for mode in sorted({r["mode"] for r in rows}):
        print(mode, dict(Counter(r["outcome"] for r in rows if r["mode"] == mode)))
    write(root / ("sample.json" if args.limit else "study.json"), dict(**context, results=rows))


if __name__ == "__main__":
    main()
