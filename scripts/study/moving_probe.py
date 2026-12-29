"""Compare observation and speed modulation with frozen AMBAC proposers.

No measurements from the hidden setup are supplied to the decision process.
One scenario is a block; different controllers, sensor seeds on the same
object and integration steps on that object are not independent samples.
"""

import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from pathlib import Path

import numpy as np

from ambac.twin.build import write
from ambac.twin.control.adaptive.adviser import Adviser
from ambac.twin.control.gate import digest, file_digest
from scripts.study.adaptive_control import example, measure
from scripts.study.adaptive_fit import disjoint, read
from scripts.study.adaptive_observations import NOISE
from scripts.study.adaptive_reconstruction import audit
from scripts.study.adaptive_teacher import tasks

MODES = {
    "standard": ("standard", False),
    "observe": ("observe", False),
    "vary": ("vary", False),
    "generate": ("vary", True),
    "original": ("standard", True),
    "passive": ("observe", True),
}


def examples(population, count, seed):
    rng = np.random.default_rng(seed)
    if population == "exception":
        case = list(tasks(20271012, 200))[134]
        yield case | dict(motion="radial")
        rng.integers(1, 2**31, size=64)
        for s in rng.integers(1, 2**31, size=count):
            yield case | dict(motion="radial", seed=int(s))
        return
    for i in range(count):
        for family in ("push", "cable"):
            item = example(rng, family, i, False)
            obj = item["scene"]["attachment"]
            goal = item["job"]["goal"]
            goal["force_N"] = float(rng.uniform(1100.0, 2400.0))
            heading = rng.normal(size=3)
            goal["relative_rotvec_deg"] = (
                heading * rng.uniform(0.8, 7.5) / np.linalg.norm(heading)
            ).tolist()
            if rng.random() < 2 / 3:
                obj["damping_Ns_m"] = float(rng.uniform(350, 1850))
            factor = 1
            if population == "radial":
                motion = "radial"
                obj["speed_m_s"] = (1 if family == "cable" else -1) * float(rng.uniform(0.28, 0.55))
            elif population == "weak":
                motion = "radial"
                obj.pop("speed_m_s")
                obj["damping_Ns_m"] = float(rng.uniform(300, 600))
            else:
                obj.pop("speed_m_s")
                motion = "rest" if i // 2 % 2 == 0 else "transverse"
                velocity = np.zeros(3)
                if motion == "transverse":
                    cross = np.cross(obj["direction"], [0.0, 0.0, 1.0])
                    velocity = (
                        cross * rng.choice([-1, 1]) * rng.uniform(0.25, 0.65) / np.linalg.norm(cross)
                    )
                obj["velocity_m_s"] = velocity.tolist()
                factor = 1 if i // 4 % 2 == 0 else 10
            group = digest(dict(job=item["job"], scene=item["scene"]))
            yield item | dict(
                motion=motion,
                group=group,
                factor=factor,
                missing="limbs" in item["scene"],
                noise={k: factor * v for k, v in NOISE.items()},
            )


def run(entry, *, root, peers, step, model):
    index, case, order = entry
    out = {}
    for name in order:
        profile, learned = MODES[name]
        adviser = model if learned else None
        folder = root / f"case-{index:04d}" / name
        trial, row = measure(
            case, name, folder, peers, step=step, adviser=adviser, probe_profile=profile
        )
        row.update(probe_profile=profile, with_memory=False, index=index)
        row["rebuild"] = audit((folder, row), memory=None, adviser=adviser)
        row.update({k: case[k] for k in ("motion", "factor", "missing")})
        if trial is not None:
            z = trial.series
            samples = trial.observations["pulses"]
            pulses = np.array([p["change_Nm"] for p in samples]).cumsum(axis=0)
            if np.max(abs(pulses.sum(axis=0))) > 1e-7:
                raise ValueError("Unbalanced excitation")
            end = round(0.04 * len(pulses) / step)
            tau = z["tau"][:end]
            delta = np.diff(z["qpos"][: end + 1, 7 : 7 + tau.shape[1]], axis=0)
            actual = case["scene"]["attachment"]
            r = trial.report
            row.update(
                observation_sha256=trial.plan["snapshot"]["observations"],
                probe_J=float(np.maximum(tau * delta, 0).sum()),
                probe_ticks=len(pulses),
                force_fraction=row["metrics"]["force_error_N"] / case["job"]["goal"]["force_N"],
                initial_k=r["estimate"]["stiffness_N_m"],
                initial_d=r["estimate"]["damping_Ns_m"],
                final_k=r["final_estimate"]["stiffness_N_m"],
                final_d=r["final_estimate"]["damping_Ns_m"],
                true_k=actual["stiffness_N_m"],
                true_d=actual.get("damping_Ns_m", 0.0),
                excitation=r["excitation"],
            )
        out[name] = row
    for profile in set(v[0] for v in MODES.values()):
        fingerprints = {
            r["observation_sha256"]
            for r in out.values()
            if r["probe_profile"] == profile and "metrics" in r
        }
        if len(fingerprints) > 1:
            raise ValueError("Unequal probe records for paired model evaluations")
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    p.add_argument("--model", type=Path, default=Path("models/ambac-adviser/generate.npz"))
    p.add_argument("--seed", type=int, required=True)
    p.add_argument("--count", type=int, required=True)
    p.add_argument("--population", choices=("exception", "radial", "other", "weak"), required=True)
    p.add_argument("--methods", nargs="+", choices=list(MODES), default=list(MODES)[:4])
    p.add_argument("--workers", type=int, default=1)
    p.add_argument("--step-us", type=int, choices=(5000, 2500), default=5000)
    p.add_argument("--peer", action="append", type=Path, default=[])
    p.add_argument("--exclude", action="append", type=Path, default=[])
    a = p.parse_args()
    if len(set(a.methods)) != len(a.methods) or min(a.count, a.workers) < 1:
        p.error("Use unique methods and positive counts")
    conditions = list(examples(a.population, a.count, a.seed))
    if a.population != "exception" and len({c["group"] for c in conditions}) != len(conditions):
        raise ValueError("Repeated task")
    for f in a.exclude:
        disjoint(conditions, read(f / "plan.json")["conditions"])
    model = Adviser.read(a.model)
    rng = np.random.default_rng(a.seed + 1)
    entries = [(i, c, rng.permutation(a.methods).tolist()) for i, c in enumerate(conditions)]
    a.output.mkdir(parents=True)
    write(
        a.output / "plan.json",
        dict(
            population=a.population,
            seed=a.seed,
            step_us=a.step_us,
            method=file_digest(Path(__file__)),
            conditions=conditions,
            methods=a.methods,
            orders=[r[2] for r in entries],
            model=model.record(),
        ),
    )
    with ProcessPoolExecutor(a.workers) as pool:
        results = []
        experiment = partial(run, root=a.output, peers=a.peer, step=a.step_us * 1e-6, model=model)
        for i, item in enumerate(pool.map(experiment, entries)):
            results.append(item)
            if i % 20 == 0:
                print(i + 1, len(entries), flush=True)
    if len({r["run"] for rows in results for r in rows.values()}) != len(entries) * len(a.methods):
        raise ValueError("Repeated simulation execution")
    report = {n: dict(Counter(b[n]["outcome"] for b in results)) for n in a.methods}
    write(a.output / "runs.json", results)
    write(a.output / "result.json", report)
    print(report)


if __name__ == "__main__":
    main()
