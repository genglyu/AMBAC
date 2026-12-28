"""Re-run archived sensor packets and fault schedules on recertified geometry.

The paired all-valve experiment keeps just one copy of each drift scenario.
In particular, it never rotates the archived world velocity to favour a
different engine installation. The 'matched' series retains both old modes.
"""

import argparse
import hashlib
import json
from concurrent.futures import ProcessPoolExecutor, as_completed

import numpy as np

from .build import write
from .ms_model import CANT_DEG, FOLDER
from .state_study import FOLDER as SOURCE
from .state_study import Trial, trial, write_rows
from .vector import Limits

OUT = FOLDER / "transfer"
VARIANTS = {
    "legacy": "",
    "ports": "_ms_ports",
    "matched": "_ms",
    "full": "_ms",
    "corrected": "_ms",
    "steered": "_ms_cant",
    "slewing": "_ms_cant",
    "corrected_old": "",
    "corrected_ports": "_ms_ports",
    "corrected_matched": "_ms",
    "drums": "_ms_turn",
    "corrected_arm_box": "_ms_box",
}
PRIMARY = tuple(VARIANTS)


def read(path):
    return json.loads(path.read_text())


def archive():
    return read(SOURCE / "standard.json") + read(SOURCE / "probe.json")


def selected(variant, row):
    if variant in ("steered", "slewing") and row["key"] not in ("rx78", "zaku"):
        return False
    if variant == "corrected_arm_box" and row["key"] != "zeong":
        return False
    if variant == "drums" and row["key"] != "oggo":
        return False
    return variant in ("matched", "corrected_matched") or not row["id"].endswith("_drift_rcs")


def load(row, variant):
    base = SOURCE / row["id"]
    job, faults = read(base / "input.json"), read(base / "disable.json")
    assert job["state"]["vehicle"] == row["key"]
    job["state"]["vehicle"] += VARIANTS[variant]
    job.setdefault("options", {})["allocation"] = (
        "bounded" if variant.startswith("corrected") else "legacy"
    )
    if variant not in ("matched", "corrected_matched"):
        job.setdefault("options", {})["supply"] = "native"
    delay = CANT_DEG[row["key"]] / Limits().main_deg_s if variant == "slewing" else 0.0
    return Trial(row["id"], row["group"], row["case"], job, faults, main_delay_s=delay)


def digest(t):
    return hashlib.sha256(
        json.dumps([t.job, t.events, t.main_delay_s], sort_keys=True).encode()
    ).hexdigest()


def run_one(variant, row, reuse=False):
    root = OUT / variant
    folder = root / row["id"]
    t = load(row, variant)
    sig = digest(t)
    if reuse and (folder / "status.json").is_file():
        prev = read(folder / "status.json")
        if prev.get("input_sha256") == sig:
            return prev
    try:
        status = trial(t, root=root, save_series=row["group"] in ("matched", "drift", "failure"))
    except (ArithmeticError, ValueError, AssertionError) as exc:
        if isinstance(exc, AssertionError) and "Inconsistent allocation" not in str(exc):
            raise
        status = {k: row[k] for k in ("id", "case", "group", "valve")}
        status.update(
            key=t.job["state"]["vehicle"],
            passed=False,
            reason=("LP: " if isinstance(exc, AssertionError) else "input: ") + str(exc),
        )
    status.update(variant=variant, family=row["key"], input_sha256=sig)
    if status["passed"]:
        a = read(folder / "feedback.json")
        b = read(folder / "refined.json")
        status.update(
            reserve_retries=a["reserve_retries"],
            main_release_s=a["main_release_s"],
            sole_kg=a["fuel_by_group"].get("sole", 0.0),
            rcs_kg=a["fuel_by_group"].get("rcs", 0.0),
            half_hold_position_m=b["hold_position_m"],
            half_energy_error_J=b["energy_error_J"],
        )
    write(folder / "status.json", status)
    return status


def summarize(variants):
    raw = archive()
    for variant in variants:
        rows = [read(OUT / variant / r["id"] / "status.json") for r in raw if selected(variant, r)]
        for v in rows:
            assert v["variant"] == variant
            assert digest(load(next(r for r in raw if r["id"] == v["id"]), variant)) == v["input_sha256"]
        write_rows(variant, rows, OUT)
        for key in sorted({s["family"] for s in rows}):
            a = [s for s in rows if s["family"] == key]
            ok = [s for s in a if s["passed"]]
            print(
                variant,
                key,
                len(ok),
                "/",
                len(a),
                "median time/fuel/work",
                np.round(
                    np.median([[s[x] for x in ("cutoff_s", "fuel_kg", "work_kJ")] for s in ok], axis=0),
                    3,
                )
                if ok
                else "-",
            )
            for s in a:
                if not s["passed"]:
                    print(s["id"], s["reason"][:120])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--variants", nargs="+", choices=VARIANTS, default=PRIMARY)
    p.add_argument("--id", nargs="+")
    p.add_argument("--workers", type=int, default=10)
    p.add_argument(
        "--reuse",
        action="store_true",
        help="Reuse saved rows with the same input. Only use on unchanged code and geometry.",
    )
    p.add_argument("--summarize", action="store_true")
    a = p.parse_args()
    tasks = [
        (v, r) for v in a.variants for r in archive() if selected(v, r) and (not a.id or r["id"] in a.id)
    ]
    if not tasks:
        p.error("No matching trials")
    if not a.summarize:
        # Dispatch long trials first, independent of result.
        tasks.sort(key=lambda item: -item[1]["cutoff_s"])
        with ProcessPoolExecutor(max_workers=a.workers) as pool:
            jobs = [pool.submit(run_one, v, r, a.reuse) for v, r in tasks]
            for future in as_completed(jobs):
                future.result()
    if not a.id:
        summarize(a.variants)


if __name__ == "__main__":
    main()
