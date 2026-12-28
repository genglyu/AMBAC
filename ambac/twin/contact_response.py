"""Paired experiment: end separation feedback after 0.48 s or retain the pair.

Both branches simulate exactly the same measurement, hardware and valve fault.
They differ only after the first observed physical contact. The reference
branch is the saved state_study run with separation remembered until cutoff.
"""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor

from .build import write
from .feedback_flight import rollout
from .mobility import table
from .state_study import FOLDER, TIMEOUT


def read(path):
    return json.loads(path.read_text())


def measures(a, b):
    c, f = a["contact"], b["contact"]
    return dict(
        passed=True,
        reason="",
        episodes=c["count"],
        half_episodes=f["count"],
        normal_Ns=c["normal_Ns"],
        half_normal_Ns=f["normal_Ns"],
        first_s=c["episodes"][0]["start_s"] if c["episodes"] else None,
        cutoff_s=a["cutoff_s"],
        fuel_kg=a["fuel_kg"],
        work_kJ=a["work_kJ"],
        target_error_deg=a["target_error_deg"],
        half_error_deg=b["target_error_deg"],
    )


def evaluate(case):
    folder = FOLDER / case["id"]
    row = {k: case[k] for k in ("id", "key", "group", "case", "valve")}
    if not case["passed"]:
        row.update(passed=False, reason=case["reason"])
        return row
    a, b = read(folder / "feedback.json"), read(folder / "refined.json")
    if a["request"]["options"]["contact_response"] != "separate":
        raise ValueError("Regenerate state_study with the separation controller")
    ref = measures(a, b)
    job = read(folder / "input.json")
    job["options"]["contact_response"] = "brief"
    off = read(folder / "disable.json")
    try:
        old = rollout(job, disable=off, timeout=TIMEOUT)
        fine = rollout(job, disable=off, timeout=TIMEOUT, resolution=2, cut_at=old.report["cutoff_s"])
        control = measures(old.report, fine.report)
        if control["first_s"] != ref["first_s"]:
            raise AssertionError("Divergence before first physical contact")
        if not ref["episodes"] and not ref["half_episodes"] and control != ref:
            raise AssertionError("Changed motion without contact")
        row.update(
            passed=True,
            reason="",
            **{"separate_" + k: v for k, v in ref.items() if k not in ("passed", "reason")},
            **{"brief_" + k: v for k, v in control.items() if k not in ("passed", "reason")},
        )
    except (ArithmeticError, ValueError) as exc:
        row.update(passed=False, reason=str(exc)[:240])
    print(case["id"], row["passed"], row["reason"], flush=True)
    return row


def run(workers=10):
    cases = read(FOLDER / "standard.json") + read(FOLDER / "probe.json")
    # The slower runs include many steps close to a physical contact.
    jobs = sorted(cases, key=lambda c: -c.get("episodes", 0))
    with ProcessPoolExecutor(workers) as pool:
        by_name = {v["id"]: v for v in pool.map(evaluate, jobs)}
    rows = [by_name[c["id"]] for c in cases]
    write(FOLDER / "response.json", rows)
    table(FOLDER / "response.csv", rows, keys=list(dict.fromkeys(k for row in rows for k in row)))


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--workers", type=int, default=10)
    run(**vars(cli.parse_args()))
