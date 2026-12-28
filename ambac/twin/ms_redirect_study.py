"""Two-clock post-release changes of the carrier velocity and angular rate."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path

import numpy as np

from .ms_redirect import Change
from .ms_turn import OUT, one, suite, summarize
from .state_study import write_rows

VELOCITIES = (
    (-0.48, -0.94, 0.51),
    (-0.2, 0.92, 0.62),
    (-0.57, -0.65, 0.1),
    (0.5, -0.35, 0.82),
    (-0.75, 0.54, 0.6),
    (-0.32, 1.3, 0.4),
)
RATES = ((-0.16, -0.35, 0.56), (0.20, -0.45, 0.68), (0.24, -0.40, 0.70))


def orders(retune=False):
    root = suite()["turn"]

    def entry(c):
        data = c.record()
        if retune:
            data["turn_spread"] = 28.0
        else:
            data.pop("turn_spread")
        return dict(root, change=data)

    result = {
        **{
            f"v{i + 1}_w{j + 1}": entry(Change(second_v=v, final_rate=w))
            for i, v in enumerate(VELOCITIES)
            for j, w in enumerate(RATES)
        },
        "stale": entry(Change(update_hands=False)),
        "defer": entry(replace(Change(), request_s=39.0, activate_s=39.56)),
    }

    return {key: job for key, job in result.items() if not retune or key.startswith("v")}


def gather(root, retune=False):
    rows = []
    with np.load(OUT / "turn/flight.npz") as trial:
        for key, job in orders(retune).items():
            f = root / key
            if not (f / "refined.json").exists():
                continue
            if json.loads((f / "input.json").read_text()) != json.loads(json.dumps(job)):
                raise ValueError("Mismatched request " + key)
            a, b = [json.loads((f / (label + ".json")).read_text()) for label in ("result", "refined")]
            c = a["change"]
            request = c["order"]
            t = request["activate_s"]
            with np.load(f / "flight.npz") as z:
                end = len(trial["t"]) if c["status"] == "deferred" else round(t / 0.01) + 1
                state = (
                    "qpos",
                    "qvel",
                    "pod_l",
                    "pod_r",
                    "vel_l",
                    "vel_r",
                    "line_l",
                    "line_r",
                    "speed_l",
                    "speed_r",
                )
                mismatch = max(float(np.max(abs(trial[name][:end] - z[name][:end]))) for name in state)
                if mismatch > 1.0e-10:
                    raise ValueError("Unexpected pre-activation change")
            rows.append(
                dict(
                    **summarize(key, a, b),
                    change_status=c["status"],
                    requested_s=request["request_s"],
                    effective_s=c.get("effective_s"),
                    applied_on_both=a["change_applied"] and b["change_applied"],
                    achieved=a["new_order_pass"] and b["new_order_pass"],
                    plan_ms=c.get("plan_ms"),
                    fine_plan_ms=b["change"].get("plan_ms"),
                    earlier_error=mismatch,
                )
            )
    write_rows("summary", rows, root)
    print("Changes accepted", sum(r["achieved"] is True for r in rows), flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--archive", type=Path)
    p.add_argument("--output", type=Path)
    p.add_argument("--workers", type=int, default=8)
    p.add_argument("--summarise", action="store_true")
    p.add_argument("--retune", action="store_true")
    a = p.parse_args()
    retune = a.retune
    if not (a.archive or a.output or a.summarise):
        p.error("Supply --archive for mesh verification or use --output for a numerical trial")
    dest = a.output or OUT / ("retune" if retune else "redirect")
    if not a.summarise:
        seq = [
            (k, j, a.archive, dest, k in ("v1_w1", "v3_w1", "defer")) for k, j in orders(retune).items()
        ]
        with ProcessPoolExecutor(a.workers) as pool:
            list(pool.map(one, seq))
    gather(dest, retune)


if __name__ == "__main__":
    main()
