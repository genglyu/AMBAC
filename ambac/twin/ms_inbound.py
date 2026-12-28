"""Change heading with the winches already hauling in, at five switch times."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path

import numpy as np

from .ms_redirect import Change
from .ms_turn import OUT, one, suite, summarize
from .state_study import write_rows

ACTIVATE = (22.40, 24.80, 26.80, 28.80, 30.80)
ORDERS = {
    "small": Change(
        second_v=(0.20, -1.25, 0.22), final_rate=(0.20, -0.35, 0.60), trim_deg=(-0.35, 0.50, -0.75)
    ),
    "medium": Change(
        second_v=(-0.48, -0.94, 0.51), final_rate=(0.20, -0.45, 0.68), trim_deg=(-1, 1, -2)
    ),
    "large": Change(second_v=(-0.57, -0.65, 0.10), final_rate=(-0.16, -0.35, 0.56)),
}


MODES = ("inbound", "extended", "bridge", "reserve")


def reserve(order, heading_s=32.0, cutoff_s=36.60):
    """Give the carrier at least 6 s and both hands at least 15.6 s.

    This study uses the first scheduled valve cutoff as the limiting one.
    Both defaults refer to the common sortie, not a universal constraint.
    """
    return replace(
        order,
        finish_s=round(max(heading_s, order.activate_s + 6.0), 8),
        delay_s=round(max(0.0, order.activate_s + 15.6 - cutoff_s), 8),
        settle_s=2.8,
    )


def orders(mode="inbound"):
    if mode not in MODES:
        raise ValueError("Unknown inbound strategy")
    base = suite()["turn"]
    result = {}
    for label, operation in ORDERS.items():
        for begin in ACTIVATE:
            order = replace(
                operation,
                request_s=round(begin - 0.56, 2),
                activate_s=begin,
                turn_spread=28.0,
                finish_s=36.0 if mode == "extended" else None,
                settle_s=2.8 if mode == "bridge" else None,
            )
            if mode == "reserve":
                order = reserve(order)
            k = f"{label}_{round(begin * 10)}"
            result[k] = dict(base, change=order.record())
            if begin == 26.80 and mode in ("inbound", "extended"):
                result[k + "_stale"] = dict(base, change=replace(order, update_hands=False).record())
    return result


def gather(root, mode="inbound"):
    rows = []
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
        "axes_l",
        "axes_r",
        "gimbal",
    )
    with np.load(OUT / "turn/flight.npz") as f:
        old = {k: f[k] for k in (*state, "t", "velocity", "range_l", "range_r")}
    for key, job in orders(mode).items():
        folder = root / key
        req, a, b = [
            json.loads((folder / (k + ".json")).read_text()) for k in ("input", "result", "refined")
        ]
        if req != json.loads(json.dumps(job)):
            raise ValueError("Unexpected input")
        c = a["change"]
        t = c["effective_s"]
        i = round(t / 0.01)
        with np.load(folder / "flight.npz") as z:
            mismatch = max(float(np.max(abs(z[name][: i + 1] - old[name][: i + 1]))) for name in state)
            if mismatch > 1.0e-9:
                raise ValueError(f"Altered pre-command history for {key}")
            # Compare against the forecast the carrier would otherwise have followed.
            j = round(a["tracking"]["keys_s"][-1] / 0.01)
            v = float(np.linalg.norm(z["velocity"][j] - old["velocity"][j])) if j < len(z["t"]) else None
            rates = [float(z["speed_" + side][i]) for side in "lr"]
            # Distinguish a new payout from still paying out before the switch.
            rewind = []
            for side in "lr":
                lengths = z["line_" + side][i:]
                rewind.append(float(np.max(lengths - np.minimum.accumulate(lengths))))
        rows.append(
            dict(
                **summarize(key, a, b),
                effective_s=t,
                goal_s=a["tracking"]["keys_s"][-1],
                requested_s=c["order"]["request_s"],
                earlier_error=mismatch,
                updated=c["order"]["update_hands"],
                achieved=a["new_order_pass"] and b["new_order_pass"],
                left_added_m=rewind[0],
                right_added_m=rewind[1],
                delay_s=c["order"].get("delay_s", 0.0),
                left_reel_m_s=rates[0],
                right_reel_m_s=rates[1],
                left_chord_m=float(old["range_l"][i]),
                right_chord_m=float(old["range_r"][i]),
                delta_v_m_s=v,
                left_cutoff_delta_m=c["delta_cutoff_m"][0],
                right_cutoff_delta_m=c["delta_cutoff_m"][1],
                plan_ms=c["plan_ms"],
                half_plan_ms=b["change"]["plan_ms"],
                line_issues=" ".join(a["cables"]["issues"]),
            )
        )
    write_rows("summary", rows, root)
    print(sum(r["achieved"] is True for r in rows), "/", len(rows))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--archive", type=Path)
    p.add_argument("--workers", type=int, default=8)
    p.add_argument("--output", type=Path)
    mode = p.add_mutually_exclusive_group()
    for flag, name, helptext in (
        ("extend", "extended", "Give only the carrier until t = 36 s"),
        ("bridge", "bridge", "Use inertial hand guidance until 2.8 s before valve closure"),
        ("reserve", "reserve", "Reschedule both hands and the turn as well as changing guidance"),
    ):
        mode.add_argument("--" + flag, action="store_const", const=name, dest="mode", help=helptext)
    p.set_defaults(mode="inbound")
    p.add_argument("--summarise", action="store_true")
    a = p.parse_args()
    root = a.output or OUT / a.mode
    if not a.summarise:
        if not a.archive:
            p.error("Provide the local --archive to screen the three moving bodies")
        runs = [
            (k, j, a.archive, root, k.endswith("_268") or (a.mode == "reserve" and k.endswith("_308")))
            for k, j in orders(a.mode).items()
        ]
        with ProcessPoolExecutor(a.workers) as pool:
            list(pool.map(one, runs))
    gather(root, a.mode)


if __name__ == "__main__":
    main()
