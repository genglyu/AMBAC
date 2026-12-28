"""Late retargeting by superposing a smooth correction on the pending command.

Unlike uniform deformation of a stretched tail, here the original command
always ends at its scheduled time. The correction starts at handover and
can continue after the original joint endpoint. The total curve stays C².
"""

import argparse
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from .constrained import Separation
from .continuation import shape_spline
from .course import read
from .experiment import save_csv
from .origin_study import write_json
from .retarget import OUT, Window, archive, clearance_bound, target_vector, window_at
from .spatial import basis


class Overlay(Window):
    def __init__(self, window, extra):
        self.__dict__.update(window.__dict__)
        if not 0.0 <= extra <= 12.0:
            raise ValueError("Overlay time out of range")
        self.extra = extra
        self.bounds = self.box()
        nominal, delta = self.matrix(120)
        self.sweep = Separation(self.m, basis=delta[0], offset=nominal[0], margin=0.045, terminal=0.108)

    def matrix(self, n, extra=0.0):
        if extra != 0.0 and abs(extra - self.extra) > 1.0e-10:
            raise ValueError("Extension changed during correction")
        s = np.linspace(0.0, 1.0, n + 1)
        speed = (self.remaining + self.extra) / self.p.duration
        u = np.minimum(1.0, self.fraction + s * speed)
        curve = shape_spline(len(self.keys))
        base = np.stack([curve(u, nu=d) @ (self.keys - self.p.q0) * speed**d for d in range(3)])
        base[0] += self.p.q0
        # Both derivatives of the underlying spline vanish at its endpoint.
        base[1:, u >= 1.0] = 0.0
        return base, basis(s)[:, :, 2:3]

    def plan(self, shift, share):
        delta, its = self.steer(shift * share)
        coarse = self.proposal(shift, share, self.extra, delta, n=160)
        if not coarse["stats"]["valid"]:
            return None
        rec = self.proposal(shift, share, self.extra, delta, n=800)
        rec["stats"].update(iterations=its)
        if not rec["stats"]["valid"]:
            return None
        return rec


def find(window, shift, share=1.0, delays=None, refine=3):
    if delays is None:
        delays = (0.0, 0.10, 0.22, 0.40, 0.60, 0.90, 1.25, 1.70, 2.2, 2.9, 3.8, 5.0, 6.5, 8.0)
    left = 0.0
    for delay in delays:
        try:
            w = Overlay(window, delay)
            rec = w.plan(shift, share)
        except ValueError:
            rec = None
        if rec is None:
            left = delay
            continue
        chosen = (w, rec)
        if delay > 0:
            for _ in range(refine):
                mid = 0.5 * (left + delay)
                try:
                    w = Overlay(window, mid)
                    new = w.plan(shift, share)
                except ValueError:
                    new = None
                if new is None:
                    left = mid
                else:
                    delay = mid
                    chosen = (w, new)
        return chosen
    raise ValueError("No overlapping solution within these limits")


def scenario(job):
    case, share, archive_all = job
    t = case["fraction"]
    window = window_at(t, case["nominal_s"])
    shift = target_vector(case["unit_axis"], case["angle_deg"])
    name = "over_" + case["id"] + "_" + str(round(share * 100))
    publish = archive_all or (case["axis"] == "diag" and case["angle_deg"] in (3, 6))
    task = dict(
        name=name,
        request=case["id"],
        fraction=t,
        body_offset_deg=np.rad2deg(shift).tolist(),
        share=share,
    )
    try:
        delta = max(0.0, 2.6 * np.sqrt(abs(share) * case["angle_deg"] / 6.0) - window.remaining)
        if share >= 0.999:
            # Test the original deadline first. Try larger overshoots only as needed.
            delays = sorted(
                {0.0, 0.06, 0.22, 0.40, 0.66, 0.92, 1.20, 1.58, 2.04, 2.64, 3.38, 4.3, 5.8, 7.0, delta}
            )
        else:
            delays = None
        w, p = find(window, shift, share, delays=delays, refine=4 if publish else 2)
        s, runs, h = w.verify(p)
        s.update(
            name=name,
            request=case["id"],
            axis=case["axis"],
            offset_deg=case["angle_deg"],
            tail_bound_m=None,
            step_refinement_deg=None,
        )
        if publish:
            s["tail_bound_m"] = clearance_bound(w, p["delta"], s["clearance_m"])
            test = Overlay(Window(t, case["nominal_s"], 4000), w.extra).verify(p)[0]
            if abs(s["work_J"] - test["work_J"]) > 50.0:
                raise AssertionError("Unstable work integral")
            s["step_refinement_deg"] = test["hold_error_deg"]
            archive(name, w, shift, p, s, runs, h, OUT)
        return s, dict(**task, valid=True)
    except (AssertionError, ValueError) as e:
        return None, dict(**task, valid=False, reason=str(e))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=8)
    args = p.parse_args()
    cases = read(OUT / "attempts.json")
    jobs = [(c, 1.0, False) for c in cases]
    jobs.extend(
        (c, u, False)
        for c in cases
        if not c["successes"] or (c["axis"] == "diag" and c["angle_deg"] in (3, 6))
        for u in (0.95, 0.75, 0.0)
    )
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        records = []
        ledger = []
        for row, rec in pool.map(scenario, jobs):
            ledger.append(rec)
            if row:
                records.append(row)
            if len(ledger) % 30 == 0:
                print(len(ledger), len(records), flush=True)
    save_csv(OUT / "overlay.csv", records)
    write_json(
        OUT / "overlay.json",
        dict(attempts=ledger, cases=[s["name"] for s in records if s["tail_bound_m"] is not None]),
    )
    print("covered", len(set(s["request"] for s in records)), len(cases))


if __name__ == "__main__":
    main()
