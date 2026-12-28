"""Perturb only the unlock time, then separately re-plan for different hand loads."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from .ms_armed import OUT, Trial, compact, run
from .ms_inputs import UNPACKED
from .state_study import write_rows

OFFSETS_MS = (-80, -40, -20, -12, -8, -4, -2, 0, 2, 4, 8, 12, 20, 40, 80)
HAND_KG = (1200.0, 1800.0)


def test_case(task):
    spec, archive, folder = task
    rows = run(spec, folder, archive, save=False)
    row = compact(rows)
    contacts = rows[-1]["surface"]["contacts"]
    row.update(
        release_s=rows[-1]["release_s"],
        carrier_x=rows[-1]["carrier_m_s"][0],
        carrier_y=rows[-1]["carrier_m_s"][1],
        carrier_z=rows[-1]["carrier_m_s"][2],
        spin_Nms=rows[-1]["mid_spin_Nms"],
        first_contact_s=min(contacts.values(), default=None),
        contacts=" ".join(contacts),
        min_adapter_gap_m=min(r["surface"]["adapter_gap_m"] for r in rows),
        all_clear=all(r["surface"]["clear"] for r in rows),
        max_drift_deg=max(r["free_drift_deg"] for r in rows),
        max_final_deg=max(r["final_angle_deg"] for r in rows),
        max_velocity_error_m_s=max(r["velocity_error_m_s"] for r in rows),
        pass_agreement=rows[0]["strict_pass"] == rows[-1]["strict_pass"],
    )
    print(folder.name, row["both_pass"], round(row["max_final_deg"], 5), flush=True)
    return row


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--archive", type=Path, default=UNPACKED)
    p.add_argument("--output", type=Path, default=OUT / "timing")
    p.add_argument("--workers", type=int, default=6)
    args = p.parse_args()
    trials = [(Trial(offset_ms=n), f"offset{n:+04d}") for n in OFFSETS_MS]
    trials.extend((Trial(hand_kg=m), f"load{m:.0f}") for m in HAND_KG)
    with ProcessPoolExecutor(args.workers) as pool:
        rows = list(pool.map(test_case, [(s, args.archive, args.output / k) for s, k in trials]))
    write_rows("summary", rows, args.output)
    if not all(r["pass_agreement"] and (r["offset_ms"] or r["both_pass"]) for r in rows):
        raise SystemExit("Inspect step-size agreement and the re-planned load cases")


if __name__ == "__main__":
    main()
