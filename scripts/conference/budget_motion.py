"""Forward replay of the constrained 08-axis alternatives selected on both simulation grids."""

import argparse
from pathlib import Path

from scripts.conference import budget_report as budget
from scripts.conference import fuel, fuel_motion
from scripts.conference.media import OUT, pack, read


def extract(key, folder=None):
    slot = (key, 8, "rated")
    if folder:
        names = [budget.sweep.name(key, 8, e) for e in budget.sweep.OPTIONS]
        records = {f: read(folder / f) for f in names}
    else:
        records = budget.documents()
    a, candidates = budget.validate(slot, fuel.documents(), records)
    selected, _ = budget.choice(candidates)
    if selected == "locked":
        raise ValueError("The example requires an improved program")
    take = fuel_motion.motion(a, "budget", candidates[selected])
    take["summary"]["variant"] = selected
    pack(OUT / f"replay/budget-{key}.json", take)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("key", choices=fuel.ORDER)
    p.add_argument("--folder", type=Path)
    args = p.parse_args()
    extract(args.key, args.folder)
