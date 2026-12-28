"""Re-bracket first contact on each new plant, including both legs."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import partial

from . import contact_ambac, contact_study
from .ms_model import FOLDER
from .state_study import write_rows

OUT = FOLDER / "contacts"
CASES = [(name + "_ms", part, speed) for name, part, speed in contact_study.CASES]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=6)
    a = p.parse_args()
    with ProcessPoolExecutor(a.workers) as pool:
        for dest, fn in (
            (OUT, partial(contact_study.one, supply="native")),
            (OUT / "ambac", contact_ambac.one),
        ):
            dest.mkdir(exist_ok=True, parents=True)
            results = list(pool.map(partial(fn, root=dest), CASES))
            write_rows("summary", results, dest)


if __name__ == "__main__":
    main()
