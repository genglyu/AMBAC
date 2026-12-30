"""Check complete 120 Hz weapon paths for the turn trials and deployed motion library."""

import argparse
import json
import subprocess
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from .check_exchange import audit, equipment, published, shells


def batch(job):
    files, key = job
    p, kit = published(key), equipment(key)
    bodies = shells(p, kit)
    results = {}
    for path in files:
        frames = json.loads(path.read_text())
        error, collisions = audit(p, kit, bodies, frames, exchange=False)
        results[path.stem] = dict(frames=len(frames), max_error=float(error), collisions=collisions)
    return results


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("models", type=Path)
    cli.add_argument("out", type=Path)
    cli.add_argument("--jobs", type=int, default=6)
    cli.add_argument(
        "--turns", type=Path, help="Also check distinct changing poses from the turn matrix"
    )
    args = cli.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    names = ("rx78", "zaku")
    tasks = [
        subprocess.Popen(["node", Path(__file__).with_suffix(".mjs"), args.models, key, args.out])
        for key in names
    ]
    for proc in tasks:
        if proc.wait():
            raise RuntimeError("Could not export equipped poses")
    # Check contact labels using the independent full equipment mesh.
    frames = json.loads((args.out / "contacts.json").read_text())
    p, kit = published("rx78"), equipment("rx78")
    _, contacts = audit(p, kit, shells(p, kit), frames, exchange=False)
    assert len(frames) == 8 and contacts == {
        "shield/foot_l": (1, 2, 2),
        "rifle/foot_r": (5, 6, 2),
    }, contacts
    (args.out / "contact-check.json").write_text(json.dumps(contacts) + "\n")
    report = check_paths(args.out, names, args.jobs, minimum=27)
    if args.turns is not None:
        extra = check_paths(args.turns, names, args.jobs)
        report.update(extra)
    hits = {k: v["collisions"] for k, v in report.items() if v["collisions"]}
    print(len(report), sum(x["frames"] for x in report.values()), hits)
    assert not hits


def check_paths(out, names, jobs, minimum=1):
    entries = []
    for key in names:
        found = sorted(out.glob(f"{key}-*.json"))
        assert len(found) >= minimum
        entries.extend((found[i::jobs], key) for i in range(jobs) if i < len(found))
    report = {}
    with ProcessPoolExecutor(max_workers=jobs) as pool:
        for section in pool.map(batch, entries):
            report.update(section)
    (out / "audit.json").write_text(json.dumps(report, sort_keys=True, indent=2) + "\n")
    return report


if __name__ == "__main__":
    main()
