"""Audit direct action reuse and online fitting in an uninterrupted six-command flight."""

import argparse
import json
import subprocess
from collections import Counter
from itertools import product
from pathlib import Path

from viewer.orbit.check_handling import inputs, save
from viewer.orbit.check_paths import batch
from viewer.orbit.qualify import FLEET, HERE, sha

SCRIPT = Path(__file__).with_suffix(".mjs")
COMMANDS = ["start", "repeat", "diagonal", "right", "back", "forward"]
GROUPS = ["online", "starts", "links"]


def summarize(rows):
    assert len(rows) == len(GROUPS) * len(FLEET) * 2 * len(COMMANDS)
    result = {}
    for mode in GROUPS:
        runs = [r for r in rows if r["practice"] == mode]
        for key, fast in product(FLEET, (False, True)):
            pair = [r for r in runs if r["key"] == key and r["fast"] == fast]
            assert [r["command"] for r in pair] == COMMANDS
        assert all(r["within"] == (r["gain"] > 0 and r["lateral"] <= 0.2 * r["gain"]) for r in runs)
        direct = [r for r in runs if r["retrieved"]]
        assert all(r["source"] in ("practiced", "projected") and not r["fit"] for r in direct)
        assert all(not r["handoff"] or mode == "links" for r in runs)
        assert all(0 < r["onset_s"] <= 8 for r in runs if r["onset_s"] is not None)
        result[mode] = dict(
            segments=len(runs),
            first_source=dict(Counter(r["source"] or "none" for r in runs)),
            direct=len(direct),
            transitions=sum(r["handoff"] for r in direct),
            resumed=sum(r["source"] == "revalidated" for r in runs),
            fitted=sum(r["fit"] for r in runs),
            positive=sum(r["gain"] > 0 for r in runs),
            within=sum(r["within"] for r in runs),
        )
    return result


def run(model, out):
    out.mkdir(parents=True, exist_ok=False)
    source = inputs(model)
    poses = out / "poses"
    poses.mkdir()
    path = out / "measured.json"
    subprocess.run(["node", SCRIPT, model, path, poses], check=True)
    assert source == inputs(model)
    rows = json.loads(path.read_bytes())
    summary = summarize(rows)
    checks = {}
    for key in ("rx78", "zaku"):
        checks.update(batch((sorted(poses.glob(key + "-*.json")), key)))
    save(out / "geometry.json", checks)
    assert len(checks) == 12 and all(not r["collisions"] for r in checks.values())
    bank = json.loads((HERE / "actions.json").read_bytes())
    save(
        out / "reuse.json",
        dict(
            model=source["model"],
            sources=source["scripts"],
            script_sha256=sha(SCRIPT),
            transition_reviews=bank["transition_reviews"],
            dt_s=1 / 120,
            press_s=8,
            coast_s=0.25,
            geometry=dict(
                paths=len(checks), frames=sum(x["frames"] for x in checks.values()), contacts=0
            ),
            groups=summary,
            rows=rows,
        ),
    )


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("model", type=Path)
    cli.add_argument("out", type=Path)
    args = cli.parse_args()
    run(args.model, args.out)
