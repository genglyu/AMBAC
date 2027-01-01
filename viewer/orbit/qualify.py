"""Reproduce the installed game checks in a fresh local folder.

Run from the AMBAC root. Full verification needs the supplied meshes,
JavaScript dependencies, the Python simulation environment and Chrome.
No test commands or raw trajectories are inserted into the release HTML.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from itertools import product
from pathlib import Path
from time import monotonic

HERE = Path(__file__).resolve().parent
FLEET = ("rx78", "zaku", "ball", "zeong", "oggo")
PARTS = ("build", "turns", "controls", "dynamics", "geometry", "browser")
COMPONENTS = ("barrels", "pivots", "pulses", "recipes", "locked", "couples", "actions")
# Order is time, departure from the commanded arc, positive work, propellant.
PREFERENCES = {
    "thrift": [15, 10, 15, 60],
    "equal": [25, 25, 25, 25],
    "rapid": [80, 5, 5, 10],
    "time": [100, 0, 0, 0],
    "attitude": [0, 100, 0, 0],
    "work": [0, 0, 100, 0],
    "fuel": [0, 0, 0, 100],
}


def sha(file):
    return hashlib.sha256(file.read_bytes()).hexdigest()


class Suite:
    def __init__(self, out, workers):
        self.out = out.resolve()
        self.out.mkdir(parents=True, exist_ok=True)
        self.logs = self.out / "logs"
        self.logs.mkdir(exist_ok=True)
        self.model = self.out / "installed.json"
        self.release = self.out / "orbit.html"
        self.jobs = workers
        self.start = monotonic()
        self.env = dict(os.environ, OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1", MKL_NUM_THREADS="1")
        self.tasks = []

    def command(self, task):
        key, script, *args = task
        call = (
            [sys.executable, "-m", "viewer.orbit." + script[:-3]]
            if script.endswith(".py")
            else ["node", HERE / script]
        )
        cmd = list(map(str, [*call, *args]))
        log = self.logs / (key + ".log")
        with log.open("wb") as stream:
            c = subprocess.run(cmd, stdout=stream, stderr=subprocess.STDOUT, env=self.env)
        if c.returncode:
            raise RuntimeError(f"Failed {key}, see {log}")
        return cmd

    def batch(self, label, items):
        with ThreadPoolExecutor(max_workers=self.jobs) as pool:
            calls = list(pool.map(self.command, items))
        print(label, len(calls), round(monotonic() - self.start, 1), flush=True)
        self.tasks.extend(calls)

    def build(self):
        self.batch("model", [("model", "installation.py", self.model, "--fixtures")])
        self.batch(
            "release",
            [
                ("installed", "installed.mjs", self.model, self.out / "installed-checks.json"),
                ("release", "build.mjs", self.model, self.release),
                ("preview", "build.mjs", self.model, self.out / "preview.html", "--test"),
            ],
        )

    def turns(self):
        paths = self.out / "turn-poses"
        paths.mkdir()
        tasks = []
        both = ("normal", "fast")
        all_three = ("mixed", "pure", "fixed")
        with_prior = (*all_three, "prior")
        for group, layout, angle, duration, branches, modes, targets in [
            ("grid", "cube", 30, 18, all_three, both, ("default",)),
            ("practice", "extra", 30, 18, all_three, both, ("default",)),
            ("held", "blind", 30, 18, all_three, both, ("default",)),
            ("middle", "cube", 60, 60, with_prior, both, ("default",)),
            ("novel", "unseen", 75, 60, with_prior, both, ("default",)),
            ("long", "cube", 90, 60, with_prior, both, ("default",)),
            ("weights", "cube", 30, 18, ("mixed",), ("normal",), tuple(PREFERENCES)),
        ]:
            folder = self.out / group
            folder.mkdir()
            for key, branch, mode, priority in product(FLEET, branches, modes, targets):
                name = f"{key}-{branch}-{mode}" if priority == "default" else f"{key}-{priority}"
                tasks.append(
                    (
                        f"{group}-{name}",
                        "check_turn.mjs",
                        self.model,
                        key,
                        folder / (name + ".json"),
                        angle,
                        duration,
                        mode,
                        branch,
                        layout,
                        priority,
                        paths,
                        *(
                            [",".join(map(str, PREFERENCES[priority]))]
                            if priority in PREFERENCES
                            else []
                        ),
                    )
                )
        self.batch("turns", tasks)
        pairs = self.out / "objectives"
        pairs.mkdir()
        self.batch(
            "objectives",
            [
                (f"objectives-{key}", "check_objectives.mjs", self.out, key, pairs / f"{key}.json")
                for key in FLEET
            ],
        )

        forecasts = self.out / "interpolation"
        forecasts.mkdir()
        self.batch(
            "interpolation",
            [
                (f"interpolation-{n}", "check_interpolation.mjs", self.model, n, forecasts / f"{n}.json")
                for n in range(4)
            ],
        )

    def controls(self):
        tasks = [
            ("probe", "check_probe.mjs", self.model, self.out / "reciprocal", 12),
            ("random", "check_random.mjs", self.model, self.out / "random.json"),
            ("schedule", "check_schedule.mjs", self.model, self.out / "schedule.json"),
        ]
        for test in ["controls", "station", "interrupt", "pulses", "actions"]:
            folder = self.out / test
            folder.mkdir()
            for key in FLEET:
                tasks.append(
                    (f"{test}-{key}", f"check_{test}.mjs", self.model, key, folder / (key + ".json"))
                )
        self.batch("controls", tasks)

    def dynamics(self):
        self.batch(
            "dynamics",
            [("dynamics", "check_dynamics.py", self.model, self.out / "dynamics", "--jobs", self.jobs)],
        )

    def geometry(self):
        self.batch(
            "geometry",
            [
                (
                    "paths",
                    "check_paths.py",
                    self.model,
                    self.out / "paths",
                    "--jobs",
                    self.jobs,
                    *(
                        ["--turns", self.out / "turn-poses"]
                        if (self.out / "turn-poses").is_dir()
                        else []
                    ),
                ),
                ("exchange", "check_exchange.py", self.model, self.out / "exchange"),
            ],
        )

    def browser(self):
        mobile = self.out / "mobile"
        self.batch(
            "motion",
            [
                ("motion", "check_motion.mjs"),
                ("mobile", "check_mobile.py", self.out / "preview.html", mobile),
            ],
        )
        self.batch(
            "replay-mobile", [("replay-mobile", "verify_log.mjs", self.model, mobile / "mobile.json")]
        )
        self.batch(
            "mounts",
            [("mounts", "check_mounts.py", self.out / "preview.html", self.out / "mounts.json")],
        )
        for group in ("browser", "strategy", "monitor", "paired", "restore"):
            folder = self.out / group
            folder.mkdir()
            options = ["--sensors", self.out / "reciprocal"] if group == "paired" else []
            self.batch(group, [(group, f"check_{group}.py", self.release, folder, *options)])
            self.batch(
                "replay-" + group,
                [("replay-" + group, "verify_log.mjs", self.model, *sorted(folder.glob("*.json")))],
            )

    def run(self, part):
        # Refuse to mix a new controller, model or library into older trials.
        record = self.logs / (part + ".json")
        if record.exists():
            raise FileExistsError(record)
        self.tasks = []
        signature = {
            f.name: sha(f)
            for f in sorted(HERE.iterdir())
            if f.suffix in (".js", ".mjs", ".html", ".css", ".json") and f.is_file()
        }
        if part != "build":
            initial = json.loads((self.logs / "build.json").read_text())
            if (
                initial["source"] != signature
                or initial["model"] != sha(self.model)
                or initial["release"] != sha(self.release)
            ):
                raise RuntimeError("Build inputs changed, use a fresh directory")
        getattr(self, part)()
        data = dict(source=signature, model=sha(self.model), release=sha(self.release), tasks=self.tasks)
        record.write_text(json.dumps(data, indent=1) + "\n")


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("out", type=Path)
    cli.add_argument("--jobs", type=int, default=6)
    cli.add_argument("--part", nargs="+", choices=PARTS, default=PARTS)
    args = cli.parse_args()
    run = Suite(args.out, args.jobs)
    for label in PARTS:
        if label in args.part:
            run.run(label)


if __name__ == "__main__":
    main()
