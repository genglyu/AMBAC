"""Rebuild the finite candidate sets without writing to any live library.

Run inside the AMBAC checkout. Every subprocess writes its own log and
intermediate candidates. The output contains a private JS tree and the
five optional release files, never an assignment to the production pilot.
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
from itertools import product
from pathlib import Path
from time import monotonic

SOURCE = Path(__file__).resolve().parent
FLEET = ("rx78", "zaku", "ball", "zeong", "oggo")
FAMILIES = ("translation", "roll", "pivot", "pulse", "reference")


def digest(f):
    return sha256(f.read_bytes()).hexdigest()


class Run:
    def __init__(self, model, out, jobs):
        self.model = model.resolve(strict=True)
        self.out = out.resolve()
        self.out.mkdir(parents=True, exist_ok=False)
        self.jobs = jobs
        self.work = self.out / "work"
        self.work.mkdir()
        self.scripts = self.out / "viewer"
        self.scripts.mkdir()
        self.records = []
        for f in SOURCE.iterdir():
            if f.suffix in (".js", ".mjs"):
                shutil.copyfile(f, self.scripts / f.name)
        # Begin with no stored solutions. The baseline used to price a
        # pivot must not invoke the very controller being calibrated.
        for name in ("barrels", "pivots", "pulses", "recipes", "locked", "actions"):
            (self.scripts / f"{name}.json").write_text("{}\n")
        shutil.copyfile(SOURCE / "couples.json", self.scripts / "couples.json")
        if not (self.out / "node_modules").exists():
            (self.out / "node_modules").symlink_to(
                SOURCE.parents[1] / "node_modules", target_is_directory=True
            )
        (self.out / "package.json").write_text('{"type":"module"}\n')
        self.start = monotonic()

    def batch(self, stage, commands):
        dst = self.work / stage
        dst.mkdir()
        env = {**os.environ, "OMP_NUM_THREADS": "1", "OPENBLAS_NUM_THREADS": "1", "MKL_NUM_THREADS": "1"}

        def task(pair):
            name, cmd = pair
            entry = cmd[0]
            tool = (
                [sys.executable, "-m", "viewer.orbit." + entry[:-3]]
                if entry.endswith(".py")
                else ["node", self.scripts / entry]
            )
            source = self.work / "layout.json" if entry == "reference.py" else self.model
            args = list(map(str, [*tool, source, *cmd[1:]]))
            log = dst / (name + ".log")
            with log.open("wb") as stream:
                proc = subprocess.run(args, stdout=stream, stderr=subprocess.STDOUT, env=env)
            if proc.returncode:
                raise RuntimeError(f"{entry} failed, see {log}")
            return args

        with ThreadPoolExecutor(max_workers=self.jobs) as pool:
            result = list(pool.map(task, commands.items()))
        self.records.append({"stage": stage, "tasks": result})
        (self.out / "runs.json").write_text(json.dumps(self.records, indent=1) + "\n")
        print(stage, len(result), round(monotonic() - self.start, 1), flush=True)

    def collect(self, name):
        filename = name + ".json"
        shutil.copyfile(self.scripts / filename, self.out / filename)
        print(
            filename,
            digest(self.out / filename),
            "matches checkout",
            digest(self.out / filename) == digest(SOURCE / filename),
            flush=True,
        )

    def translation(self):
        w = self.work
        stage = "fresh"
        self.batch(
            stage,
            {
                f"{k}-{i}": ["train_trim.mjs", k, w / stage / f"{k}-{i}.json", "WSADUN", 100, 38, i, 3]
                for k, i in product(FLEET, range(1, 4))
            },
        )
        for tag, count, drift in [
            ("direct", 20, 0),
            ("drift5", 13, 0.048),
            ("drift20", 20, 0.19),
            ("drift50", 10, 0.48),
            ("nearAll", 24, 22),
        ]:
            subset = tag == "nearAll"
            keys = ("ball", "oggo") if subset else FLEET
            depths = (1, 2, 3) if subset else (1, 2)
            self.batch(
                tag,
                {
                    f"{k}-{d}": [
                        "trim.py",
                        k,
                        w / tag / f"{k}-{d}-0.json",
                        "--drift",
                        drift,
                        "--directions",
                        "WSDUN" if subset else "WSADUN",
                        "--depth",
                        d,
                        "--attempts",
                        count,
                        "--start",
                        0,
                        "--guesses",
                        w / stage,
                    ]
                    for k, d in product(keys, depths)
                },
            )
        inputs = [w / j for j in ("direct", "fresh", "drift5", "drift20", "drift50", "nearAll")]
        self.batch(
            "trimmed", {k: ["select_trim.mjs", k, w / "trimmed" / (k + ".json"), *inputs] for k in FLEET}
        )
        data = self.scripts / "recipes.json"
        self.batch("unpriced", {"all": ["catalog.mjs", w / "trimmed", data]})
        self.batch(
            "prices", {k: ["price_trim.mjs", k, data, w / "prices" / (k + ".json")] for k in FLEET}
        )
        self.batch("translation", {"all": ["catalog.mjs", w / "trimmed", data, w / "prices"]})
        self.collect("recipes")

    def roll(self):
        w = self.work
        # This search uses W poses for initialization. A standalone roll
        # rebuild explicitly uses the published set. Full rebuilds use
        # the new set produced by this invocation, never the previous run.
        seeds = (self.out if (self.out / "recipes.json").exists() else SOURCE) / "recipes.json"
        self.batch(
            "barrel1",
            {
                f"{k}-{d}-{i}": [
                    "train_roll.py",
                    k,
                    w / "barrel1" / f"{k}-{d}-{i}.json",
                    "--recipes",
                    seeds,
                    "--depth",
                    d,
                    "--start",
                    i,
                    "--attempts",
                    12,
                ]
                for k, d, i in product(("rx78", "zaku"), (1, 2), range(0, 96, 12))
            },
        )
        self.batch(
            "barrel2",
            {
                f"zaku-{d}-{i}": [
                    "train_roll.py",
                    "zaku",
                    w / "barrel2" / f"zaku-{d}-{i}.json",
                    "--recipes",
                    seeds,
                    "--depth",
                    d,
                    "--start",
                    i,
                    "--attempts",
                    24,
                    "--warm",
                    w / "barrel1/zaku-2-12.json",
                ]
                for d, i in product((2, 3), range(0, 144, 24))
            },
        )
        self.screen_roll()

    def screen_roll(self):
        from .check_paths import check_paths

        w = self.work
        inputs = [w / "roll-poses", w / "barrel1", w / "barrel2"]
        self.batch("roll-poses", {"all": ["catalog_roll.mjs", "preflight", *inputs]})
        paths = check_paths(w / "roll-poses", ("rx78", "zaku"), self.jobs)
        print(
            "roll collision veto",
            sum(bool(r["collisions"]) for r in paths.values()),
            "/",
            len(paths),
            flush=True,
        )
        self.batch("roll", {"all": ["catalog_roll.mjs", self.scripts / "barrels.json", *inputs]})
        self.collect("barrels")

    def pivot(self):
        w = self.work
        for name, attempts, mode in [("pivot2", 16000, []), ("lock0", 14000, ["zeong", "fixed"])]:
            self.batch(
                name,
                {
                    str(i): ["find_pivot.mjs", w / name / f"{i}.json", attempts, i, *mode]
                    for i in range(1, 7)
                },
            )
        self.batch(
            "pure",
            {
                f"{mode}-{deg}": [
                    "check_pure.mjs",
                    "zeong",
                    w / "pure" / f"zeong-{mode}-{deg}.json",
                    deg,
                    window,
                    mode,
                ]
                for mode in ("normal", "fast")
                for deg, window in ((15, 18), (30, 18), (60, 40), (90, 60))
            },
        )
        self.batch(
            "pivot",
            {
                "all": [
                    "catalog_pivot.mjs",
                    w / "pivot2",
                    w / "pure",
                    self.scripts / "pivots.json",
                    w / "lock0",
                ]
            },
        )
        self.batch(
            "pivot-price",
            {str(i): ["price_pivot.mjs", i, w / "pivot-price" / f"{i}.json"] for i in range(26 * 3 * 2)},
        )
        self.batch(
            "pivot-book",
            {"all": ["price_pivot.mjs", "book", w / "pivot-price", self.scripts / "pivots.json"]},
        )
        self.collect("pivots")

    def pulse(self):
        w = self.work
        batches = []

        def run(
            tag,
            seed,
            design="cube",
            keys=FLEET,
            modes=("mixed", "pure"),
            width=13,
            transient=False,
            angle=30,
            warm=None,
            stages=None,
        ):
            commands = {}
            for key, mode, i in product(keys, modes, range(0, 24 if design == "sphere" else 26, width)):
                n = stages or (
                    10 if angle > 30 or (key in ("zeong", "oggo") and mode != "vector") else 7
                )
                name = f"{key}-{mode}-{i}"
                commands[name] = [
                    "train_pulse.py",
                    key,
                    w / tag / (name + ".json"),
                    "--stages",
                    n,
                    "--steps",
                    3,
                    "--start",
                    i,
                    "--count",
                    width,
                    "--design",
                    design,
                    "--angle",
                    angle,
                    "--seed",
                    seed,
                    "--mode",
                    mode,
                ]
                if angle > 30:
                    commands[name] += ["--horizon", 60]
                if warm is not None:
                    commands[name] += ["--warm-dir", w / warm]
                if transient:
                    commands[name].append("--transient")
            self.batch(tag, commands)
            batches.append(w / tag)

        run("edge", 0)
        run("sphere", 100, "sphere")
        run("vector", 301, keys=("zeong", "zaku", "rx78"), modes=("vector",), width=5)
        run("pace", 400, keys=("rx78", "zaku", "ball", "oggo"))
        run("brakeA", 700, modes=("mixed",), width=7, transient=True)
        run("brakeB", 800, keys=("rx78", "zaku", "zeong"), modes=("vector",), width=5, transient=True)
        # A long joint trajectory seeds the co-optimisation of rates and
        # nonnegative flows. The same actuator checks apply to all stages.
        for angle, rest, mixed, vector in [(60, 1200, 1300, 1510), (90, 901, 1102, 1411)]:
            warm = f"reach{angle}"
            run(warm, rest, modes=("pure",), width=7, angle=angle)
            run(
                f"couple{angle}",
                mixed,
                keys=("rx78", "zaku", "ball", "oggo"),
                modes=("mixed",),
                width=7,
                transient=True,
                angle=angle,
                warm=warm,
            )
            run(
                f"steer{angle}",
                vector,
                keys=("rx78", "zaku"),
                modes=("vector",),
                width=5,
                transient=True,
                angle=angle,
                warm=warm,
            )
        # Use motion from complete pilot trials as an independent warm
        # start. The private pulse table is still empty here. No trial
        # from the test-only directions is used in these training runs.
        learners = ("rx78", "zaku", "ball", "oggo")
        for keys, angle, knots, pure, both in [
            (learners, 60, 16, 1852, 1972),
            (learners, 90, 16, 1651, 1702),
            (("oggo",), 90, 24, 1801, 2080),
        ]:
            step = f"{angle}_{knots}"
            demo = f"attempt{step}"
            self.batch(
                demo,
                {
                    key: ["observed.mjs", key, w / demo / f"{key}-pure-0.json", angle, knots]
                    for key in keys
                },
            )
            for mode, seed in (("pure", pure), ("mixed", both)):
                run(
                    f"learn_{mode}_{step}",
                    seed,
                    keys=keys,
                    modes=(mode,),
                    width=7,
                    transient=mode == "mixed",
                    angle=angle,
                    warm=demo,
                    stages=knots,
                )
        self.batch(
            "pulse", {k: ["catalog_pulse.mjs", k, w / "pulse" / (k + ".json"), *batches] for k in FLEET}
        )
        data = {k: json.loads((w / "pulse" / f"{k}.json").read_text()) for k in FLEET}
        # Preserve JavaScript numeric rendering so a replay is byte comparable.
        assert all(len(v["poses"]) > 0 for v in data.values())
        content = ",".join(
            json.dumps(k) + ":" + (w / "pulse" / f"{k}.json").read_text().strip() for k in FLEET
        )
        (self.scripts / "pulses.json").write_text("{" + content + "}\n")
        self.collect("pulses")

    def reference(self):
        # Zeong has a separate locked-wrench search in pivot(). For the
        # other four, measure the starting installation before optimization.
        w = self.work
        layout = w / "layout.json"
        self.batch("layout", {"map": ["check_reference.mjs", layout]})
        self.batch(
            "locked",
            {
                f"{k}-{i}": ["reference.py", k, w / "locked" / f"{k}-{i}.json", "--seed", i]
                for k, i in product(("rx78", "zaku", "ball", "oggo"), (0, 2))
            },
        )
        self.batch(
            "focus",
            {
                f"ball-{n}-{t}": [
                    "reference.py",
                    "ball",
                    w / "locked" / f"ball-{n}-{t}.json",
                    "--focus",
                    w / "locked/ball-2.json",
                    "--duration",
                    t,
                    "--intervals",
                    n,
                ]
                for n, t in product((9, 12), (4.5, 7.5, 10.5, 13.5, 16.5, 17.25))
                if (n, t) != (9, 17.25)  # already tried with seed zero
            },
        )
        self.batch(
            "locked-check",
            {"apply": ["check_reference.mjs", layout, w / "locked", self.scripts / "locked.json"]},
        )
        self.collect("locked")


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("model", type=Path)
    cli.add_argument("out", type=Path)
    cli.add_argument("--jobs", type=int, default=6)
    cli.add_argument("--family", choices=FAMILIES, nargs="+", default=FAMILIES)
    args = cli.parse_args()
    run = Run(args.model, args.out, args.jobs)
    for name in FAMILIES:
        if name in args.family:
            getattr(run, name)()


if __name__ == "__main__":
    main()
