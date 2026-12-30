"""Second, post-hoc round on all 130 physical tasks, plus specified sensitivity trials."""

import argparse
from functools import lru_cache
from pathlib import Path
from time import perf_counter

import numpy as np

from ambac.twin.authority import DIRECTIONS
from ambac.twin.control.coupled.command import Program, verify
from ambac.twin.control.coupled.search import MODES, Search
from ambac.twin.control.coupled.seed import Seed
from ambac.twin.control.gate import digest, file_digest
from ambac.twin.design_data import ORDER
from scripts.conference import direct_records as dr
from scripts.conference.coupled import context, settings
from scripts.conference.media import OUT, pack, read

PATH = OUT / "data/renewed.json"
POWER = ("warm-rated", "warm-half", "stretch-rated", "stretch-half")


def design():
    for key in ORDER[:2]:
        for group in POWER:
            for mode in ("limbs",) if group.startswith("stretch") else ("limbs", "both"):
                yield group, key, 8, mode
    for index in range(26):
        for key in ORDER:
            for mode in MODES:
                yield "revised", key, index, mode
            if key in ORDER[2:]:
                yield "unlock", key, index, "both"


def config(slot):
    group, key, i, mode = slot
    source = None
    if group == "revised":
        options = settings(key, mode, "primary" if key in ORDER[:2] and mode != "jets" else "extra")
        options.update(local=key in ORDER[:2] and mode != "jets", wide=key in ORDER[2:])
    elif group == "unlock":
        options = settings(key, mode, "primary")
        source = "primary", key, i, "jets"
    elif group in POWER:
        options = settings(key, mode, group.split("-")[-1])
        source = "primary", key, i, mode
    else:
        raise ValueError("Unknown cohort")
    return options, source


@lru_cache(maxsize=1)
def originals():
    return {dr.code(r): r for r in dr.load()}


@lru_cache(maxsize=1)
def inputs():
    return dict(
        schema="ambac.coupled/2",
        code=context(),
        base=file_digest(dr.PATH),
        runner=file_digest(Path(__file__)),
        verification=file_digest(Path(dr.__file__)),
    )


def header(slot):
    settings, source = config(slot)
    return dict(
        study=slot[0],
        axis=slot[2],
        settings=settings,
        method=digest(inputs()),
        rotvec_deg=(DIRECTIONS[slot[2]] * 30).tolist(),
        seed=dr.identifier(source) if source else None,
    )


def dilation(key, mode, i, source, cap):
    initial = Program.read(source["commands"])
    peak = max(r["peak_power_kW"] for r in source["readings"])
    ticks = int(np.ceil(initial.ticks.sum() * max(1, peak / (0.995 * cap)) ** (1 / 3)))
    try:
        measurements, z = verify(key, dr.case(key, i), mode, initial, power_kw=cap, passive_ticks=ticks)
    except (ValueError, ArithmeticError) as exc:
        return dict(passed=False, attempts=[dict(reason=str(exc))]), None
    return dict(
        passed=True,
        readings=measurements,
        commands=initial.export(),
        attempts=[dict(status="Uniform passive dilation")],
        passive_ticks=ticks,
    ), z


def run(slots, folder):
    solver = None
    active = None
    for slot in slots:
        group, key, i, mode = slot
        t = perf_counter()
        file = folder / (dr.identifier(slot) + ".json")
        if file.exists():
            check(slot, read(file))
            continue
        row = header(slot)
        options, previous = config(slot)
        if group.startswith("stretch"):
            record, z = dilation(key, mode, i, originals()[previous], options["power_kw"])
        else:
            if solver is None or previous or active != options:
                seed = None
                if previous:
                    program = Program.read(originals()[previous]["commands"])
                    seed = Seed.prepare(key, i, dr.case(key, i), previous[3], program)
                solver = Search(**options, seed=seed)
                active = options if seed is None else None
            record, z = solver.run(i)
        row.update(**record, host_s=perf_counter() - t)
        check(slot, row)
        file.parent.mkdir(parents=True, exist_ok=True)
        if z is not None:
            np.savez_compressed(
                file.with_suffix(".npz"),
                **{
                    k: z[k][::24]
                    for k in ("t", "qpos", "qvel", "u", "tau", "integrals", "H", "com", "axes")
                },
            )
        temp = file.with_suffix(".partial")
        pack(temp, row)
        temp.replace(file)
        label = row["readings"][-1]["time_s"] if row["passed"] else row["attempts"][-1]["reason"]
        print(dr.identifier(slot), label, round(row["host_s"], 2), flush=True)


def check(slot, row, *, replay=False):
    hdr = header(slot)
    if (
        any(row[k] != v for k, v in hdr.items())
        or not 1 <= len(row["attempts"]) <= 9
        or type(row["passed"]) is not bool
        or row["passed"] != ("commands" in row)
        or row["passed"] != ("readings" in row)
        or row["passed"] == ("reason" in row["attempts"][-1])
        or ("passive_ticks" in row) != (row["passed"] and slot[0].startswith("stretch"))
    ):
        raise ValueError("Wrong second-round trial " + dr.identifier(slot))
    if row["passed"]:
        if "passive_ticks" in row and row["commands"] != originals()[config(slot)[1]]["commands"]:
            raise ValueError("Different trajectory in the scaling control")
        return dr.program_checks(row, replay=replay, passive_ticks=row.get("passive_ticks"))


def collect(folder):
    cohort = []
    for slot in design():
        record = read(folder / (dr.identifier(slot) + ".json"))
        check(slot, record)
        cohort.append(record)
    pack(PATH, dict(method=inputs(), trials=cohort, checksum=digest(cohort)))


def load():
    archive = read(PATH)
    if archive["method"] != inputs() or digest(archive["trials"]) != archive["checksum"]:
        raise ValueError("Changed study")
    for slot, row in zip(design(), archive["trials"], strict=True):
        check(slot, row)
    return archive["trials"]


def jobs(folder, group):
    slots = [x for x in design() if group == "all" or x[0] == group]
    if not slots or len(slots) != len(set(slots)):
        raise ValueError("Unknown or duplicate set")
    batch = [dr.identifier(s) for s in slots if s[0] in POWER]
    for j in range(0, 26, 5):
        for key in ORDER:
            for mode in MODES:
                items = [
                    slot
                    for slot in slots
                    if slot[0] not in POWER
                    and slot[1] == key
                    and slot[3] == mode
                    and j <= slot[2] < j + 5
                ]
                if items:
                    batch.append(" ".join(dr.identifier(slot) for slot in items))
    if sorted(" ".join(batch).split()) != sorted(dr.identifier(s) for s in slots):
        raise ValueError("Incomplete queue")
    folder.mkdir(parents=True, exist_ok=True)
    (folder / (group + ".jobs")).write_text("\n".join(batch) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("targets", nargs="*")
    parser.add_argument("--queue")
    parser.add_argument("--collect", action="store_true")
    parser.add_argument("--verify", action="store_true")
    args = parser.parse_args()
    if args.queue:
        jobs(args.folder, args.queue)
    elif args.collect or args.verify:
        if args.collect:
            collect(args.folder)
        trials = load()
        print(len(trials), sum(r["passed"] for r in trials))
    else:
        index = {dr.identifier(slot): slot for slot in design()}
        if not args.targets:
            parser.error("Specify one or more tasks, --queue, --verify or --collect")
        run([index[t] for t in args.targets], args.folder)


if __name__ == "__main__":
    main()
