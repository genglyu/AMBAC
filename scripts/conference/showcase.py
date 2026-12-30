"""Export the actual replay of seven selected 30° programs. All axes are in the initial frame."""

import argparse
import tempfile
from pathlib import Path

import numpy as np

from ambac.twin.control.gate import digest, file_digest
from ambac.twin.design_data import ORDER
from scripts.conference import direct_records as dr
from scripts.conference import renewed, selection, valve_test
from scripts.conference.media import OUT, WORK, export, pack, read

PATH = OUT / "data/showcase.json"


def axis_inputs(working):
    if working is None:
        runs, tests = selection.records()
        return [r for r in runs if r["axis"] == 8], tests
    trials = [r for r in dr.load() if r["axis"] == 8]
    for slot in renewed.design():
        if slot[2] != 8:
            continue
        trial = read(working / ("direct-v2/" + dr.identifier(slot) + ".json"))
        renewed.check(slot, trial)
        trials.append(trial)
    records = {}
    for trial in valve_test.selected(trials):
        slot = dr.code(trial)
        record = read(working / ("ablate/" + dr.identifier(slot) + ".json"))
        valve_test.check(trial, record)
        records[slot] = record
    return trials, records


def study(working=None, render=True):
    src, off = axis_inputs(working)
    trials = {dr.identifier(dr.code(r)): r for r in src}
    original = read(OUT / "data/atlas.json")
    records = {}
    clips = {}
    for k in ORDER:
        row = selection.task(k, 8, original, [], src, off)
        records[k] = row["choices"]
        if working is None and row != read(selection.PATH)["vehicles"][k][8]:
            raise ValueError("Different movie and report task")
        for mode in ("limbs", "both", "jets") if k == "ball" else ("allow",):
            win = records[k][mode]
            name = "observed-joint-" + k + "-" + win["mode"]
            file = OUT / "replay" / (name + ".json")
            source = trials[win["source"]]
            if selection.direct(source) != win:
                raise ValueError("Different selection")
            if render:
                print("Replay", name, win["source"], flush=True)
                z = dr.program_checks(source, replay=True)
                with tempfile.TemporaryDirectory(dir=WORK) as folder:
                    path = Path(folder) / "forward.npz"
                    np.savez(
                        path,
                        **{
                            label: z[label]
                            for label in ("t", "qpos", "qvel", "com", "u", "tau", "H", "velocity")
                        },
                    )
                    clip = export(path, name, win["ticks"] / 25, k)
                    clip["summary"].update(source=win["source"], program=digest(source["commands"]))
                    pack(file, clip)
            snap = read(file)
            if (
                snap["summary"]["program"] != digest(source["commands"])
                or snap["summary"]["time"] != win["ticks"] / 25
                or not np.isclose(snap["t"][-1], win["ticks"] / 25 + 2)
                or snap["t"][0] != 0
                or abs(snap["error"][0] - 30) > 1e-5
            ):
                raise ValueError("Video clock or command discrepancy")
            clips[name] = file_digest(file)
    return dict(vehicles=records, clips=clips, axis=8, hz=25, coast_s=2)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--working", type=Path)
    parser.add_argument("--verify", action="store_true")
    args = parser.parse_args()
    if args.verify:
        if study(args.working, False) != read(PATH):
            raise ValueError("Different motion selection or replay")
    else:
        pack(PATH, study(args.working))
