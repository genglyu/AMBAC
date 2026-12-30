"""Pair controller commands and readouts from the actuator study. No trajectory samples needed."""

import argparse
from dataclasses import replace
from functools import lru_cache
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from ambac.twin.authority import DIRECTIONS
from ambac.twin.common import G0
from ambac.twin.control.coupled.command import Program, verify
from ambac.twin.control.coupled.search import MODES
from ambac.twin.control.gate import digest
from ambac.twin.design_data import ORDER
from ambac.twin.ms_comparison import ASSETS, load_case, scenario
from scripts.conference.atlas_data import HZ, valid_ticks
from scripts.conference.coupled import context, settings
from scripts.conference.media import OUT, pack, read

PATH = OUT / "data/direct.json"
BASE = "89aebec5b59662a7fc9d472470ffcbf0f5fc19e2a6d110faae57e500ac44e9ad"


def registered():
    for key in ORDER:
        for i in range(26):
            for mode in MODES:
                yield "primary", key, i, mode
        if key in ("rx78", "zaku", "ball"):
            yield "extra", key, 8, "limbs"
            yield "free", key, 8, "both"
            for mode in ("both", "limbs"):
                yield "wide", key, 8, mode
                if key != "ball":
                    for study in ("rated", "half"):
                        yield study, key, 8, mode


@lru_cache(maxsize=5)
def template(key):
    return load_case(ASSETS, key, 0)


def case(key, i):
    req, ch, craft = template(key)
    return replace(req, target=Rotation.from_rotvec(DIRECTIONS[i] * np.pi / 6)), ch, craft


def code(row):
    return row["study"], row["settings"]["key"], row["axis"], row["settings"]["mode"]


def identifier(record):
    name, key, i, mode = record
    return f"{name}/{key}-{i:02}-{mode}"


def program_checks(row, *, replay=False, passive_ticks=None):
    """Check every duration and both resolutions against the physical command, even on export."""
    _, key, i, mode = code(row)
    cfg = row["settings"]
    reads = row["readings"]
    program = Program.read(row["commands"])
    req, ch, c = case(key, i)
    program.validate(c.rig, mode)
    ticks = valid_ticks(int(program.ticks.sum()) if passive_ticks is None else passive_ticks)
    if passive_ticks is not None and (mode != "limbs" or not program.seconds <= ticks / HZ <= 90):
        raise ValueError("Unexpected stretching of active valves or clock")
    impulse = float(np.sum(program.levels @ program.ticks) / HZ)
    if len(reads) != 2 or len(program.ticks) != cfg["blocks"]:
        raise ValueError("Incomplete command or verification")
    limits = dict(power_kw=cfg["power_kw"], com_limit=0.035 if cfg["relaxed"] else 0.0001)
    for hz, m in zip((1200, 2400), reads, strict=True):
        if (
            m["time_s"] != ticks / HZ
            or not np.isclose(m["step_s"], 1 / hz, rtol=0, atol=1e-12)
            or m["samples"] != 1 + (ticks + 2 * HZ) * (hz // HZ)
            or abs(m["drift_s"] - 2) > 1e-8
            or not np.isclose(m["scalar_Ns"], impulse, atol=1e-7, rtol=1e-8)
            or not np.isclose(m["kg_2000"] * G0 * 2000, impulse, atol=1e-7, rtol=1e-8)
            or not np.isclose(m["peak_thrust_N"], program.levels.sum(0).max(), atol=1e-7, rtol=1e-8)
            or not all(np.isfinite(v) and v >= 0 for v in m.values())
            or max(m["error_deg"], m["hold_rate_deg_s"], m["joint_drift_deg"]) > 0.001
            or max(m["P_error_Ns"], m["H_error_Nms"]) > 0.002
            or max(m["speed_frac"], m["torque_frac"]) > 1 + 1e-6
            or m["reserve"] < 0.01 - 1e-6
            or m["jet_frac"] > 0.990001
            or m["peak_thrust_N"] > scenario(key)[2] * G0 + 0.001
            or m["hold_error_m"] > 0.0001
            or m["hold_speed_m_s"] > 1e-5
            or m["path_error_m"] > limits["com_limit"]
            or (cfg["power_kw"] is not None and m["peak_power_kW"] > cfg["power_kw"] + 1e-6)
            or (mode == "jets" and m["sweep_deg"] > 1e-6)
        ):
            raise ValueError("Clock, supply, impulse, drift or margin mismatch")
    if not all(
        np.isclose(reads[0][k], reads[1][k], rtol=1e-3, atol=1e-5)
        for k in ("scalar_Ns", "work_kJ", "torque_frac")
    ):
        raise ValueError("Resolution dependence")
    if replay:
        actual, z = verify(key, (req, ch, c), mode, program, passive_ticks=passive_ticks, **limits)
        for original, reproduced in zip(reads, actual, strict=True):
            if set(original) != set(reproduced) or not all(
                np.isclose(original[k], v, rtol=1e-7, atol=1e-8) for k, v in reproduced.items()
            ):
                raise ValueError("Different forward replay")
        return z


def check(row, slot, method=BASE, *, replay=False):
    study, key, i, mode = slot
    if (
        code(row) != slot
        or row["method"] != method
        or row["settings"] != settings(key, mode, study)
        or not np.allclose(row["rotvec_deg"], 30 * DIRECTIONS[i], rtol=0, atol=1e-12)
        or not 1 <= len(row["attempts"]) <= 9
        or type(row["passed"]) is not bool
        or row["passed"] != ("commands" in row)
        or row["passed"] != ("readings" in row)
        or row["passed"] == ("reason" in row["attempts"][-1])
    ):
        raise ValueError("Changed experiment " + identifier(slot))
    if row["passed"]:
        return program_checks(row, replay=replay)


def assemble(folder):
    ctx = context()
    if digest(ctx) != BASE:
        raise ValueError("The initial experiment must be collected from its own source version")
    tasks = []
    for slot in registered():
        row = read(folder / (identifier(slot) + ".json"))
        check(row, slot)
        tasks.append(row)
    return dict(context=ctx, trials=tasks, checksum=digest(tasks))


def load(path=PATH):
    archive = read(path)
    if digest(archive["context"]) != BASE or digest(archive["trials"]) != archive["checksum"]:
        raise ValueError("Changed study")
    for slot, row in zip(registered(), archive["trials"], strict=True):
        check(row, slot)
    return archive["trials"]


def main():
    arg = argparse.ArgumentParser(description=__doc__)
    arg.add_argument("--collect", type=Path)
    arg.add_argument("--replay", help="Full replay of one command, a prefix, or all")
    args = arg.parse_args()
    if args.collect:
        pack(PATH, assemble(args.collect))
    tasks = load()
    for mode in MODES:
        batch = [r for r in tasks if code(r)[0] == "primary" and code(r)[3] == mode]
        print(mode, sum(r["passed"] for r in batch), "/", len(batch))
    if args.replay:
        jobs = [
            r
            for r in tasks
            if r["passed"] and (args.replay == "all" or identifier(code(r)).startswith(args.replay))
        ]
        if not jobs:
            raise ValueError("No passing program selected")
        for row in jobs:
            program_checks(row, replay=True)
            print(identifier(code(row)), flush=True)


if __name__ == "__main__":
    main()
