"""Retain the time of sensing, stance transitions and catch impulses from one pair."""

import argparse
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from ambac.twin.control.gate import file_digest
from ambac.twin.ms_carrier import CASES, loaded
from ambac.twin.ms_course import motion
from ambac.twin.ms_stride import vehicle
from scripts.conference.media import OUT, pack, read
from scripts.documentary.pack import arr


def detail(folder, index, out):
    trial = read(folder / "trial.json")
    report = read(folder / "course.json")
    info = trial["balance"]
    proof = report["weftlark"]
    state = trial["trial"]
    key = state["mode"]
    label = state["name"]
    if (
        trial["index"] != index
        or not report["passed"]
        or trial["outcome"] != "success"
        or trial["run"] != proof["run"]
        or proof["physical_outcome"] != "unknown"
        or state["seed"] != 20270519
        or trial["writes"] != trial["commands_reconstructed"]
    ):
        raise ValueError("Unmatched footfall experiment")
    with np.load(folder / "course.npz", allow_pickle=False) as a:
        z = {
            k: a[k]
            for k in (
                "t",
                "qpos",
                "force",
                "com",
                "feet",
                "velocity",
                "lowest",
                "observed_com",
                "latest_optical_ns",
            )
        }
        follow = a["follow_foot"] if "follow_foot" in a else None
    t = z["t"]
    dt = state["step_us"] * 1e-6
    np.testing.assert_allclose(np.diff(t), dt)
    with np.load(folder / "sensors.npz", allow_pickle=False) as a:
        np.testing.assert_allclose(a["sampled_ns"] * 1e-9, t, atol=1e-9)
        pressure = a["pressure_N"]
    case = CASES[label]
    model = vehicle(case)
    weight = 9.80665 * report["mass_kg"]
    starts = info["stances"]
    landing = next(i for i, a in enumerate(starts) if a["role"] == "landing")
    following = starts[landing + 1]
    if following["foot"] != 0:
        raise ValueError("Wrong landing sequence")
    lo = starts[landing]["end"]
    hi = following["start"] - 0.15
    pre = (t >= lo) & (t < hi)
    imp = np.cumsum(pre * z["force"][:, 0, 2]) * dt / weight
    np.testing.assert_allclose(imp[-1], info["early_impulse_BW_s"], atol=1e-10)
    with TemporaryDirectory() as temp:
        path = Path(temp) / "replay.json"
        motion(case.key, z, m=model, path=path, mount=loaded(case)[1])
        output = out / "replay" / f"{label}-{key}.json"
        pack(output, read(path))
    select = np.unique(
        np.r_[np.arange(0, len(t), 16), np.flatnonzero((t >= 5.98) & (t < 6.34)), len(t) - 1]
    )
    return dict(
        trial=state,
        run=trial["run"],
        reads=trial["writes"],
        source=file_digest(folder / "course.npz"),
        sensors=file_digest(folder / "sensors.npz"),
        replay=file_digest(output),
        metrics=info,
        hurdle=report["hurdle"],
        window_s=[lo, hi],
        t=arr(t[select], 7),
        height_mm=arr(z["lowest"][select, 0] * 1000, 5),
        pressure_BW=arr(pressure[select] / weight, 6),
        normal_BW=arr(z["force"][select, :, 2] / weight, 6),
        com_error_mm=arr(1000 * np.linalg.norm(z["com"][select] - z["observed_com"][select], axis=1), 6),
        early_impulse=arr(imp[select], 9),
        lift=None if follow is None else arr(follow[select], 6),
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("batch", type=Path)
    p.add_argument("--output", type=Path, default=OUT)
    args = p.parse_args()
    trials = read(args.batch / "runs.json")
    checks = []
    for r in trials:
        if r["trial"]["group"] != "unseen":
            continue
        checks.append(
            dict(
                id=r["index"],
                trial=r["trial"],
                run=r["run"],
                outcome=r["outcome"],
                cause=r["cause"],
                work_MJ=r.get("work_MJ"),
                impulse=(r.get("balance") or {}).get("early_impulse_BW_s"),
            )
        )
    if len(checks) != 32:
        raise ValueError("Incomplete test")
    for a, b in zip(checks[::2], checks[1::2], strict=True):
        if a["trial"] | dict(mode="follow") != b["trial"] or a["trial"]["mode"] != "sensed":
            raise ValueError("Missing pair")
    items = {
        trials[i]["trial"]["mode"]: detail(args.batch / trials[i]["path"], i, args.output)
        for i in (58, 59)
    }
    pack(args.output / "data/footfall.json", dict(checks=checks, detail=items))


if __name__ == "__main__":
    main()
