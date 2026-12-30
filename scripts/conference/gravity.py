"""Repeat the ballistic controls at full and half steps and save the measured fall."""

import argparse
import csv
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from ambac.twin.control.gate import file_digest
from ambac.twin.ms_gravity import ASSETS, BIPEDS, TARGET, Slower, flight, load_case
from scripts.conference.media import FILM, OUT, pack
from scripts.documentary.pack import arr, clip


def simulate(key, source, resolution, out):
    _, ch, c = load_case(ASSETS, key, None)
    r = c.rig
    if not c.passive:
        raise ValueError("Unexpected actuators")
    gt = r.m.opt.gravity.copy()
    results = []
    try:
        for which, v in zip(("zero", "moon", "earth"), source, strict=True):
            g = float(v["gravity_m_s2"])
            r.m.opt.gravity[:] = [0.0, 0.0, -g]
            z, log = flight(
                r, Slower(c), c.T, resolution=resolution, passive=True, settle=0, preload=ch.x.load
            )
            t = z["t"]
            i = np.searchsorted(t, c.T - 1e-8)
            rot = Rotation.from_quat(z["qpos"][:, 3:7], scalar_first=True)
            drop = z["com"][0, 2] - z["com"][:, 2]
            ballistic = np.max(abs(drop - 0.5 * g * t * t))
            if g == 0:
                reference = rot
                tau = z["tau"]
            diff = float(np.max(np.rad2deg((reference.inv() * rot).magnitude())))
            change = float(np.max(abs(z["tau"] - tau)))
            hold = float(np.max(np.rad2deg((TARGET.inv() * rot[i:]).magnitude())))
            np.testing.assert_allclose(
                [t[i], drop[i]], [float(v["time_s"]), float(v["drop_m"])], atol=1e-7, rtol=0
            )
            if (
                max(diff, ballistic) > 1e-7
                or log["fuel_kg"] != 0
                or max(hold, log["hold_rate_deg_s"]) > 0.001
            ):
                raise ValueError("Failed gravity check")
            summary = dict(
                id=which,
                vehicle=key,
                time=c.T,
                dt_s=t[1],
                gravity=g,
                drop_m=float(drop[i]),
                max_error_m=float(ballistic),
                deviation_deg=diff,
                hold_deg=hold,
                torque_delta_Nm=change,
            )
            if resolution == 24 and key == "rx78":
                idx = np.arange(0, len(t), 6)
                s = clip(z, summary, index=idx)
                del s["u"]
                s.update(drop=arr(drop[idx], 8), angle=arr(np.rad2deg(rot[idx].magnitude()), 8))
                p = out / "replay" / f"observed-fall-{which}.json"
                pack(p, s)
                summary = summary | dict(replay=file_digest(p))
            results.append(summary)
            print(key, which, resolution, round(drop[i], 5), diff, ballistic, flush=True)
    finally:
        r.m.opt.gravity[:] = gt
    return results


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", type=Path, default=OUT)
    args = p.parse_args()
    f = FILM / "gravity/freefall.csv"
    with f.open() as file:
        src = list(csv.DictReader(file))
    rows = []
    for key in BIPEDS:
        for n in (12, 24):
            rows.extend(simulate(key, [r for r in src if r["vehicle"] == key], n, args.output))
    pack(args.output / "data/gravity.json", dict(source=file_digest(f), rows=rows))


if __name__ == "__main__":
    main()
