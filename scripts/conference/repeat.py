"""Large-angle turns by repeating one closed-path skill without resetting the plant."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from time import perf_counter

import numpy as np
from scipy.spatial.transform import Rotation

from ambac.twin.build import write
from ambac.twin.control.gate import file_digest, replay
from ambac.twin.controller import solve
from ambac.twin.design_data import ORDER
from ambac.twin.ms_comparison import DEADLINE, TARGET
from scripts.conference.maneuvers import request
from scripts.conference.media import OUT, pack, read
from scripts.documentary.pack import arr, clip


def trial(key, n):
    j = request(key)
    target = Rotation.from_rotvec(TARGET.as_rotvec() * n)
    j["goal"].update(attitude_wxyz=target.as_quat(scalar_first=True).tolist())
    j["options"].update(cycles=n, closed=True, bounds=dict(time_s=90, min_margin=0.01))
    return j


def sample(key, z, n, T, goal):
    """Use the full rotation target for error, including on the 180 degree cut."""
    step = float(z["t"][1])
    stride = max(1, round((0.01 if T <= 20 else 0.04) / step))
    index = np.arange(0, len(z["t"]), stride)
    if index[-1] != len(z["t"]) - 1 or not np.any(np.isclose(z["t"][index], T, rtol=0, atol=1e-8)):
        raise ValueError("Lost the endpoint")
    meta = read(OUT.parents[0] / "film" / "replay" / (key + ".json"))
    caps = np.array([j["effort_Nm"] for j in meta["joints"]])
    details = dict(
        id="cycle", vehicle=key, time=T, cycles=n, target_wxyz=goal.as_quat(scalar_first=True).tolist()
    )
    x = clip(z, details, index=index)
    del x["u"]
    x["load"] = arr(np.max(abs(z["tau"][index]) / caps, axis=1), 5)
    x["power"] = arr(np.maximum(z["tau"][index] * z["qvel"][index, 6:], 0).sum(1) / 1000, 4)
    x["H"] = arr(z["H"][index])
    hull = Rotation.from_quat(z["qpos"][index, 3:7], scalar_first=True)
    x["error"] = arr(np.rad2deg((goal.inv() * hull).magnitude()))
    return x


def simulate(item):
    output, key, n, peers = item
    tag = f"repeat-{key}-{n}"
    folder = output / tag
    j = trial(key, n)
    t = perf_counter()
    s = solve(j)
    wall = perf_counter() - t
    r = s.report
    a, b = r["chosen"], r["refined"]
    T = float(a["time_s"])
    evidence = r["weftlark"]
    check = evidence["assessment"]
    if (
        r["forecast"] != a
        or check["outcome"] != "success"
        or evidence["physical_outcome"] != "unknown"
        or abs(a["step_s"] - 2 * b["step_s"]) > 1e-10
        or any(stage["cycles"] != n for stage in (a, b))
    ):
        raise ArithmeticError("Missing evidence, different plan or step size")
    z = s.trajectory
    s.save(folder)
    for p in peers:
        if replay(folder, p) != evidence:
            raise ValueError("Different decision")
    if z["u"].any() or z["tau"][z["t"] >= T - 1e-8].any():
        raise ValueError("Unexpected actuation")
    # Independent targets at the ends of the cycles, using the original
    # development axis and angle, not the solver's cycle decomposition.
    rot = Rotation.from_rotvec(np.arange(n + 1)[:, None] * TARGET.as_rotvec())
    ids = np.rint(np.arange(n + 1) * T / n / z["t"][1]).astype(int)
    np.testing.assert_allclose(z["t"][ids], np.arange(n + 1) * T / n, atol=1e-9, rtol=0)
    reached = Rotation.from_quat(z["qpos"][ids, 3:7], scalar_first=True)
    angles = np.rad2deg((rot.inv() * reached).magnitude())
    shape = np.rad2deg(abs(z["qpos"][ids, 7:] - z["qpos"][0, 7:]).max(axis=1))
    drift = np.rad2deg(np.linalg.norm(z["qvel"][ids, 3:6], axis=1))
    if max(max(angles), max(shape), max(drift)) > 0.001:
        raise ArithmeticError("Incorrect cycle endpoint")
    audit = dict(
        time_s=z["t"][ids].tolist(),
        residual_deg=angles.tolist(),
        return_deg=shape.tolist(),
        body_rate_deg_s=drift.tolist(),
        work_kJ=(z["integrals"][ids, 7] * 0.001).tolist(),
    )
    sampled = sample(key, z, n, T, rot[-1])
    if abs(sampled["error"][0] - 30 * n) > 0.001 or max(sampled["error"][-10:]) > 0.001:
        raise ArithmeticError("Inconsistent target in replay")
    pack(output / f"{tag}.json", sampled)
    control = {k: a[k] for k in ("offsets_rad", "clock_coefficients")}
    result = dict(
        vehicle=key,
        cycles=n,
        total_deg=n * 30,
        job=j,
        audit=audit,
        controls=control,
        by_18_s=T <= DEADLINE + 1e-8,
        nominal={k: v for k, v in a.items() if k not in control},
        refined={k: v for k, v in b.items() if k not in control},
        wall_s=wall,
        record=file_digest(folder / "flight.npz"),
        replay=file_digest(output / f"{tag}.json"),
        writes=evidence["writes"],
        run=evidence["run"],
        assessment=check,
    )
    write(folder / "result.json", result)
    print(key, n, T, evidence["writes"], max(angles), max(shape), max(drift), flush=True)
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    p.add_argument("--workers", type=int, default=1)
    p.add_argument("--peer", type=Path, action="append", default=[])
    a = p.parse_args()
    a.output.mkdir(exist_ok=True, parents=True)
    tests = [(k, 3) for k in ORDER] + [("rx78", 6), ("zaku", 6)]
    with ProcessPoolExecutor(a.workers) as pool:
        results = list(pool.map(simulate, [(a.output, k, n, a.peer) for k, n in tests]))
    controls = {r["vehicle"]: r["controls"] for r in read(OUT / "data/closed.json")["checks"]}
    for result in results:
        result["same_controls"] = controls[result["vehicle"]] == result["controls"]
    write(a.output / "repeat.json", dict(method=file_digest(Path(__file__)), trials=results))


if __name__ == "__main__":
    main()
