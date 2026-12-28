"""Use 25 Hz measurements of a released unit to trigger and calculate despin.

This is a narrow identification experiment. The four lines of action, output,
COM and principal-axis ratios are known. A single scalar multiplying the
nominal inertia tensor is unknown and may be different on the two sides.
The commanded pulse is used as the excitation. No ideal identification of
an arbitrary 3x3 inertia tensor is assumed.
"""

import argparse
import hashlib
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from scipy.integrate import simpson
from scipy.spatial.transform import Rotation

from .build import write
from .condition import assemble
from .ms_audit import mesh_data
from .ms_inputs import models_at
from .ms_model import measurements
from .ms_module import (
    BLOCKED,
    CAP,
    OUT,
    PULSE,
    Witness,
    carrier,
    drive,
    redistribute,
    trial,
)
from .ms_pod_control import solve
from .ms_separation import sweep
from .ms_trials import read
from .state_study import write_rows

TICK = 0.04
START = 2.0
STAGES = 3
DURATION = 1.2
HORIZON = 12.0
ROOT = OUT / "observed"


def identify(nominal, quats, omega, force):
    """Find k from k Δ(R I_nom ω) = ∫ R τ dt for one held valve command."""
    q = Rotation.from_quat(quats, scalar_first=True)
    I = np.array(nominal["inertia_local_kgm2"])
    T = np.array(nominal["wrench_local_per_N"])[3:]
    omega = np.asarray(omega)
    if omega.shape != (round(PULSE / TICK) + 1, 3) or len(q) != len(omega):
        raise ValueError("Expected the 11 observations bounding the 10 valve intervals")
    h = q.apply(omega @ I)
    delta = h[-1] - h[0]
    impulse = simpson(q.apply(T @ force), dx=TICK, axis=0)
    if min(np.linalg.norm(impulse), np.linalg.norm(delta)) < 1e-6:
        raise ValueError("No measurable angular excitation")
    k = float(delta @ impulse / (delta @ delta))
    error = float(np.linalg.norm(k * delta - impulse) / np.linalg.norm(impulse))
    if not np.isfinite([k, error]).all() or k <= 0 or error > 1.0e-3:
        raise ValueError("Response incompatible with scalar inertia model")
    return dict(scale=k, relative_residual=error)


def gate(blocked, rates, after, nominal, estimates):
    """Stop at the first eligible tick. Read no sample past that tick.

    Both hands must have had all four outlets clear for 0.2 s since
    carrier cutoff. A separate 100/200 Hz sweep audits the resulting plan.
    """
    n = round(0.20 / TICK) + 1
    run = 0
    for i in range(int(np.ceil(after / TICK - 1e-9)), min(map(len, blocked.values()))):
        run = 0 if any(b[i].any() for b in blocked.values()) else run + 1
        if run < n:
            continue
        brake = {}
        for s, row in nominal.items():
            model = {
                "wrench_local_per_N": row["wrench_local_per_N"],
                "inertia_local_kgm2": np.asarray(row["inertia_local_kgm2"]) * estimates[s]["scale"],
            }
            brake[s] = solve(model, rates[s][i, 3:], STAGES, DURATION, CAP)
        return i, brake
    raise ValueError("No shared clearance window")


def sense(mesh, craft, impulse, angle):
    """Generate sensor samples on a free continuation. Retain only its causal prefix."""
    change, z, req, ctl = craft
    dt = z["t"][1]
    step = round(TICK / dt)
    pilot = {k: a[: round(HORIZON / dt) + 1 : step] for k, a in z.items()}
    cap = round(HORIZON / dt) + 1
    pulse = np.zeros((cap, 4))
    pulse[round(START / dt) : round((START + PULSE) / dt), 3] = impulse / PULSE
    plant = assemble("zeong_ms").plant
    coast = {}
    for side, unit in change["units"].items():
        (q, v, err), _ = drive(unit, plant, side, dt, pulse, CAP)
        coast[side] = (q[::step], v[::step], err)
    watch = Witness(plant, pilot["t"], {s: pulse[::step] for s in coast}, angle)
    info, _ = sweep(mesh, change, pilot, req, trajectories=coast, observer=watch)
    limit = round(info["checked_until_s"] / TICK) + 1
    nominal = {s: read(OUT / "plants" / f"unit_{s}.json") for s in coast}
    rates = {s: coast[s][1] for s in coast}
    blocked = {s: watch.blocked[s][:limit] for s in coast}
    sl = slice(round(START / TICK), round((START + PULSE) / TICK) + 1)
    observed = {
        s: identify(nominal[s], coast[s][0][sl, 3:], rates[s][sl, 3:], pulse[::step][sl.start])
        for s in coast
    }
    cutoff = change["dwell_s"] + ctl["cutoff_s"]
    i, cmd = gate(blocked, rates, cutoff, nominal, observed)
    brake = i * TICK
    stop = brake + STAGES * DURATION
    count = round((stop + 2.0) / dt) + 1
    packet = {k: a[:count] for k, a in z.items()}
    inputs = {}
    for s in coast:
        u = np.zeros((count, 4))
        u[: i * step] = pulse[: i * step]
        u[i * step : round(stop / dt)] = np.repeat(cmd[s], round(DURATION / dt), axis=0)
        inputs[s] = u
        full = np.flatnonzero(~blocked[s][: i + 1].any(axis=1) & (pilot["t"][: i + 1] >= START))
        observed[s].update(
            first_clear_s=float(full[0] * TICK),
            omega_body_rad_s=rates[s][i, 3:].tolist(),
            levels_N=cmd[s].tolist(),
        )
    result, series = trial(
        mesh, (change, packet, req, ctl), dict(begin_s=START, angle_deg=angle), inputs=inputs
    )
    for s in coast:
        np.testing.assert_allclose(
            series[f"pod_{s}"][: i * step + 1 : step], coast[s][0][: i + 1], atol=1e-10
        )
        np.testing.assert_array_equal(series[f"masked_{s}"][: i * step + 1 : step], blocked[s][: i + 1])
    return dict(estimate=observed, brake_s=brake, end_s=stop, **result), series


def cases():
    for label, l, r in (
        ("080", 0.8, 0.8),
        ("090", 0.9, 0.9),
        ("100", 1, 1),
        ("110", 1.1, 1.1),
        ("120", 1.2, 1.2),
        ("mixed", 0.8, 1.2),
    ):
        yield dict(
            id="known_" + label,
            scale=dict(l=l, r=r),
            impulse_Ns=5000.0,
            angle_deg=5.0,
            sample="comparison",
        )
    # Keep these draws separate from the five earlier transfer cases.
    gen = np.random.default_rng(20261228)
    for i in range(12):
        l, r = gen.uniform(0.80, 1.20, 2)
        yield dict(
            id=f"new_{i:02d}",
            scale=dict(l=float(l), r=float(r)),
            impulse_Ns=float(gen.uniform(4500, 5500)),
            angle_deg=float(gen.uniform(3, 7)),
            sample="new",
        )


def worker(args):
    archive, case = args
    folder = ROOT / case["id"]
    folder.mkdir(exist_ok=True, parents=True)
    with TemporaryDirectory() as tmp, models_at(archive) as z:
        src = measurements()["models"]["zeong"]
        buf = z.read(src["member"])
        if hashlib.sha256(buf).hexdigest() != src["sha256"]:
            raise ValueError("Wrong Zeong source file")
        path = Path(tmp) / "zeong.glb"
        path.write_bytes(buf)
        mesh = mesh_data(path, "zeong")
    outputs = []
    for res in [1, 2]:
        craft = carrier("lr", res, BLOCKED, HORIZON + STAGES * DURATION + 2.0)
        redistribute(craft[0], case["scale"])
        row, z = sense(mesh, craft, case["impulse_Ns"], case["angle_deg"])
        if res == 1:
            write(folder / "release.json", craft[0])
            if row["geometry_ok"]:
                np.savez_compressed(folder / "combined.npz", **z)
        outputs.append(row)
    x, y = outputs
    row = dict(**case, primary=x, refined=y)
    write(folder / "result.json", row)
    item = dict(
        **case,
        brake_s=x["brake_s"],
        half_brake_s=y["brake_s"],
        end_s=x["end_s"],
        error_max=max(abs(d["estimate"][s]["scale"] - case["scale"][s]) for s in "lr" for d in outputs),
        peak_hold_deg_s=max(d["units"][s]["hold_rate_deg_s"] for s in "lr" for d in outputs),
        min_gap_m=min(d["min_gap_m"] for d in outputs),
        clear=all(d["geometry_ok"] for d in outputs),
        passed=all(d["despun"] for d in outputs),
        fuel_kg=sum(u["fuel_kg"] for u in x["units"].values()),
    )
    print(
        case["id"],
        item["brake_s"],
        item["passed"],
        item["error_max"],
        item["peak_hold_deg_s"],
        x["first_pod_plume"],
        x["first_hit"],
        flush=True,
    )
    return item


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("archive", type=Path)
    p.add_argument("--workers", type=int, default=6)
    a = p.parse_args()
    with ProcessPoolExecutor(a.workers) as pool:
        rows = list(pool.map(worker, [(a.archive, c) for c in cases()]))
    write_rows("summary", rows, ROOT)


if __name__ == "__main__":
    main()
