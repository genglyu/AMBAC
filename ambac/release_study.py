"""Resting latch, active launch and passive coast, angular-momentum unloading."""

from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace

import numpy as np

from .dynamics import G0, ISP
from .experiment import save_csv
from .origin import READY, dexterous, dexterous_xml
from .origin_controls import DEST
from .origin_study import save_trace, write_json
from .release import (
    REFERENCE,
    aim_spin,
    brake_keep,
    experiment,
    minus_shield,
    radial_rates,
    ramp,
    run_phase,
    spin_in,
)
from .spatial import ZERO, rotation

OUT = DEST / "release"
INCOMING = (1.0, -1.0, -1.0)
T = 1.8


def configurations():
    delta = aim_spin(INCOMING, T=T, elbow=30.0)
    base = dict(incoming=INCOMING, T=T, delta=delta)
    yield "unlatch", dict(incoming=ZERO, T=T, delta=delta * 0)
    yield "swing", dict(base, incoming=ZERO)
    yield "brake", base
    yield "radial", dict(incoming=ZERO, T=2.4, delta=radial_rates(0.35, damping=0.1), radial=True)
    yield "yaw", dict(incoming=(0.0, 0.0, 3.0), T=T, delta=aim_spin((0.0, 0.0, 3.0), T=T, elbow=15.0))
    for offset in (-100, -50, -20, -10, 10, 20, 50, 100):
        yield f"dt{offset:+}", dict(base, fraction=0.5 + offset / 1000 / T)
    for kg in (-600, -300, 300, 600):
        yield f"dm{kg:+}", dict(base, layout=replace(REFERENCE, shield=3000.0 + kg, gross=60000.0 + kg))


def reduce_motion(r, name):
    """Preserve poses on both sides, never interpolate the breakup."""
    a, b = r.before.data, r.after.data
    pre = np.unique(np.rint(np.linspace(0, len(a["t"]) - 1, 241)).astype(int))
    post = np.unique(np.rint(np.linspace(0, len(b["t"]) - 1, 241)).astype(int))
    coast = np.arange(len(b["t"]) - 1, len(r.data["t"]), 4)
    ids = np.unique(np.r_[post, coast, len(r.data["t"]) - 1])
    d = r.data
    data = {f"pre_{k}": a[k][pre] for k in ("t", "qpos", "qvel", "com", "H", "tau", "integral")}
    data.update({f"post_{k}": b[k][post] for k in ("t", "com", "H", "tau", "integral")})
    data.update({f"free_{k}": d[k][ids] for k in d})
    np.savez_compressed(OUT / (name + ".npz"), **data)


def scenario(case):
    name, args = case
    steps = 1600 if name in ("brake", "radial", "swing", "yaw", "unlatch") else 800
    r = experiment(**args, dwell=10.0, steps=steps)
    s = r.stats
    if (
        name in ("brake", "yaw", "radial")
        and max(s["final_omega_deg_s"], s["coast_drift_deg"], s["final_joint_rate_deg_s"]) > 1e-4
    ):
        raise AssertionError("Failed stopping test")
    if name in ("brake", "yaw", "unlatch", "swing", "radial"):
        reduce_motion(r, name)
    row = dict(
        name=name, ideal_recoil_correction_kg=s["remaining_kg"] * s["drift_m_s"] / (G0 * ISP), **s
    )
    summary = {
        k: {key: np.asarray(v).tolist() for key, v in item.items()} if isinstance(item, dict) else item
        for k, item in r.split.items()
    }
    write_json(
        OUT / (name + ".json"),
        dict(
            stats=row,
            split=summary,
            q0_deg=np.rad2deg(READY).tolist(),
            radial=args.get("radial", False),
            command_deg_or_deg_s=np.rad2deg(args["delta"]).tolist(),
            steps_per_phase=steps,
            incoming_deg_s=args["incoming"],
            model=asdict(args.get("layout", REFERENCE)),
        ),
    )
    if name == "brake":
        final = rotation(r.after.data["qpos"][-1, 3:7])
        keep = brake_keep(args["delta"], final, INCOMING)
        save_trace(OUT / "retain.npz", keep)
        write_json(OUT / "retain.json", dict(stats=keep.stats, plan=asdict(keep.plan)))
        # Keep the shield and execute exactly the same open-loop sweep without RCS.
        shell = dexterous()
        state = spin_in(shell, READY, np.deg2rad(INCOMING))
        ref = ramp(np.linspace(0, 1, 2 * steps + 1), READY, args["delta"], T)
        passive = run_phase(shell, state, ref, T)
        passive.validate(closed=False, stationary=False)
        write_json(OUT / "retain_no_rcs.json", passive.stats)
    return row


def main():
    OUT.mkdir(exist_ok=True, parents=True)
    cases = list(configurations())
    with ProcessPoolExecutor(max_workers=10) as pool:
        rows = list(pool.map(scenario, cases))
    save_csv(OUT / "summary.csv", rows)
    # Identical command, successively halved time step.
    convergence = []
    for name, args in (cases[2], cases[3]):
        for n in (800, 1600, 3200):
            s = experiment(**args, dwell=10.0, steps=n).stats
            convergence.append(dict(name=name, steps_per_phase=n, **s))
    save_csv(OUT / "convergence.csv", convergence)
    (OUT / "after.xml").write_text(dexterous_xml(minus_shield(REFERENCE)))
    for r in rows:
        print(
            r["name"],
            f"{r['final_omega_deg_s']:.6g} deg/s, {r['drift_m_s']:.6g} m/s,",
            f"{r['clearance_m']:.4f} m gap",
        )


if __name__ == "__main__":
    main()
