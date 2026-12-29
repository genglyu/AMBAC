"""Six-axis example: integrate a closed-form yaw connection and check against MuJoCo."""

import argparse
from dataclasses import asdict
from pathlib import Path

import numpy as np

from ambac import planner
from ambac.cases import Case
from ambac.dynamics import Plan, load_model
from ambac.twin.build import write
from ambac.twin.control.gate import file_digest
from scripts.conference.media import OUT, ROOT, pack
from scripts.documentary.pack import mech


def connection(beta, gamma):
    """Two counter-swinging arms, symmetric hip spread, angles in radians.

    Coefficients are read separately from the published vehicle.xml.
    The center of mass stays on the local vertical axis. No engine calls.
    """
    s, v = np.sin(beta), np.sin(gamma)
    a = 6000 * (3.6**2 + (3.35 * s) ** 2) + 1800 + (21000 - 1800) * s**2
    l = 9000 * (1.28 + 4.8 * v) ** 2 + 8100 + (76500 - 8100) * v**2
    inertia = 110000 + 2 * a + 2 * l
    derivative = 4 * np.cos(gamma) * (9000 * (1.28 + 4.8 * v) * 4.8 + (76500 - 8100) * v)
    factor = 2 * 6000 * 3.6 * 3.35 * np.cos(beta)
    return -factor / inertia, -factor * derivative / inertia**2, inertia


def predict(beta, spread, *, steps=32768):
    u = np.linspace(0, 2 * np.pi, steps + 1)
    c, s = np.cos(u), np.sin(u)
    q = -np.deg2rad(beta) * s * (1 - c) * 4 / (3 * np.sqrt(3))
    dq = -np.deg2rad(beta) * (c - np.cos(2 * u)) * 4 / (3 * np.sqrt(3))
    p = np.deg2rad(spread) * (1 - c) ** 2 / 4
    b, _, _ = connection(q, p)
    return float(np.rad2deg(np.trapezoid(b * dq, u)))


def family():
    beta = float(planner.solve_swing(load_model(), 15, 35))
    for tag, arm, spread, target in [
        ("swing", beta, 0, 0),
        ("spread", 0, 35, 0),
        ("loop", beta, 35, 15),
        ("back", -beta, 35, -15),
    ]:
        yield Plan("demo-" + tag, 9.24, arm, spread), target
    yield Plan("demo-open", 4, 50, motion="hold"), None


def analyze(work, dest):
    xml = ROOT / "ambac/vehicle.xml"
    work.mkdir(exist_ok=True, parents=True)
    models = {}
    layers = {}
    for plan, goal in family():
        tag = plan.name[5:]
        if goal is not None:
            target = predict(plan.arm_deg, plan.spread_deg)
        else:
            b = np.linspace(0, np.deg2rad(-plan.arm_deg), 32769)
            target = float(np.rad2deg(np.trapezoid(connection(b, 0)[0], b)))
        trials = []
        for steps in [3200, 6400]:
            sim = Case(plan, tag, "", target=goal, steps=steps).run()
            z = sim.data
            q, v = z["qpos"][:, 7:], z["qvel"][:, 6:]
            gain, _, inertia = connection(q[:, 0], q[:, 3])
            rate_error = z["qvel"][:, 5] - gain * v[:, 0]
            error = abs(target - sim.stats["yaw_deg"])
            if (
                error > 1e-5
                or abs(z["qvel"][:, 3:5]).max() > 1e-8
                or abs(rate_error).max() > 1e-8
                or z["jet_force"].any()
            ):
                raise ArithmeticError(f"{tag} {error} {abs(rate_error).max()}")
            trials.append(
                dict(
                    steps=steps,
                    max_rate_discrepancy_rad_s=float(abs(rate_error).max()),
                    yaw_discrepancy_deg=error,
                    inertia_kg_m2=[float(inertia.min()), float(inertia.max())],
                    measurement=sim.stats,
                )
            )
        layers[tag] = q.copy()
        path = work / (tag + ".npz")
        np.savez_compressed(path, **z)
        mech(plan.name, path, xml, writer=lambda name, d: pack(dest / "replay" / (name + ".json"), d))
        models[tag] = dict(plan=asdict(plan), yaw_formula_deg=target, trials=trials)
        print(tag, target, sim.stats["yaw_deg"], sim.stats["peak_H_Nms"], flush=True)
    error = np.max(abs(layers["swing"][:, :2] - layers["loop"][:, :2]))
    reverse = np.max(abs(layers["back"][::-1] - layers["loop"]))
    if max(error, reverse) > 1e-7:
        raise ArithmeticError("Not a matched control sequence")
    write(
        dest / "data/holonomy.json",
        dict(
            source=file_digest(Path(__file__)),
            vehicle=file_digest(xml),
            shoulder_difference_rad=float(error),
            reverse_difference_rad=float(reverse),
            cases=models,
        ),
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("work", type=Path)
    p.add_argument("--output", type=Path, default=OUT)
    args = p.parse_args()
    (args.output / "data").mkdir(parents=True, exist_ok=True)
    analyze(args.work, args.output)
