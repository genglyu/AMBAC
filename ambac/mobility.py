"""Check 3-D local accessibility, closed-shape loops and arbitrary SO(3) goals."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace

import numpy as np
from scipy.optimize import root
from scipy.spatial.transform import Rotation as Rot

from .continuation import HI, LO, READY, D, Transfer, readiness, trajectory
from .experiment import save_csv
from .origin_controls import DEST
from .origin_study import BASE, initial_state, record, write_json
from .origin_verify import bound_gap
from .simulate import clearance
from .spatial import integrate

OUT = DEST / "mobility"
CENTER = READY + np.deg2rad([-31, 16, 0, 26, 31, 16, 0, 26, 29, 16, 0, 27, -29, 16, 0, 27])


def loop(conn, center, delta, n):
    keys = np.stack([center + delta, center - delta, READY])
    q, v = trajectory(READY, keys, n, False)[:2]
    I, b = conn.momentum(q, v)
    rv = integrate(np.linalg.solve(I, -b[..., None])[..., 0]).as_rotvec()
    return rv, keys


def response(conn, n=100, eps=1.0e-4):
    # When delta=0 this shape simply retraces itself. Test the linear response
    # to sixteen antisymmetric perturbations, each leaving both endpoints fixed.
    y, keys = loop(conn, CENTER, np.zeros(D), n)
    probes = np.eye(D) * eps
    ref = [(loop(conn, CENTER, x, n)[0] - loop(conn, CENTER, -x, n)[0]) / (2 * eps) for x in probes]
    J = np.stack(ref, axis=1)
    return y, keys, J


def closed_candidate(task, cycles=1):
    """Three unknowns, no neural prior. A repeatable local fallback at READY."""
    if np.max(np.abs(task.q0 - READY)) > 1e-10 or task.options.lock_bends or task.lock_twist:
        raise ValueError("Loop basis is specific to the unrestricted starting posture")
    c = task.conn
    if task.reserve > readiness(c, READY)["slack_fraction"] + 1e-9:
        raise ValueError("Insufficient READY reserve")
    _, _, J = response(c, 60)
    if np.linalg.svd(J, compute_uv=False)[-1] < 0.01:
        raise ValueError("Rank loss")
    directions = np.linalg.pinv(J)
    target = task.relative.as_rotvec() / cycles
    x = target.copy()
    for n in (80, 640):

        def residual(u, n=n):
            return loop(c, CENTER, directions @ u, n)[0] - target

        sol = root(residual, x, tol=2.0e-10)
        if np.linalg.norm(sol.fun) > 1.0e-8:
            raise ValueError("Local inverse failed")
        x = sol.x
    _, k = loop(c, CENTER, directions @ x, 640)
    if np.any(k < LO) or np.any(k > HI):
        raise ValueError("Shape outside the available range")
    poses = np.tile(c.m.qpos0, (161, 1))
    poses[:, 7:] = trajectory(READY, k, 160, False)[0]
    if clearance(c.m, poses, 1) < 0.045:
        raise ValueError("Shape is too close to an obstacle")
    return task.candidate(k, False, cycles, 0.5, False)


def targets():
    idx = np.arange(42)
    z = 1.0 - 2 * (idx + 0.5) / len(idx)
    a = idx * np.pi * (3.0 - np.sqrt(5.0))
    basis = np.stack([np.cos(a) * np.sqrt(1 - z * z), np.sin(a) * np.sqrt(1 - z * z), z], axis=1)
    for i, v in enumerate(basis):
        yield f"small_{i:02d}", np.deg2rad(3.0) * v
    rng = np.random.default_rng(782016)
    for i, v in enumerate(Rot.random(32, rng=rng).as_rotvec()):
        yield f"space_{i:02d}", v
    for i, v in enumerate(((1, 1, 1), (1, -1, 1), (1, 1, -1), (-1, 1, 1))):
        yield f"flip_{i:02d}", np.pi * np.array(v) / np.sqrt(3.0)


def evaluate(job):
    name, v = job
    little = name.startswith("small")
    opts = replace(BASE, refine=45, multistart=False, reset=little)
    z = Transfer(Rot.from_rotvec(v), options=opts)
    source = "symmetric_pair" if little else "local_search"
    if little:
        z.candidates.append(closed_candidate(z))
        result = z.run(name, steps=1200, state=initial_state(z))
    else:
        try:
            result = z.run(name, steps=1000, state=initial_state(z))
        except ValueError:
            try:
                z.options = replace(opts, refine=70, multistart=True)
                z.search()
                result = z.run(name, steps=1000, state=initial_state(z))
            except ValueError:
                source = "repeated_pair"
                for step in (8.0, 5.0, 3.0, 2.0):
                    try:
                        c = closed_candidate(z, int(np.ceil(np.rad2deg(z.relative.magnitude()) / step)))
                        result = z.verify(c, name, steps=600, state=initial_state(z))
                        break
                    except (ValueError, AssertionError):
                        continue
                else:
                    raise ValueError(f"No validated solution for {name}") from None
    rec = record(z, result)
    rec["clearance"] = bound_gap(z.conn.m, result.plan, result.stats["min_clearance_m"])
    rec["generation"] = source
    write_json(OUT / (name + ".json"), rec)
    s = result.stats
    row = dict(
        name=name,
        action=source,
        x_rad=v[0],
        y_rad=v[1],
        z_rad=v[2],
        gap_lower_m=rec["clearance"]["gap_lower_m"],
    )
    for key in (
        "target_angle_deg",
        "cycles",
        "closed",
        "duration_s",
        "positive_work_J",
        "propellant_kg",
        "hold_error_deg",
        "hold_omega_deg_s",
        "hold_joint_drift_deg",
        "slack_fraction",
        "min_clearance_m",
        "peak_rate_deg_s",
        "requested_torque_Nm",
    ):
        row[key] = s[key]
    print(name, source, round(s["target_angle_deg"], 2), round(s["duration_s"], 2), flush=True)
    return row


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=12)
    args = p.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    z = Transfer(Rot.identity())
    ranks = []
    for n, eps in ((60, 1e-3), (160, 1e-4), (640, 1e-5)):
        y, k, J = response(z.conn, n, eps)
        ranks.append(
            dict(
                steps=n,
                epsilon=eps,
                identity_deg=np.linalg.norm(np.rad2deg(y)),
                jacobian=J.tolist(),
                singular_values=np.linalg.svd(J, compute_uv=False).tolist(),
            )
        )
    write_json(OUT / "rank.json", dict(center_deg=np.rad2deg(CENTER).tolist(), tests=ranks))
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        rows = list(pool.map(evaluate, targets()))
    save_csv(OUT / "summary.csv", rows)


if __name__ == "__main__":
    main()
