"""One stream from a 3-D tumble through separation to a specified inertial velocity."""

import json
from concurrent.futures import ProcessPoolExecutor

import mujoco as mj
import numpy as np

from .boost import get
from .experiment import save_csv
from .origin_controls import DEST
from .origin_study import write_json
from .release import detached, minus_shield, ramp, release, separation_track, spin_in
from .simulate import simulate
from .soles import BUDGET, CAP, HOME, LEVEL, LIFT16, REFERENCE, Action, Drive, Rig, fly, xml
from .spatial import rotation

OUT = DEST / "combined"
FINAL = np.array([5.0, 0.0, 0.0])
NO_SHIELD = minus_shield(REFERENCE)


def throw(n=1200):
    """Execute the earlier shoulder gesture on the 20-drive model, ankles locked."""
    config = json.loads((DEST / "release" / "brake.json").read_text())
    r = Rig(90.0)
    light = Rig(90.0, NO_SHIELD)
    incoming = np.deg2rad(config["incoming_deg_s"])
    d = spin_in(r.m, HOME, incoming)
    delta = np.zeros(20)
    delta[LIFT16] = np.deg2rad(config["command_deg_or_deg_s"])
    T = config["stats"]["flight_s"]
    plate = detached(REFERENCE)

    def move(rig, state, start):
        m = rig.m
        ref = ramp(np.linspace(start, start + 0.5, 2 * n + 1), HOME, delta, T)
        m.opt.timestep = T / (2 * n)
        p = Action("sweep", T * 0.5, tuple(state.qpos[7:]))
        driver = Drive(m, p.duration, ref, np.zeros(4))
        flight = simulate(m, p, np.deg2rad(90.0), controller=driver, state=state)
        flight.validate(stationary=start > 0.4, closed=False, inertial=start == 0.0)
        state.ctrl.fill(0.0)
        state.qfrc_applied.fill(0.0)
        return flight

    before = move(r, d, 0.0)
    state, free, balance = release(r.m, d, light.m, plate)
    after = move(light, state, 0.5)
    return light, state, plate, free, before, after, balance


def setup(n=1200):
    rig, d, plate, free, before, after, balance = throw(n)
    v0 = after.data["com_vel"][-1]
    impulse = FINAL - v0
    direction = impulse / np.linalg.norm(impulse)
    target = rotation(d.qpos[3:7]).inv().apply(direction)
    duration = np.linalg.norm(impulse) * rig.m.body_mass.sum() / BUDGET.sum()
    return rig, d, plate, free, before, after, balance, direction, duration, target


def attempt(job):
    key, penalty = job
    rig, d, _, _, _, _, _, _, _, goal = setup(700)
    seed, _ = get(key)
    try:
        q, _ = rig.tune(
            full=True,
            start=d.qpos[7:],
            goal=goal,
            seed=seed,
            reserve=0.08,
            delay=penalty,
            aim_samples=100,
            iterations=165,
        )
        return (key, penalty, q.tolist())
    except ValueError:
        return None


def plume_on_plate(plate, frames, poses, ray_step=8):
    """Check sampled cones against the moving plate in its own coordinates."""
    # The free plate has exactly one box. A slab test includes both faces.
    half = plate.geom_size[0]
    rings = np.deg2rad(np.arange(0.5, 5.01, 0.5))
    az = np.arange(32) * (2 * np.pi / 32)
    radius = np.tan(rings[:, None])
    local = np.column_stack([(radius * np.cos(az)).ravel(), (radius * np.sin(az)).ravel()])
    local = np.vstack([np.zeros((1, 2)), local])
    for i in range(0, len(poses), ray_step):
        R = rotation(poses[i, 3:]).inv()
        start = R.apply(frames["jet_position"][i].reshape(4, 3) - poses[i, :3])
        z = R.apply(-frames["jet_force"][i].reshape(4, 3))
        z /= np.linalg.norm(z, axis=1)[:, None]
        ref = np.eye(3)[np.abs(z).argmin(axis=1)]
        x = np.cross(z, ref)
        x /= np.linalg.norm(x, axis=1)[:, None]
        y = np.cross(z, x)
        rays = z[:, None, :] + local[None, :, 0:1] * x[:, None, :] + local[None, :, 1:2] * y[:, None, :]
        rays = np.where(np.abs(rays) > 1e-13, rays, 1e-13)
        a = (-half - start[:, None, :]) / rays
        b = (half - start[:, None, :]) / rays
        low = np.maximum(0, np.min([a, b], axis=0).max(axis=-1))
        high = np.max([a, b], axis=0).min(axis=-1)
        if (low <= high).any():
            return True
    return False


def check(q, key="new", n=1400, save=False, lag=0.4):
    rig, d, plate, free, before, after, balance, direction, duration, _ = setup(n)
    old = key.startswith("old")
    cap = CAP
    t0 = d.time
    if lag <= 0:
        raise ValueError("Use a positive free interval")
    m = rig.m
    m.opt.timestep = lag / n
    ref = ramp(np.linspace(0, 1, 2 * n + 1), d.qpos[7:], np.zeros(m.nu), lag)
    dwell = simulate(
        m,
        Action("clear", lag, tuple(d.qpos[7:])),
        np.deg2rad(90.0),
        controller=Drive(m, lag, ref, np.zeros(4)),
        state=d,
    )
    dwell.validate(inertial=False, stationary=True, closed=True)
    d.ctrl.fill(0.0)
    d.qfrc_applied.fill(0.0)
    s, stages, hold = fly(
        rig,
        np.asarray(q),
        LEVEL,
        T=duration,
        cap=cap,
        rate=90.0,
        steps=n,
        trim=not old,
        start=d.qpos[7:].copy(),
        state=d,
        target=direction,
    )
    runs = [before, after, dwell, *stages]
    assert len(runs) == 5
    times = [0.0]
    positions = [free.qpos.copy()]
    bodies = [after.data["qpos"][0]]
    for step in runs[1:]:
        plate.opt.timestep = step.stats["dt_s"]
        for a in step.data["qpos"][1:]:
            mj.mj_step(plate, free)
            times.append(free.time - before.plan.duration)
            positions.append(free.qpos.copy())
            bodies.append(a)
    plate.opt.timestep = 0.0025
    for row in hold[1:]:
        mj.mj_step(plate, free, nstep=20)
        times.append(free.time - before.plan.duration)
        positions.append(free.qpos.copy())
        bodies.append(row[1 : rig.m.nq + 1])
    if abs(d.time - free.time) > 1e-7 or np.any(free.warning.number):
        raise AssertionError("The two bodies were not propagated to the same horizon")
    pose = np.asarray(positions)
    gap = separation_track(REFERENCE, bodies, pose, hull_xml=xml(NO_SHIELD, 90.0))
    plume = plume_on_plate(plate, stages[-1].data, pose[3 * n : 4 * n + 1], 1 if save else 10)
    velocity = stages[-1].data["com_vel"][-1]
    miss = np.linalg.norm(velocity - FINAL)
    valid = gap.min() > 0.05 and not plume and (s["first_hit_deg"] is None or s["first_hit_deg"] > 5.0)
    if not old and (not valid or miss > 0.0001) and (save or n > 650):
        raise AssertionError(f"Missed separation or velocity {gap.min()} {plume} {miss}")
    stats = dict(
        name=key,
        throw_s=t0,
        release_s=before.plan.duration,
        wait_s=lag,
        flight_s=t0 + lag + s["total_s"],
        valid=valid and not old,
        end_vx_m_s=velocity[0],
        end_vy_m_s=velocity[1],
        end_vz_m_s=velocity[2],
        velocity_error_m_s=miss,
        throw_rate_deg_s=after.stats["final_omega_deg_s"],
        initial_drift_m_s=after.stats["final_com_speed_m_s"],
        shield_gap_m=gap.min(),
        shield_boost_gap_m=gap[3 * n : 4 * n + 1].min(),
        shield_end_gap_m=gap[-1],
        shield_plume_hit=bool(plume),
        total_work_J=sum(r.stats["positive_work_J"] for r in runs),
        **s,
    )
    if save:
        write_json(
            OUT / (key + ".json"),
            dict(
                stats=stats,
                pose_rad=np.asarray(q).tolist(),
                target_m_s=FINAL.tolist(),
                unit_axis=direction.tolist(),
                pulse_error=balance["residual"],
            ),
        )
        sample = {}
        for j, r in enumerate(runs):
            ix = np.unique(np.rint(np.linspace(0, n, 201)).astype(int))
            for field in (
                "qpos",
                "qvel",
                "t",
                "com",
                "com_vel",
                "H",
                "integral",
                "power",
                "tau",
                "jet_force",
                "jet_position",
            ):
                sample[str(j) + "_" + field] = r.data[field][ix]
            if j:
                sample[str(j) + "_plate"] = pose[(j - 1) * n + ix]
                sample[str(j) + "_gap"] = gap[(j - 1) * n + ix]
        np.savez_compressed(
            OUT / (key + ".npz"), **sample, hold=hold, coast_plate=pose[4 * n :], coast_gap=gap[4 * n :]
        )
    return stats


def screen(item):
    key, p, q, lag = item
    st = check(q, "old" if key == "old" else "new", 320, lag=lag)
    return st["flight_s"], st["shield_gap_m"], st["shield_plume_hit"], item


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    cases = [(k, w) for k in ("full90", "aligned90", "near90", "high90") for w in (0.0, 0.24, 0.55)]
    candidates = []
    with ProcessPoolExecutor(max_workers=12) as pool:
        items = list(pool.map(attempt, cases))
        unique = []
        for item in items:
            if item and not any(np.linalg.norm(np.subtract(item[2], s[2])) < 0.0001 for s in unique):
                unique.append(item)
        unique.append(("old", 0.0, get("full90")[0].tolist()))
        print("unique", len(unique), flush=True)
        write_json(OUT / "seeds.json", unique)
        jobs = [
            (*x, lag)
            for x in unique
            for lag in (0.002, 0.1, 0.25, 0.4, 0.6, 0.8, 1.0, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0)
        ]
        table = []
        for t, gap, plume, item in pool.map(screen, jobs):
            print(item[:2], item[3], round(t, 3), round(gap, 4), plume, flush=True)
            if gap > 0.1 and not plume and item[0] != "old":
                candidates.append((t, item))
            table.append(
                dict(seed=item[0], weight=item[1], lag_s=item[3], flight_s=t, gap_m=gap, plume_hit=plume)
            )
        save_csv(OUT / "screen.csv", table)
    if not candidates:
        raise ValueError("All combined maneuvers rejected")
    best = min(candidates)[1]
    lag = best[3]
    rows = [
        check(best[2], save=True, lag=lag),
        check(get("full90")[0], "old", save=True, lag=1.5),
        check(best[2], "matched", save=True, lag=1.5),
    ]
    if rows[1]["shield_gap_m"] < 0.05 or rows[1]["shield_plume_hit"]:
        raise AssertionError("Comparison requires a clean pass")
    doubled = check(best[2], n=2800, lag=lag)
    write_json(
        OUT / "convergence.json", dict(samples_per_phase=[1400, 2800], base=rows[0], fine=doubled)
    )
    save_csv(OUT / "summary.csv", rows)
    print("Accepted", best[:2], rows[0]["flight_s"], rows[0]["velocity_error_m_s"])


if __name__ == "__main__":
    main()
