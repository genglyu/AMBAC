"""Forward replay and tests for a continuous run / hurdle / sprint course."""

import json
from pathlib import Path

import numpy as np
from scipy.ndimage import uniform_filter1d
from scipy.spatial.transform import Rotation

from .common import D2R, G0
from .condition import assemble
from .control.ground import CourseExecution, CourseResult
from .fleet import LOADOUTS, catalogue_digest
from .ms_gravity import model
from .ms_stride import EFFORT, RATE, Pace, combined, evaluate, execute, regulator, vehicle

OUT = Path("results/motion")
KEYS = ["rx78", "zaku"]
WALL = (43.6, 1.2, 3.0)
TUNING = {"rx78": (0.4, 1.0), "zaku": (0.6, 3.0)}


def dump(path, obj):
    path.write_text(json.dumps(obj, allow_nan=False, ensure_ascii=False, separators=(",", ":")) + "\n")


def course_record(name, plan):
    """Ground references are joint programs for one installation and loadout."""
    key, _, item = name.partition("-")
    if key not in KEYS or (name != key and item not in LOADOUTS[key]["order"]):
        raise ValueError("Unregistered biped configuration")
    return dict(configuration=name, catalogue_sha256=catalogue_digest(), plan=plan)


def read_course(name, path):
    expected = course_record(name, None)
    data = json.loads((path / (name + "-plan.json")).read_text())
    if not isinstance(data, dict) or not isinstance(data.get("plan"), dict):
        raise ValueError("Missing registered ground plan")
    expected["plan"] = data["plan"]
    if data != expected:
        raise ValueError("Ground plan belongs to a different installation or loadout")
    return data["plan"]


def plan(key, path=OUT):
    parts = read_course(key, path)
    return {
        k: tuple(np.array(v[n]) for n in ("x", "f")) + ((float(v["dx"]),) if "dx" in v else ())
        for k, v in parts.items()
    }


def paces(key):
    return Pace(key, 0.02, 24, 16, 10.0, 17.0), Pace(key, 0.02, 20, 14, 16.0, 25.0)


def prepare(key):
    run, fast = paces(key)
    s = plan(key)
    x, f = combined(run, s["running"], fast, s["sprint"], s["hurdle"], s["accelerate"])
    ref = evaluate(run, x, f, np.arange(4 * (len(f) - 1) + 1) * 0.005)
    gain = regulator(run, ref, strength=TUNING[key][0])
    return ref, gain


def motion(key, z, *, m=None, path=None, mount=None):
    if m is None:
        m = vehicle(key)
    t = z["t"]
    dt = t[1]
    # An exposure-time average only for displaying contact and for dust.
    exposure = uniform_filter1d(z["force"][:, :, 2], round(1 / 60 / dt), axis=0)
    weight = m.body_mass.sum() * G0
    idx = np.unique(np.r_[np.rint(np.arange(0, t[-1], 1 / 120) / dt).astype(int), len(t) - 1])

    def take(x, n=6):
        return x[idx].round(n).tolist()

    dump(
        path or OUT / (key + ".json"),
        dict(
            key=key,
            t=take(t, 7),
            q=take(z["qpos"], 9),
            com=take(z["com"]),
            v=take(z["velocity"]),
            soles=take(z["feet"]),
            loads=take(exposure / weight, 5),
            wall=WALL,
            **({"mount": mount} if mount else {}),
        ),
    )


def clearance(m, q, dt, *, wall=WALL):
    """Conservative vertical gap over an infinite-width wall at integration ticks."""
    import mujoco as mj

    x, depth, height = wall
    body = mj.MjData(m)
    assert m.geom("ground").id == 0 and np.all(m.geom_type[1:] == mj.mjtGeom.mjGEOM_BOX)
    gap = np.inf
    # Ignore the floor. Project the complete oriented boxes, not just the
    # ankle positions. Pad x by 120 m/s times one tick to catch edge crossings.
    for pose in q:
        body.qpos[:] = pose
        mj.mj_fwdPosition(m, body)
        extent = (abs(body.geom_xmat[1:].reshape(-1, 3, 3)) @ m.geom_size[1:, :, None])[:, :, 0]
        pos = body.geom_xpos[1:]
        overlap = abs(pos[:, 0] - x) <= extent[:, 0] + depth / 2 + 120 * dt
        if overlap.any():
            gap = min(gap, (pos[:, 2] - extent[:, 2])[overlap].min() - height)
    return gap


def steps(t, loads, feet, *, centres=None):
    # Split at midpoints between expected stance centres. Secondary touches
    # count toward the impulses, not as new strides.
    if centres is None:
        centres = np.r_[
            0.24 + np.arange(5) * 0.8, 5.76 + np.arange(4) * 0.8, 8.92, 9.60 + np.arange(6) * 0.68
        ]
    edges = np.r_[0, np.searchsorted(t, 0.5 * (centres[1:] + centres[:-1])), len(t) - 1]
    result = []
    for k, (a, b) in enumerate(zip(edges[:-1], edges[1:], strict=True)):
        side = k % 2
        impulse = loads[a:b].sum(0) * t[1]
        xy = feet[a:b, side, :2][loads[a:b, side] > 0.03]
        spread = np.linalg.norm(np.ptp(xy, axis=0)) if len(xy) else None
        result.append(
            dict(
                foot="LR"[side],
                support_BWs=impulse[side],
                other_BWs=impulse[1 - side],
                pad_diagonal_m=spread,
            )
        )
    return result


def measure(key, m, z):
    t = z["t"]
    dt = t[1]
    mass = m.body_mass.sum()
    v = z["velocity"]
    q = z["qpos"]
    com = z["com"]
    load = z["force"][:, :, 2] / (mass * G0)
    vertical = load.sum(1)
    intervals = np.flatnonzero(np.diff(np.r_[0, vertical < 1e-6, 0])).reshape(-1, 2)
    a, b = max(intervals, key=lambda ab: ab[1] - ab[0])
    peak = a + com[a:b, 2].argmax()
    margin = np.minimum(q[:, 7:] - m.jnt_range[1:, 0], m.jnt_range[1:, 1] - q[:, 7:])
    torque = abs(z["request"]) / EFFORT
    rate = abs(z["qvel"][:, 6:]) / RATE

    def limiter(ratio):
        i, j = np.unravel_index(ratio.argmax(), ratio.shape)
        return dict(joint=m.joint(int(j + 1)).name, t_s=t[i], ratio=ratio[i, j])

    pitch = Rotation.from_quat(q[:, 3:7], scalar_first=True).as_euler("xyz", degrees=True)[:, 1]

    load20 = uniform_filter1d(vertical, round(0.02 / dt), mode="nearest")
    knee_l, knee_r, shoulder_l = [
        m.jnt_qposadr[m.joint(name).id] for name in ("knee_l", "knee_r", "shoulder_pitch_l")
    ]
    catch = slice(b, b + round(0.45 / dt))

    def segment(start, end):
        i, j = round(start / dt), round(end / dt)
        return dict(
            avg_m_s=(com[j, 0] - com[i, 0]) / (t[j] - t[i]),
            mean_pitch_deg=pitch[i:j].mean(),
            knee_range_deg=np.ptp(q[i:j, knee_l]) / D2R,
            shoulder_range_deg=np.ptp(q[i:j, shoulder_l]) / D2R,
            free_fraction=np.mean(vertical[i:j] < 1e-6),
        )

    impulse = z["force"][:-1].sum((0, 1)) * dt / mass
    if "external_N" in z:
        impulse += z["external_N"][:-1].sum(0) * dt / mass
    residual = v[-1] - v[0] - m.opt.gravity * t[-1] - impulse
    air_error = v[a : b + 1] - v[a] - (t[a : b + 1, None] - t[a]) * m.opt.gravity
    audit = assemble(model(key)[0]).audit(q[:, 7:], False)
    stances = steps(t, load, z["feet"])
    gap = clearance(m, q, dt)
    ok = bool(
        gap > 0
        and audit["passed"]
        and margin.min() > 0
        and rate.max() < 1
        and torque.max() < 1
        and all(s["support_BWs"] > 0.35 and s["other_BWs"] < 0.1 for s in stances)
        and t[b] - t[a] > 1.7
        and np.linalg.norm(residual) < 0.03
    )
    return dict(
        passed=ok,
        dt_ms=dt * 1e3,
        duration_s=t[-1],
        travel_m=com[-1, 0] - com[0, 0],
        mass_kg=mass,
        run=segment(0, 3.2),
        sprint=segment(9.4, t[-1]),
        hurdle=dict(
            lift_s=t[a],
            land_s=t[b],
            flight_s=t[b] - t[a],
            distance_m=com[b, 0] - com[a, 0],
            launch_vz_m_s=v[a, 2],
            landing_vz_m_s=v[b, 2],
            touchdown_knee_deg=q[b, knee_r] / D2R,
            catch_knee_deg=q[catch, knee_r].max() / D2R,
            catch_peak_BW=vertical[catch].max(),
            catch_peak_20ms_BW=load20[catch].max(),
            rise_m=com[peak, 2] - com[a, 2],
            apex_s=t[peak],
            apex_m=com[peak, 2],
            wall_gap_m=gap,
            max_ballistic_v_error_m_s=np.linalg.norm(air_error, axis=1).max(),
            phase_shift_ms=1e3 * z["phase"][abs(z["phase"]).argmax()],
        ),
        peak_load_BW=vertical.max(),
        peak_load_20ms_BW=load20.max(),
        peak_ground_overlap_mm=max(0.0, -z["lowest"].min()) * 1000,
        min_margin_deg=margin.min() / D2R,
        torque=limiter(torque),
        rate=limiter(rate),
        positive_work_MJ=np.maximum(z["tau"][:-1] * np.diff(q[:, 7:], axis=0), 0).sum() * 1e-6,
        impulse_error_m_s=np.linalg.norm(residual),
        self_contact=audit,
        stances=stances,
    )


def run_course(
    body, ref, gain, dt, *, servo, supervision=None, direction_feedback=False, check_mesh=False
):
    """Execute a prepared course on a fresh, single-writer ground simulation."""
    m = vehicle(body, dt)
    run = CourseExecution(
        body,
        m,
        ref,
        gain,
        servo=servo,
        wall=WALL,
        supervision=supervision,
        direction_feedback=direction_feedback,
        check_mesh=check_mesh,
    )
    with run.run():
        z = execute(m, ref, gain, dt, servo=servo, execution=run)
        loaded = not isinstance(body, str)
        row = measure(body.key if loaded else body, m, z)
        if loaded:
            from .ms_carry import mesh_check, metrics

            row["equipment"] = metrics(body, m, z)
            if check_mesh:
                row["mesh"] = mesh_check(body, z["qpos"][:: round(0.005 / dt)])
        row["weftlark"] = run.verify(z, row)
        row["passed"] = row["passed"] and row["weftlark"]["outcome"] == "success"
        return CourseResult(row, z, run.journal, run.binary)


def main():
    rows = {}
    accepted = {}
    for key in KEYS:
        ref, gain = prepare(key)
        rows[key] = []
        for dt in [0.00025, 0.000125, 0.0005]:
            result = run_course(key, ref, gain, dt, servo=TUNING[key][1])
            result.save(OUT / "weftlark" / key / str(round(dt * 1e6)))
            z, row = result.series, result.report
            print(key, dt, row["travel_m"], row["hurdle"]["wall_gap_m"], row["passed"], flush=True)
            rows[key].append(row)
            if not row["passed"]:
                raise ArithmeticError(f"Course failed for {key} at {dt} s")
            if dt == 0.00025:
                accepted[key] = z
    for key, z in accepted.items():
        motion(key, z)
    (OUT / "checks.json").write_text(json.dumps(rows, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
