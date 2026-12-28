"""What can the four parallel rectangular ports do after uncoupling?

Retain the measured outlet corners. A free module has four unilateral
MuJoCo site transmissions and no direct force or torque on the base. The
optional sweeps compare prescribed test impulses, not inferred engine
ratings. Intersections reject a trajectory, with no unmodelled push from
plume impact. Zero supply remains the default in the carrier experiments.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory

import fcl
import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from ..simulate import _CALLBACK_LOCK
from .build import urdf, write
from .common import D2R, G0, ISP
from .condition import assemble
from .controller import Request
from .feedback_flight import rollout
from .ms_audit import mesh_data
from .ms_inputs import models_at
from .ms_model import FOLDER, measurements
from .ms_pod_control import solve as stop
from .ms_release import components
from .ms_separation import OUT as STAGED
from .ms_separation import brace, freebody, join, sweep, xyz
from .ms_trials import read
from .state_study import write_rows

OUT = FOLDER / "module"
PULSE = 0.40
CAP = 20_000.0
BLOCKED = ("rcs_aux_16", "rcs_aux_20")


def streams(plant, side, angle=5.0, extent=34.0):
    """Envelope a rectangular exit, expanding each edge by tan(angle)*z.

    Extrude the actual four lip vertices in the local frame. The square
    expansion at corners conservatively encloses circular spreading. Both
    ends are capped, and the first face is 32 mm downstream of the lip.
    """
    com = plant.pivots["elbow_" + side] + components(plant, side)[0]["com"]
    ports = plant.scan["mounts"][side]["outlets"]
    out = {}
    for port in ports:
        centre = port["center_m"] - com
        corners = np.array(port["corners_m"]) - com
        w = np.array(port["axis"])
        ex = corners[1] - corners[0]
        ex -= w * (w @ ex)
        ex /= np.linalg.norm(ex)
        ey = np.cross(w, ex)
        base = np.array([ex, ey])
        size = abs((corners - centre) @ base.T).max(0)
        np.testing.assert_allclose(np.sort(2 * size), np.sort(port["span_m"]), atol=2.0e-5)
        face = np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]])
        v = np.vstack(
            [centre + (face * (size + np.tan(angle * D2R) * d)) @ base - w * d for d in [0.032, extent]]
        )
        faces = [[0, 1, 2, 3], [7, 6, 5, 4]]
        for i in range(4):
            j = (i + 1) % 4
            faces.append([i, i + 4, j + 4, j])
        encoded = [x for f in faces for x in [len(f), *f]]
        out[port["name"]] = fcl.CollisionObject(fcl.Convex(v, len(faces), encoded))
    return out


def trim(B, permitted=None):
    """Return minimum-norm nonnegative shares for unit torque-free thrust.

    With four controls the exact active-set enumeration is tiny. A feasible
    solution with an unavailable jet is still required to sum to one.
    """
    available = np.ones(4, bool) if permitted is None else np.asarray(permitted, bool)
    A = np.vstack((np.ones(4), B[3:]))
    target = np.array([1.0, 0.0, 0.0, 0.0])
    fallback = None
    for mask in range(15, 0, -1):
        ix = (mask & (1 << np.arange(4))) > 0
        if np.any(ix & ~available):
            continue
        y = np.zeros(4)
        y[ix] = np.linalg.lstsq(A[:, ix], target, rcond=None)[0]
        if y.min() < -1.0e-10 or np.max(abs(A @ y - target)) > 1.0e-9:
            continue
        if fallback is None or y @ y < fallback @ fallback:
            fallback = np.maximum(0.0, y)
            if np.array_equal(ix, available):
                break
    return fallback


def motor_rig(unit, plant, side, dt, cap, *, export=None):
    props, ports, B = components(plant, side)
    np.testing.assert_allclose(B, unit["wrench_local_per_N"])
    assert unit["port_names"] == [j.name for j in ports]
    sites, act = [], []
    if export is not None:
        for box in props["boxes"]:
            x = np.array(box["center"]) - props["com"]
            h = 0.5 * np.array(box["size"])
            sites.append(
                f'<geom type="box" pos="{xyz(x)}" size="{xyz(h)}" contype="0" conaffinity="0"/>'
            )
    for jet in ports:
        x = np.array(jet.pos) - props["com"]
        sites.append(f'<site name="{jet.name}" pos="{xyz(x)}" size="0.01"/>')
        act.append(
            f'<motor name="{jet.name}" site="{jet.name}" gear="{xyz(jet.axis)} 0 0 0" ctrllimited="true" ctrlrange="0 {cap}"/>'
        )
    return freebody(
        unit,
        dt,
        sites="".join(sites),
        actuators="<actuator>" + "".join(act) + "</actuator>",
        export=export,
    )


def export_units():
    """Standalone COM-centred URDF, MJCF and physical control matrices."""
    p = assemble("zeong_ms").plant
    units = read(STAGED / "brace_lr" / "release.json")["units"]
    out = OUT / "plants"
    out.mkdir(parents=True, exist_ok=True)
    for side, unit in units.items():
        name = "unit_" + side
        props, ports, B = components(p, side)
        x = np.asarray(props["com"])
        block = dict(
            props,
            com=[0.0, 0.0, 0.0],
            boxes=[dict(b, center=(b["center"] - x).tolist()) for b in props["boxes"]],
        )
        nozzles = [
            replace(
                j,
                link="hull",
                pos=(j.pos - x).tolist(),
                limit=CAP,
                mounting=name,
                source="rectangular lip, independent experimental supply",
            )
            for j in ports
        ]
        urdf(name, {"hull": block}, nozzles, out / (name + ".urdf"), table=[])
        motor_rig(unit, p, side, 0.01, CAP, export=out / (name + ".xml"))
        drops = {}
        for j, jet in enumerate(ports):
            w = trim(B, np.arange(len(ports)) != j)
            drops[jet.name] = None if w is None else w.tolist()
        write(
            out / (name + ".json"),
            dict(
                origin="module COM",
                frame="aligned with the elbow frame while docked",
                powered_limit_assumption_N=CAP,
                urdf=block,
                ports=[j.record() for j in nozzles],
                trim=trim(B).tolist(),
                trim_without=drops,
                equal_lever_m=float(np.linalg.norm(B[3:].mean(axis=1))),
                **unit,
            ),
        )


def drive(unit, plant, side, dt, levels, cap):
    """RK4 quadrature using the independently reconstructed body wrench."""
    m, d = motor_rig(unit, plant, side, dt, cap)
    B = np.array(unit["wrench_local_per_N"])
    inertia = np.array(unit["inertia_local_kgm2"])
    n = len(levels)
    poses, rates = np.empty((n, 7)), np.empty((n, 6))
    integrals = np.zeros((n, 7))
    stage = 0
    accumulation = np.zeros(7)
    if np.any(levels < 0) or np.any(levels > cap + 1.0e-8) or levels[-1].any():
        raise ValueError("Invalid unit command")

    def observe(model, data):
        nonlocal stage
        R = data.xmat[1].reshape(3, 3)
        f, tau = (B @ data.ctrl).reshape(2, 3)
        factor = (1.0, 2.0, 2.0, 1.0)[stage] * dt / 6.0
        accumulation[:3] += factor * (R @ f)
        accumulation[3:6] += factor * (R @ tau)
        accumulation[6] += factor * (data.qvel[:3] @ (R @ f) + data.qvel[3:] @ tau)
        stage += 1

    with _CALLBACK_LOCK:
        prior = mj.get_mjcb_control()
        try:
            mj.set_mjcb_control(observe)
            for i in range(n):
                poses[i], rates[i] = d.qpos, d.qvel
                integrals[i] = accumulation
                if i + 1 < n:
                    stage = 0
                    d.ctrl[:] = levels[i]
                    mj.mj_step(m, d)
                    if stage != 4:
                        raise ArithmeticError("Expected RK4")
        finally:
            mj.set_mjcb_control(prior)
    R = Rotation.from_quat(poses[:, 3:], scalar_first=True)
    P = unit["mass_kg"] * rates[:, :3]
    H = R.apply(rates[:, 3:] @ inertia)
    E = 0.5 * (
        np.sum(P * rates[:, :3], axis=1) + np.sum((rates[:, 3:] @ inertia) * rates[:, 3:], axis=1)
    )
    err = dict(
        P_error_Ns=float(np.max(np.linalg.norm(P - P[0] - integrals[:, :3], axis=1))),
        H_error_Nms=float(np.max(np.linalg.norm(H - H[0] - integrals[:, 3:6], axis=1))),
        work_error_J=float(np.max(abs(E - E[0] - integrals[:, 6]))),
    )
    if max(err.values()) > 1.0e-4:
        raise ArithmeticError(err)
    return (poses, rates, err), integrals


class Witness:
    """For each transformed unit test its four rectangular exhaust volumes
    against itself, the remaining carrier, and the other free unit.
    """

    def __init__(self, plant, t, commands, angle):
        self.t = t
        self.nozzles = {s: streams(plant, s, angle) for s in commands}
        self.blocked = {s: np.zeros_like(u, dtype=bool) for s, u in commands.items()}
        self.actual = {}
        for s, u in commands.items():
            active = u > 1.0e-7
            active[1:] |= active[:-1].copy()
            self.actual[s] = active
        self.hits = []
        self.req = fcl.CollisionRequest()

    def __call__(self, i, body, loose, flight):
        targets = body | loose
        for s, ports in self.nozzles.items():
            x, A = flight[s]
            tr = fcl.Transform(A[i].copy(), x[i].copy())
            for j, (name, jet) in enumerate(ports.items()):
                jet.setTransform(tr)
                for k, shell in targets.items():
                    if fcl.collide(jet, shell, self.req, fcl.CollisionResult()):
                        self.blocked[s][i, j] = True
                        if self.actual[s][i, j]:
                            self.hits.append(dict(time_s=float(self.t[i]), outlet=name, link=k))
                        break


def coast_until(req, z, until):
    """Continue *all* carrier coordinates unpowered through the free trial."""
    dt = z["t"][1]
    n = round(until / dt) + 1
    if n <= len(z["t"]):
        return z
    rig = req.craft.vehicle("native")
    m, d = rig.m, rig.d
    m.opt.timestep = dt
    m.opt.integrator = mj.mjtIntegrator.mjINT_RK4
    d.qpos[:] = z["qpos"][-1]
    d.qvel[:] = z["qvel"][-1]
    output = {"t": np.arange(n) * dt}
    for k in ("qpos", "qvel", "u"):
        output[k] = np.zeros((n, z[k].shape[1]))
        output[k][: len(z["t"])] = z[k]
    for i in range(len(z["t"]), n):
        mj.mj_step(m, d)
        if d.ncon or d.qfrc_applied.any() or d.ctrl.any():
            raise ArithmeticError("Unexpected force or contact on extended coast")
        output["qpos"][i], output["qvel"][i] = d.qpos, d.qvel
    return output


def carrier(sides, res, off, until):
    root = STAGED / ("brace_" + sides)
    change, coast, job = brace(sides, 8000.0, 1.0, 0.01 / res)
    job["state"]["ports"].update({name: 0.0 for name in off})
    cut_at = read(root / "status.json")["cutoff_s"]
    ctl = rollout(job, resolution=res, cut_at=cut_at)
    req = Request.parse(job, online=True)
    z = join(coast, ctl)
    if not off and res == 1:
        with np.load(root / "combined.npz") as old:
            for k in ("t", "qpos", "qvel", "u"):
                np.testing.assert_allclose(z[k], old[k], atol=1.0e-9)
    return change, coast_until(req, z, until), req, ctl.report


def counter(B, h):
    """One-tick linear projection onto the moment plane. No axial torque."""
    from itertools import combinations

    w = B[:3, 0]
    b = w * (w @ h) - h
    candidates = []
    for pair in combinations(range(4), 2):
        ids = list(pair)
        a, _, rank, _ = np.linalg.lstsq(B[3:, ids], b, rcond=None)
        if rank == 2 and a.min() >= -1.0e-8:
            v = np.zeros(4)
            v[ids] = np.maximum(0.0, a)
            candidates.append(v)
    return min(candidates, key=lambda v: v.sum())


def schedule(plant, s, unit, t, test):
    n = len(t)
    dt = float(t[1])
    B = np.array(unit["wrench_local_per_N"])
    u = np.zeros((n, 4))
    if test.get("strategy") == "replay":
        # Hold the very same valve levels for 40 ms even on the finer grid.
        with np.load(OUT / "coordinated_lr" / "combined.npz") as z:
            assert abs(z["t"][-1] - t[-1]) < 1.0e-10
            ids = np.floor(t / 0.04 + 1.0e-8).astype(int) * 4
            return z["forces_" + s][ids]
    # Stage boundaries must coincide with both integration and valve ticks.
    at = test["begin_s"]
    mix = trim(B) if test.get("trim") else np.eye(4)[3]
    u[round(at / dt) : round((at + PULSE) / dt)] = mix * (test["impulse_Ns"] / PULSE)
    if "brake_s" in test:
        begin = test["brake_s"]
        start = round(begin / dt)
        stages = test["stages"]
        step = test["duration_s"]
        stride = round(step / dt)
        # Predict the incoming momentum using measured free-body dynamics
        # up to the switching point. Replan for each independent time step.
        (x, v, _), _ = drive(unit, plant, s, dt, u[: start + 1], CAP)
        omega = v[-1, 3:]
        if stages == 1:
            # Linear instantaneous cancellation, for comparison only.
            u[start : start + stride] = counter(B, unit["inertia_local_kgm2"] @ omega) / step
        else:
            values = stop(unit, omega, stages, step, CAP)
            u[start : start + stages * stride] = np.repeat(values, stride, axis=0)
    stride = round(0.04 / dt)
    if ((np.flatnonzero(np.any(np.diff(u, axis=0), axis=1)) + 1) % stride).any():
        raise ArithmeticError("An unclocked unit command")
    return u


def trial(mesh, craft, test, *, inputs=None):
    change, z, req, ctl = craft
    t = z["t"]
    dt = t[1] - t[0]
    plant = assemble("zeong_ms").plant
    commands = {}
    driven = {}
    log = {}
    for s, unit in change["units"].items():
        u = schedule(plant, s, unit, t, test) if inputs is None else inputs[s]
        if u.shape != (len(t), 4):
            raise ValueError("One sample per outlet and step is required")
        commands[s] = u
        driven[s], ledger = drive(unit, plant, s, dt, u, CAP)
        log["forces_" + s] = u
        log["balance_" + s] = ledger
    witness = Witness(plant, t, commands, test["angle_deg"])
    carrier_check, loose = sweep(mesh, change, z, req, trajectories=driven, observer=witness)
    last = round(carrier_check["checked_until_s"] / dt)
    ok = carrier_check["clear"] and not witness.hits
    info = {}
    for s, unit in change["units"].items():
        a, b, _ = driven[s]
        mask = witness.blocked[s][: last + 1]
        log["masked_" + s] = mask
        R = Rotation.from_quat(a[: last + 1, 3:], scalar_first=True)
        settled = t[: last + 1] >= test["begin_s"] - 1.0e-9
        available = ~mask
        B = np.array(unit["wrench_local_per_N"])
        feasible = {tuple(row): trim(B, row) is not None for row in np.unique(available, axis=0)}
        clear = np.array([feasible[tuple(r)] for r in available]) & settled
        full = available.all(axis=1) & settled
        # Only classify despin when there is a two-second unpowered tail.
        coast = t[: last + 1] >= t[last] - 2.0 - 1.0e-9
        rest = not commands[s][: last + 1][coast].any() and t[last] >= 2.0
        deviation = float((R[coast][0].inv() * R[coast]).magnitude().max() / D2R)
        rate = float(np.linalg.norm(b[: last + 1][coast, 3:], axis=1).max() / D2R)
        info[s] = dict(
            first_trim_s=float(t[np.argmax(clear)]) if clear.any() else None,
            first_four_s=float(t[np.argmax(full)]) if full.any() else None,
            open_at_pulse=[
                unit["port_names"][i] for i in np.flatnonzero(available[round(test["begin_s"] / dt)])
            ]
            if settled.any()
            else [],
            open_at_end=[unit["port_names"][i] for i in np.flatnonzero(available[last])],
            impulse_Ns=float(commands[s].sum() * dt),
            fuel_kg=float(commands[s].sum() * dt / (G0 * ISP)),
            peak_outlet_N=float(commands[s].max()),
            peak_total_N=float(commands[s].sum(axis=1).max()),
            dv_m_s=float(np.linalg.norm(b[last, :3] - b[0, :3])),
            end_speed_m_s=float(np.linalg.norm(b[last, :3])),
            end_rate_deg_s=float(np.linalg.norm(b[last, 3:]) / D2R),
            peak_rate_deg_s=float(np.linalg.norm(b[: last + 1, 3:], axis=1).max() / D2R),
            turn_deg=float((R[0].inv() * R[-1]).magnitude() / D2R),
            hold_s=2.0 if rest else 0.0,
            hold_rate_deg_s=rate,
            hold_drift_deg=deviation,
            despun=bool(rest and max(rate, deviation) <= 0.001),
        )
    result = dict(
        geometry_ok=ok,
        despun=ok and all(v["despun"] for v in info.values()),
        first_pod_plume=witness.hits[0] if witness.hits else None,
        plume_hit_samples=len(witness.hits),
        units=info,
        carrier_kg=ctl["fuel_kg"],
        carrier_cutoff_s=change["dwell_s"] + ctl["cutoff_s"],
        **carrier_check,
    )
    return result, z | loose | log


def cases():
    def case(label, impulse, begin=1.0, *, sides="lr", angle=5.0, trim=False, off=(), brake=None):
        spec = dict(
            id=label,
            sides=sides,
            begin_s=begin,
            impulse_Ns=impulse,
            trim=trim,
            angle_deg=angle,
            off=list(off),
        )
        if brake:
            start, n, dur = brake
            spec.update(brake_s=start, stages=n, duration_s=dur, end_s=start + n * dur)
        return spec

    yield case("drift", 0.0)
    yield case("trim", 1000.0, trim=True)
    for impulse in (1000.0, 2000.0, 4000.0, 8000.0):
        yield case(f"early_{int(impulse)}", impulse)
    yield case("masked", 5000.0, 2.0, off=BLOCKED)
    yield case("linear", 5000.0, 2.0, off=BLOCKED, brake=(8.0, 1, 0.40))
    for sides in ("l", "r", "lr"):
        yield case("coordinated_" + sides, 5000.0, 2.0, off=BLOCKED, brake=(8.0, 3, 1.2), sides=sides)
    for n, dur in ((2, 0.8), (4, 1.6)):
        yield case("stages_" + str(n), 5000.0, 2.0, off=BLOCKED, brake=(8.0, n, dur))
    yield case("late", 4000.0, 7.2, brake=(13.6, 3, 1.2))
    for angle in (3.0, 7.0):
        yield case(
            "spread_" + str(int(angle)), 5000.0, 2.0, off=BLOCKED, brake=(8.0, 3, 1.2), angle=angle
        )


def variations():
    """Known inertias varied without changing the outer mould, COM or mass."""
    nominal = next(row for row in cases() if row["id"] == "coordinated_lr")
    for label, left, right in (
        ("080", 0.8, 0.8),
        ("090", 0.9, 0.9),
        ("110", 1.1, 1.1),
        ("120", 1.2, 1.2),
        ("mixed", 0.8, 1.2),
    ):
        for strategy in ("replay", "solve", "wait"):
            delay = (
                max(0.0, max(left, right) - 1.0) * (nominal["brake_s"] - nominal["begin_s"])
                if strategy == "wait"
                else 0.0
            )
            # With fixed impulse, free angular motion slows in proportion
            # to inertia. Never advance the nominal brake. The full mesh
            # and both directions of exhaust still have to be checked.
            start = round((nominal["brake_s"] + delay) / 0.04) * 0.04
            yield dict(
                nominal,
                id=f"{strategy}_{label}",
                strategy=strategy,
                inertia_scale=dict(l=left, r=right),
                brake_s=start,
                end_s=start + nominal["stages"] * nominal["duration_s"],
            )


def redistribute(change, scales):
    """Same impulse at the same seat from rest implies the same world spin H.

    Only the kinetic energy of ejection changes. The released module was
    stationary before the split. No stored pre-impact spin is discarded.
    """
    delta = 0.0
    if np.linalg.norm(change["before_H_Nms"]) > 1.0e-8:
        raise ValueError("Only the stationary braced condition is supported")
    for side, unit in change["units"].items():
        R = Rotation.from_quat(unit["rotation_wxyz"], scalar_first=True)
        I = np.array(unit["inertia_local_kgm2"])
        w = R.inv().apply(unit["omega_world_deg_s"]) * D2R
        k = scales[side]
        angular_impulse = np.cross(np.subtract(unit["seat_world_m"], unit["com_m"]), unit["applied_Ns"])
        np.testing.assert_allclose(R.apply(I @ w), angular_impulse, atol=1.0e-8)
        delta += 0.5 * (w @ I @ w) * (1 / k - 1)
        unit["omega_world_deg_s"] = (np.array(unit["omega_world_deg_s"]) / k).tolist()
        unit["inertia_local_kgm2"] = (I * k).tolist()
    change["separation_work_J"] += float(delta)
    change["ejection_work_delta_J"] = float(delta)


def worker(args):
    archive, test = args
    root = OUT / test["id"]
    root.mkdir(exist_ok=True, parents=True)
    with models_at(archive) as z, TemporaryDirectory() as tmp:
        path = Path(tmp) / "zeong.glb"
        path.write_bytes(z.read(measurements()["models"]["zeong"]["member"]))
        mesh = mesh_data(path, "zeong")
    records = []
    for res in (1, 2):
        craft = carrier(test["sides"], res, test["off"], test.get("end_s", 0) + 2.0)
        if "inertia_scale" in test:
            redistribute(craft[0], test["inertia_scale"])
        result, series = trial(mesh, craft, test)
        change, z, req, ctl = craft
        write(root / ("carrier.json" if res == 1 else "carrier_refined.json"), ctl)
        records.append(result)
        if res == 1:
            write(root / "release.json", change)
            if result["geometry_ok"]:
                np.savez_compressed(root / "combined.npz", **series)
        print(
            test["id"],
            res,
            result["geometry_ok"],
            result["despun"],
            result["first_pod_plume"],
            result["first_hit"],
            result["plume_ports"],
            flush=True,
        )
    a, b = records
    info = dict(
        **test,
        primary=a,
        refined=b,
        passed=a["geometry_ok"] and b["geometry_ok"],
        stopped=a["despun"] and b["despun"],
    )
    write(root / "result.json", info)
    return info


def summarize(specs, label="summary"):
    rows = []
    for test in specs:
        r = read(OUT / test["id"] / "result.json")
        a, b = r["primary"], r["refined"]
        unit = a["units"]
        rows.append(
            dict(
                **test,
                passed=r["passed"],
                stopped=r["stopped"],
                min_gap_m=min(a["min_gap_m"], b["min_gap_m"]),
                end_gap_m=min(a["end_gap_m"], b["end_gap_m"]),
                blocked_mother=" ".join(a["plume_ports"]),
                blocked_hand=a["first_pod_plume"],
                collision=a["first_hit"],
                time_s=test.get("end_s"),
                mother_fuel_kg=a["carrier_kg"],
                unit_fuel_kg=sum(j["fuel_kg"] for j in unit.values()),
                peak_rate_deg_s=max(j["peak_rate_deg_s"] for j in unit.values()),
                end_rate_deg_s=max(j["end_rate_deg_s"] for j in unit.values()),
                half_end_rate_deg_s=max(j["end_rate_deg_s"] for j in b["units"].values()),
                turn_deg=min(j["turn_deg"] for j in unit.values()),
                end_speed_m_s=max(j["end_speed_m_s"] for j in unit.values()),
            )
        )
    write_rows(label, rows, OUT)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("archive", type=Path)
    p.add_argument("--workers", type=int, default=6)
    p.add_argument("--transfer", action="store_true", help="Run after nominal, for inertia sensitivity")
    p.add_argument("--names", nargs="+", choices=[c["id"] for c in (*cases(), *variations())])
    p.add_argument("--reuse", action="store_true")
    a = p.parse_args()
    specs = list(variations() if a.transfer else cases())
    if a.names and set(a.names) - {s["id"] for s in specs}:
        p.error("Names must match the selected experiment")
    if a.transfer and not (OUT / "coordinated_lr" / "combined.npz").is_file():
        p.error("Run nominal module experiments first")
    OUT.mkdir(exist_ok=True, parents=True)
    export_units()
    jobs = []
    for c in specs:
        if a.names and c["id"] not in a.names:
            continue
        path = OUT / c["id"] / "result.json"
        if not a.reuse or not path.exists() or any(read(path).get(k) != v for k, v in c.items()):
            jobs.append((a.archive, c))
    with ProcessPoolExecutor(a.workers) as pool:
        list(pool.map(worker, jobs))
    if all((OUT / c["id"] / "result.json").is_file() for c in specs):
        summarize(specs, "transfer" if a.transfer else "summary")


if __name__ == "__main__":
    main()
