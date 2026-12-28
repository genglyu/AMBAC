"""Short-range separation of the MSN-02 modules.

The impact map accounts for the instantaneous transfer. This independent
check asks whether the freed hardware could actually leave its socket. It
propagates each module as a torque-free MuJoCo rigid body, rejects overlap
with the original triangles, and checks firing carrier plumes. At the first
invalid sample the collision-free hypothesis is falsified. No contact or
tether force on the free module is fabricated. No output is an animation
clip from the supplied archive.
"""

import argparse
from pathlib import Path
from tempfile import TemporaryDirectory

import fcl
import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from .build import write
from .clearance import RADII, frames, funnel, obj
from .common import D2R, fk
from .condition import assemble
from .controller import Request, Snapshot, record_state
from .feedback_flight import rollout
from .impact import event
from .ms_audit import mesh_data
from .ms_inputs import models_at
from .ms_model import FOLDER, measurements
from .ms_release import OUT as RELEASE
from .ms_release import components, release
from .ms_trials import read
from .state_study import Trial, trial, write_rows

OUT = FOLDER / "separation"
DT = 0.01


def xyz(vals):
    return " ".join(map(str, vals))


def freebody(unit, dt, *, sites="", actuators="", export=None):
    """Unconstrained module, COM origin and a full body-frame inertia tensor."""
    I = np.array(unit["inertia_local_kgm2"])
    params = I[[0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2]]
    xml = f"""<mujoco>
    <compiler inertiafromgeom="false"/>
    <option gravity="0 0 0" integrator="RK4" timestep="{dt}"/>
    <worldbody><body><freejoint/>
    <inertial pos="0 0 0" mass="{unit["mass_kg"]}" fullinertia="{xyz(params)}"/>
    {sites}</body></worldbody>{actuators}</mujoco>"""
    m = mj.MjModel.from_xml_string(xml)
    d = mj.MjData(m)
    d.qpos[:3] = unit["com_m"]
    d.qpos[3:] = unit["rotation_wxyz"]
    d.qvel[:3] = unit["velocity_m_s"]
    w = np.array(unit["omega_world_deg_s"]) * D2R
    d.qvel[3:] = Rotation.from_quat(d.qpos[3:], scalar_first=True).inv().apply(w)
    if export is not None:
        # mj_saveLastXML rounds the inertia and site coordinates. Preserve
        # the numerical input literals and the actual post-release state.
        key = f'<keyframe><key name="released" qpos="{xyz(d.qpos)}" qvel="{xyz(d.qvel)}"/></keyframe>'
        export.write_text(xml.replace("</mujoco>", key + "</mujoco>") + "\n")
    return m, d


def ballistic(unit, n, dt):
    """Free body with its origin at its own COM. H is world-frame spin."""
    m, d = freebody(unit, dt)
    I = np.array(unit["inertia_local_kgm2"])
    poses, rates = np.empty((n, 7)), np.empty((n, 6))
    for i in range(n):
        poses[i], rates[i] = d.qpos, d.qvel
        mj.mj_step(m, d)
    R = Rotation.from_quat(poses[:, 3:], scalar_first=True)
    h = R.apply(rates[:, 3:] @ I)
    energy = 0.5 * np.sum((rates[:, 3:] @ I) * rates[:, 3:], axis=1)
    shift = poses[:, :3] - poses[0, :3] - np.arange(n)[:, None] * dt * rates[0, :3]
    residual = dict(
        spin_error_Nms=float(np.linalg.norm(h - h[0], axis=1).max()),
        spin_energy_error_J=float(np.ptp(energy)),
        linear_error_m=float(np.linalg.norm(shift, axis=1).max()),
    )
    if max(residual.values()) > 1.0e-4:
        raise ArithmeticError(residual)
    return poses, rates, residual


def brace(sides, impulse, dwell, dt, *, moving=None):
    """Lock both arms before opening the interface. Then coast
    freely and unlock at zero hinge rates. No teleport or extra impulse.
    """
    start = dict(vehicle="zeong_ms", limbs=dict(left_arm="locked", right_arm="locked"))
    if moving is not None:
        latch = event(moving, dict(locked=["left_arm", "right_arm"]))
        start = latch["state"]
    change = release(start, sides, impulse)
    if moving is not None:
        change.update(latch=latch)
    initial = change["state"]
    req = Request.parse(dict(state=initial), online=True)
    c = req.craft
    rig = c.vehicle("native")
    m, d = rig.m, rig.d
    m.opt.timestep = dt
    m.opt.integrator = mj.mjtIntegrator.mjINT_RK4
    Snapshot.start(req, rig).load(m, d)
    if m.nu or m.nv != 6 or m.opt.gravity.any():
        raise AssertionError("Expected a free rigid body in zero gravity")
    n = round(dwell / dt)
    series = {"t": np.arange(n + 1) * dt, "qpos": np.empty((n + 1, 7)), "qvel": np.empty((n + 1, 6))}
    for i in range(n + 1):
        series["qpos"][i] = d.qpos
        series["qvel"][i] = d.qvel
        mj.mj_step(m, d)
    state = record_state(c, series, n)
    for joint in state["joints"].values():
        if joint["rate_deg_s"] != 0 or joint["state"] != "locked":
            raise AssertionError("Releasing moving hinge")
        joint["state"] = "active"
    job = dict(
        state=state,
        goal=dict(attitude_wxyz=[1, 0, 0, 0]),
        options=dict(self_contact="allow", supply="native", emergency=moving is not None),
    )
    req = Request.parse(job, online=True)
    at = Snapshot.start(req, req.craft.vehicle("native"))
    np.testing.assert_allclose(at.pos[:7], series["qpos"][-1], atol=1e-9)
    np.testing.assert_allclose(at.vel[:6], series["qvel"][-1], atol=1e-9)
    P0 = c.plant.gross * np.array(initial["velocity_m_s"])
    h0 = np.array(change["carrier_H_Nms"])
    dp = np.linalg.norm(P0 - c.plant.gross * at.v)
    dh = np.linalg.norm(h0 - at.H)
    if max(dp, dh) > 0.0001:
        raise ArithmeticError((dp, dh))
    change.update(dwell_s=dwell, coast_P_error_Ns=float(dp), coast_H_error_Nms=float(dh))
    # Store the coast in the unlocked coordinate chart with constant q.
    series["qpos"] = np.column_stack((series["qpos"], np.tile(at.q, (n + 1, 1))))
    series["qvel"] = np.column_stack((series["qvel"], np.tile(at.dq, (n + 1, 1))))
    return change, series, job


def join(coast, control):
    n = len(coast["t"]) - 1
    z = control.series
    dt = z["t"][1]
    return dict(
        t=np.arange(n + len(z["t"])) * dt,
        qpos=np.vstack([coast["qpos"][:n], z["qpos"]]),
        qvel=np.vstack([coast["qvel"][:n], z["qvel"]]),
        u=np.vstack([np.zeros((n, z["u"].shape[1])), z["u"]]),
    )


def shell(vertices, triangles, anchor):
    indices, rev = np.unique(triangles.ravel(), return_inverse=True)
    return obj(vertices[indices] - anchor, rev.reshape(-1, 3))


def shapes(mesh, p, sides):
    v, faces, labels, lookup = mesh
    root = fk(p.joints, p.q * 0)
    free = {m["bone"]: s for s, m in p.scan["mounts"].items() if s in sides}
    groups = {}
    arm = {}
    for i in np.unique(labels):
        if i in free:
            s = free[i]
            m = components(p, s)[0]
            arm[s] = shell(v, faces[labels[faces[:, 0]] == i], p.pivots["elbow_" + s] + m["com"])
        else:
            groups.setdefault(lookup[i], []).append(i)
    body = {
        k: shell(v, faces[np.isin(labels[faces[:, 0]], ids)], root[k][0])
        for k, ids in groups.items()
        if np.any(np.isin(labels, ids))
    }
    return body, arm


def sweep(mesh, change, z, req, *, trajectories=None, observer=None):
    dt = float(z["t"][1])
    units = change["units"]
    base = assemble("zeong_ms").plant
    body, loose = shapes(mesh, base, units)
    ship = req.craft
    t = z["t"]
    if req.cruise.any():
        raise ValueError("Use an inertial, stationary goal")
    pose = fk(base.joints, ship.expand(z["qpos"][:, 7:]))
    pos = z["qpos"][:, :3]
    R = Rotation.from_quat(z["qpos"][:, 3:7], scalar_first=True).inv().as_matrix()
    jets = ship.plant.ports
    exhaust = [funnel(j.radius_m or RADII[j.group], 5, n=32, solid=True) for j in jets]
    active = z["u"] > 1.0e-7
    active[1:] |= active[:-1].copy()
    flight = {}
    errors = []
    store = {}
    for s, u in units.items():
        pod, v, err = ballistic(u, len(t), dt) if trajectories is None else trajectories[s]
        errors.append(err)
        x = np.einsum("nij,nj->ni", R, pod[:, :3] - pos)
        B = R @ Rotation.from_quat(pod[:, 3:], scalar_first=True).as_matrix()
        anchor = base.pivots["elbow_" + s]
        cfg = base.scan["mounts"][s]
        centre = anchor + components(base, s)[0]["com"]
        seat = x + B @ (cfg["seat_m"] - centre)
        axis = B @ cfg["axis"]
        a, b = pose["fore_" + s]
        pin = a + b @ (cfg["pin_tip_m"] - anchor)
        opening = np.sum((seat - pin) * axis, axis=1)
        np.testing.assert_allclose(opening[0], -cfg["insertion_m"], atol=1.0e-7)
        flight[s] = (x, B)
        store.update(
            {f"pod_{s}": pod, f"vel_{s}": v, f"axial_{s}": opening, f"gap_{s}": np.full(len(t), np.nan)}
        )
    # Build the time-varying port frames once, including moving links.
    plume = {}
    for j in np.flatnonzero(active.any(0)):
        jet = jets[j]
        x, A = pose[jet.link]
        plume[j] = (x + A @ jet.pos, A @ frames(np.array([jet.axis]))[0])
    first_hit = None
    first_fire = None
    hot = set()
    contact = fcl.CollisionRequest()
    distance = fcl.DistanceRequest()
    for i in range(len(t)):
        for k, shape in body.items():
            if k != "hull":
                x, A = pose[k]
                shape.setTransform(fcl.Transform(A[i].copy(), x[i].copy()))
        for s, shape in loose.items():
            x, A = flight[s]
            shape.setTransform(fcl.Transform(A[i].copy(), x[i].copy()))
        if observer is not None:
            observer(i, body, loose, flight)
        for j in np.flatnonzero(active[i]):
            x, A = plume[j]
            exhaust[j].setTransform(fcl.Transform(A[i].copy(), x[i].copy()))
        for s, shape in loose.items():
            near = min(
                (fcl.distance(shape, k, distance, fcl.DistanceResult()), a)
                for a, k in [*body.items(), *((a, k) for a, k in loose.items() if a != s)]
            )
            store["gap_" + s][i] = max(0.0, near[0])
            if near[0] <= 1.0e-8 and not first_hit:
                first_hit = dict(side=s, link=near[1], time_s=float(t[i]))
            for j in np.flatnonzero(active[i]):
                if fcl.collide(shape, exhaust[j], contact, fcl.CollisionResult()):
                    hot.add(jets[j].name)
                    if not first_fire:
                        first_fire = dict(side=s, port=jets[j].name, time_s=float(t[i]))
        if first_hit:
            break
    exit_time = {}
    for s in loose:
        opened = store["axial_" + s][: i + 1] >= 0.0
        if np.any(opened):
            exit_time[s] = float(t[np.argmax(opened)])
    report = dict(
        complete=not first_hit,
        clear=not first_hit and not hot and len(exit_time) == len(loose),
        checked_until_s=float(t[i]),
        step_s=dt,
        first_hit=first_hit,
        first_plume=first_fire,
        plume_ports=sorted(hot),
        clear_time_s=exit_time,
        min_gap_m=min(float(np.nanmin(store["gap_" + s])) for s in loose),
        end_gap_m=min(float(store["gap_" + s][i]) for s in loose),
        **{k: max(e[k] for e in errors) for k in errors[0]},
    )
    return report, {k: a[: i + 1] for k, a in store.items()}


def recorded(mesh, spec):
    name = spec["id"]
    root = RELEASE / name
    req = Request.parse(read(root / "request.json"), online=True)
    change = read(root / "release.json")
    with np.load(root / "flight.npz") as z:
        report, _ = sweep(mesh, change, {k: z[k] for k in ("t", "qpos", "u")}, req)
    fine = rollout(read(root / "request.json"), resolution=2, cut_at=spec["cutoff_s"])
    check, _ = sweep(mesh, change, fine.series, req)
    return dict(id=name, **report, **{"half_" + k: x for k, x in check.items()})


def staged(mesh, sides, *, kick=8000.0, dwell=1.0, res=1, cut_at=None, off=(), moving=None):
    change, coast, job = brace(sides, kick, dwell, DT / res, moving=moving)
    job["state"]["ports"].update({name: 0.0 for name in off})
    sol = rollout(job, resolution=res, cut_at=cut_at)
    combined = join(coast, sol)
    req = Request.parse(job, online=True)
    report, loose = sweep(mesh, change, combined, req)
    row = dict(
        id=f"brace_{sides}",
        sides=sides,
        kick_Ns=kick,
        dwell_s=dwell,
        cutoff_s=sol.report["cutoff_s"],
        fuel_kg=sol.report["fuel_kg"],
        work_kJ=sol.report["work_kJ"],
        separation_J=change["separation_work_J"],
        coast_P_error_Ns=change["coast_P_error_Ns"],
        coast_H_error_Nms=change["coast_H_error_Nms"],
        off=sorted(off),
        **report,
    )
    return row, sol, combined | loose, change


def cases(mesh):
    for spec in read(RELEASE / "summary.json"):
        if spec["sides"] and spec["passed"]:
            row = recorded(mesh, spec)
            print(row, flush=True)
            yield row


def verify(mesh, sides, kind=None, *, dwell=1.0, kick=8000.0, settled=False, restore=False):
    off = set()
    attempts = []
    moving = read(RELEASE / f"{kind}_{sides}_8000" / "release.json")["initial"] if kind else None
    refined = moving
    if settled:
        prior = OUT / f"prepare_{kind}" if restore else RELEASE / f"{kind}_on_0"
        main = read(prior / "feedback.json")
        fine = read(prior / "refined.json")
        # Each continuation takes the actual output of the corresponding
        # time step, including its two-second uncontrolled verification.
        moving = main["next_state"]
        refined = fine["next_state"]
    for attempt in range(6):
        row, sol, z, change = staged(mesh, sides, off=off, moving=moving, dwell=dwell, kick=kick)
        if kind:
            row.update(
                id=kind + "_" + sides,
                baseline=kind + "_" + sides + "_8000",
                latch_loss_J=change["latch"]["latch_loss_J"],
            )
        if dwell != 1.0 or kick != 8000.0:
            row.update(id=f"{row['id']}_{dwell:g}s_{kick:g}")
        row["elapsed_s"] = dwell + row["cutoff_s"]
        if settled:
            row["id"] = ("restored_" if restore else "settled_") + row["id"]
            row.update(
                prior=prior.name,
                wait_s=main["cutoff_s"] + main["coast_s"],
                total_elapsed_s=main["cutoff_s"] + main["coast_s"] + row["elapsed_s"],
                total_fuel_kg=main["fuel_kg"] + row["fuel_kg"],
                total_work_kJ=main["work_kJ"] + row["work_kJ"],
            )
        attempts.append(row.copy())
        print(row["id"], row["clear"], row["first_hit"], row["plume_ports"], flush=True)
        if not row["complete"] or not row["plume_ports"] or attempt == 5:
            break
        off.update(row["plume_ports"])
    folder = OUT / row["id"]
    folder.mkdir(parents=True, exist_ok=True)
    check, ref, _, _ = staged(
        mesh, sides, res=2, cut_at=row["cutoff_s"], off=off, moving=refined, dwell=dwell, kick=kick
    )
    row.update({"half_" + k: x for k, x in check.items() if k != "id"})
    row["attempts"] = len(attempts)
    write(folder / "attempts.json", attempts)
    write(folder / "refined.json", ref.report)
    write(folder / "release.json", change)
    if row["clear"] and check["clear"]:
        sol.save(folder)
        np.savez_compressed(folder / "combined.npz", **z)
    write(folder / "status.json", row)
    return row


def restored(mesh):
    """For release only, recover to a known launch shape, then unlock."""
    results = []
    for k in ("stroke", "spin"):
        job = read(RELEASE / f"{k}_on_0" / "input.json")
        job["options"]["closed"] = True
        spec = Trial(f"prepare_{k}", "preparation", k, job, {})
        status = trial(spec, root=OUT, save_series=True)
        if not status["passed"]:
            raise ArithmeticError(status["reason"])
        for sides in ("l", "r", "lr"):
            results.append(verify(mesh, sides, k, settled=True, restore=True))
    return results


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("archive", type=Path)
    p.add_argument(
        "--group",
        choices=("recorded", "braced", "paired", "delayed", "settled", "restored", "all"),
        default="all",
    )
    a = p.parse_args()
    with models_at(a.archive) as archive, TemporaryDirectory() as tmp:
        path = Path(tmp) / "zeong.glb"
        path.write_bytes(archive.read(measurements()["models"]["zeong"]["member"]))
        mesh = mesh_data(path, "zeong")
    OUT.mkdir(exist_ok=True, parents=True)
    if a.group in ("all", "braced"):
        write_rows("braced", [verify(mesh, s) for s in ("l", "r", "lr")], OUT)
    if a.group in ("all", "paired"):
        write_rows(
            "paired", [verify(mesh, s, k) for k in ("stroke", "spin") for s in ("l", "r", "lr")], OUT
        )
    if a.group in ("all", "delayed"):
        write_rows(
            "delayed",
            [verify(mesh, s, k, dwell=4.0) for k in ("stroke", "spin") for s in ("l", "r", "lr")],
            OUT,
        )
    if a.group in ("all", "settled"):
        write_rows(
            "settled",
            [verify(mesh, s, k, settled=True) for k in ("spin", "stroke") for s in ("l", "r", "lr")],
            OUT,
        )
    if a.group in ("all", "restored"):
        write_rows("restored", restored(mesh), OUT)
    if a.group in ("all", "recorded"):
        write_rows("recorded", list(cases(mesh)), OUT)


if __name__ == "__main__":
    main()
