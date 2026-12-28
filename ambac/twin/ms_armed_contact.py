"""Continue an actual unlock through contact with the forearm adapter.

Both free bases, the retained 21-axis plant and the released plate share a
single MuJoCo constraint solve. No impulse is prescribed. The controller
still sees the carrier and drives only its joints, even during contact.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from ..dynamics import motor_effort
from ..simulate import _CALLBACK_LOCK
from .build import num, write
from .common import D2R
from .contact import Ledger
from .controller import Request, Snapshot, record_state
from .flight import norm
from .ms_armed import OUT, Trial, controller, rig
from .ms_inputs import UNPACKED
from .ms_trials import read
from .payload import motion, update
from .state_study import write_rows


def coupled(carrier, packet, shape):
    """Keep the calibrated inertia in either collision approximation."""
    p = carrier.plant
    xml = ET.fromstring(p.xml)
    world, pairs = xml.find("worldbody"), xml.find("contact")
    targets = [g.attrib["name"] for g in world.iter("geom")]
    rule = pairs.find("pair").attrib
    body = ET.SubElement(world, "body", name="free_plate")
    ET.SubElement(body, "freejoint")
    dims = np.asarray(packet["size_m"])
    mass = packet["mass_kg"]
    np.testing.assert_allclose(dims, p.plate["size_m"], rtol=0, atol=1e-10)
    inertia = mass / 12 * (dims @ dims - dims**2)
    ET.SubElement(body, "inertial", pos="0 0 0", mass=str(mass), diaginertia=num(inertia))

    def geometry(name, kind, half, center, **kw):
        ET.SubElement(
            body,
            "geom",
            name=name,
            type=kind,
            size=num(half),
            pos=num(center),
            contype="0",
            conaffinity="0",
            **kw,
        )
        for target in targets:
            ET.SubElement(pairs, "pair", rule | dict(geom1=target, geom2=name))

    if shape == "box":
        geometry("plate", "box", dims / 2, [0, 0, 0])
    elif shape == "boss":
        # Approximate the actual low point by the measured circular pad.
        # Inset the rest of the back face by 30 cm. Both solids are
        # collision shapes only. No mass is relocated to the pad.
        depth = 0.30
        offset = np.asarray(p.plate["mount_to_center_m"])
        center = [-offset[0], (depth - dims[1]) / 2, -offset[2]]
        geometry(
            "pad",
            "cylinder",
            [p.plate["connector_radius_m"], depth / 2],
            center,
            quat="0.70710678118655 -0.70710678118655 0 0",
        )
        geometry("plate", "box", (dims - [0, depth, 0]) / 2, [0, depth / 2, 0])
    else:
        raise ValueError("Select boss or box contact")
    model = mj.MjModel.from_xml_string(ET.tostring(xml, encoding="unicode"))
    if model.nv != p.model.nv + 6 or model.nq != p.model.nq + 7:
        raise ValueError("Unexpected number of free joints")
    return model


def initialize(spec, record, shape):
    if not spec.released:
        raise ValueError("This continuation requires an unlock")
    req = Request.parse(dict(state=record["state"], options=dict(self_contact="allow", supply="native")))
    craft = req.craft
    if craft.name != spec.profile or craft.right_hand != spec.hand or craft.left_shield_kg:
        raise ValueError("Incompatible post-release state")
    packet = record["shield"]
    if packet["mass_kg"] != spec.shield_kg:
        raise ValueError("Wrong shield mass")
    core = craft.vehicle("native")
    start = Snapshot.start(req, core)
    m = coupled(craft, packet, shape)
    d = mj.MjData(m)
    d.qpos[:] = np.r_[start.pos, packet["com_m"], packet["attitude_wxyz"]]
    d.qvel[:] = np.r_[start.vel, packet["velocity_m_s"], np.asarray(packet["omega_body_deg_s"]) * D2R]
    update(m, d)
    np.testing.assert_allclose(d.subtree_linvel[1], record["state"]["velocity_m_s"], atol=1e-10)
    np.testing.assert_allclose(
        d.energy[1], record["after_energy_J"] + record["released_energy_J"], atol=1e-6
    )
    if d.ncon:
        raise ValueError("Unexpected contact at the split")
    return craft, core, m, d


def schedule(t0, cut, end, level):
    # A 1 ms output grid, much smaller integration steps while the two
    # latch faces are close. Halve every step on the verification pass.
    if level not in (1, 2, 4):
        raise ValueError("Choose a refinement of 1, 2 or 4")
    segments = []
    for a, b, h in (
        (t0, min(t0 + 0.30, cut), 0.00010),
        (min(t0 + 0.30, cut), cut, 0.00050),
        (cut, end, 0.001),
    ):
        if b <= a:
            continue
        h /= level
        times = np.linspace(a, b, round((b - a) / h) + 1)
        np.testing.assert_allclose(np.diff(times), h, atol=1e-13)
        segments.append((times, h, round(0.001 / h)))
    return segments


def solve(src, shape, level=1):
    spec = Trial(**read(src / "input.json"))
    record = read(src / "event.json")
    craft, core, m, d = initialize(spec, record, shape)
    with TemporaryDirectory() as tmp:
        crafts, plants = rig(spec, Path(tmp))
        cmd = controller(plants, crafts[0].q, spec)
    start, duration = cmd["start"], cmd["duration"]
    cut = start + duration
    t0 = start + duration / 2 + cmd["release_offset_s"]
    end = cut + cmd["coast"]
    expected = motion(cmd["q"], cmd["rates"], np.array([t0]), start, duration)
    np.testing.assert_allclose(d.qpos[7:-7], expected.q[0], rtol=0, atol=1e-6)
    np.testing.assert_allclose(d.qvel[6:-6], expected.dq[0], rtol=0, atol=1e-6)
    d.time = t0
    law = craft.contact_law
    ledger = Ledger(SimpleNamespace(m=m, range=core.range, contact_law=law))
    mass = np.empty((m.nv, m.nv))
    motion_work = positive_work = passive = peak = 0.0
    sub = 0
    # A body wrench reconstructed from the contacts can be checked against
    # the exact change of linear momentum of the free plate.
    samples = []
    plate_id = m.body("free_plate").id
    index = m.geom_bodyid == plate_id

    def sample():
        update(m, d)
        samples.append(
            (
                float(d.time),
                d.qpos.copy(),
                d.qvel.copy(),
                d.subtree_linvel[1].copy(),
                d.subtree_linvel[0] * m.body_subtreemass[0],
                d.subtree_angmom[0].copy(),
                float(d.energy[1]),
                ledger.impulse[index].sum(0),
                ledger.work,
                motion_work,
                positive_work,
                passive,
            )
        )

    def servo(m, d):
        nonlocal sub, peak, motion_work, positive_work, passive
        w = weights[sub]
        if active:
            j = 2 * i + (0, 1, 1, 2)[sub]
            vel = d.qvel[6:-6]
            acc = ref.ddq[j] + 40 * (ref.dq[j] - vel) + 400 * (ref.q[j] - d.qpos[7:-7])
            # Before the constraint solve, the two free bases are disjoint
            # blocks in M. Entries belonging to the plate are never actuated.
            target[:-6] = acc
            tau = motor_effort(m, d, target, mass)[: m.nu]
            peak = max(peak, float(np.max(abs(tau) / core.effort)))
            d.ctrl[:] = np.clip(tau, -core.effort, core.effort)
            power = vel * d.ctrl
            motion_work += w * float(power.sum())
            positive_work += w * float(np.maximum(power, 0).sum())
        passive += w * float(d.qfrc_passive @ d.qvel)
        if d.nefc:
            mj.mj_fwdActuation(m, d)
            mj.mj_fwdAcceleration(m, d)
            mj.mj_fwdConstraint(m, d)
            ledger.collect(d, w)
        sub += 1

    target = np.zeros(m.nv - 6)
    with _CALLBACK_LOCK:
        previous = mj.get_mjcb_control()
        try:
            mj.set_mjcb_control(servo)
            sample()
            for times, h, stride in schedule(t0, cut, end, level):
                m.opt.timestep = h
                weights = np.array([1.0, 2.0, 2.0, 1.0]) * h / 6
                active = times[0] < cut
                if active:
                    ref = motion(
                        cmd["q"],
                        cmd["rates"],
                        np.linspace(times[0], times[-1], 2 * len(times) - 1),
                        start,
                        duration,
                    )
                else:
                    d.ctrl.fill(0.0)
                for i in range(len(times) - 1):
                    sub = 0
                    mj.mj_step(m, d)
                    if sub != 4:
                        raise ArithmeticError("Expected a four-stage integration")
                    if (i + 1) % stride == 0:
                        sample()
        finally:
            mj.set_mjcb_control(previous)
    if np.any(d.warning.number):
        raise ArithmeticError("MuJoCo warning")
    keys = "t qpos qvel velocity P H energy impulse contact_work work positive passive".split()
    z = {k: np.asarray(v) for k, v in zip(keys, zip(*samples, strict=True), strict=True)}
    np.testing.assert_allclose(z["t"], np.linspace(t0, end, len(samples)), atol=1e-9, rtol=0)
    return summary(z, spec, craft, core, shape, level, ledger, peak), z


def summary(z, spec, craft, core, shape, level, ledger, peak):
    v = z["velocity"]
    u = z["qvel"][:, -6:-3]
    P = spec.shield_kg * u + core.mass * v
    J = z["impulse"]
    np.testing.assert_allclose(P, z["P"], atol=1e-8)
    mech = z["energy"] - z["work"] - z["contact_work"] - z["passive"]
    contacts = ledger.summary()
    events = contacts["episodes"]
    base = {"qpos": z["qpos"][:, :-7], "qvel": z["qvel"][:, :-6]}
    report = dict(
        offset_ms=spec.offset_ms,
        shape=shape,
        refinement=level,
        release_s=float(z["t"][0]),
        first_contact_s=events[0]["start_s"] if events else None,
        contact_Ns=float(norm(J[-1])),
        normal_Ns=contacts["normal_Ns"],
        depth_mm=1000 * contacts["max_depth_m"],
        contact_J=contacts["work_J"],
        carrier_delta_m_s=float(norm(v[-1] - v[0])),
        final_speed_m_s=float(norm(v[-1])),
        final_shield_m_s=float(norm(u[-1])),
        final_deg=Rotation.from_quat(z["qpos"][-1, 3:7], scalar_first=True).magnitude() / D2R,
        final_deg_s=float(norm(z["qvel"][-1, 3:6])) / D2R,
        peak_torque_ratio=peak,
        peak_rate_ratio=float(np.max(abs(z["qvel"][:, 6:-6]) / core.speed)),
        balance_Ns=float(norm(P - P[0]).max()),
        balance_Nms=float(norm(z["H"] - z["H"][0]).max()),
        balance_J=float(abs(mech - mech[0]).max()),
        check_shield_Ns=float(norm(spec.shield_kg * (u - u[0]) - J).max()),
        check_carrier_Ns=float(norm(core.mass * (v - v[0]) + J).max()),
        final_velocity_m_s=v[-1].tolist(),
        final_shield_velocity_m_s=u[-1].tolist(),
        contact=contacts,
        next_state=record_state(craft, base, -1),
    )
    pose = z["qpos"][-1, -7:]
    report["free_shield"] = dict(
        mass_kg=spec.shield_kg,
        com_m=pose[:3].tolist(),
        attitude_wxyz=pose[3:].tolist(),
        velocity_m_s=u[-1].tolist(),
        omega_body_deg_s=(z["qvel"][-1, -3:] / D2R).tolist(),
    )
    report["passed"] = bool(
        max(report[k] for k in ("balance_Ns", "balance_Nms", "check_shield_Ns", "check_carrier_Ns"))
        < 1e-3
        and report["balance_J"] < 0.01
        and report["peak_torque_ratio"] <= 1
        and report["peak_rate_ratio"] <= 1
        and report["contact_J"] <= 1e-4
        and max(contacts["limit_depth_deg"], default=0) == 0
        and (not events or events[-1]["end_s"] < z["t"][-1] - 0.001)
    )
    return report


def audit_contact(spec, z, archive):
    """Retain timings of shell contacts separately from the compliant load."""
    from .condition import assemble
    from .ms_armed_mesh import Survey

    armed = assemble(spec.profile, physical=True, right_hand=spec.hand, left_shield_kg=spec.shield_kg)
    survey = Survey(archive, spec.item, armed, armed.vehicle("native"))
    return survey.check(z, {}, detached=True)


def run_one(task):
    src, folder, shape, level, archive = task
    report, z = solve(src, shape, level)
    folder.mkdir(parents=True, exist_ok=True)
    if level == 2:
        # The feedback controller consumes carrier and shield coordinates
        # separately. Split the arrays after integration, never during contact.
        z["shield"], z["qpos"] = z["qpos"][:, -7:], z["qpos"][:, :-7]
        z["twist"], z["qvel"] = z["qvel"][:, -6:], z["qvel"][:, :-6]
        if archive and report["offset_ms"] == -80:
            report["surface"] = audit_contact(Trial(**read(src / "input.json")), z, archive)
            if set(report["surface"]["contacts"]) - {"shield/adapter"}:
                raise ValueError("Additional surface contact outside the studied interface")
        np.savez_compressed(folder / "flight.npz", **z)
    write(folder / "result.json", report)
    print(folder.name, report["passed"], round(report["contact_Ns"], 3), flush=True)
    return {k: v for k, v in report.items() if not isinstance(v, (list, dict))}


def recover(task):
    from .ms_armed_stop import feedback

    src, root, dest, archive, action = task
    data = read(root / "result.json")
    if not data["passed"] or not data["contact"]["count"]:
        raise ValueError("Use the measured end state of a resolved contact")
    spec = Trial(**read(src / "input.json"))
    return feedback(root, dest, archive, spec, data["next_state"], data["free_shield"], 0.0, action)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=6)
    p.add_argument("--archive", type=Path, default=UNPACKED)
    p.add_argument("--study", type=Path, default=OUT)
    p.add_argument("--output", type=Path)
    p.add_argument("--contact-only", action="store_true", help="Skip subsequent plume-audited feedback")
    opt = p.parse_args()
    dest = opt.output or (opt.study / ("contact_only" if opt.contact_only else "recontact"))
    tasks = []
    follow = []
    for offset in (-80, -40, 0):
        src = opt.study / "timing" / f"offset{offset:+04d}"
        for shape in ("box", "boss"):
            for level in (1, 2, 4) if offset == -80 else (1, 2):
                folder = dest / f"{shape}{offset:+04d}_{level}"
                tasks.append((src, folder, shape, level, None if opt.contact_only else opt.archive))
                if level == 2 and offset == -80:
                    for action in ("correct", "stop"):
                        out = dest / "feedback" / f"{shape}_{action}"
                        follow.append((src, folder, out, opt.archive, action))
    with ProcessPoolExecutor(opt.workers) as pool:
        rows = list(pool.map(run_one, tasks))
        write_rows("summary", rows, dest)
        if not all(r["passed"] for r in rows):
            raise SystemExit("Check post-contact balances and hardware limits")
        if not opt.contact_only:
            rows = [
                dict(shape=t[1].name.split("-")[0], **r)
                for t, r in zip(follow, pool.map(recover, follow), strict=True)
            ]
            write_rows("summary", rows, dest / "feedback")
            if not all(r["coarse_pass"] and r["refined_pass"] for r in rows):
                raise SystemExit("Inspect plume and state residuals of contact recovery")


if __name__ == "__main__":
    main()
