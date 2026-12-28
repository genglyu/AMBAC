"""Release MSN-02 forearm units at their socket while retaining both elbows.

Ideal, instantaneous transition. The separated unit inherits its own velocity
and angular velocity. An optional interface impulse has an exactly opposite
reaction on the surviving arm. No tether force or later interaction between
free units and carrier is included. Flight validation concerns the carrier.
"""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from .build import write
from .common import D2R
from .condition import assemble, number
from .controller import Request, Snapshot
from .impact import observe
from .mechanical import aggregate
from .ms_events import snapshot
from .ms_model import FOLDER
from .state_study import Trial, moving, trial, write_rows

OUT = FOLDER / "release"
# Zero impulse is a change in constraints only. The nonzero trial is a
# sensitivity check, not a rating inferred from the coloured rectangles.
CASES = [
    (kind, sides, impulse)
    for kind in ("stroke", "spin")
    for sides, impulse in (
        ("", 0.0),
        ("l", 0.0),
        ("r", 0.0),
        ("lr", 0.0),
        ("l", 8000.0),
        ("r", 8000.0),
        ("lr", 8000.0),
    )
]


def components(plant, side):
    link = "fore_" + side
    parts = plant.parts[link][1:]
    if not parts:
        raise ValueError("No attached forearm unit")
    mass = sum(part["mass"] for part in parts)
    props = aggregate({link: parts}, [], mass)[link]
    centre = np.array(props["com"])
    jets = [p for p in plant.ports if p.link == link and p.name.startswith("hand_")]
    axes = np.array([p.axis for p in jets])
    arms = np.array([p.pos for p in jets]) - centre
    A = np.hstack((axes, np.cross(arms, axes))).T
    if len(jets) != 4 or np.linalg.matrix_rank(A) != 3 or any(p.limit for p in jets):
        raise ArithmeticError("Unexpected forearm outlet mapping")
    return props, jets, A


def release(state, sides, impulse_Ns=0.0, *, centering=0.0):
    """Input axes are the existing public world/rig axes. Return a new public state."""
    if not isinstance(sides, str) or sides not in ("", "l", "r", "lr"):
        raise ValueError("Use l, r or lr")
    impulse = number(impulse_Ns, "impulse_Ns", 0)
    centering = number(centering, "centering", 0, 1)
    if impulse and not sides:
        raise ValueError("No release interface selected")
    req = Request.parse(dict(state=state, options=dict(self_contact="allow", emergency=True)))
    c = req.craft
    base = c.name.partition("_free_")[0]
    if base not in ("zeong_ms", "zeong_ms_wire"):
        raise ValueError("Requires the assembled MSN-02")
    for side in sides:
        if side in c.plant.released or "fore_" + side in c.absent:
            raise ValueError("Selected unit is not attached")
    held = Snapshot.start(req, c.vehicle("native"))
    x, d, M = observe(c, held.pos, held.vel)
    remaining = "".join(s for s in "lr" if s in sides + c.plant.released)
    key = base + ("_free_" + remaining if remaining else "")
    fractions = {k: v for k, v in c.fractions.items() if not (k.startswith("hand_") and k[-1] in sides)}
    post = assemble(key, joints=c.joints, ports=fractions, physical=True, emergency=True)
    m = post.plant.model
    _, after, A = observe(post, x.pos, x.vel)
    if [j.name for j in c.table] != [j.name for j in post.table]:
        raise ArithmeticError("Release must retain the elbow state")
    Q = np.zeros(m.nv)
    P, H = np.zeros(3), np.zeros(3)
    mass = energy = work = 0.0
    packets = {}
    for side in sides:
        link = "fore_" + side
        props, jets, B = components(c.plant, side)
        i = c.plant.model.body(link).id
        R = d.xmat[i].reshape(3, 3)
        com = d.xpos[i] + R @ props["com"]
        cfg = c.plant.scan["mounts"][side]
        point = d.xpos[i] + R @ (np.array(cfg["seat_m"]) - c.plant.pivots["elbow_" + side])
        jp, jw = np.empty((2, 3, m.nv))
        mj.mj_jac(c.plant.model, d, jp, jw, com, i)
        v, w = jp @ x.vel, jw @ x.vel
        J = impulse * (R @ cfg["axis"])
        seat = point.copy()
        if centering:
            n = R @ cfg["axis"]
            offset = com - point
            point += centering * (offset - n * (offset @ n))
            if np.linalg.norm(point - seat) >= cfg["pin_radius_m"]:
                raise ValueError("The release impulse would miss the pin")
        I = R @ props["inertia"] @ R.T
        u = v + J / props["mass"]
        spin = w + np.linalg.solve(I, np.cross(point - com, J))
        # Same interface point, equal and opposite impulses.
        mj.mj_applyFT(m, after, -J, np.zeros(3), point, m.body(link).id, Q)
        p = props["mass"] * u
        h = I @ spin + np.cross(com - x.com, p)
        P += p
        H += h
        mass += props["mass"]
        energy += 0.5 * (u @ p + spin @ I @ spin)
        work += 0.5 * ((u + v) @ J + (w + spin) @ np.cross(point - com, J))
        packets[side] = dict(
            mass_kg=props["mass"],
            com_m=com.tolist(),
            velocity_m_s=u.tolist(),
            rotation_wxyz=Rotation.from_matrix(R).as_quat(scalar_first=True).tolist(),
            omega_world_deg_s=(spin / D2R).tolist(),
            inertia_local_kgm2=props["inertia"],
            seat_world_m=seat.tolist(),
            **({"impulse_world_m": point.tolist()} if centering else {}),
            applied_Ns=J.tolist(),
            port_names=[j.name for j in jets],
            wrench_local_per_N=B.tolist(),
            rank=int(np.linalg.matrix_rank(B)),
            P_Ns=p.tolist(),
            H_about_old_COM_Nms=h.tolist(),
        )
    velocity = x.vel + np.linalg.solve(A, Q)
    work += 0.5 * (velocity + x.vel) @ Q
    y, _, _ = observe(post, x.pos, velocity)
    p = post.plant.gross * y.v
    h = y.H + np.cross(y.com - x.com, p)
    errors = dict(
        mass_error_kg=abs(post.plant.gross + mass - c.plant.gross),
        P_error_Ns=float(np.linalg.norm(p + P - c.plant.gross * x.v)),
        H_error_Nms=float(np.linalg.norm(h + H - x.H)),
        energy_error_J=float(abs(0.5 * (velocity @ A @ velocity - x.vel @ M @ x.vel) + energy - work)),
    )
    if max(errors.values()) > 1e-5:
        raise ArithmeticError(f"Bad socket transition {errors}")
    output = dict(
        **post.snapshot(y.q, y.dq),
        **({"nozzle_axes": req.nozzle_axes.copy()} if req.nozzle_axes is not None else {}),
        **({"rear_deploy": True} if req.rear_deploy else {}),
        **({"plume_used": req.plume_used.copy()} if req.plume_used is not None else {}),
        attitude_wxyz=y.R.as_quat(scalar_first=True).tolist(),
        omega_body_deg_s=(y.w / D2R).tolist(),
        com_m=y.com.tolist(),
        velocity_m_s=y.v.tolist(),
    )
    # Round-trip through the public input convention. Never inherit the
    # pre-separation COM velocity or silently zero a joint velocity.
    request = Request.parse(dict(state=output, options=dict(self_contact="allow", emergency=True)))
    back = Snapshot.start(request, post.vehicle("native"))
    np.testing.assert_allclose(np.r_[back.pos, back.vel], np.r_[y.pos, y.vel], atol=1e-10, rtol=0)
    return dict(
        state=output,
        initial=req.export()["state"],
        units=packets,
        impulse_each_Ns=impulse,
        before_kg=c.plant.gross,
        after_kg=post.plant.gross,
        removed_kg=mass,
        separation_work_J=float(work),
        com_jump_m=(y.com - x.com).tolist(),
        carrier_delta_v_m_s=(y.v - x.v).tolist(),
        base_delta_omega_deg_s=((y.w - x.w) / D2R).tolist(),
        before_H_Nms=x.H.tolist(),
        carrier_H_Nms=y.H.tolist(),
        **errors,
    )


def one(spec):
    kind, sides, impulse = spec
    name = f"{kind}_{sides or 'on'}_{int(impulse)}"
    if kind == "stroke":
        t, state = snapshot("zeong")
    else:
        t, state = 0.0, moving("zeong", "intact")["state"]
        state["vehicle"] = "zeong_ms"
    change = release(state, sides, impulse)
    folder = OUT / name
    folder.mkdir(parents=True, exist_ok=True)
    write(folder / "release.json", change)
    job = dict(
        state=change["state"], options=dict(supply="native", self_contact="allow", emergency=True)
    )
    row = trial(Trial(name, "hand", kind, job, {}), root=OUT, save_series=True)
    row.update(
        sides=sides,
        record_s=t,
        impulse_each_Ns=impulse,
        remaining_kg=change["after_kg"],
        com_shift_m=float(np.linalg.norm(change["com_jump_m"])),
        speed_change_m_s=float(np.linalg.norm(change["carrier_delta_v_m_s"])),
        base_spin_change_deg_s=float(np.linalg.norm(change["base_delta_omega_deg_s"])),
        pre_H_Nms=float(np.linalg.norm(change["before_H_Nms"])),
        post_H_Nms=float(np.linalg.norm(change["carrier_H_Nms"])),
        **{"jump_" + k: v for k, v in change.items() if "_error_" in k},
    )
    write(folder / "status.json", row)
    return row


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--workers", type=int, default=4)
    cli.add_argument("--input", type=Path)
    cli.add_argument("--sides", choices=("l", "r", "lr"), default="l")
    cli.add_argument("--impulse", type=float, default=0.0)
    cli.add_argument("--output", type=Path)
    a = cli.parse_args()
    if a.input is not None:
        if not a.output or a.input.resolve() == a.output.resolve():
            cli.error("Specify a separate --output JSON")
        data = json.loads(a.input.read_text())
        a.output.parent.mkdir(parents=True, exist_ok=True)
        write(a.output, release(data.get("state", data), a.sides, a.impulse))
    else:
        with ProcessPoolExecutor(a.workers) as pool:
            rows = list(pool.map(one, CASES))
        write_rows("summary", rows, OUT)


if __name__ == "__main__":
    main()
