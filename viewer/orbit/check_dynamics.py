"""Recompute free flight from joint rates and valve inputs in MuJoCo.

The URDF-backed mass matrix, angular momentum matrix, bias forces, COM
and site frames are independent of the browser kinematics. The replay
retains the 120 Hz input schedule at both integration resolutions.
"""

import argparse
import json
import math
import subprocess
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from ambac.twin.condition import assemble
from ambac.twin.installed import FOLDER
from ambac.twin.motor_power import budget, usage
from ambac.twin.outfit import SHIELD_KG


def direction(p, x, y):
    unit = np.asarray(p["dir"])
    unit /= np.linalg.norm(unit)
    lip = np.asarray(p["lip"])
    mode = p["drive"]
    if mode in {"bell", "skirt"}:
        f = np.array([x, y, 1.0])
        f /= np.linalg.norm(f)
        if mode == "bell":
            axis = np.cross(unit, f)
            origin = np.asarray(p["pivot"])
            angle = np.arccos(np.clip(unit @ f, -1, 1))
            if angle > 0:
                lip = origin + Rotation.from_rotvec(axis * angle / np.linalg.norm(axis)).apply(
                    lip - origin
                )
    elif mode == "pitch":
        f = Rotation.from_rotvec([0, x, 0]).apply(unit)
    elif mode == "hand":
        side = np.cross(unit, [0, 1, 0])
        side /= np.linalg.norm(side)
        f = unit + x * side + y * np.cross(unit, side)
        f /= np.linalg.norm(f)
    else:
        assert x == y == 0
        f = unit
    return f, lip


def audit_valves(tape, src):
    """Rebuild the operating envelope from measured axes and delivered newtons."""
    dt = tape["dt"]
    assert dt == 1 / 120
    left, cooling = 2.0, False
    used = recovered = peak = above = slew = tilt = 0.0
    active_bells = 0
    previous = [[0.0, 0.0] for _ in src["ports"]]
    for tick, (_, commands, _, angles) in enumerate(tape["actions"]):
        peak_allowed = tape["code"] in ("WQ", "dash", "roll", "look") or (
            tape["code"] == "park" and tick < 510
        )
        jets = {name: (value, x, y) for name, value, x, y in commands}
        assert len(jets) == len(commands)
        load = hull = rcs = 0.0
        hands = dict.fromkeys(src["hands"], 0.0)
        for p, (x, y), (x0, y0) in zip(src["ports"], angles, previous, strict=True):
            mode = p["drive"]
            if mode == "fixed":
                assert x == y == 0
            else:
                limit = math.radians(p["cone"])
                assert math.hypot(x, y) <= (limit if mode == "pitch" else math.tan(limit)) + 1e-8
                ratio = math.hypot(x - x0, y - y0) / (dt * math.radians(p["speed"]))
                assert ratio <= 1 + 1e-8
                slew = max(slew, ratio)
            if mode == "bell":
                tilt = max(tilt, math.degrees(math.atan(math.hypot(x, y))))
            if p["name"] not in jets:
                continue
            value, u, v = jets.pop(p["name"])
            assert (u, v) == (x, y) and value > 0
            if mode == "bell":
                active_bells += 1
                for a, b in ((x, y), (x0, y0)):
                    gap = a - math.tan(math.radians(p["pitchMin"]))
                    assert gap >= -1e-8 and abs(b) <= p["sideSlope"] + gap * p["sideGain"] + 1e-8
            elif mode == "pitch":
                assert y == 0 and max(x, x0) <= math.radians(p["pitchMax"]) + 1e-8
            load = max(load, value / p["cap"])
            if p["feed"] in hands:
                hands[p["feed"]] += value
            else:
                hull += value
            if p["aux"]:
                rcs += value
        assert not jets
        previous = angles
        load = max(
            load,
            hull / src["supply"],
            rcs / src["manifold"],
            *(v / src["hands"][k] for k, v in hands.items()),
        )
        peak = max(peak, load)
        if load > 1 + 1e-10:
            assert peak_allowed and not cooling and load <= 3 + 1e-10
            spent = (load - 1) * dt / 2
            above += dt
            used += spent
            left -= spent
            assert left >= -1e-9
            if left < 1e-10:
                cooling, left = True, 0.0
        else:
            before = left
            left = min(2, left + dt / 4)
            if left >= 2 - 1e-10:
                cooling, left = False, 2.0
            recovered += left - before
    result = dict(
        remaining_s=left, used_s=used, recovered_s=recovered, above_rated_s=above, maximum=peak
    )
    actual = tape["finish"]["burst"]
    assert actual["cooling"] == cooling
    assert all(abs(actual[k] - v) < 1e-8 for k, v in result.items())
    return dict(**result, slew_fraction=slew, tilt_deg=tilt, active_bells=active_bells)


def replay(m, ports, tape, split, limits):
    d = mj.MjData(m)
    total = m.body_mass.sum()
    A = np.empty((3, m.nv))
    matrix = np.empty((m.nv, m.nv))
    F = np.empty(m.nv)
    q = np.array(tape["q"], dtype=float)
    X, V, H, w = np.zeros((4, 3))
    R = Rotation.identity()
    dt = tape["dt"]
    steps = 0
    peak = single = work = worst = impulse = 0.0
    streak = 0
    before = np.zeros_like(q)

    def pose(q):
        d.qpos[7:] = q
        mj.mj_fwdPosition(m, d)
        mj.mj_angmomMat(m, d, A, 1)

    def spin(H, U, rates):
        return np.linalg.solve(A[:, 3:6], U.inv().apply(H) - A[:, 6:] @ rates)

    def loads(active):
        for b, f, lip in active:
            mat = d.xmat[b].reshape(3, 3)
            yield b, mat @ f, d.xpos[b] + mat @ lip

    for tick, (rates, commands, tau, _) in enumerate(tape["actions"]):
        active = []
        for name, N, x, y in commands:
            p = ports[name]
            site = m.site(name)
            b = int(site.bodyid[0])
            assert m.body(b).name == p["mount"]
            # The tighter per-tick and per-feed checks run in audit_valves.
            assert 0 < N <= 3 * p["cap"] + 1e-7
            impulse += N * dt
            axis, lip = direction(p, x, y)
            active.append((b, N * axis, lip))
        after = np.asarray(rates)
        a = (after - before) / dt
        if split == 1:
            d.qpos[7:] = q
            d.qvel[3:6] = w
            d.qvel[6:] = before
            mj.mj_forward(m, d)
            mj.mj_fullM(m, d, matrix)
            F.fill(0)
            for b, f, at in loads(active):
                mj.mj_applyFT(m, d, f, np.zeros(3), at, b, F)
            bias = d.qfrc_bias - F
            root = np.linalg.solve(matrix[:6, :6], -bias[:6] - matrix[:6, 6:] @ a)
            effort = matrix[6:] @ np.r_[root, a] + bias[6:]
            peak_w, share = usage(limits, effort, before, after)
            if share > 1 + 1e-8:
                streak += 1
            work += dt * np.maximum(effort * (before + after) / 2, 0).sum()
            peak = max(peak, float(peak_w.sum()))
            single = max(single, float(peak_w.max()))
            worst = max(worst, float(np.max(np.abs(effort - tau))))
        # Derive the local step from the independent input schedule.
        # The servo and power audit remain on the original 120 Hz clock.
        coast = (
            tape["code"] == "park"
            and tick >= 510
            and not active
            and (np.any(before) or np.any(after))
            and all(p["drive"] == "fixed" for p in ports.values())
        )
        substeps = split * (4 if coast else 1)
        steps += substeps
        h = dt / substeps
        for k in range(substeps):
            start = before + a * (k * h)
            mid = start + 0.5 * h * a
            orientation = R * Rotation.from_rotvec(0.5 * h * w)
            pose(q + 0.5 * h * (start + 0.25 * h * a))
            linear, angular = np.zeros((2, 3))
            for _, f, at in loads(active):
                linear += f
                angular += np.cross(at - d.subtree_com[1], f)
            dp = h * orientation.apply(linear) / total
            dl = h * orientation.apply(angular)
            R = R * Rotation.from_rotvec(h * spin(H + 0.5 * dl, orientation, mid))
            X += h * (V + 0.5 * dp)
            V += dp
            H += dl
            q += h * mid
            pose(q)
            w = spin(H, R, start + h * a)
        before = after
    end = tape["finish"]
    err = (Rotation.from_quat(end["xyzw"]).inv() * R).magnitude()
    result = dict(
        steps=steps,
        q_rad=float(np.max(np.abs(q - end["q"]))),
        attitude_deg=float(np.rad2deg(err)),
        rate_rad_s=float(np.linalg.norm(w - end["w"])),
        mass_kg=float(total),
        position_m=float(np.linalg.norm(X - end["xyz"])),
        velocity_m_s=float(np.linalg.norm(V - end["gain"])),
        momentum_Nms=float(np.linalg.norm(H - end["momentum"])),
        impulse_Ns=abs(impulse - end["impulse"]),
    )
    if split == 1:
        result.update(
            torque_Nm=worst,
            work_J=abs(work - end["work"]),
            peak_W=abs(peak - end["peak"]),
            single_W=abs(single - end["single"]),
            violations=streak,
        )
    return result


def check(job):
    file, src, generator = job
    tape = json.loads(file.read_text())
    key = tape["key"]
    assert sha256((FOLDER / key / (key + ".urdf")).read_bytes()).hexdigest() == tape["urdf"]
    gear = {
        "rx78": dict(loadout="rifle", left_shield_kg=SHIELD_KG),
        "zaku": dict(loadout="launcher"),
    }.get(key, {})
    m = assemble(key, physical=True, **gear).vehicle().m
    valves = audit_valves(tape, src)
    ports = {p["name"]: p for p in src["ports"]}
    record = [replay(m, ports, tape, n, budget(generator / 1e3)) for n in (1, 2)]
    return file.stem, (record, valves)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--saved", action="store_true")
    parser.add_argument("--jobs", type=int, default=6)
    args = parser.parse_args()
    args.folder.mkdir(parents=True, exist_ok=args.saved)
    fleet = json.loads(args.source.read_text())["vehicles"]
    if not args.saved:
        procs = [
            subprocess.Popen(["node", Path(__file__).with_suffix(".mjs"), args.source, key, args.folder])
            for key in fleet
        ]
        assert all(p.wait() == 0 for p in procs)
    jobs = []
    for key, src in fleet.items():
        for code in [
            "turn",
            "fast",
            "pure",
            "W",
            "S",
            "WQ",
            "example",
            "oblique",
            "large",
            "dash",
            "roll",
            "look",
            *(["park"] if key in ("ball", "oggo") else []),
        ]:
            jobs.append(
                (
                    args.folder / f"{key}-{code}.json",
                    {k: src[k] for k in ("ports", "hands", "supply", "manifold")},
                    src["motors"]["generator_W"],
                )
            )
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        pairs = dict(pool.map(check, jobs))
    out = {k: v[0] for k, v in pairs.items()}
    valves = {k: v[1] for k, v in pairs.items()}
    (args.folder / "valves.json").write_text(json.dumps(valves, allow_nan=False, indent=2) + "\n")
    (args.folder / "audit.json").write_text(json.dumps(out, allow_nan=False, indent=2) + "\n")
    for i, title in enumerate(("matched step", "half step")):
        stats = {k: max(x[i][k] for x in out.values()) for k in next(iter(out.values()))[i]}
        print(title, len(out), stats)
    for sample, finer in out.values():
        assert max(sample["position_m"], sample["velocity_m_s"], sample["attitude_deg"]) < 1e-6
        assert max(sample[k] for k in ("peak_W", "single_W", "torque_Nm", "work_J")) < 0.001
        assert not sample["violations"]
        assert finer["attitude_deg"] < 0.01
        assert max(finer["position_m"], finer["velocity_m_s"]) < 0.002


if __name__ == "__main__":
    main()
