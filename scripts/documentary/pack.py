"""Pack measured states, inertial geometry and time-aligned telemetry for the film."""

import csv
import json
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from ambac.twin.controller import Request
from ambac.twin.design_data import DATA, ORDER
from ambac.twin.ms_propulsion import RATIO
from ambac.twin.ms_view import export

ROOT = Path(__file__).resolve().parents[2]
R = ROOT / "results"
MS = R / "twin/profiles/ms"
DEST = R / "film/replay"
E = R / "film/experiment/graded"
F = R / "film/fleet"


def save(tag, content):
    (DEST / f"{tag}.json").write_text(
        json.dumps(content, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
    )


def read(file):
    return json.loads(file.read_text())


def table(file):
    with file.open() as f:
        return list(csv.DictReader(f))


def arr(x, n=6):
    return np.array(x).round(n).tolist()


def indexes(t, hz=45):
    length = max(5, round((t[-1] - t[0]) * hz))
    return np.unique(np.linspace(0, len(t) - 1, length + 1).round().astype(int))


def mech(k, path, xml, ratings=None, *, writer=save):
    """Forward kinematics only. Read joint and base states from actual rollouts."""
    m = mj.MjModel.from_xml_path(str(xml))
    d = mj.MjData(m)
    z = np.load(path)
    t = z["t"]
    idx = indexes(t, 80 if k == "wheel" else 45)
    bodies = []
    centers = []
    for q in z["qpos"][idx]:
        d.qpos[:] = q
        mj.mj_fwdPosition(m, d)
        bodies.append(np.column_stack((d.xpos[1:], d.xquat[1:])))
        centers.append(d.subtree_com[1].copy())
    if "com" in z:
        np.testing.assert_allclose(centers, z["com"][idx], atol=1.0e-4)
    geom = []
    for i in range(m.ngeom):
        body = int(m.geom_bodyid[i] - 1)
        if body < 0:
            continue
        ty = int(m.geom_type[i])
        mat = int(m.geom_matid[i])
        color = m.mat(mat).name if mat >= 0 else m.body(body + 1).name
        geom.append(
            dict(
                kind=ty,
                body=body,
                pos=arr(m.geom_pos[i]),
                quat=arr(m.geom_quat[i]),
                size=arr(m.geom_size[i]),
                paint=color,
            )
        )
    q = z["qpos"][idx]
    vel = z["qvel"][idx]
    dat = dict(
        geometry=geom,
        body=arr(bodies),
        com=arr(centers),
        t=arr(t[idx]),
        end=float(t[-1]),
        Q=arr(q[:, 3:7]),
        angles=arr(np.degrees(q[:, 7:]), 3),
        omega=arr(np.degrees(vel[:, 3:6]), 5),
        speed=arr(np.degrees(np.linalg.norm(vel[:, 3:6], axis=1))),
        H=arr(z["H"][idx] * 0.001),
        yaw=arr(Rotation.from_quat(q[:, 3:7], scalar_first=True).as_euler("ZYX", degrees=True)[:, 0]),
    )
    if "tau" in z:
        dat["tau"] = arr(z["tau"][idx] * 0.001, 5)
    if "integral" in z:
        dat.update(work=arr(z["integral"][idx, 9] * 0.001, 5))
    if "jet_force" in z:
        dat.update(
            f=arr(z["jet_force"][idx].reshape(len(idx), -1, 3), 4),
            nozzles=arr(z["jet_position"][idx].reshape(len(idx), -1, 3), 5),
        )
    if "fuel" in z:
        dat["fuel"] = arr(z["fuel"][idx])
    if "error_deg" in z:
        dat["err"] = arr(z["error_deg"][idx])
    if "H_trunk" in z:
        dat["trunk"] = arr(z["H_trunk"][idx] * 0.001)
    if ratings:
        dat["motors"] = [m.actuator(i).name for i in range(m.nu)]
        dat["ratings"] = [ratings[tag] * 0.001 for tag in dat["motors"]]
        dat["util"] = arr(abs(z["tau"][idx]) / np.array(dat["ratings"]) * 0.1, 5)
    if "force_l" in z:
        dat["normal"] = arr((z["force_l"][idx, 2] + z["force_r"][idx, 2]) * 0.001, 3)
    writer("mech-" + k, dat)


def clip(z, meta, hz=40, expand=None, index=None):
    t = z["t"]
    idx = indexes(t, hz) if index is None else index
    x = z["qpos"][idx]
    joints = x[:, 7:]
    if expand is not None:
        joints = expand(joints)
    a = dict(
        t=arr(t[idx], 8),
        base=arr(x[:, 3:7], 9),
        q=arr(joints, 8),
        spin=arr(np.rad2deg(np.linalg.norm(z["qvel"][idx, 3:6], axis=1))),
        com=arr(z["com"][idx]),
        world=arr(x[:, :3]),
        ids=[],
        summary=meta,
    )
    if "u" in z:
        a["u"] = arr(z["u"][idx] * 0.001, 5)
    if "velocity" in z:
        a["speed"] = arr(np.linalg.norm(z["velocity"][idx], axis=1))
    if "base_no_contact" in z:
        a["impulse"] = arr(z["contact_Ns"][idx] * 0.001)
        a["effect"] = arr(
            np.rad2deg(np.linalg.norm(z["qvel"][idx, 3:6] - z["base_no_contact"][idx, 3:6], axis=1))
        )
    goal = Rotation.from_rotvec(np.array([-1, 1, 1]) * np.pi / (6 * np.sqrt(3)))
    a["error"] = arr(
        np.rad2deg((goal.inv() * Rotation.from_quat(x[:, 3:7], scalar_first=True)).magnitude())
    )
    return a


def machines():
    original = export()["craft"]
    metrics = read(F / "turns.json")
    verified = table(F / "verified.csv")
    refs = {}
    for k in ORDER:
        data = original[k]
        latest = data["latest"]
        # Keep the exact original bones and part offsets for skeleton binding.
        data["series"] = {"exit": data["series"]["exit"]}
        latest["trim"] = {"spin": latest["trim"]["spin"]}
        film = latest["film"] = {}
        winners = {x["priority"]: x for x in metrics if x["vehicle"] == k}
        dry = min(
            (x for x in verified if x["vehicle"] == k and x["kind"] == "dry"),
            key=lambda x: float(x["time_s"]),
        )
        fastest = float(dry["time_s"])
        for label, row in {**winners, "dry": dry}.items():
            src = np.load(F / (row["id"] + ".npz"))
            assert list(src["names"]) == [x["name"] for x in latest["ports"]]
            film[label] = clip(
                src, dict(time=float(row["time_s"])), hz=12 if float(row["time_s"]) > 25 else 50
            )
            if k != "ball" or label != "lock":
                assert film[label]["error"][-1] < 0.001
        if k == "ball":
            folder = MS / "guidance/balanced/ball_fresh_093"
            req = Request.parse(read(folder / "input.json"))
            src = np.load(folder / "flight.npz")
            film["lock"] = clip(src, dict(time=22.16), expand=req.craft.expand)
            target = np.asarray(read(folder / "input.json")["goal"]["velocity_m_s"])
            film["lock"]["verr"] = arr(
                np.linalg.norm(src["velocity"][indexes(src["t"], 40)] - target, axis=1)
            )
            # The bracket trial predates the four cannon-base locations.
            film["lock"]["ports"] = req.craft.spec["ports"]
        if k == "zeong":
            coast = MS / "contacts/zeong_ms_arm_28/passive/coast.npz"
            film["hit"] = clip(np.load(coast), dict(time=0.08), hz=5000)
            latest["turn"] = {k: latest["turn"][k] for k in ("turn", "failure")}
            latest.pop("tether")
            latest.pop("trade")
        if k == "rx78":
            latest["retimed"] = {"oblique_1600ms": latest["retimed"]["oblique_1600ms"]}
            latest["armed"] = {"rifle": latest["armed"]["rifle"]}
        if k in ("rx78", "zaku"):
            latest["gear"] = {}
        # Keep the analytic thrust witnesses for the new, stricter skin gates.
        maps = {}
        for mode in ("instant", "swing"):
            field = np.load(F / f"{k}_{mode}.npz")
            maps[mode] = arr(field["a"])
        refs[k] = dict(
            wins=winners,
            dry=fastest,
            height=DATA[k]["height_m"],
            mass=DATA[k]["gross_kg"],
            kgf=DATA[k]["thrust_kgf"],
            maps=maps,
        )
        data.pop("fields")
        src = np.load(MS / "departures" / (k + ".npz"))
        z = data["series"]["exit"]
        i = np.searchsorted(src["t"], np.asarray(z["t"]) - 1.0e-6)
        z.update(com=arr(src["com"][i]), velocity=arr(src["velocity"][i]))
        save(k, data)
    return refs


def main():
    DEST.mkdir(exist_ok=True, parents=True)
    from scripts.documentary.floor import prepare

    prepare(R / "film", clip, read, save, arr, table, indexes)
    ex = read(E / "experiment.json")
    for k in ("reciprocal", "limbs", "platform", "wheel"):
        file = ROOT / "ambac" / ((k if k in ("platform", "wheel") else "vehicle") + ".xml")
        mech(k, R / "traces" / (k + ".npz"), file)
    for k in ex["plans"]:
        mech(k, E / (k + ".npz"), ROOT / "ambac/articulated.xml", ex["ratings_Nm"])
    for k in ("spin_on", "spin_off"):
        mech(k, R / "spatial" / (k + ".npz"), ROOT / "ambac/articulated.xml")
    s = R / "twin/operations/surface"
    mech("surface", s / "left.npz", s / "left.xml")
    directions = table(R / "directions/refine_36.csv")
    grid = np.load(F / "grid.npz")
    save(
        "measurements",
        dict(
            craft=machines(),
            ratio=RATIO,
            engines=table(R / "film/propulsion/engines.csv"),
            rates=table(R / "film/power/free.csv"),
            fields=read(F / "fields.json"),
            direction=arr(grid["direction"]),
            faces=arr(grid["triangles"]),
            departures=table(MS / "departures/summary.csv")[:5],
            winners={x["priority"]: x for x in ex["winners"]},
            quarter={
                m: [
                    [float(x[n]) for n in ["axis_x", "axis_y", "axis_z", "duration_s", "propellant_kg"]]
                    for x in directions
                    if x["mode"] == m
                ]
                for m in ("ambac", "hybrid", "jets")
            },
            variants={
                k: read(E.parent / k / "experiment.json")["winners"]
                for k in ("equal", "graded", "distal")
            },
        ),
    )


if __name__ == "__main__":
    main()
