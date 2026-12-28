"""Select the same forward trajectories used for each conference figure.

Packing uses whole free-base poses. Fast contact intervals get additional
samples for slow motion. No cut puts the feet or torso on a scripted path.
"""

import numpy as np
from scipy.spatial.transform import Rotation

from ambac.twin.common import G0
from ambac.twin.design_data import DATA
from ambac.twin.ms_lift import set_at_pose, stance


def falling():
    from scipy.integrate import solve_ivp

    from ambac.twin.ms_balance import Challenge, start, tipping

    scenario = Challenge()
    plant = start(scenario)
    m, q, c, tau, front, back = plant
    ref = tipping(scenario, plant)
    pivot = c + [front, 0.0, -c[2]]
    k = m.body_mass.sum() * G0 * np.linalg.norm(c - pivot) / ref["inertia"]
    tt = np.linspace(0.0, ref["tip_s"], 512)
    trajectory = solve_ivp(
        lambda t, y: [y[1], k * np.sin(y[0])],
        (0.0, tt[-1]),
        [np.deg2rad(2.0), 0.0],
        t_eval=tt,
        rtol=2.0e-11,
        atol=1.0e-12,
    )
    angle = trajectory.y[0]
    assert abs(np.degrees(angle[-1]) - 35.0) < 0.0001
    return dict(
        pivot=pivot.tolist(),
        angle=(angle + np.deg2rad(ref["critical_tilt_deg"])).tolist(),
        end=ref["tip_s"],
        critical=ref["critical_tilt_deg"],
    )


def prepare(root, clip, read, save, arr, table, indexes):
    g = read(root / "gravity/contact.json")
    p = read(root / "power/jump.json")
    walk = read(root / "steps/gait.json")
    fine = read(root / "steps/gait-refined.json")
    lift = read(root / "lift/fixed.json")
    long = read(root / "lift/jump.json")
    bound = read(root / "bound/clearance.json")
    crouch = read(root / "crouch/catch.json")
    flare = read(root / "flare/approach.json")
    hoist = table(root / "hoist/lift.csv")
    factors = read(root / "balance/brackets.json")

    def subset(rows, k, **filters):
        return [
            r for r in rows if r.get("vehicle", k) == k and all(r[n] == v for n, v in filters.items())
        ]

    def select(rows, k, **filters):
        return subset(rows, k, **filters)[0]

    for k in ["rx78", "zaku"]:
        films = {}
        _, q = stance(k)
        task, _, _ = set_at_pose(k, q, np.array([0.0, 0.0, 1.0]))

        def add(
            group,
            label,
            meta=None,
            *,
            hz=45,
            fast=False,
            prefix=None,
            target=None,
            k=k,
            task=task,
            films=films,
        ):
            path = root / group / ((prefix if prefix is not None else k + "_") + label + ".npz")
            with np.load(path) as data:
                z = {
                    n: data[n]
                    for n in data.files
                    if n
                    in {
                        "t",
                        "qpos",
                        "qvel",
                        "com",
                        "u",
                        "velocity",
                        "force_l",
                        "force_r",
                        "force",
                        "normal",
                        "lowest",
                        "hand",
                        "feet",
                        "lip",
                        "ids",
                        "axes",
                        "cop",
                        "pitch",
                        "xi",
                        "names",
                    }
                }
            t = z["t"]
            if "velocity" in z and z["velocity"].ndim != 2:
                z.pop("velocity")
            ids = indexes(t, hz)
            if fast:
                for tag in ["takeoff", "touchdown"]:
                    when = meta[tag]
                    knots = np.arange(when - 0.16, when + 0.16, 0.00125)
                    ids = np.unique(np.r_[ids, np.searchsorted(t, knots).clip(0, len(t) - 1)])
            meta = dict(meta or {})
            meta.update(time=float(t[-1]), start=float(t[0]))
            a = clip(z, meta, hz=hz, index=ids)
            if "names" in z:
                assert list(z["names"]) == list(task.r.names)
            if "axes" in z:
                a["ids"] = z["ids"].tolist()
                a["aim"] = arr(z["axes"], 8)
                lip = z["lip"] if "lip" in z else task.r.steering.sites(z["axes"])
                a["mouths"] = arr(lip, 8)
            if "force_l" in z:
                a["reaction"] = arr(np.column_stack([z["force_" + s][ids, 2] for s in "lr"]) * 0.001, 3)
            elif "force" in z and z["force"].ndim == 3:
                a["reaction"] = arr(z["force"][ids, :, 2] * 0.001, 3)
            elif "normal" in z:
                a["reaction"] = arr(z["normal"][ids] * 0.001, 3)
            if "feet" in z:
                a["foot"] = arr(z["feet"][ids].reshape(-1, 6))
            if "hand" in z:
                a["hand"] = arr(z["hand"][ids])
            if "lowest" in z:
                a["sole"] = arr(z["lowest"][ids].min(axis=1))
            if "velocity" in z:
                a["vz"] = arr(z["velocity"][ids, 2])
            if "cop" in z:
                a["cop"] = arr(z["cop"][ids])
            angles = Rotation.from_quat(z["qpos"][ids, 3:7], scalar_first=True).as_euler(
                "ZYX", degrees=True
            )
            a["yaw"] = arr(angles[:, 0])
            a["pitch"] = arr(angles[:, 1])
            a["weight"] = DATA[k]["gross_kg"] * G0 * 0.001
            if label in ("catch", "reach"):
                # Compare 10 ms centred averages drawn from the full log,
                # not the sparser animated samples.
                index = np.searchsorted(t, meta["touchdown"] + np.linspace(-0.02, 0.16, 361))
                force = z["force_l"][:, 2] + z["force_r"][:, 2]
                h = round(0.005 / t[1])
                prefix = np.r_[0.0, np.cumsum(force)]
                a["window"] = arr((prefix[index + h] - prefix[index - h]) / (2 * h * a["weight"] * 1000))
            films[target or label] = a

        for label in ("lunar", "earth", "earth_stance"):
            add("gravity", label, select(g, k, id=label, step_s=0.00025), hz=70)
        add("power", "high_jump", select(p, k, step_s=0.0001), hz=84)
        for label, case in [("straight", "fast"), ("pivot", "fast"), ("arc", "tuned"), ("arc", "moon")]:
            add(
                "steps", label + "_" + case, select(walk, k, task=label, case=case, step_s=0.0005), hz=28
            )
        for name in ("moon_vent_1", "earth_vent_1"):
            add("lift", name, select(lift, k, id=k + "_" + name, step_s=0.001), hz=32)
        for name in ("earth_free", "earth_power", "moon_free", "moon_half", "moon_sprint"):
            add("lift", name, select(long, k, case=name, dt_s=0.00025))
        add("bound", "running", select(bound, k, case="running", dt_s=0.0001), fast=True)
        for name in ("catch", "coast", "shallower", "straight"):
            add("crouch", name, select(crouch, k, case=name, dt_s=0.0001), fast=True)
        if k == "rx78":
            for name in ("reach", "fixed10", "retime10"):
                add("flare", name, select(flare, k, case=name, dt_s=0.0001), fast=True)
            for name in ("x1_delay10", "x4_delay10"):
                add("balance", name)
            add("hoist", "lift_3", hoist[0], prefix="")
        save("surface-" + k, films)
    save(
        "footnotes",
        dict(
            fall=falling(),
            balance=factors,
            steps=fine,
            hoist=table(root / "hoist/static.csv"),
            bound=subset(bound, "rx78", dt_s=0.00005) + subset(bound, "zaku", dt_s=0.00005),
            crouch=subset(crouch, "rx78", dt_s=0.00005) + subset(crouch, "zaku", dt_s=0.00005),
            flare=[x for x in flare if x["dt_s"] == 0.00005],
        ),
    )
