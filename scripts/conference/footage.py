"""Make traceable replay samples for the optical and unilateral-load comparisons."""

import argparse
from copy import deepcopy
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from ambac.twin.contact import enable
from ambac.twin.control.adaptive.body import RADIUS, calibrated
from ambac.twin.control.adaptive.execution import adapt
from ambac.twin.control.adaptive.reconstruction import derive, measurements
from ambac.twin.control.gate import digest, file_digest
from scripts.conference.media import FILM, OUT, ROOT, pack, read
from scripts.documentary.pack import arr, clip

TRIALS = {
    "unsafe": "trim/000-2500-unguarded",
    "guard": "trim/000-2500-sparse",
    "refit": "trim/000-2500-repair",
    "single": "panel/019-2500-practice",
    "between": "panel/017-2500-sparse",
    "coarse": "panel/017-5000-sparse",
    "forearm": "solo/014-2500-practice",
    "ahead": "solo/014-2500-anticipate",
}
EX = ROOT / "examples/weftlark"


def contacts(body, angles):
    """Same registered pairs as the evaluator. Retain the closest witness."""
    m = enable(deepcopy(body.craft)).plant.model
    m.pair_margin[:] = 0.1
    d = mj.MjData(m)
    distance = np.full(len(angles), 0.1)
    minimum = 0.1
    witness = None
    for i, q in enumerate(angles):
        d.qpos[7:] = q
        mj.mj_fwdPosition(m, d)
        if d.ncon:
            c = d.contact[int(np.argmin(d.contact.dist))]
            distance[i] = c.dist
            if c.dist < minimum:
                witness = dict(
                    index=i,
                    pair=[m.geom(k).name for k in c.geom],
                    point=c.pos.tolist(),
                    normal=c.frame[:3].tolist(),
                )
                minimum = c.dist
    if witness is None:
        raise ValueError("This clip requires a near-contact witness")
    return distance, witness


def observed(root, out, tag, name):
    p = root / name
    record = read(p / "readings.json")
    feedback = read(p / "feedback.json")
    a = read(p / "adaptation.json")
    proof = a["weftlark"]
    if proof["run"] != record["run"] or record["log"] != file_digest(p / "weftlark.jsonl.gz"):
        raise ValueError("Unmatched observation or receipt")
    observation = read(p / "observations.json")
    if digest(observation) != record["survey"]:
        raise ValueError("Unexpected survey")
    e = record["measurements"]
    profile = record["request"]["state"]["vehicle"]
    full = calibrated(profile)
    b = calibrated(profile, tuple(record["missing"]))
    key = record["vehicle"]
    display = read(FILM / "replay" / (key + ".json"))
    if [j["name"] for j in display["joints"]] != full.names:
        raise ValueError("Unexpected displayed joint order")
    removed = [
        name for name in display["latest"]["boxes"] if mj.mj_name2id(b.m, mj.mjtObj.mjOBJ_BODY, name) < 0
    ]
    idx = [full.names.index(j) for j in b.names]

    def survivors(q):
        x = np.tile(full.craft.q, (len(q), 1))
        x[:, idx] = q
        return x

    with np.load(p / "trace.npz", allow_pickle=False) as raw:
        z = {k: raw[k] for k in ("t", "qpos", "qvel", "com", "velocity", "tau")}
    gap, mark = contacts(b, z["qpos"][:, 7:])
    t = z["t"]
    dt = t[1]
    np.testing.assert_allclose(
        [dt, t[-1], gap.min()],
        [record["step_us"] * 1e-6, e["end_s"], e["box_gap_capped_m"]],
        rtol=0,
        atol=1e-8,
    )
    min_index = mark.pop("index")
    mark["time"] = float(t[min_index])
    mark["gap_mm"] = float(gap.min() * 1000)
    mark["first_s"] = float(t[np.argmax(gap <= 0)]) if gap.min() <= 0 else None
    dense = np.flatnonzero(abs(t - mark["time"]) < 0.45)
    k = max(1, int(round((0.04 if t[-1] > 30 else 0.01) / dt)))
    select = np.unique(np.r_[np.arange(0, len(t), k), dense, np.flatnonzero(t < 0.3), len(t) - 1])
    summary = dict(
        id=name,
        vehicle=key,
        time=e["cutoff_s"],
        measurements=e,
        failed=record["failed"],
        outcome=record["outcome"],
        direction=record["request"]["goal"]["relative_rotvec_deg"],
        scene=record["scene"],
        estimate={k: v for k, v in a["estimate"].items() if k != "fit_ms"},
        witness=mark,
        trim=record["trim_s"],
        before=record["at_trim_deg"],
        shape=a["adviser"]["corrections"],
        writes=record["writes"],
        survey=record["survey"],
        commands=record["rebuilt"],
        trace=file_digest(p / "trace.npz"),
        previews=[f["preview"] for f in feedback if "preview" in f],
    )
    data = clip(z, summary, index=select, expand=survivors)
    if tag == "nearby":
        data["lookups"] = record["lookups"]
    goal = Rotation.from_rotvec(summary["direction"], degrees=True)
    data["error"] = arr(
        (goal.inv() * Rotation.from_quat(z["qpos"][select, 3:7], scalar_first=True)).magnitude()
        * 180
        / np.pi,
        8,
    )
    data["absent"] = removed
    data["clearance"] = arr(1000 * gap[select], 6)
    data["load"] = arr(np.max(abs(z["tau"][select]) / b.effort, axis=1), 6)
    if tag == "refit":
        # The terminal observation ends the servo. It issues no command.
        np.testing.assert_allclose(feedback[-1]["t_s"], e["cutoff_s"], atol=1e-8)
        feedback = feedback[:-1]
        clocks = np.asarray([f["t_s"] for f in feedback])
        ticks = np.rint(clocks / dt).astype(int)
        np.testing.assert_allclose(clocks, t[ticks], atol=1e-8)
        if len(ticks) + 6 != record["writes"] or len(ticks) != len(set(ticks)):
            raise ValueError("Invalid number of servo frames")
        data["control"] = dict(
            t=arr(clocks, 5),
            joint_rad=arr([f["frames"][-1]["angle_rad"] for f in feedback], 9),
            samples=[len(f["frames"]) for f in feedback],
            command_Nm=arr(z["tau"][ticks], 4),
            caps_Nm=arr(b.effort, 4),
            feedback_sha256=file_digest(p / "feedback.json"),
        )
    data["evidence"] = dict(
        t=[r["time_s"] for r in observation["frames"]],
        q=[r["angle_rad"] for r in observation["frames"]],
        jump=arr(
            np.stack(
                [np.array(r["accel_after_m_s2"]) - r["accel_before_m_s2"] for r in observation["pulses"]]
            ),
            10,
        ),
        tau=arr(np.cumsum([r["change_Nm"] for r in observation["pulses"]], axis=0), 7),
    )
    if abs(data["error"][-1]) > 0.001:
        raise ValueError("Does not pass the angle threshold")
    pack(out / "replay" / ("observed-" + tag + ".json"), data)
    print(tag, record["outcome"], removed, round(mark["time"], 6), round(mark["gap_mm"], 5))


def object_run(out, name):
    changing = name == "weak-damping"
    job = read(EX / ((name if changing else "force") + ".json"))
    scene = read(EX / (name + ".scene.json"))
    noise = read(EX / ("noisy.json" if changing else "sensors.json"))
    seed = 1915615643 if changing else 100
    step = 0.005 if changing else 0.0025
    trial = adapt(job, scene, noise=noise, seed=seed, step=step)
    z = trial.series
    r = trial.report
    raw = measurements(trial.observations, trial.feedback)
    check = derive(job, raw)
    if (
        r["weftlark"]["outcome"] != "success"
        or len(check.replans) != int(changing)
        or check.selected != r["selected"]
    ):
        raise ValueError("Missing measured recovery")
    m = mj.MjModel.from_xml_string(trial.xml)
    d = mj.MjData(m)
    if not np.all(m.geom_type == mj.mjtGeom.mjGEOM_BOX):
        raise ValueError("Unsupported display geometry")
    centers = []
    rotations = []
    mount = []
    for q in z["qpos"]:
        d.qpos[:] = q
        mj.mj_fwdPosition(m, d)
        centers.append(d.geom_xpos.copy())
        rotations.append(d.geom_xmat.copy())
        mount.append(d.site("line_origin").xpos.copy())
    tip = z["qpos"][:, -7:-4]
    np.testing.assert_allclose(tip - np.array(mount), z["line"], atol=1e-9)
    quats = Rotation.from_matrix(np.asarray(rotations).reshape(-1, 3, 3)).as_quat(scalar_first=True)
    poses = np.concatenate([centers, quats.reshape(len(centers), -1, 4)], axis=-1)
    data = dict(
        id=name,
        t=arr(z["t"], 8),
        q=arr(poses, 9),
        com=arr(z["com"], 8),
        boxes=[
            dict(name=m.body(m.geom_bodyid[j]).name, size=arr(2 * m.geom_size[j]))
            for j in range(m.ngeom)
        ],
        radius=RADIUS,
        cargo=arr(tip),
        anchor=arr(np.stack(mount)),
        force=arr(z["force_N"], 7),
        distance=arr(z["distance_m"], 7),
        scene=scene,
        request=job,
        seed=seed,
        noise=noise,
        step_s=step,
        selected=check.selected,
        estimate=check.estimate,
        final_estimate=check.final_estimate,
        replans=check.report()["replans"],
        reviews=check.reviews,
        measurements=r["weftlark"]["assessment"]["metrics"],
        sensor_digest=digest(raw),
        commands=check.report()["series_sha256"],
        writes=r["weftlark"]["writes"],
    )
    pack(out / "replay" / ("response-" + name + ".json"), data)
    print(name, r["completed_with"], r["weftlark"]["writes"], round(z["force_N"][-1], 2))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("archive", type=Path)
    p.add_argument("--sampling", type=Path, help="Companion archive with the interior checks")
    p.add_argument("--search", type=Path, help="Alternative single-arm starts")
    p.add_argument("--ranking", type=Path, help="Paired orderings in the single-arm task")
    p.add_argument("--output", type=Path, default=OUT)
    p.add_argument("--only", nargs="+")
    args = p.parse_args()
    for name in ("tow", "push", "weak-damping"):
        if not args.only or name in args.only:
            object_run(args.output, name)
    for tag, path in TRIALS.items():
        if not args.only or tag in args.only:
            observed(args.archive, args.output, tag, path)
    if args.search and (not args.only or "nearby" in args.only):
        observed(args.search, args.output, "nearby", "general/187-2500-neighbours")
    if args.ranking:
        for method in ("shared", "learned"):
            tag = "order-" + method
            if not args.only or tag in args.only:
                observed(args.ranking, args.output, tag, f"order/108-2500-{method}")
    if args.sampling:
        for root, tag, path in (
            (args.archive, "skipped", "cargo/027-2500-anticipate"),
            (args.sampling, "checked", "cargo/027-2500-interior"),
            (args.sampling, "replicate-neighbours", "loaded/122-2500-neighbours"),
            (args.sampling, "replicate-checked", "loaded/122-2500-checked"),
        ):
            if not args.only or tag in args.only:
                observed(root, args.output, tag, path)


if __name__ == "__main__":
    main()
