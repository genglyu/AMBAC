"""Export recorded shape, body and cargo poses for figures, film and interactive inspection."""

import argparse
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from ambac.twin.control.adaptive.body import RADIUS, calibrated
from ambac.twin.control.adaptive.execution import parse
from ambac.twin.control.adaptive.features import approximate, describe
from ambac.twin.control.gate import digest, file_digest, series_digest
from ambac.twin.control.learning.short import FeedbackPrior, propose
from ambac.twin.control.retained import load_bank
from scripts.conference.learning import runner, tasks
from scripts.conference.media import FILM, OUT, pack, read
from scripts.documentary.pack import arr, clip
from scripts.study.adaptive_teacher import readout


def load(root, item, mode):
    f = runner.folder_at(root, item, 2500, mode)
    r = read(f / "proof.json")
    a = read(f / "adaptation.json")
    with np.load(f / "trace.npz", allow_pickle=False) as z:
        raw = dict(z)
    p = a["weftlark"]
    if (
        r["evidence"] != file_digest(f / "weftlark.jsonl.gz")
        or p["run"] != r["run"]
        or r["trial"] != digest(item)
        or p["series_sha256"] != series_digest(raw)
        or p["outcome"] != r["outcome"]
        or not r["rebuilt"]
        or p["assessment"]["metrics"] != r["metrics"]
        or p["physical_outcome"] != "unknown"
    ):
        raise ValueError("Missing or unrelated scene")
    v, _, goal, _ = parse(item["request"])
    score = np.rad2deg(
        (goal.inv() * Rotation.from_quat(raw["qpos"][:, 3:7], scalar_first=True)).magnitude()
    )
    return f, r, a, raw, v, score


def response(root, index, mode):
    item = tasks.design()["sphere", "local", index]
    folder, r, a, z, v, err = load(root, item, mode)
    data = mj.MjData(m := mj.MjModel.from_xml_path(str(folder / "plant.xml")))
    if (
        v != "rx78"
        or not np.all(m.geom_type == mj.mjtGeom.mjGEOM_BOX)
        or r["interaction"] not in ("cable", "push")
    ):
        raise ValueError("Not a short contact trial")
    # Read the scored trajectory, only use forward kinematics for visual anchors.
    idx = np.unique(np.r_[np.arange(0, len(err), 2), len(err) - 1])
    transforms = []
    ends = []
    for q in z["qpos"][idx]:
        data.qpos[:] = q
        mj.mj_fwdPosition(m, data)
        quat = Rotation.from_matrix(data.geom_xmat.reshape(-1, 3, 3)).as_quat(scalar_first=True)
        transforms.append(np.column_stack((data.geom_xpos, quat)))
        ends.append(data.site("line_origin").xpos.copy())
    tip = z["qpos"][idx, -7:-4]
    np.testing.assert_allclose(tip - np.array(ends), z["line"][idx], rtol=0, atol=1e-8)
    name = f"learning-{index}-{mode}"
    speed = np.rad2deg(np.linalg.norm(z["qvel"][idx, 3:6], axis=1))
    record = dict(
        id=name,
        t=arr(z["t"][idx], 8),
        q=arr(transforms, 9),
        com=arr(z["com"][idx], 8),
        boxes=[
            dict(name=m.body(m.geom_bodyid[i]).name, size=arr(2 * m.geom_size[i]))
            for i in range(m.ngeom)
        ],
        radius=RADIUS,
        cargo=arr(tip),
        anchor=arr(np.stack(ends)),
        force=arr(z["force_N"][idx], 7),
        distance=arr(z["distance_m"][idx], 7),
        spin=arr(speed),
        error=arr(err[idx], 8),
        scene=item["scene"],
        request=item["request"],
        seed=item["seed"],
        noise=item["noise"],
        selected=a["selected"],
        last=r["last"],
        status=r["outcome"],
        failed=r["failed"],
        estimate={k: v for k, v in a["estimate"].items() if k != "fit_ms"},
        final_estimate=a["final_estimate"],
        reviews=a["load_reviews"],
        replans=[{k: p[k] for k in ("at_ns", "trigger", "selected")} for p in a["replans"]],
        adviser=a["adviser"],
        measurements=r["metrics"],
        survey=r["survey_sha"],
        trial=r["trial"],
        evidence=r["evidence"],
        trace=a["weftlark"]["series_sha256"],
    )
    if index in (89, 233) and mode == "transfer":
        six = read(runner.folder_at(root, item, 2500, "six") / "proof.json")
        local = read(runner.folder_at(root, item, 2500, "local") / "proof.json")
        observations = read(folder / "observations.json")
        x = describe(*readout(item["request"], observations))
        raw = approximate(x)
        model = FeedbackPrior.build(load_bank("local").entries)
        _, predicted = propose(x, model.weights)
        learned = raw + predicted["gain"]
        choices = [s["action"] for s in six["scores"]]
        if (
            not all(q["survey_sha"] == digest(observations) for q in (r, local, six))
            or a["adviser"]["input"] != digest(x.tolist())
            or a["adviser"]["gain"] != predicted["gain"]
            or local["first"] != choices[np.argmin(raw)]
            or r["first"] != choices[np.argmin(learned)]
            or len(choices) != 6
        ):
            raise ValueError("Different scores or sensory inputs")
        record["decision"] = dict(
            features=x.tolist(),
            approx=raw.tolist(),
            learned=learned.tolist(),
            six=six["scores"],
            lines=[local["evidence"], six["evidence"], r["evidence"]],
        )
    pack(OUT / "replay" / f"response-{name}.json", record)


def single(root, suite, index, mode):
    item = tasks.design()[suite, "large", index]
    _, r, a, z, v, err = load(root, item, mode)
    key = v.split("_")[0]
    full = calibrated(v)
    body = calibrated(v, tuple(r["missing"]))
    rig = read(FILM / "replay" / f"{key}.json")
    if full.names != [j["name"] for j in rig["joints"]] or r["outcome"] != "success":
        raise ValueError("Unregistered visual rig or unsuccessful large motion")
    removed = [
        name for name in rig["latest"]["boxes"] if mj.mj_name2id(body.m, mj.mjtObj.mjOBJ_BODY, name) < 0
    ]
    if not removed:
        raise ValueError("Expected an absent limb")
    ix = [full.names.index(k) for k in body.names]

    def expand(angles):
        all_q = np.tile(full.craft.q, (len(angles), 1))
        all_q[:, ix] = angles
        return all_q

    name = f"observed-skill-{suite}-{index}-{mode}"
    summary = dict(
        id=name,
        vehicle=key,
        time=r["metrics"]["cutoff_s"],
        measurements=r["metrics"],
        direction=item["request"]["goal"]["relative_rotvec_deg"],
        scene=item["scene"],
        trace=a["weftlark"]["series_sha256"],
        survey=r["survey_sha"],
        strategy=r["first"],
        direction_id=r["source"],
        trial=r["trial"],
        evidence=r["evidence"],
        estimate={k: v for k, v in a["estimate"].items() if k != "fit_ms"},
        ranking=r["ranking"],
        timing=a["adviser"]["timing"],
        ticks=a["adviser"]["ticks"],
        corrections=a["adviser"].get("corrections", []),
    )
    step = 8 if z["t"][-1] < 28 else 16
    idx = np.unique(np.r_[np.arange(0, len(err), step), len(err) - 1, np.flatnonzero(z["t"] < 0.28)])
    data = clip(
        {k: z[k] for k in ("t", "qpos", "qvel", "com", "velocity")}, summary, index=idx, expand=expand
    )
    data.update(
        absent=removed,
        error=arr(err[idx], 8),
        load=arr(np.max(abs(z["tau"][idx]) / body.effort, axis=1)),
    )
    if max(np.asarray(data["error"])[np.asarray(data["t"]) >= summary["time"]]) > 0.00101:
        raise ValueError("Coast failed")
    pack(OUT / "replay" / (name + ".json"), data)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    args = p.parse_args()
    for i, methods in [
        (3, ["nominal", "transfer"]),
        (89, ["local", "transfer"]),
        (233, ["local", "transfer"]),
        (398, ["transfer"]),
    ]:
        for mode in methods:
            response(args.root, i, mode)
    single(args.root, "nearby", 85, "transfer")
    for i in [30, 45]:
        for mode in ("closest", "transfer"):
            single(args.root, "nearby", i, mode)
