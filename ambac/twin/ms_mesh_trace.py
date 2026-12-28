"""Independent skin checks at saved trajectory samples, without skin dynamics.

Use the actual triangles of the supplied rigid meshes. Compare the moving
outlet centres with MuJoCo sites, and test non-adjacent triangle pairs or
the unexpanded and expanded sides of each held RCS command. The main
dynamics continues to use only analytical proxies, even if checks fail.
"""

import argparse
from pathlib import Path
from tempfile import TemporaryDirectory

import fcl
import mujoco as mj
import numpy as np

from .clearance import RADII, frames, funnel, obj
from .common import fk
from .condition import assemble
from .controller import Request
from .feedback import Feedback
from .ms_audit import mesh_data
from .ms_inputs import models_at
from .ms_model import FOLDER, measurements
from .ms_placement import EXTENDED, GUIDANCE, PORTS, VARIANTS
from .ms_placement import OUT as BRACKET
from .ms_trials import read
from .state_study import write_rows


def solids(mesh, plant, *, split=False):
    v, faces, labels, lookup = mesh
    at_zero = fk(plant.joints, np.zeros(len(plant.joints)))
    links = np.array([lookup[b] for b in labels])
    if np.any(np.ptp(labels[faces], axis=1)):
        raise ValueError("Expected a rigid partition")
    groups = {}
    for link in sorted(set(links)):
        keep = links[faces[:, 0]] == link
        if split and link.startswith("fore_"):
            # Exclude the mating elbow pin only, not the fingers or louvres.
            unit = 16 if link.endswith("_l") else 26
            keep &= labels[faces[:, 0]] == unit
        if np.any(keep):
            selected, reverse = np.unique(faces[keep].ravel(), return_inverse=True)
            groups[link] = obj(v[selected] - at_zero[link][0], reverse.reshape(-1, 3))
    return groups


def position(solids, poses, i, absent=()):
    for k, shell in solids.items():
        if k in absent or k == "hull":
            continue
        x, R = poses[k]
        shell.setTransform(fcl.Transform(R[i].copy(), x[i].copy()))


def zeong_runs():
    yield "ambac", FOLDER / "ambac" / "guarded" / "zeong_30_08_resolved.npz", assemble("zeong_ms")
    yield "depart", FOLDER / "departures" / "zeong.npz", assemble("zeong_ms")
    for k in (12, 28):
        folder = FOLDER / "contacts" / f"zeong_ms_arm_{k}" / "recovery"
        yield (
            f"impact_{k}",
            folder / "flight.npz",
            Request.parse(read(folder / "request.json"), online=True).craft,
        )
    for root in (FOLDER / "transfer" / "corrected", FOLDER / "release"):
        for path in sorted(root.rglob("flight.npz")):
            if root.name == "corrected" and not path.parent.name.startswith("zeong_"):
                continue
            yield (
                path.parent.name,
                path,
                Request.parse(read(path.parent / "request.json"), online=True).craft,
            )


def staged_runs():
    """Include the preparation and the still attached hand after a single release."""
    root = FOLDER / "separation"
    for name in ("prepare_stroke", "prepare_spin"):
        path = root / name
        yield name, path / "flight.npz", Request.parse(read(path / "request.json"), online=True).craft
    for group in ("braced", "paired", "delayed", "settled", "restored"):
        for status in read(root / (group + ".json")):
            if status["clear"] and status["half_clear"] and len(status["sides"]) == 1:
                path = root / status["id"]
                yield (
                    path.name,
                    path / "combined.npz",
                    Request.parse(read(path / "request.json"), online=True).craft,
                )


def docked(mesh, runs=zeong_runs):
    base = assemble("zeong_ms").plant
    shells = solids(mesh, base, split=True)
    local = {}
    for side, mount in base.scan["mounts"].items():
        origin = base.pivots["elbow_" + side]
        # Verify the four corners against the rigid vertex group.
        vertices = mesh[0][mesh[2] == mount["bone"]]
        for jet in mount["outlets"]:
            chosen = [
                vertices[np.argmin(np.linalg.norm(vertices - a, axis=1))] for a in jet["corners_m"]
            ]
            np.testing.assert_allclose(chosen, jet["corners_m"], atol=2.0e-7)
            local[jet["name"]] = (np.mean(chosen, axis=0) - origin, np.array(jet["axis"]))
    for label, path, c in runs():
        r = c.vehicle("native")
        keep = [name for name in local if name in r.names]
        if not keep:
            continue
        sites = np.array([r.ids[r.names.index(name)] for name in keep])
        with np.load(path) as z:
            t, q = z["t"], z["qpos"][:, 7:]
        poses = fk(base.joints, c.expand(q))
        side = [s for s in "lr" if "hand_1_" + s in keep]
        diffs = []
        for name in keep:
            x, R = poses["fore_" + name[-1]]
            v, axis = local[name]
            diffs.append((x + R @ v, R @ axis))
        expected = np.stack([a for a, _ in diffs], axis=1)
        axes = np.stack([a for _, a in diffs], axis=1)
        observed = np.empty_like(expected)
        reaction = np.empty_like(axes)
        gaps = {s: np.empty(len(t)) for s in side}
        other = {s: 0 for s in side}
        distance = fcl.DistanceRequest()
        collision = fcl.CollisionRequest()
        for i, angle in enumerate(q):
            r.d.qpos[7:] = angle
            mj.mj_fwdPosition(r.m, r.d)
            observed[i] = r.d.site_xpos[sites]
            reaction[i] = r.d.site_xmat[sites].reshape(-1, 3, 3)[:, :, 2]
            position(shells, poses, i, c.absent)
            for s in side:
                unit = shells["fore_" + s]
                gaps[s][i] = max(0.0, fcl.distance(unit, shells["hull"], distance, fcl.DistanceResult()))
                opposite = "l" if s == "r" else "r"
                targets = ["upper_" + opposite] + (["fore_" + opposite] if opposite in side else [])
                other[s] += int(
                    any(
                        fcl.collide(unit, shells[a], collision, fcl.CollisionResult())
                        for a in targets
                        if a not in c.absent
                    )
                )
        for s in side:
            ix = [i for i, k in enumerate(keep) if k.endswith("_" + s)]
            err = float(np.linalg.norm((observed - expected)[:, ix], axis=2).max())
            vector = float(np.linalg.norm((reaction - axes)[:, ix], axis=2).max())
            if max(err, vector) > 2.0e-6:
                raise ArithmeticError((label, s, err, vector))
            row = dict(
                id=label,
                side=s,
                samples=len(t),
                dt_s=float(t[1] - t[0]),
                port_samples=len(ix) * len(t),
                centre_error_m=err,
                axis_error=vector,
                min_hull_gap_m=float(gaps[s].min()),
                nearest_s=float(t[gaps[s].argmin()]),
                hull_touches=int((gaps[s] <= 1.0e-8).sum()),
                other_arm_touches=other[s],
            )
            print(row, flush=True)
            yield row


def exhaust(shells, poses, c, which, jet, axis, point):
    tip = funnel(RADII["rcs"], 5, n=32, solid=True)
    tip.setTransform(fcl.Transform(frames(axis[None])[0].copy(), point.copy()))
    request = fcl.CollisionRequest()
    count = 0
    hits = set()
    for i in np.flatnonzero(which):
        position(shells, poses, i, c.absent)
        collide = [
            link
            for link, shell in shells.items()
            if link not in c.absent and fcl.collide(shell, tip, request, fcl.CollisionResult())
        ]
        count += bool(collide)
        hits.update(collide)
    return dict(port=jet, checks=int(which.sum()), hits=count, links=" ".join(sorted(hits)))


def proposed(mesh):
    for key in ("ball_ms", "ball_ms_bracket"):
        f = Feedback(dict(state=dict(vehicle=key), options=dict(supply="rcs", posture="unmask")))
        p = f.craft.plant
        shells = solids(mesh, p)
        r = f.rig
        for a, b in [(0.0, 0.0), (35.45, 6.0), (83.55, 20.0)]:
            q = np.deg2rad([a, b, 0.0] * 2)
            poses = fk(p.joints, q[None])
            x = r.at(q)
            block = f.geometry.shadow(r.d, f.enabled)
            for name in PORTS:
                j = r.names.index(name)
                item = exhaust(shells, poses, f.craft, np.ones(1, bool), name, x.n[j], x.r[j])
                yield dict(profile=key, pitch_deg=a, spread_deg=b, blocked=bool(block[j]), **item)


def firing(mesh, variants, root=BRACKET):
    shells = solids(mesh, assemble("ball_ms").plant)
    for v in variants:
        for row in read(root / (v + ".json")):
            if not row["passed"]:
                continue
            folder = root / v / row["id"]
            c = Request.parse(read(folder / "request.json"), online=True).craft
            r = c.vehicle("rcs")
            x = r.at(c.q)
            with np.load(folder / "flight.npz") as z:
                poses = fk(c.plant.joints, c.expand(z["qpos"][:, 7:]))
                u = z["u"]
                t = z["t"]
            for name in PORTS:
                j = r.names.index(name)
                mask = u[:, j] > 1.0e-7
                mask[1:] |= mask[:-1].copy()
                item = exhaust(shells, poses, c, mask, name, x.n[j], x.r[j])
                yield dict(
                    variant=v, id=row["id"], impulse_Ns=float(u[:, j].sum() * (t[1] - t[0])), **item
                )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("archive", type=Path)
    p.add_argument("--key", choices=("ball", "zeong"))
    p.add_argument("--variants", nargs="+", choices=VARIANTS, default=VARIANTS)
    group = p.add_mutually_exclusive_group()
    group.add_argument(
        "--extensions", action="store_true", help="Check staged separation and extended timeouts"
    )
    group.add_argument("--guidance", action="store_true", help="Check Ball valve-loss comparison")
    a = p.parse_args()
    with models_at(a.archive) as z, TemporaryDirectory() as tmp:
        for key in ["ball"] if a.guidance else [a.key] if a.key else ["zeong", "ball"]:
            path = Path(tmp) / (key + ".glb")
            path.write_bytes(z.read(measurements()["models"][key]["member"]))
            mesh = mesh_data(path, key)
            if a.guidance:
                for variant in GUIDANCE:
                    rows = list(firing(mesh, [variant], EXTENDED))
                    print(variant, sum(r["hits"] for r in rows), "/", sum(r["checks"] for r in rows))
                    write_rows(variant + "_skin", rows, EXTENDED)
            elif a.extensions:
                if key == "zeong":
                    write_rows("staged_motion", list(docked(mesh, staged_runs)), FOLDER)
                else:
                    root = FOLDER / "followup"
                    write_rows("unmask_skin", list(firing(mesh, ["unmask"], root)), root)
            elif key == "zeong":
                rows = list(docked(mesh))
                write_rows("hand_motion", rows, FOLDER)
            else:
                rows = list(proposed(mesh))
                write_rows("static", rows, BRACKET)
                checks = list(firing(mesh, a.variants))
                for v in a.variants:
                    subset = [r for r in checks if r["variant"] == v]
                    print(v, sum(r["hits"] for r in subset), "/", sum(r["checks"] for r in subset))
                    write_rows(v + "_skin", subset, BRACKET)


if __name__ == "__main__":
    main()
