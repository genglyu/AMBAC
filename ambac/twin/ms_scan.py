"""Recover geometric landmarks from the supplied model directory or ZIP, offline.

Seeds are approximate hand-picked regions on the resting skinned meshes.
The accepted vertices supply the fitted centre, plane and radius. The sign of
the plane normal and the interpretation as a nozzle are explicit hypotheses.
The GLBs and their animation clips are never copied into the result tree.
"""

import argparse
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from .asset import Source
from .build import write
from .design_data import DATA, ORDER
from .ms_inputs import TREE_ID, WEAPONS_TREE, fingerprint, models_at

DEFAULT = Path(__file__).with_name("ms_points.json")
FILES = dict(rx78="RX-78-2", zaku="MS-06", ball="RB-79", zeong="MSN-02", oggo="MP-02A")
# All supplied containers have identical calibration inputs. Keep the first
# digest as the dataset identity on previously published rigs. Check the
# actual container separately, then verify the model members independently.
CALIBRATION = "af8b173d52d38111f952b125e829c9f8a37413aa980f774059702b3d56326d51"
ARCHIVES = {
    CALIBRATION: "five-model survey",
    "2c62da4b0b72544d051f7ff69c6cda5ae35e1bd089d9368283e8766fd96c2a97": "same five models plus two weapon collections",
    "54bdff9f3134096ed1190148744dcf72fd46377b250ba937a166ba8b337aeada": "same five models and weapons plus the separate RX shield",
}
# A cyclic coordinate permutation, not a reflection. GLB +Z is forward, +X
# is the vehicle's left, +Y is up, including on the MS-06.
ROT = np.eye(3)[[2, 0, 1]]
PIVOTS = {
    "rx78": dict(shoulder=(13, 26), elbow=(14, 27), hip=(50, 58), knee=(51, 59), ankle=(52, 60)),
    "zaku": dict(shoulder=(16, 33), elbow=(17, 34), hip=(62, 75), knee=(63, 76), ankle=(64, 77)),
    "ball": dict(shoulder=(4, 15), elbow=(5, 16), wrist=(8, 19)),
    "zeong": dict(shoulder=(13, 23), elbow=(15, 25), wrist=(16, 26)),
    "oggo": dict(shoulder=(4, 15), spread=(5, 16), elbow=(6, 17), wrist=(7, 18)),
}
# These are sibling bones, not descendants of the upper arm. Their
# independent channels are reduced to the same shoulder motion in the rig.
ARMOUR = {"rx78": (23, 35), "zaku": (31, 44), "zeong": (21, 31)}


def seeds(key):
    """name, function, weighted bone, centre in GLB, radius, sign hint, vertex count."""
    up = (0, 1, 0)
    for i, (side, d) in enumerate((("l", 1), ("r", -1))):
        if key == "rx78":
            yield "main_" + side, "main", 37 + 2 * i, (d * 0.66, 12.38, -2.03), 0.329, up, 12
            for n, b, z in [(1, 53, 0.404), (2, 52, -0.451)]:
                yield f"sole{n}_{side}", "sole", b + 8 * i, (d * 1.178, 0.136, z), 0.355, up, 16
        elif key == "zaku":
            yield "main_" + side, "main", 45 + 2 * i, (d * 0.575, 12.65, -1.951), 0.376, up, 10
            yield "sole1_" + side, "sole", 64 + 13 * i, (d * 1.45, 0.108, 0.038), 0.520, up, 12
        elif key == "ball":
            yield "back_" + side, "main", 31 + 2 * i, (d * 1.749, 2.672, -9.324), 0.730, (0, 1, 0.5), 12
            for j, y in enumerate([3.944, 2.977]):
                yield f"side{j}_{side}", "candidate", 3, (d * 4.622, y, -4.903), 0.442, (-d, 0, 0), 12
            for label, z, sign in (("fore", -3.827, -1), ("aft", -5.978, 1)):
                yield f"{label}_{side}", "candidate", 3, (d * 3.759, 4.725, z), 0.321, (0, 0, sign), 10
        elif key == "zeong":
            yield "front_" + side, "main", 43 + 2 * i, (d * 2.99, 1.06, 3.402), 2.415, up, 40
        elif key == "oggo":
            x = (2.361, -4.485)[i]
            yield "pod_" + side, "main", 3, (x, 5.203, -4.946), 0.612, (0, 0, 1), 16
    if key == "ball":
        yield "lower_0", "main", 29, (0, 0.297, -4.903), 0.73, up, 12
    if key == "zeong":
        for i, (x, z) in enumerate(
            [(-4.374, -0.271), (-2.522, -2.213), (0, -3.485), (2.522, -2.213), (4.374, -0.271)]
        ):
            yield "aft_" + str(i), "main", 35, (x, 1.076, z), 1.084, up, 18


def fit(points, hint):
    """Least-squares plane and circle, area and coverage diagnostics."""
    mean = points.mean(0)
    _, _, v = np.linalg.svd(points - mean, full_matrices=False)
    normal = v[2] if v[2] @ hint > 0 else -v[2]
    xy = (points - mean) @ v[:2].T
    a = np.column_stack((2 * xy, np.ones(len(xy))))
    centre = np.linalg.lstsq(a, (xy**2).sum(1), rcond=None)[0][:2]
    center = mean + centre @ v[:2]
    r = np.linalg.norm(xy - centre, axis=1)
    angle = np.sort(np.arctan2(*(xy - centre).T))
    gaps = np.diff(np.r_[angle, angle[0] + 2 * np.pi])
    return dict(
        center_glb_m=center.tolist(),
        reaction_glb=normal.tolist(),
        radius_glb_m=float(r.mean()),
        radius_residual_m=float(np.max(abs(r - r.mean()))),
        plane_residual_m=float(np.max(abs((points - center) @ normal))),
        max_gap_deg=float(np.rad2deg(gaps.max())),
        vertices=len(points),
    )


def zeong_hands(vertices, labels, origin, scale, references):
    """Register the two rigid hand units by their own round mating surfaces.

    In the supplied bind pose the forearm pod points along GLB +Z, while
    the elbow pin points nearly down. The pod and its fingers have the same
    single weight. Leave twist at zero by retaining the transverse axis.
    Insertion into the throat is an assumption, not an extra mesh landmark.
    """

    def landmark(points):
        return scale * (np.asarray(points) - origin) @ ROT.T

    result = {}
    for side, bone in (("l", 16), ("r", 26)):

        def samples(index):
            v = vertices[labels == index]
            return v[np.unique(v.round(5), axis=0, return_index=True)[1]]

        stub, unit = samples(bone - 1), samples(bone)
        end = fit(stub[stub[:, 1] < 7.55], [0, -1, 0])
        root = fit(stub[abs(stub[:, 1] - 8.299) < 0.008], [0, -1, 0])
        seat = fit(unit[abs(unit[:, 2] - 0.3184) < 0.0003], [0, 0, 1])
        if any(
            r["vertices"] != count or r["radius_residual_m"] > 0.0001 or r["plane_residual_m"] > 0.0001
            for r, count in ((end, 10), (root, 10), (seat, 12))
        ):
            raise ValueError((side, end, root, seat))
        pin = np.array(end["center_glb_m"])
        shaft = pin - root["center_glb_m"]
        axis = shaft / np.linalg.norm(shaft)
        tip = np.asarray(seat["center_glb_m"])
        # Normalized transverse projection is the same at both sockets.
        transverse = np.cross(axis, [1, 0, 0])
        transverse /= np.linalg.norm(transverse)
        rotation = np.stack([np.cross(transverse, axis), transverse, axis], axis=1)
        insertion = 0.25
        translation = pin - insertion * axis - rotation @ tip
        R = ROT @ rotation @ ROT.T
        offset = landmark(rotation @ origin + translation)
        mounted = landmark(unit) @ R.T + offset
        np.testing.assert_allclose(R.T @ R, np.eye(3), atol=1e-10)
        np.testing.assert_allclose(np.linalg.det(R), 1.0, atol=1e-10)
        np.testing.assert_allclose(landmark(tip) @ R.T + offset, landmark(pin - insertion * axis))
        # Outer face of each dark louvred rectangle in the yellow surround.
        # Never count the circular socket or the four fastener heads as jets.
        corners = unit[abs(unit[:, 2] - unit[:, 2].min()) < 0.0001]
        if len(corners) != 16:
            raise ValueError("Unrecognized hand outlets")
        jets = []
        for j, (coord, sign) in enumerate(((0, 1), (1, 1), (0, -1), (1, -1))):
            rect = corners[(corners[:, coord] - tip[coord]) * sign > 1.0]
            span = np.ptp(rect, axis=0)
            if len(rect) != 4 or span[2] > 1e-4 or min(span[:2]) < 0.29:
                raise ValueError("Hand louvre corners")
            centre = landmark(rect.mean(0))
            fitted = landmark(rect) @ R.T + offset
            indices = [int(np.argmin(np.linalg.norm(vertices - corner, axis=1))) for corner in rect]
            if not np.all(labels[indices] == bone):
                raise ArithmeticError("Corner on unexpected hand")

            jets.append(
                dict(
                    name=f"hand_{j + 1}_{side}",
                    bone=bone,
                    samples=references[indices].tolist(),
                    raw_center_m=centre.tolist(),
                    center_m=(R @ centre + offset).tolist(),
                    corners_m=fitted.tolist(),
                    span_m=(scale * span[:2]).tolist(),
                    radius_m=float(scale * np.linalg.norm(span[:2]) / 2),
                    axis=(ROT @ axis).tolist(),
                    plane_residual_m=float(np.ptp(fitted @ (ROT @ axis))),
                )
            )
        result[side] = dict(
            bone=bone,
            elbow_bone=bone - 1,
            rotation=R.tolist(),
            translation_m=offset.tolist(),
            pin_tip_m=landmark(pin).tolist(),
            pin_root_m=landmark(root["center_glb_m"]).tolist(),
            seat_raw_m=landmark(tip).tolist(),
            seat_m=landmark(pin - insertion * axis).tolist(),
            pin_radius_m=end["radius_glb_m"] * scale,
            bore_radius_m=seat["radius_glb_m"] * scale,
            axis=(ROT @ axis).tolist(),
            insertion_m=scale * insertion,
            raw_seat_tip_distance_m=float(np.linalg.norm(tip - pin) * scale),
            mounted_bounds_m=[mounted.min(0).tolist(), mounted.max(0).tolist()],
            outlets=jets,
        )
    return result


def telescope_collar(key, p, labels, bone, scale, origin):
    """Three circular sections for a plume-only proxy at each RB-79 pivot."""
    if key != "ball":
        return {}
    result = {}
    for s, j in zip("lr", PIVOTS["ball"]["shoulder"], strict=True):
        v = (p[labels == j] - bone[j]) @ ROT.T * scale
        v = v[np.unique(v.round(5), axis=0, return_index=True)[1]]
        rings = []
        for x in [-0.472, 0.0, 0.498]:
            section = v[abs(v[:, 0] - x) < 0.001]
            fitted = fit(section, [1, 0, 0])
            if len(section) != 16 or max(fitted["plane_residual_m"], fitted["radius_residual_m"]) > 2e-5:
                raise ValueError("Invalid shoulder profile")
            if np.max(abs(np.asarray(fitted["center_glb_m"])[1:])) > 1e-5:
                raise ValueError("Off-axis shoulder")
            rings.append([fitted["center_glb_m"][0], fitted["radius_glb_m"]])
        all_body = (p - origin) @ ROT.T * scale
        pivot = (bone[j] - origin) @ ROT.T * scale
        sub = all_body[labels == j + 10] - pivot
        ram = all_body[labels == j + 9] - pivot
        # Flared base of the cylinder and the upper pivot lug. Both are
        # wider than the return strut further down the telescope.
        lug = v[(v[:, 0] > 0.51) & (v[:, 0] < 2.0)]
        edge = all_body[
            (labels == 3)
            & (abs(all_body[:, 1] - pivot[1]) < 0.003)
            & (all_body[:, 0] > 2.6)
            & (all_body[:, 2] < -5.03)
        ]
        if len(edge) < 1 or np.max(np.ptp(edge, axis=0)) > 1e-4:
            raise ValueError("Unknown bearing edge")
        # Hypothetical auxiliary port below the fixed bearing at the pivot
        # station. Only the bearing edge and the return strut are measured.
        foot = edge.mean(0)
        result[s] = dict(
            rings=rings,
            bearing_edge_m=foot.tolist(),
            strut_bone=j + 10,
            strut_bounds_m=[sub.min(0).tolist(), sub.max(0).tolist()],
            cylinder_bone=j + 9,
            cylinder_bounds_m=[ram.min(0).tolist(), ram.max(0).tolist()],
            lug_bounds_m=[lug.min(0).tolist(), lug.max(0).tolist()],
            underside_site_m=[*pivot[:2], foot[2] - 0.07],
        )
    return result


def zeong_torso(vertices, labels, origin, scale, references, bones):
    """Survey the internal rectangular lips and tag the two waist barrels.

    The interpretation is supplied by the user. Only the lip plane and the
    hinge locations come from the geometry. No actuator rating is inferred.
    """
    v = scale * (vertices - origin) @ ROT.T
    x, y, z = v.T
    ports, excluded = [], []
    for side, sign in (("l", 1), ("r", -1)):
        for rear in (False, True):
            bone = (33 if side == "l" else 34) if rear else 4
            indices = np.flatnonzero(
                (labels == bone)
                & (abs(abs(sign * y - 2.159) - 0.598) < 0.002)
                & (z < 0.55)
                & ((x < -0.4) if rear else (x > 5.0))
            )
            ids = indices[np.unique(v[indices].round(5), axis=0, return_index=True)[1]]
            ids = ids[np.lexsort((y[ids], x[ids].round(4)))]
            if len(ids) != 4:
                raise ValueError("Changed torso aperture")
            corners = v[ids]
            centre = corners.mean(0)
            edge = corners[2:].mean(0) - corners[:2].mean(0)
            n = np.cross(edge, [0.0, 1.0, 0.0])
            n /= np.linalg.norm(n)
            residual = float(np.max(abs((corners - centre) @ n)))
            span = [np.linalg.norm(edge), np.ptp(corners[:, 1])]
            if residual > 1e-5 or np.max(abs(np.array(span) - [0.6425, 1.1958])) > 0.001:
                raise ValueError("Torso rectangle failed planarity or width checks")
            name = ("back_" if rear else "chest_") + side
            ports.append(
                dict(
                    name=name,
                    bone=bone,
                    samples=references[ids].tolist(),
                    center_m=centre.tolist(),
                    corners_m=corners.tolist(),
                    span_m=span,
                    axis=n.tolist(),
                    radius_m=float(0.5 * np.linalg.norm(span)),
                    pivot_m=(scale * ROT @ (bones[bone] - origin)).tolist() if rear else centre.tolist(),
                    plane_residual_m=residual,
                    rear=rear,
                )
            )
        # This octagon is at the end of the small central barrel. The
        # surrounding conical recess and the barrel are both non-propulsive.
        candidate = np.flatnonzero(
            (labels == 35) & (abs(x - 4.2707) < 0.0002) & (sign * y > 1.8) & (sign * y < 2.2)
        )
        ids = candidate[np.unique(v[candidate].round(5), axis=0, return_index=True)[1]]
        if len(ids) != 8:
            raise ValueError("Changed waist barrel")
        excluded.append(
            dict(
                name="waist_" + side,
                bone=35,
                role="weapon",
                propulsive=False,
                samples=references[ids].tolist(),
                center_m=v[ids].mean(0).tolist(),
            )
        )
    return dict(outlets=ports, excluded=excluded)


def oggo_ports(vertices, labels, origin, scale, references):
    """Axial outer rims of the two end triads and pair above the barrel."""
    v = scale * (vertices - origin) @ ROT.T
    marks = []
    for side, sign in (("l", 1), ("r", -1)):
        for label, x, z, dx, dz in (
            ("top", -0.035, 0.784, 0.0, -0.50),
            ("fore", 0.643, -0.392, -0.433, 0.25),
            ("aft", -0.714, -0.392, 0.433, 0.25),
            ("center", -0.636, 0.875, 1.0, 0.0),
        ):
            mid = label == "center"
            target = np.array([x, (1.277 if mid else 3.940) * sign, z])
            n = np.array([dx, 0.0 if mid else -0.866 * sign, dz])
            radius = 0.178 if mid else 0.122
            ids = np.flatnonzero(
                (labels == 3)
                & (abs((v - target) @ n) < 0.002)
                & (abs(np.linalg.norm(v - target, axis=1) - radius) < 0.004)
            )
            ids = ids[np.unique(v[ids].round(5), axis=0, return_index=True)[1]]
            # fit operates in GLB axes. Keep the two different frames explicit.
            r = fit(vertices[ids], ROT.T @ n)
            if (
                len(ids) != (12 if mid else 8)
                or r["max_gap_deg"] > 46.0
                or r["plane_residual_m"] > 1e-5
                or r["radius_residual_m"] > 0.003
            ):
                raise ValueError(("Oggo aperture", side, label, r))
            marks.append(
                dict(
                    name="barrel_" + label + "_" + side,
                    bone=3,
                    samples=references[ids].tolist(),
                    center_m=(scale * ROT @ (np.array(r["center_glb_m"]) - origin)).tolist(),
                    axis=(ROT @ r["reaction_glb"]).tolist(),
                    radius_m=scale * r["radius_glb_m"],
                    **r,
                )
            )
    return marks


def ball_crown(vertices, labels, origin, scale, references, bones):
    """Four fixed openings. Bones 44 through 47 are separate locator nodes."""
    out = []
    for marker, label, direction in (
        (44, "fore", [-1, 0, 0]),
        (45, "l", [0, -1, 0]),
        (46, "r", [0, 1, 0]),
        (47, "aft", [1, 0, 0]),
    ):
        target = bones[marker]
        hint = np.array(direction) @ ROT
        delta = vertices - target
        ids = np.flatnonzero(
            (labels == 3)
            & (abs(delta @ hint) < 0.003)
            & (abs(np.linalg.norm(delta, axis=1) - 0.246) < 0.004)
        )
        ids = ids[np.unique(vertices[ids].round(5), axis=0, return_index=True)[1]]
        r = fit(vertices[ids], hint)
        mismatch = float(scale * np.linalg.norm(target - r["center_glb_m"]))
        if (
            len(ids) != 8
            or mismatch > 0.002
            or r["radius_residual_m"] > 0.0001
            or r["max_gap_deg"] > 46.0
            or r["plane_residual_m"] > 0.0001
        ):
            raise ValueError(("RB-79 upper ring", label, r))
        out.append(
            dict(
                name="crown_" + label,
                bone=3,
                marker=marker,
                marker_error_m=mismatch,
                samples=references[ids].tolist(),
                **r,
                center_m=(scale * ROT @ (np.array(r["center_glb_m"]) - origin)).tolist(),
                axis=(ROT @ r["reaction_glb"]).tolist(),
                radius_m=scale * r["radius_glb_m"],
            )
        )
    return out


def shoulder_vents(vertices, labels, origin, scale, references, meshes, source):
    """RX-78-2. Each shoulder has two apertures on one textured quad.

    The two long dark runs (mean RGB < 70, >10 pixels) are measured on
    the 2048 px albedo. Store the pixel bounds for this exact atlas to
    avoid requiring an image decoder for a re-scan. UV interpolation
    supplies *distinct* positions on the one common sloping plane.
    """
    v = scale * (vertices - origin) @ ROT.T
    uv = np.vstack([m.uv for m in meshes]) * 2048.0
    mat = np.concatenate([np.full(len(m.p), m.material) for m in meshes])
    corners_uv = np.array([[32.8125, 1367.0], [32.8125, 1496.0], [66.0625, 1367.0], [66.0625, 1496.0]])
    out = []
    for side, bone, sign in (("l", 23, 1.0), ("r", 35, -1.0)):
        ids = []
        for texel in corners_uv:
            found = np.flatnonzero((labels == bone) & (np.max(abs(uv - texel), axis=1) < 0.001))
            if not len(found) or np.ptp(v[found], axis=0).max() > 1e-5:
                raise ValueError("Shoulder UV corner changed")
            ids.append(found[0])
        material = source.obj["materials"][mat[ids[0]]]
        index = material["pbrMetallicRoughness"]["baseColorTexture"]["index"]
        atlas = source.image(source.obj["textures"][index]["source"])
        if (
            hashlib.sha256(atlas).hexdigest()
            != "ef9a4c8655cd935d708a5298bd94681bd5bb51d8764ef3a866b1940a6f3b77f5"
        ):
            raise ValueError("Re-measure the shoulder atlas")
        plane = v[ids]
        normal = np.cross(plane[1] - plane[0], plane[2] - plane[0])
        normal = -sign * normal / np.linalg.norm(normal)
        if -sign * normal[1] < 0.85 or normal[2] < 0.48:
            raise ValueError("Wrong shoulder plane orientation")
        for name, y0, y1 in (("fore", 1376.0, 1428.0), ("aft", 1434.0, 1487.0)):
            box = np.array([[36.0, y0], [36.0, y1], [61.0, y0], [61.0, y1]])
            a, b = ((box - corners_uv[0]) / np.ptp(corners_uv, axis=0)).T
            weights = np.column_stack(((1 - a) * (1 - b), (1 - a) * b, a * (1 - b), a * b))
            pts = weights @ plane
            centre = pts.mean(0)
            span = np.linalg.norm(pts[[1, 2]] - pts[0], axis=1)
            out.append(
                dict(
                    name=f"shoulder_{name}_{side}",
                    bone=bone,
                    samples=references[ids].tolist(),
                    sample_weights=weights.mean(0).tolist(),
                    uv_pixel_bounds=[box[0].tolist(), box[-1].tolist()],
                    center_m=centre.tolist(),
                    corners_m=pts.tolist(),
                    span_m=span.tolist(),
                    radius_m=0.5 * float(np.linalg.norm(span)),
                    axis=normal.tolist(),
                    plane_residual_m=float(np.max(abs((pts - centre) @ normal))),
                )
            )
    return out


def read_model(key, path):
    source = Source.__new__(Source)
    source.load(path)
    meshes = list(source.surfaces())
    p = np.vstack([m.p for m in meshes])
    # References into the user's model, for independent browser-side checks
    # against actual skinned vertices after applying the joint transforms.
    samples = []
    for node in source.obj["nodes"]:
        if "mesh" in node:
            for part, primitive in enumerate(source.obj["meshes"][node["mesh"]]["primitives"]):
                n = source.obj["accessors"][primitive["attributes"]["POSITION"]]["count"]
                samples.append(
                    np.column_stack([np.full(n, node["mesh"]), np.full(n, part), np.arange(n)])
                )
    references = np.vstack(samples)
    if len(references) != len(p):
        raise ArithmeticError("GLB surface indices")

    ids = {
        int(n["name"][5:]): i
        for i, n in enumerate(source.obj["nodes"])
        if n["name"].startswith("Bone_") and n["name"][5:].isdigit()
    }
    inverse = {i: j for j, i in ids.items()}
    labels = np.array([inverse[i] for mesh in meshes for i in mesh.labels])
    bone = {j: source.world[i, :3, 3] for j, i in ids.items()}
    if key in ("rx78", "zaku"):
        # Exclude the V fins, radio antenna and backpack sword. The paired
        # helmet vertices close to the sagittal plane define the crown.
        helmet = p[(labels == 8) & (abs(p[:, 0]) > 0.09) & (abs(p[:, 0]) < 0.55)]
        datum = float(np.max(helmet[:, 1]) - p[:, 1].min())
        origin = np.mean([bone[i] for i in PIVOTS[key]["hip"]], axis=0)
    else:
        datum = float(np.ptp(p[:, 1]))
        if key == "ball":
            origin = bone[3]
        elif key == "zeong":
            origin = np.array([0, 0.5 * (p[:, 1].min() + p[:, 1].max()), 0])
        else:
            origin = np.array([bone[3][0], bone[32][1], bone[4][2]])
    scale = DATA[key]["height_m"] / datum

    def body(x):
        return (scale * ROT @ (x - origin)).tolist()

    rings = []
    for name, kind, j, rough, radius, hint, count in seeds(key):
        pool = p[labels == j]
        residual = abs(np.linalg.norm(pool - rough, axis=1) - radius)
        hint = np.array(hint, dtype=float)
        normal = hint / np.linalg.norm(hint)
        # The tilted RB-79 points use a deliberately approximate axis prior.
        if name.startswith("back_"):
            normal = np.array([0, 0.866, 0.5])
        mask = (residual < 0.021) & (abs((pool - rough) @ normal) < 0.012)
        chosen = pool[mask]
        # Merge UV seams, retaining original float coordinates.
        _, unique = np.unique(chosen.round(5), axis=0, return_index=True)
        ring = fit(chosen[unique], hint)
        if (
            ring["vertices"] != count
            or ring["max_gap_deg"] > 1.3 * 360 / count
            or ring["plane_residual_m"] > 0.003
            or ring["radius_residual_m"] > 0.006
        ):
            raise ValueError((key, name, ring))
        rings.append(
            dict(
                name=name,
                kind=kind,
                bone=j,
                bone_origin_m=body(bone[j]),
                samples=references[labels == j][mask][unique].tolist(),
                **ring,
                center_m=body(ring["center_glb_m"]),
                radius_m=scale * ring["radius_glb_m"],
                axis=(ROT @ ring["reaction_glb"]).tolist(),
            )
        )
    pivots = {}
    armour = {}
    if key in ARMOUR:
        for s, arm, cap in zip("lr", PIVOTS[key]["shoulder"], ARMOUR[key], strict=True):
            parent = source.parent[ids[arm]]
            if source.parent[ids[cap]] != parent:
                raise ValueError("Armour branch changed")
            armour[s] = dict(
                upper=arm,
                bone=cap,
                parent=inverse[parent],
                link="upper_" + s,
                pivot_m=body(bone[cap]),
                weighted_vertices=int((labels == cap).sum()),
            )
    for joint, indices in PIVOTS[key].items():
        for i, side in zip(indices, ("l", "r"), strict=True):
            pivots[f"{joint}_{side}"] = dict(bone=i, glb_m=bone[i].tolist(), body_m=body(bone[i]))
    # Lower edge of each rigid shank relative to the ankle pivot. At
    # negative values the skirt wraps around the foot, so a single solid
    # contact box cannot represent it without closing the ankle socket.
    shank_edge_m = {}
    if key in ("rx78", "zaku"):
        for s in ("l", "r"):
            j = pivots["knee_" + s]["bone"]
            shank_edge_m[s] = scale * (p[labels == j, 1].min() - pivots["ankle_" + s]["glb_m"][1])
    return dict(
        collars=telescope_collar(key, p, labels, bone, scale, origin),
        mounts=zeong_hands(p, labels, origin, scale, references) if key == "zeong" else {},
        **({"torso": zeong_torso(p, labels, origin, scale, references, bone)} if key == "zeong" else {}),
        **({"barrel": oggo_ports(p, labels, origin, scale, references)} if key == "oggo" else {}),
        **({"crown": ball_crown(p, labels, origin, scale, references, bone)} if key == "ball" else {}),
        **(
            {"shoulder_vents": shoulder_vents(p, labels, origin, scale, references, meshes, source)}
            if key == "rx78"
            else {}
        ),
        **({"armour": armour} if armour else {}),
        shank_edge_m=shank_edge_m,
        model=FILES[key],
        member=f"models/{FILES[key]}.glb",
        sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
        nodes=len(source.obj["nodes"]),
        joints=len(source.obj["skins"][0]["joints"]),
        triangles=sum(len(m.faces) for m in meshes),
        bounds_glb_m=[p.min(0).tolist(), p.max(0).tolist()],
        full_span_glb_m=np.ptp(p, axis=0).tolist(),
        origin_glb_m=origin.tolist(),
        datum_glb_m=datum,
        scale=scale,
        pivots=pivots,
        rings=rings,
    )


def scan(archive):
    digest = fingerprint(archive)
    registered = digest in ARCHIVES or digest in (TREE_ID, WEAPONS_TREE)
    data = dict(
        format=2,
        sha256=CALIBRATION if registered else digest,
        source_archives=ARCHIVES if registered else {digest: "new survey"},
        coordinates="body_xyz_m = scale * (glb_m - origin_glb_m)[2,0,1]; axis is reaction",
        models={},
    )
    with models_at(archive) as z, TemporaryDirectory() as folder:
        for key in ORDER:
            name = FILES[key] + ".glb"
            path = Path(folder) / name
            path.write_bytes(z.read("models/" + name))
            data["models"][key] = read_model(key, path)
    return data


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("archive", type=Path)
    cli.add_argument("--output", type=Path, default=DEFAULT)
    cli.add_argument("--check", action="store_true")
    args = cli.parse_args()
    data = scan(args.archive)
    print(
        "Input manifest SHA256" if args.archive.is_dir() else "Input ZIP SHA256",
        fingerprint(args.archive),
    )
    if args.check:
        if json.loads(args.output.read_text()) != data:
            raise ValueError(
                "Archive or measurements differ. Compare a fresh --output before replacing."
            )
    else:
        args.output.parent.mkdir(exist_ok=True, parents=True)
        write(args.output, data)
    for key, model in data["models"].items():
        print(key, model["sha256"][:12], len(model["rings"]), round(model["scale"], 6))


if __name__ == "__main__":
    main()
