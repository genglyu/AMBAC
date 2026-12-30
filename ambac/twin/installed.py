"""One measured installation for both the five-body simulator and the flight range.

Keep the original experiment profiles addressable by their explicit names.
Bare vehicle names use the reviewed intersection of the second GLB survey,
its fitted openings and the reference clearance check. There is no fallback
to the additional control sites on the historical rigs.
"""

import argparse
import json
from dataclasses import replace
from hashlib import sha256
from pathlib import Path
from tempfile import TemporaryDirectory

import mujoco as mj
import numpy as np

from . import OUT, ROOT
from .build import compile_urdf, urdf
from .ms_model import Surveyed
from .ms_scan import DEFAULT

LAYOUT = {
    "rx78": "ms_grille",
    "zaku": "ms_outer",
    "ball": "ms_crown",
    "zeong": "ms_wire",
    "oggo": "ms_rcs",
}
FOLDER = OUT / "installed"

# Freeze the accepted, named subset. A new recognition or new site in an
# experiment requires an explicit review. Never infer equipment from rank.
SOLE = "main_l sole1_l main_r sole1_r"
ALLOWED = {
    "rx78": SOLE + " sole2_l sole2_r shoulder_fore_l shoulder_aft_l shoulder_fore_r shoulder_aft_r",
    "zaku": SOLE,
    "ball": "back_l back_r lower_0 crown_fore crown_l crown_r rcs_aux_14 rcs_aux_16 rcs_aux_18 rcs_aux_20",
    "oggo": "pod_l pod_r barrel_top_l barrel_aft_r barrel_fore_r barrel_top_r",
    "zeong": "front_l front_r aft_0 aft_1 aft_2 aft_3 aft_4 chest_l chest_r "
    + " ".join(f"hand_{j}_{s}" for s in "lr" for j in range(1, 5)),
}
SURVEY = "806179fca0c424d727a7f1b1298256535d7204b6cb6bb70f17c320fd0595324f"
VERSION = "ambac.installation.2"


def visual_binding(key, folder):
    """Read only the user's measured skin, never an earlier flight solution."""
    data = json.loads((ROOT / "results/film/replay" / (key + ".json")).read_bytes())
    visual = {
        k: data[k]
        for k in (
            "model",
            "member",
            "scale",
            "origin",
            "mounts",
            "armour",
            "joints",
            "pose",
            "pivots",
            "cant",
        )
    }
    visual["latest"] = {"marks": data["latest"]["marks"]}
    blob = (folder / data["member"]).read_bytes()
    if sha256(blob).hexdigest() != data["hash"]:
        raise ValueError("Mismatch between skin and rig")
    return visual, blob


def vectoring(key, ports, hands):
    """Publish only the axes and travel that the same MainDrive permits."""
    from .ms_vector import BACKPACK, CHEST_MAX, RATE, SIDE_GAIN, SIDE_SLOPE, limit

    table = {}
    for p in ports:
        if p.name in hands:
            h = hands[p.name]
            table[p.name] = dict(
                drive="hand", cone=h["cone_deg"], speed=h["rate_deg_s"], spread=h["spread_deg"]
            )
        elif key in BACKPACK and p.group == "main":
            table[p.name] = dict(
                drive="bell",
                cone=limit(key, p.name),
                speed=RATE,
                pitchMin=BACKPACK[key],
                sideSlope=SIDE_SLOPE,
                sideGain=SIDE_GAIN,
            )
        elif key == "zeong" and (p.group == "main" or p.name.startswith("chest_")):
            cfg = dict(drive="skirt", cone=limit(key, p.name), speed=RATE)
            if p.name.startswith("chest_"):
                cfg.update(drive="pitch", pitchMax=CHEST_MAX)
            table[p.name] = cfg
        else:
            table[p.name] = dict(drive="fixed")
    return table


def installed(key):
    """Filter before compiling any URDF, MJCF, collision or actuator table."""
    if sha256(DEFAULT.read_bytes()).hexdigest() != SURVEY:
        raise ValueError("Review changed GLB registration before using this installation")
    p = Surveyed(key, LAYOUT[key])
    marks = {m["name"]: m for m in p.registration}
    expected = ALLOWED[key].split()
    if len(marks) != len(p.registration) or not set(expected) <= marks.keys():
        raise ValueError("Missing or duplicated registered opening")
    enabled = []
    feeds = {}
    limits = {}
    if key == "zeong":
        # The measured outlets stay on their forearms. The carrier may
        # use the existing independent modules while latched on the new rig.
        from .ms_module import CAP
        from .ms_reel import Experiment

        cfg = Experiment()
        feeds = {"hand_l": 4 * CAP, "hand_r": 4 * CAP}
    for jet in p.ports:
        if jet.name not in expected:
            continue
        m = marks[jet.name]
        if (
            not jet.source.startswith("GLB")
            or jet.link != m["link"]
            or not np.allclose([jet.pos, jet.axis], [m["local_m"], m["axis"]], atol=1e-9, rtol=0)
        ):
            raise ValueError(f"Unregistered actuator frame: {jet.name}")
        if m.get("independent"):
            if key != "zeong" or jet.limit or not jet.name.startswith("hand_"):
                raise ValueError("Unrecognised independent module")
            jet = replace(jet, limit=CAP, source="GLB hand louvre, independent forearm supply")
            limits[jet.name] = dict(
                feed="hand_" + jet.name[-1],
                cone_deg=cfg.gimbal,
                rate_deg_s=cfg.slew,
                spread_deg=cfg.spread,
            )
        if jet.limit <= 0:
            raise ValueError(f"An inhibited opening cannot be enabled: {jet.name}")
        enabled.append(jet)
    if sorted(j.name for j in enabled) != sorted(expected):
        raise ValueError("Installed port list mismatch")
    exclusions = {
        n: p.data.get("inhibited", {}).get(n) or ("stowed" if m.get("rear") else "obstructed")
        for n, m in marks.items()
        if n not in expected
    }
    p.ports = enabled
    p.registration = [marks[j.name] for j in p.ports]
    p.base = FOLDER / key
    p.data.pop("replaced_sites", None)
    p.data.update(
        installation=VERSION,
        survey_sha256=SURVEY,
        source_profile=p.profile,
        independent_N=feeds,
        hand_vectoring=limits,
        vectoring=vectoring(key, enabled, limits),
        inhibited=exclusions,
        registration=p.registration,
        ports=[j.record() for j in p.ports],
    )
    p.data["assumptions"].update(
        auxiliary="registered only, independent mounted hand supplies",
        gimbal="local reaction axes, see ms_vector",
    )
    return p


def published(key):
    """Read the installed URDF itself. A changed mount is never a fallback."""
    p = installed(key)
    source = p.base / f"{key}.urdf"
    with TemporaryDirectory() as tmp:
        check = Path(tmp) / source.name
        urdf(key, p.blocks, p.ports, check, table=p.joints)
        if not source.is_file() or source.read_bytes() != check.read_bytes():
            raise ValueError(f"Missing or changed surveyed URDF: {source}")
    # Forces and supply groups do not fit in a URDF fixed joint. The released
    # sidecar must carry exactly the inventory that generated this tree.
    sidecar = source.with_name("rig.json")
    if not sidecar.is_file():
        raise ValueError(f"Missing surveyed rig: {sidecar}")
    record = json.loads(sidecar.read_bytes())
    for field in (
        "key",
        "installation",
        "source_profile",
        "budgets",
        "glb_sha256",
        "survey_sha256",
        "inhibited",
        "registration",
        "ports",
        "independent_N",
        "hand_vectoring",
        "vectoring",
    ):
        if record.get(field) != json.loads(json.dumps(p.data[field], allow_nan=False)):
            raise ValueError(f"Changed surveyed rig {key}: {field}")
    p.xml = compile_urdf(source)
    p.model = mj.MjModel.from_xml_string(p.xml)
    p.data.update(
        extent_datum_m=p.extents(p.q * 0).tolist(),
        extent_ready_m=p.extents(p.q).tolist(),
        urdf_sha256=sha256(source.read_bytes()).hexdigest(),
    )
    return p


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=FOLDER)
    args = parser.parse_args()
    for key in LAYOUT:
        p = installed(key).compile(args.output / key)
        print(key, p.model.nsite, "registered sites", args.output / key / (key + ".urdf"))


if __name__ == "__main__":
    main()
