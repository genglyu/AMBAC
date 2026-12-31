"""One measured installation for both the five-body simulator and the flight range.

The shared vehicle names use the reviewed intersection of the second GLB survey,
its fitted openings and the reference clearance check. There is no fallback
to the additional control sites on the historical rigs.
"""

from dataclasses import replace
from hashlib import sha256
from io import StringIO

import mujoco as mj
import numpy as np

from . import fleet
from .build import compile_urdf, urdf
from .common import D2R, Jet, Joint
from .ms_model import CANT_DEG, Surveyed, measurements

FOLDER = fleet.FOLDER
SURVEY = fleet.SURVEY
VERSION = fleet.VERSION
# Only the checked record determines which surveyed openings are usable.
LAYOUT = {k: fleet.read(k, "physics")["profile"] for k in fleet.VEHICLES}
ALLOWED = {k: " ".join(p["name"] for p in fleet.read(k, "physics")["ports"]) for k in LAYOUT}


def visual_binding(key, folder):
    """Construct the visual transform from the same measured frames as the rig."""
    p = installed(key)
    scan = p.scan
    blob = (folder / fleet.entry(key)["appearance"]).read_bytes()
    if sha256(blob).hexdigest() != scan["sha256"]:
        raise ValueError("Mismatch between skin and rig")
    # The full survey also includes occluded openings. Markers are never valves.
    marks = []
    for source in Surveyed(key, p.mode).registration:
        mark = dict(source)
        if "samples" not in mark:
            mark["samples"] = p.rings[mark.get("candidate", mark["name"])]["samples"]
        marks.append(mark)
    return dict(
        model=scan["model"],
        member=scan["member"],
        scale=scan["scale"],
        origin=scan["origin_glb_m"],
        mounts=scan["mounts"],
        armour=scan.get("armour", {}),
        joints=p.data["joints"],
        pose=p.q.tolist(),
        pivots={n: x["bone"] for n, x in scan["pivots"].items()},
        cant=CANT_DEG.get(key, 0),
        latest={"marks": marks},
    ), blob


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


def survey_check(key):
    """Independent reconstruction from the survey for the audit only."""
    if sha256(fleet.SURVEY_FILE.read_bytes()).hexdigest() != SURVEY:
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


class Installed(Surveyed):
    """One checked physical record. Never build a nominal substitute at runtime."""

    def __init__(self, key):
        entry = fleet.entry(key)
        if sha256(fleet.SURVEY_FILE.read_bytes()).hexdigest() != SURVEY:
            raise ValueError("Review changed GLB registration before using this installation")
        self.name = key
        self.base = FOLDER / key
        self.scan = scan = measurements()["models"][key]
        self.data = data = fleet.read(key, "physics", folder=FOLDER)
        if (
            data["key"] != key
            or data["installation"] != VERSION
            or entry["appearance"] != scan["member"]
            or data["survey_sha256"] != SURVEY
            or data["glb_sha256"] != scan["sha256"]
        ):
            raise ValueError(f"Incompatible registration for {key}")
        self.mode = data["profile"]
        self.profile = data["source_profile"]
        self.meta = data["spec"]
        self.gross = data["mass_kg"]
        self.thrust = data["budgets"]["total_N"]
        self.rcs = data["budgets"]["rcs_total_N"]
        self.prop = self.thrust - self.rcs
        self.split = data["assumptions"]["rcs_fraction"]
        self.ports = [Jet(**v) for v in data["ports"]]
        self.registration = data["registration"]
        self.blocks = data["links"]
        self.parts = {k: r["boxes"] for k, r in self.blocks.items() if r["boxes"]}
        self.joints = [
            Joint(
                j["name"],
                j["parent"],
                j["link"],
                j["origin"],
                j["axis"],
                j["limits_deg"],
                j["effort_Nm"],
                j["speed_rad_s"],
            )
            for j in data["joints"]
        ]
        self.pose = data["reference_pose_deg"]
        self.q = np.asarray(self.pose) * D2R
        self.pivots = {k: np.array(v["body_m"]) for k, v in scan["pivots"].items()}
        self.rings = {r["name"]: r for r in scan["rings"]}
        self.cant = data["prepared_main_deg"]
        self.wired, self.barrel = key == "zeong", key == "oggo"
        self.released = ""
        self.full = True

    def description(self):
        return urdf(self.name, self.blocks, self.ports, None, table=self.joints)

    def compile(self, directory=None):
        """A carried load is a transient change. Never publish a second URDF or XML."""
        self.xml = compile_urdf(StringIO(self.description()))
        if "left_shield_kg" in self.data:
            plate = len(self.parts["fore_l"]) - 1
            self.xml = self.xml.replace(f'name="collision_fore_l_{plate}"', 'name="shield"')
        return self._bind()

    def _bind(self):
        self.model = mj.MjModel.from_xml_string(self.xml)
        self.data.update(
            extent_datum_m=self.extents(self.q * 0).tolist(),
            extent_ready_m=self.extents(self.q).tolist(),
        )
        return self


def installed(key):
    return Installed(key)


def published(key):
    """Refuse a modified robot description before constructing the simulator."""
    source = fleet.checked(key, "urdf", folder=FOLDER)
    p = installed(key)
    if source.read_bytes() != p.description().encode():
        raise ValueError(f"Missing or changed surveyed URDF: {source}")
    p.xml = compile_urdf(source)
    p.data["urdf_sha256"] = fleet.entry(key)["urdf"]["sha256"]
    return p._bind()


def main():
    import json

    print(f"{fleet.verify_sources()} source files checked")
    for key in LAYOUT:
        p = published(key)
        check = survey_check(key)
        for field, value in check.data.items():
            if json.loads(json.dumps(value)) != p.data[field]:
                raise ValueError(f"{key}: registration mismatch for {field}")
        visual_binding(key, fleet.ASSETS)
        print(key, p.model.nsite, "registered sites", fleet.path(key, "urdf"))


if __name__ == "__main__":
    main()
