"""Registered MS-series geometry on the existing parametric dynamics.

ms_ports changes only the major outlet lines and their moving mounts.
ms additionally updates pivots and simple mass/collision proxies. The
original models and their recorded experiments are left intact.
"""

import json
from dataclasses import replace
from functools import lru_cache

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from .build import compile_urdf, urdf, write
from .common import Jet, articulated, unit
from .design import FOLDER as OLD
from .design import Design
from .design_data import ORDER
from .mechanical import SLEEVE, aggregate, box
from .ms_scan import DEFAULT

FOLDER = OLD / "ms"
MODES = ("ms_ports", "ms")
PROFILES = {f"{key}_{mode}": (key, mode) for key in ORDER for mode in MODES}
# Prepared fixed angles chosen strictly inside the rate/deflection bound.
CANT_DEG = {"rx78": 14.0, "zaku": 12.0}
for family in CANT_DEG:
    PROFILES[family + "_ms_cant"] = (family, "ms_cant")
PROFILES["ball_ms_bracket"] = ("ball", "ms_bracket")
PROFILES["rx78_ms_box"] = ("rx78", "ms_box")
for extra in ("ms_box", "ms_free_l", "ms_free_r", "ms_free_lr"):
    PROFILES["zeong_" + extra] = ("zeong", extra)
PROFILES["oggo_ms_turn"] = ("oggo", "ms_turn")
# Preserve the original 19-profile paired experiment. Replacing four sites
# is an intervention, including when both forearms are still attached.
WIRE_PROFILES = {
    "zeong_ms_wire" + suffix: ("zeong", "ms_wire" + suffix)
    for suffix in ("", "_free_l", "_free_r", "_free_lr")
}
BARREL_PROFILES = {"oggo_ms_rcs": ("oggo", "ms_rcs"), "oggo_ms_duct": ("oggo", "ms_duct")}
CROWN_PROFILES = {"ball_ms_crown": ("ball", "ms_crown")}
ROLL_PROFILE = "rx78_ms_grille_roll"
REACH_PROFILE = "rx78_ms_grille_reach"
SABER_PROFILE = "rx78_ms_grille_saber"
SABER_KG = 250.0
RACK_PROFILE = "rx78_ms_grille_rack"
GRIP_PROFILE = "rx78_ms_grille_grip"
PLATE_PROFILES = (ROLL_PROFILE, REACH_PROFILE, SABER_PROFILE, RACK_PROFILE, GRIP_PROFILE)
SHOULDER_PROFILES = {
    "rx78_ms_grille" + s: ("rx78", "ms_grille" + s)
    for s in ("", "_cant", "_roll", "_reach", "_saber", "_rack", "_grip")
}
OUTER_PROFILES = {"zaku_ms_outer" + s: ("zaku", "ms_outer" + s) for s in ("", "_cant")}
REVISIONS = WIRE_PROFILES | BARREL_PROFILES | CROWN_PROFILES | SHOULDER_PROFILES | OUTER_PROFILES
SURVEYED = PROFILES | REVISIONS
SIDES = (("l", 1), ("r", -1))


@lru_cache(maxsize=1)
def measurements():
    return json.loads(DEFAULT.read_text())


def vector(v):
    return np.asarray(v, dtype=float)


def calibrated_design(key, mode):
    return Surveyed(key, mode) if (key, mode) in SURVEYED.values() else Design(key, mode)


class Surveyed(Design):
    def __init__(self, key, mode="ms"):
        if (key, mode) not in SURVEYED.values():
            raise ValueError((key, mode))
        super().__init__(key)
        self.mode = mode
        self.profile = f"{key}_{mode}"
        self.base = FOLDER / "plants" / self.profile
        self.scan = measurements()["models"][key]
        self.pivots = {k: vector(v["body_m"]) for k, v in self.scan["pivots"].items()}
        self.rings = {r["name"]: r for r in self.scan["rings"]}
        self.full = mode != "ms_ports"
        self.cant = CANT_DEG[key] if mode.endswith("_cant") else 0.0
        self.registration = []
        self.released = mode.partition("_free_")[2]
        self.wired = mode.startswith("ms_wire")
        self.barrel = self.profile in BARREL_PROFILES
        if self.profile in REVISIONS and "armour" in self.scan:
            self.data["armour"] = self.scan["armour"]
        old = self.ports
        self.ports = []
        if self.full:
            if key in ("rx78", "zaku"):
                self.humanoid()
            else:
                getattr(self, "resize_" + key)()
        if self.profile in PLATE_PROFILES:
            from .payload import articulated_elbow, with_roll

            self.joints = articulated_elbow(self.joints)
            if self.profile == REACH_PROFILE:
                # Study a wider left axial bearing separately. Do not raise
                # its speed or torque ratings or change the standard rig.
                self.joints = tuple(
                    replace(j, limits=[-100.0, j.limits[1]]) if j.name == "shoulder_twist_l" else j
                    for j in self.joints
                )
            self.q = with_roll(self.q)
            self.pose.insert(4, 0.0)
            self.parts["hull"][0]["mass"] -= SLEEVE
            # The adapter stays with the forearm, including its mass already
            # in the forearm budget. The 20 mm latch stroke has no dynamics.
            self.plate = json.loads((FOLDER / "gear/rx78/shield.json").read_text())
            if self.profile in (RACK_PROFILE, GRIP_PROFILE):
                from .ms_saber import install

                install(self)
            if self.profile == SABER_PROFILE:
                # The arm bracket leaves the hand available. Carry the hilt
                # from the first state, on the measured opposite palm socket.
                reg = json.loads((FOLDER / "gear/rx78/registration.json").read_text())
                shaft = reg["items"]["hilt"]
                offset = vector(self.plate["palm_m"]) - shaft["held_m"]
                boxes = [
                    box(
                        SABER_KG * b["mass"] / reg["load_kg"], (offset + b["center"]).tolist(), b["size"]
                    )
                    for b in shaft["boxes"]
                ]
                self.parts["fore_l"].extend(boxes)
                self.gross += SABER_KG
                # The beam has no mass or contact response. Its radius and
                # length are study parameters used in the geometry audit.
                beam = dict(
                    length_m=10.0,
                    radius_m=0.11,
                    start_m=boxes[-1]["center"][0]
                    + boxes[-1]["size"][0] / 2
                    - self.plate["palm_m"][0]
                    + 0.02,
                )
                self.data["left_hilt"] = dict(
                    mass_kg=SABER_KG,
                    boxes=boxes,
                    axis=shaft["axis"],
                    beam=beam,
                    held_m=self.plate["palm_m"],
                    socket=self.plate["palm"],
                )
            self.parts["fore_l"].append(self.plate["adapter"])
        self.blocks = aggregate(self.parts, self.joints, self.gross)
        self.major()
        self.attitude_ports([p for p in old if p.group == "rcs"])
        if key == "zeong" and self.full and mode != "ms_box":
            self.hand_ports()
            self.data.update(
                released_sides=list(self.released),
                mount_insertion_m=0.25,
                hand_mass_fraction_of_forearm=0.90,
            )
        # The "ports" intervention isolates position, axis and mount. Only
        # the complete model also applies measured diameters to the plume.
        if self.full:
            radii = {v["name"]: v["radius_m"] for v in self.registration}
            for nozzle in self.ports:
                nozzle.radius_m = radii.get(nozzle.name)
        if any(np.linalg.eigvalsh(b["inertia"]).min() <= 0 for b in self.blocks.values()):
            raise ValueError("Invalid inertia tensor")
        if not np.isclose(self.rcs + sum(p.limit for p in self.ports if p.group != "rcs"), self.thrust):
            raise ValueError("Thrust budget changed")
        if len(set(p.name for p in self.ports)) != len(self.ports):
            raise ValueError("Duplicate port name")
        self.data.update(
            profile=mode,
            specimen=self.scan["model"],
            mass_kg=self.gross,
            spec_origin="reference height, mass and thrust budgets only",
            prepared_main_deg=self.cant,
            assumptions=dict(
                constant_mass=True,
                rcs_fraction=self.split,
                shape="measured pivots with proxy boxes" if self.full else "old rigid bodies",
                pressure="fixed group budget; no inference of thrust or flow from area",
                gimbal="pre-aimed, main locked"
                if self.cant
                else "neutral fitted reaction, limits unchanged",
                exhaust_radius="fitted rim where registered" if self.full else "reference by group",
                passive_geometry="rigid analytical blocks",
                registration="GLB bind pose to q=0 link frames",
                auxiliary="supplemental unless tagged candidate",
            ),
            joints=articulated(self.joints),
            links=self.blocks,
            reference_pose_deg=self.pose,
            ports=[p.record() for p in self.ports],
            registration=self.registration,
            archive_sha256=measurements()["sha256"],
            glb_sha256=self.scan["sha256"],
        )
        self.data["budgets"].update(
            main_N=sum(p.limit for p in self.ports if p.group == "main"),
            leg_N=sum(p.limit for p in self.ports if p.group == "sole"),
        )

    def carry(self, boxes):
        """Add the gripped rigid solids before importing the multibody model."""
        if (
            self.profile not in ("rx78_ms_grille", "zaku_ms_outer", *PLATE_PROFILES)
            or "right_hand" in self.data
            or len(self.parts["fore_r"]) != 1
        ):
            raise ValueError("Expected an unladen registered arm")
        self._add_load("fore_r", boxes)

    def attach_shield(self, mass):
        """The removable plate and its permanently installed latch are distinct."""
        if not np.isfinite(mass) or mass <= 0:
            raise ValueError("The attached shield must have a positive mass")
        if self.profile not in PLATE_PROFILES or "left_shield_kg" in self.data:
            raise ValueError("Supply one left shield on the RX roll bearing")
        self._add_load("fore_l", [box(mass, self.plate["center_m"], self.plate["size_m"])])
        self.data["left_shield_kg"] = mass

    def _add_load(self, link, boxes):
        self.parts[link].extend(boxes)
        mass = sum(b["mass"] for b in boxes)
        self.gross += mass
        self.blocks = aggregate(self.parts, self.joints, self.gross)
        self.data.update(
            links=self.blocks, mass_kg=self.gross, payload_kg=self.data.get("payload_kg", 0.0) + mass
        )

    def resize(self, name, i, center, size):
        if np.min(size) <= 0:
            raise ValueError("Invalid box")
        b = self.parts[name][i]
        b.update(center=vector(center).tolist(), size=vector(size).tolist())

    def set_origin(self, name, value):
        next(j for j in self.joints if j.name == name).origin = vector(value).tolist()

    def humanoid(self):
        z = self.name == "zaku"
        p = self.pivots
        shoulder = p["shoulder_l"][2]
        ankle = float(
            self.scan["scale"]
            * (self.scan["pivots"]["ankle_l"]["glb_m"][1] - self.scan["bounds_glb_m"][0][1])
        )
        self.ankle = ankle
        height = self.meta["height_m"] - (-p["ankle_l"][2] + ankle)
        neck = height - (2.03 if z else 2.11)
        self.resize("hull", 0, [0, 0, 0.37], [2.26 if z else 2.1, 3.36 if z else 3.13, 2.12])
        self.resize(
            "hull",
            1,
            [-0.04, 0, (neck + 1.43) / 2],
            [2.46 if z else 2.23, 3.45 if z else 3.36, neck - 1.43],
        )
        self.resize(
            "hull",
            2,
            [-0.12, 0, (neck + height) / 2],
            [2.61 if z else 1.98, 2.53 if z else 1.88, height - neck],
        )
        self.resize(
            "hull",
            3,
            [-1.98 if z else -1.91, 0, shoulder - 0.38],
            [1.44 if z else 1.36, 2.24 if z else 2.21, 2.92],
        )
        for s, d in SIDES:
            arm, elbow, hip, knee, foot = [
                p[x + "_" + s] for x in ("shoulder", "elbow", "hip", "knee", "ankle")
            ]
            for n, v in (
                ("shoulder_pitch", arm),
                ("elbow", elbow - arm),
                ("hip_pitch", hip),
                ("knee", knee - hip),
                ("ankle_roll", foot - knee),
            ):
                self.set_origin(n + "_" + s, v)
            reach = arm[2] - elbow[2]
            self.resize(
                "upper_" + s,
                0,
                [0, 0, -0.39 * reach],
                [1.4 if z else 1.25, 1.33 if z else 1.25, 1.06 * reach],
            )
            if z:
                self.resize(
                    "upper_" + s,
                    1,
                    [0, 1.08 * d, -0.36 if d > 0 else -1.6],
                    [2.33, 0.88 if d > 0 else 0.39, 1.76 if d > 0 else 4.31],
                )
            self.resize("fore_" + s, 0, [0, 0, -2.03], [1.44 if z else 1.2, 1.36 if z else 1.15, 4.18])
            thigh = hip[2] - knee[2]
            shin = knee[2] - foot[2]
            self.resize(
                "thigh_" + s,
                0,
                [0, 0, -0.48 * thigh],
                [1.7 if z else 1.58, 1.71 if z else 1.50, thigh - 0.39],
            )
            length = shin - 0.54
            # Truncate a rectangular shank at the measured lower edge if
            # it exceeds that length. Retain the original top, mass and
            # joint. The uncorrected RX proposal is kept as a control.
            trim = max(0.0, self.scan["shank_edge_m"][s] - (0.01 * shin + 0.27))
            if self.mode == "ms_box":
                trim = 0.0
            self.resize(
                "shin_" + s,
                0,
                [0, 0, -0.49 * shin + 0.5 * trim],
                [1.88 if z else 1.72, 1.87 if z else 1.68, length - trim],
            )
            self.resize(
                "foot_" + s,
                0,
                [0.49 if z else 0.952, 0.09 * d, -ankle + 0.71],
                [4.38 if z else 4.57, 2.42 if z else 2.13, 1.42],
            )

    def resize_ball(self):
        # The supplied model has a straight, extended telescope at the
        # surveyed instant. Leave two angular axes and one elbow per arm.
        self.resize("hull", 0, [0, 0, 0], [6.85, 7.04, 7.04])
        self.resize("hull", 1, [0, 0, 4.23], [2.38, 2.77, 2.04])
        self.resize("hull", 2, [4.07, 0, 6.15], [20.25, 1.54, 1.83])
        if self.mode == "ms_crown":
            # Leave the four measured exits outside the taper at the crown.
            pieces = self.parts["hull"]
            m = pieces[0]["mass"]
            part = 6.85 * 7.04 * 6.27 / (6.85 * 7.04 * 6.27 + 4.5**2 * 0.77)
            pieces[0] = box(m * part, [0.0, 0.0, -0.385], [6.85, 7.04, 6.27])
            pieces.append(box(m * (1.0 - part), [0.0, 0.0, 3.135], [4.5, 4.5, 0.77]))
        for s, _ in SIDES:
            p = self.pivots
            a, b, c = [p[k + "_" + s] for k in ("shoulder", "elbow", "wrist")]
            self.set_origin("pitch_" + s, a)
            self.set_origin("elbow_" + s, b - a)
            self.resize("upper_" + s, 0, (b - a) * 0.5, [b[0] - a[0] + 0.42, 1.24, 1.41])
            # Lower return link of the telescope, from the under-arm strut.
            support = self.parts["upper_" + s]
            m = support[0]["mass"] * 0.23
            support[0]["mass"] -= m
            bottom = -self.scan["origin_glb_m"][1] * self.scan["scale"] - a[2]
            support.append(box(m, [2.97, 0.0, bottom + 0.465], [5.95, 0.93, 0.93]))
            if self.mode in ("ms_bracket", "ms_crown"):
                # The short actuator guard extends further aft than the
                # long telescope. Its mass is already in the return strut.
                for tag in ("strut", "cylinder", "lug"):
                    lo, hi = vector(self.scan["collars"][s][tag + "_bounds_m"])
                    support.append(box(0.0, ((lo + hi) * 0.5).tolist(), (hi - lo).tolist()))
            self.resize("fore_" + s, 0, (c - b) * 0.5, [c[0] - b[0], 1.07, 1.15])
            self.resize("fore_" + s, 1, c - b, [1.41, 1.44, 2.93])
            self.resize("fore_" + s, 2, c - b + [1.03, 0, 0.99], [2.2, 1.12, 0.67])
            self.resize("fore_" + s, 3, c - b + [1.03, 0, -0.99], [2.2, 1.12, 0.67])

    def resize_zeong(self):
        self.resize("hull", 0, [0, 0, -6.09], [12.5, 12.2, 2.72])
        self.resize("hull", 1, [0.27, 0, -2.91], [9.60, 9.35, 4.09])
        self.resize("hull", 2, [1.42, 0, 2.51], [6.7, 6.02, 6.66])
        self.resize("hull", 3, [1.98, 0, 7.15], [3.18, 3.12, 3.0])
        # Aft lip below the seven bells. The inside is open to the plume.
        m = 0.01 * self.gross
        self.parts["hull"][0]["mass"] -= m
        self.parts["hull"].append(box(m, [-6.14, 0, -7.74], [1.27, 3.66, 1.82]))
        if self.mode != "ms_box":
            # A single rectangular skirt fills the space directly below
            # both elbow sockets. Approximate the measured taper with
            # horizontal layers, clipping the two forward corners. Split
            # the previous layer masses by volume, keep the original sum.
            def layer(index, bounds):
                pieces = []
                mass = self.parts["hull"][index]["mass"]
                for lo, hi, left, right, half_width in bounds:
                    dims = [right - left, 2 * half_width, hi - lo]
                    pieces.append(
                        box(float(np.prod(dims)), [(left + right) / 2, 0, (lo + hi) / 2], dims)
                    )
                factor = mass / sum(x["mass"] for x in pieces)
                for x in pieces:
                    x["mass"] *= factor
                self.parts["hull"][index] = pieces[0]
                self.parts["hull"].extend(pieces[1:])

            layer(0, [(-7.45, -4.90, -5.60, 4.23, 6.18), (-7.45, -4.90, 4.23, 6.60, 4.30)])
            if self.wired:
                # The broad torso proxy sealed the two aft exhausts. Model
                # a narrower lower rib under their hinges. Keep the layer
                # mass and recompute COM and inertia just as for the skirt.
                layer(2, [(-0.82, 1.8, -0.50, 4.77, 3.01), (1.8, 5.84, -1.93, 4.77, 3.01)])
            layer(
                1,
                [
                    (-4.90, -3.37, -3.90, 3.80, 5.55),
                    (-4.90, -3.37, 3.80, 6.08, 4.19),
                    (-3.37, -2.28, -2.82, 3.18, 4.88),
                    (-3.37, -2.28, 3.18, 5.55, 3.58),
                    (-2.28, -1.53, -1.72, 3.88, 4.01),
                    (-2.28, -1.53, 3.88, 4.99, 2.65),
                    (-1.53, -0.82, -0.77, 4.55, 3.25),
                ],
            )
            # Bone 35 flares beyond the load-bearing layers. Two local
            # contact pieces approximate the outer lip. Their mass has
            # already been accounted for in the layers above.
            for a, b, w, z0, z1 in [(-0.5, 3.12, 6.48, -6.6, -4.92), (3.12, 4.42, 5.75, -5.36, -4.43)]:
                self.parts["hull"].append(
                    box(0.0, [(a + b) / 2, 0, (z0 + z1) / 2], [b - a, 2 * w, z1 - z0])
                )
        for s, d in SIDES:
            a, b, c = [self.pivots[k + "_" + s] for k in ("shoulder", "elbow", "wrist")]
            self.set_origin("pitch_" + s, a)
            self.set_origin("elbow_" + s, b - a)
            self.resize("upper_" + s, 0, (b - a) * 0.5, [1.89, 1.78, a[2] - b[2]])
            self.resize("upper_" + s, 1, [0, 0.64 * d, 0.5], [3.34, 2.54, 2.63])
            arm = "fore_" + s
            if self.mode == "ms_box":
                self.resize(arm, 0, (c - b) * 0.56, [1.68, 1.69, b[2] - c[2] + 0.66])
                continue
            # The surviving elbow carries the pivot and stub even after
            # release. Total arm mass is unchanged while both units dock.
            fit = self.scan["mounts"][s]
            tip = vector(fit["pin_tip_m"]) - b
            mass = self.parts[arm][0]["mass"]
            self.parts[arm] = [box(0.10 * mass, (0.5 * tip).tolist(), [0.86, 0.74, -tip[2]])]
            if s in self.released:
                self.gross -= 0.90 * mass
                continue
            origin = vector(fit["seat_m"]) - b
            axis = vector(fit["axis"])
            # Measured bands along the pod from the throat. The connector
            # between the four jets is hollow in the skin. Contact uses the
            # outer band only and ignores internal mating surfaces.
            for fraction, offset, dims in (
                (0.18, 0.025, [3.36, 3.36, 0.73]),
                (0.27, 1.18, [2.10, 2.10, 1.56]),
                (0.24, 2.74, [2.08, 2.08, 1.56]),
                (0.14, 4.53, [1.38, 2.62, 2.02]),
                (0.07, 6.52, [0.57, 2.20, 1.96]),
            ):
                center = origin + offset * axis
                if fraction == 0.07:
                    center += [0.40, 0.04 * d, 0]
                if fraction == 0.14:
                    center += [0.05, -0.16 * d, 0]
                self.parts[arm].append(box(fraction * mass, center.tolist(), dims))
            # The thumb is inset relative to the palm centre and reaches
            # 1.73 m inboard of the socket axis on both rigid hand meshes.
            self.parts[arm].append(
                box(0.0, (origin + [-0.39, -1.59 * d, -4.83]).tolist(), [0.66, 0.30, 2.10])
            )

    def hand_ports(self):
        # Record the hardware on the forearm frame. Its separate supply
        # cannot be spent by the docked carrier, even in native mode.
        for side, mount in self.scan["mounts"].items():
            if side in self.released:
                continue
            for r in mount["outlets"]:
                link = "fore_" + side
                pos = (vector(r["center_m"]) - self.pivots["elbow_" + side]).tolist()
                self.ports.append(
                    Jet(
                        r["name"],
                        link,
                        "rcs",
                        pos,
                        r["axis"],
                        0.0,
                        link,
                        "GLB hand louvre, inhibited on carrier",
                    )
                )
                self.registration.append(
                    dict(
                        **r,
                        link=link,
                        local_m=pos,
                        exit_extension_m=0.0,
                        independent=True,
                        format="rectangular",
                    )
                )

    def resize_oggo(self):
        # The narrow drum-shaped hull carries both main outlets (bone 3).
        # The articulated shoulder is below the nozzle, not at its centre.
        self.resize("hull", 0, [0.04, 0, 0.09], [2.6, 5.76, 2.15])
        self.resize("hull", 1, [0.22, 0, 1.71], [2.6, 1.1, 1.77])
        self.resize("hull", 2, [-2.34, 0, -1.04], [2.34, 1.00, 1.69])
        self.resize("hull", 3, [1.77, 0, 0.08], [2.10, 1.16, 1.67])
        for s, d in SIDES:
            a, b, c, e = [self.pivots[k + "_" + s] for k in ("shoulder", "spread", "elbow", "wrist")]
            self.set_origin("drum_pitch_" + s, a)
            self.set_origin("spread_" + s, b - a)
            self.set_origin("elbow_" + s, c - b)
            self.resize("drum_" + s, 0, [-0.02, 0, 0], [3.12, 0.83, 0.82])
            self.resize("drum_" + s, 1, [0, -d * 0.52, 0.12], [1.23, 1.1, 0.66])
            self.resize("upper_" + s, 0, (c - b) * 0.5, [0.62, 0.52, b[2] - c[2] + 0.16])
            fore = self.parts["fore_" + s]
            m = fore[0]["mass"] * 0.45
            fore[0]["mass"] -= m
            self.resize("fore_" + s, 0, [0.85, 0, -0.62], [2.80, 0.76, 2.12])
            fore.append(box(m, [(e[0] - c[0]) * 0.5 + 1.74, 0, 0], [4.81, 0.72, 0.62]))
            # The alternate design rotates thrust with the articulated pod.
            drum = self.parts["drum_" + s]
            load = drum[0]["mass"] * 0.86
            drum[0]["mass"] -= load
            solid = box(load, [-0.55, 3.42 * d, 0], [4.0, 0.80 if self.barrel else 1.12, 1.62])
            if self.mode == "ms_turn":
                solid["center"] = (vector(solid["center"]) - a).tolist()
                drum.append(solid)
            else:
                self.parts["hull"].append(solid)
        if self.barrel:
            # A cylindrical section narrows at its crown. Split the load
            # between the two levels, leaving room for the central pair.
            pieces = self.parts["hull"]
            m = pieces[0]["mass"]
            portion = 2.60 * 1.57 / (2.60 * 1.57 + 2.08 * 0.58)
            pieces[0] = box(portion * m, [0.04, 0.0, -0.20], [2.60, 5.76, 1.57])
            pieces.append(box((1.0 - portion) * m, [0.30, 0.0, 0.875], [2.08, 5.76, 0.58]))

    def major(self):
        key = self.name
        for r in self.scan["rings"]:
            if r["kind"] == "candidate":
                continue
            n = r["name"]
            p = vector(r["center_m"])
            u = vector(r["axis"])
            # Suppress floating-point chatter only (fitted angular residuals
            # below a thousandth of a degree). The RB-79 tilt is preserved.
            u[abs(u) < 1e-5] = 0
            u = unit(u)
            link = "hull"
            shift = 0.0
            if r["kind"] == "sole":
                link = "foot_" + n[-1]
                p -= self.pivots["ankle_" + n[-1]]
                b = self.parts[link][0]
                shift = max(0.0, p[2] - (b["center"][2] - 0.5 * b["size"][2] - 0.05))
                p -= shift * u
                fraction = 3 / 14 / (4 if key == "rx78" else 2)
            elif key in ("rx78", "zaku"):
                if self.cant:
                    # Rotate the bell about the supplied nozzle bone. The
                    # fitting is on the lip, not at the steering pivot.
                    origin = vector(r["bone_origin_m"])
                    turn = Rotation.from_euler("Y", self.cant, degrees=True)
                    p = origin + turn.apply(p - origin)
                    u = turn.apply(u)
                fraction = 11 / 28
                b = self.parts["hull"][3]
                shift = max(0.0, p[2] - (b["center"][2] - 0.5 * b["size"][2] - 0.05))
                p -= shift * u
            elif key == "ball":
                fraction = 1 / 3
            elif key == "zeong":
                fraction = 0.32 if n.startswith("front") else 0.072
                if not self.full:
                    shift = p[2] + 8.72
                    p -= shift * u
            else:
                fraction = 0.5
                if self.mode == "ms_turn":
                    link = "drum_" + n[-1]
                    p -= self.pivots["shoulder_" + n[-1]]
                elif not self.full:
                    # Exit the old hull's aft proxy along the measured line.
                    shift = max(0.0, p[0] + 4.54)
                    p -= shift * u
            self.ports.append(
                Jet(n, link, r["kind"], p.tolist(), u.tolist(), fraction * self.prop, n, "GLB rim")
            )
            self.registration.append(
                dict(
                    name=n,
                    bone=r["bone"],
                    pivot_m=r["bone_origin_m"],
                    center_m=r["center_m"],
                    radius_m=r["radius_m"],
                    link=link,
                    local_m=p.tolist(),
                    axis=u.tolist(),
                    exit_extension_m=float(shift),
                )
            )

    def attitude_ports(self, ports):
        if not self.full:
            self.ports += ports
            return
        if self.name in ("rx78", "zaku"):
            for p in ports:
                d = 1 if p.name.endswith("_l") else -1
                name = p.name[4:].rsplit("_", 1)[0]
                b = self.parts[p.link][0]
                cx, cy, cz = b["center"]
                a, h, t = np.array(b["size"]) / 2
                if name == "chest":
                    p.pos = [1.32, 0.78 * d, 3.47]
                elif name == "pack":
                    p.pos = [-2.88, 0.72 * d, 3.74]
                elif name == "dorsal":
                    p.pos = [-1.96, 0.77 * d, self.parts["hull"][3]["center"][2] + 1.58]
                elif name == "side":
                    p.pos = [0, d * (1.64 if self.name == "zaku" else 0.75), 0]
                elif name == "cap":
                    p.pos = [0, d * 0.52, 0.69 if self.name == "zaku" else 0.45]
                elif name in ("knee", "heel"):
                    p.pos = [(1 if name == "knee" else -1) * (a + 0.1), 0, cz]
                elif name == "outside":
                    p.pos = [0, (h + 0.09) * d, cz]
                elif name in ("front", "rear"):
                    p.pos = [cx + (1 if name == "front" else -1) * (a + 0.08), cy, cz]
                elif name == "base":
                    p.pos = [0.34, cy, cz - t - 0.08]
                elif name == "pelvis":
                    p.pos = [0, 0, -0.81]
                p.source = "supplement on measured-scale proxy"
            if self.profile in SHOULDER_PROFILES:
                self.shoulder_ports(ports)
            if self.profile in OUTER_PROFILES:
                # Move only *assumed* outlets just beyond the local shell
                # along the same line of action. No change in moment arm.
                extension = {}
                for p in ports:
                    if p.name.startswith(("rcs_side_", "rcs_rear_")):
                        extension[p.name] = 0.22
                        p.pos = (np.array(p.pos) - 0.22 * np.array(p.axis)).tolist()
                        p.source = "assumed 0.22 m standoff on the same supplemental thrust line"
                self.data.update(replaced_sites={}, supplement_extension_m=extension)
        else:
            # Preserve legacy valve identities and signed axes. Distances
            # to the corresponding proxy surfaces follow the new envelope.
            old = {"ball": [2.97] * 3, "oggo": [4.4, 3.22, 3.64], "zeong": [6.70, 6.25, 8.65]}[self.name]
            new = {"ball": [3.45, 3.54, 3.55], "oggo": [1.38, 2.90, 1.22], "zeong": [6.40, 6.20, 7.53]}[
                self.name
            ]
            for p in ports:
                u = vector(p.axis)
                v = (vector(p.pos) + 0.17 * u) * np.array(new) / old - 0.17 * u
                p.pos = v.tolist()
                p.source = "supplement on measured-scale proxy"
            if self.wired:
                self.torso_ports(ports)
            if self.barrel:
                self.barrel_ports(ports)
            if self.name == "ball":
                # Four lateral and four fore/aft recesses have mesh rings
                # and corresponding skeleton markers. Count them as candidate
                # attitude ports, replacing eight otherwise assumed sites.
                for i, name in [
                    (0, "fore_r"),
                    (2, "fore_l"),
                    (4, "aft_r"),
                    (6, "aft_l"),
                    (8, "side1_l"),
                    (10, "side0_l"),
                    (12, "side1_r"),
                    (14, "side0_r"),
                ]:
                    p = ports[i]
                    r = self.rings[name]
                    if np.dot(r["axis"], p.axis) < 0.999:
                        raise ValueError("Unexpected RCS order")
                    p.pos = r["center_m"].copy()
                    p.source = "GLB candidate " + name
                    self.registration.append(
                        dict(
                            name=p.name,
                            candidate=name,
                            bone=r["bone"],
                            center_m=r["center_m"],
                            radius_m=r["radius_m"],
                            link=p.link,
                            local_m=p.pos,
                            axis=p.axis,
                            exit_extension_m=0.0,
                        )
                    )
            if self.mode == "ms_crown":
                self.crown_ports(ports)
            if self.name == "ball" and self.mode in ("ms_bracket", "ms_crown"):
                for p in ports:
                    if p.name in ("rcs_aux_28", "rcs_aux_29"):
                        side = "l" if p.name.endswith("29") else "r"
                        p.pos = self.scan["collars"][side]["underside_site_m"].copy()
                        p.source = "assumed outlet below fixed GLB bearing edge"
        self.ports += ports

    def shoulder_ports(self, ports):
        """Louvres are on the shoulder armour, a sibling of the arm pitch bone.

        The common shoulder swing and the independent armour rotation are
        reduced to one moving upper-arm link. The jets transfer their load
        through all three shoulder axes. Losing the link removes both jets.
        """
        covered = {}
        for r in self.scan["shoulder_vents"]:
            _, label, side = r["name"].split("_")
            old = ("rcs_side_" if label == "fore" else "rcs_cap_") + side
            j = next(p for p in ports if p.name == old)
            covered[old] = j.name = r["name"]
            j.link = j.mounting = "upper_" + side
            j.pos = (vector(r["center_m"]) - self.pivots["shoulder_" + side]).tolist()
            j.axis = r["axis"].copy()
            j.source = "GLB shoulder grille UV band, normal to armour, assumed RCS allocation"
            self.registration.append(
                dict(**r, link=j.link, local_m=j.pos, exit_extension_m=0.0, format="rectangular")
            )
        self.data.update(replaced_sites=covered)

    def torso_ports(self, ports):
        """Exchange the four supplemental +Z jets. Keep the shared budget."""
        group = self.scan["torso"]
        covered = {}
        for mark in group["outlets"]:
            i = (27 if mark["rear"] else 29) + int(mark["name"].endswith("_l"))
            old = next(j for j in ports if j.name == f"rcs_aux_{i}")
            np.testing.assert_allclose(old.axis, [0, 0, 1])
            covered[old.name] = mark["name"]
            old.name = mark["name"]
            old.pos = mark["center_m"].copy()
            old.axis = mark["axis"].copy()
            old.source = "GLB torso louvre, single pitch axis, assumed RCS allocation"
            self.registration.append(
                dict(
                    **mark,
                    link="hull",
                    local_m=old.pos,
                    exit_extension_m=0.0,
                    format="rectangular",
                    pitch_only=True,
                )
            )
        self.data.update(replaced_sites=covered, non_propulsive=group["excluded"])

    def barrel_ports(self, ports):
        """Replace eight supplemental mounts, never count a launch tube as RCS."""
        covered = {}
        inhibited = {}
        for r in self.scan["barrel"]:
            _, label, side = r["name"].split("_")
            i = dict(top=12, fore=11, aft=10, center=9)[label]
            if side == "r":
                i += 4 if label != "center" else -2
            j = next(j for j in ports if j.name == f"rcs_aux_{i}")
            covered[j.name] = r["name"]
            j.name = r["name"]
            extension = 0.20 if label == "center" and self.mode == "ms_duct" else 0.0
            j.axis = unit(r["axis"]).tolist()
            j.pos = (vector(r["center_m"]) - extension * vector(j.axis)).tolist()
            j.source = "GLB barrel RCS" + (" with assumed extension" if extension else "")
            self.registration.append(
                dict(
                    **r,
                    link="hull",
                    local_m=j.pos,
                    exit_extension_m=extension,
                    installed_limit_N=j.limit,
                )
            )
            if side == "l" and label in ("fore", "aft"):
                inhibited[j.name] = "side payload"
            if label == "center" and not extension:
                inhibited[j.name] = "barrel wall"
            if j.name in inhibited:
                j.limit = 0.0
        self.data.update(replaced_sites=covered, inhibited=inhibited)

    def crown_ports(self, ports):
        covered = {}
        for r in self.scan["crown"]:
            k = dict(crown_fore=7, crown_aft=11, crown_l=17, crown_r=21)[r["name"]]
            j = next(j for j in ports if j.name == f"rcs_aux_{k}")
            if np.dot(j.axis, r["axis"]) < 0.9999:
                raise ArithmeticError("Wrong sign at RB-79 upper ring")
            covered[j.name] = r["name"]
            j.name = r["name"]
            j.axis = unit(r["axis"]).tolist()
            j.pos = r["center_m"].copy()
            j.source = "GLB upper RCS, fixed to hull"
            self.registration.append(
                dict(
                    **r,
                    link="hull",
                    local_m=j.pos,
                    exit_extension_m=0.0,
                    installed_limit_N=j.limit,
                )
            )
            if j.name == "crown_aft":
                j.limit = 0.0
        self.data.update(replaced_sites=covered, inhibited={"crown_aft": "overhead assembly at rest"})

    def compile(self, directory=None):
        dest = directory or self.base
        dest.mkdir(exist_ok=True, parents=True)
        path = dest / (self.name + ".urdf")
        urdf(self.name, self.blocks, self.ports, path, table=self.joints)
        self.xml = compile_urdf(path)
        if "left_shield_kg" in self.data:
            plate = len(self.parts["fore_l"]) - 1
            self.xml = self.xml.replace(f'name="collision_fore_l_{plate}"', 'name="shield"')
        path.with_suffix(".xml").write_text(self.xml)
        self.model = mj.MjModel.from_xml_string(self.xml)
        self.data.update(
            extent_datum_m=self.extents(self.q * 0).tolist(),
            extent_ready_m=self.extents(self.q).tolist(),
        )
        write(dest / "rig.json", self.data)
        return self
