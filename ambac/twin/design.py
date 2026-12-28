"""Five alternative SI plants, independent of external meshes and the matched control.

The reference attitude is a measured datum only in the sense documented in
design_data. All mass splits, inertias, actuator and valve laws are hypotheses.
"""

from copy import deepcopy

import mujoco as mj
import numpy as np

from . import OUT, mechanical
from .build import compile_urdf, urdf, write
from .common import D2R, G0, ISP, articulated
from .design_data import DATA, ORDER
from .mechanical import box
from .morphology import Prototype
from .path import ready

FOLDER = OUT / "profiles"
EXTRA = {"zaku": ("alternate",), "oggo": ("deployed",), "ball": ("slanted",)}
NAMES = {key: ("nominal", "feed05", "feed15", *EXTRA.get(key, ())) for key in ORDER}


class Design(Prototype):
    def __init__(self, key, mode="nominal"):
        if mode not in NAMES[key]:
            raise ValueError((key, mode))
        self.name = key
        self.mode = mode
        self.meta = b = DATA[key]
        self.gross = b["gross_kg"]
        self.thrust = b["thrust_alternate_kgf" if mode == "alternate" else "thrust_kgf"] * G0
        self.split = {"feed05": 0.05, "feed15": 0.15}.get(mode, 0.1)
        self.rcs = self.split * self.thrust
        self.prop = self.thrust - self.rcs
        self.gain = self.arm_mass = 1.0
        self.ports = []
        self.joints = []
        self.pose = []
        self.parts = {}
        if key in ("rx78", "zaku"):
            self.human(key)
        else:
            getattr(self, key)()
        # Trunk residual also includes the remaining loaded mass. Never equate
        # gross minus empty weight with available propellant.
        used = sum(t["mass"] for boxes in self.parts.values() for t in boxes)
        sleeve = sum(j.link not in self.parts for j in self.joints) * mechanical.SLEEVE
        self.parts["hull"][0]["mass"] += self.gross - used - sleeve
        self.blocks = mechanical.aggregate(self.parts, self.joints, self.gross)
        self.q = np.array(self.pose) * D2R
        if not np.isclose(sum(j.limit for j in self.ports if j.group != "rcs") + self.rcs, self.thrust):
            raise AssertionError("Invalid total supply")
        if any(
            min(np.linalg.eigvalsh(a["inertia"])) <= 0 or a["mass"] <= 0 for a in self.blocks.values()
        ):
            raise AssertionError("Invalid inertias")
        self.base = FOLDER / key if mode == "nominal" else FOLDER / "variants" / (key + "_" + mode)
        self.data = dict(
            key=key,
            profile=mode,
            spec=b,
            frame="X forward, Y left, Z up. Metres. +Z at site is force.",
            assumptions=dict(
                rcs_fraction=self.split,
                constant_mass=True,
                independent_of_visual_mesh=True,
                pose="compact envelope"
                if key == "oggo" and mode != "deployed"
                else "deployed"
                if key == "oggo"
                else "reference",
            ),
            budgets=dict(
                total_N=self.thrust,
                rcs_total_N=self.rcs,
                main_N=sum(j.limit for j in self.ports if j.group == "main"),
                leg_N=sum(j.limit for j in self.ports if j.group in ("sole", "calf")),
                isp_s=ISP,
                g0=G0,
            ),
            joints=articulated(self.joints),
            links=self.blocks,
            reference_pose_deg=self.pose,
            ports=[p.record() for p in self.ports],
        )

    def human(self, key):
        z = key == "zaku"
        h = self.meta["heights_m"]
        hip = h["hip"]
        shoulder = h["shoulder"] - hip
        top = self.meta["height_m"] - hip
        thigh = hip - h["knee"]
        shin = h["knee"] - h["ankle"]
        ankle = h["ankle"]
        arm = h["shoulder"] - h["elbow"]
        half = self.meta["shoulder_span_m"] / 2.0
        waist = self.meta["hip_span_m"] / 2.0
        head = 2.16 if z else 2.12
        # Sole, ankle, knee, hip and shoulder elevations are enforced at q=0.
        self.joints = list(deepcopy(mechanical.joints()))
        self.pose = (ready() / D2R).tolist()
        self.parts = {
            "hull": [
                box(0.0, [0, 0, 0.27], [2.55 if z else 2.3, 3.85 if z else 3.48, 1.90]),
                box(
                    0.144 * self.gross,
                    [0, 0, (top - head + 1.22) / 2],
                    [2.96 if z else 2.5, 4.22 if z else 3.64, top - head - 1.22],
                ),
                box(
                    0.034 * self.gross,
                    [0, 0, top - head / 2],
                    [2.5 if z else 1.85, 2.37 if z else 1.8, head],
                ),
                box(
                    0.086 * self.gross,
                    [-2.05 if z else -1.99, 0, shoulder - 0.53],
                    [1.5 if z else 1.48, 2.92 if z else 2.65, 2.65],
                ),
            ]
        }
        arm_width = 1.62 if z else 1.28
        side_width = 1.93 if z else 1.8
        hand = 3.57 if z else 3.78
        foot = 4.28 if z else 4.2
        for sign, side in ((1, "l"), (-1, "r")):
            origins = {
                "shoulder_pitch": [0, half * sign, shoulder],
                "elbow": [0, 0, -arm],
                "hip_pitch": [0, waist * sign, 0],
                "knee": [0, 0, -thigh],
                "ankle_roll": [0, 0, -shin],
            }
            for j in self.joints:
                if j.name.endswith("_" + side) and j.name[:-2] in origins:
                    j.origin = origins[j.name[:-2]]
            self.parts["upper_" + side] = [
                box(0.035 * self.gross, [0, 0, -0.40 * arm], [arm_width, arm_width, arm * 1.02])
            ]
            if z:
                # Asymmetric worn equipment is local to the upper arms.
                self.parts["upper_" + side].append(
                    box(
                        0.009 * self.gross,
                        [0, 1.14 * sign, -0.35 if sign > 0 else -0.95],
                        [2.22, 0.75 if sign > 0 else 0.34, 1.61 if sign > 0 else 3.32],
                    )
                )
            self.parts["fore_" + side] = [
                box(
                    0.036 * self.gross,
                    [0, 0, -0.49 * hand],
                    [1.45 if z else 1.25, 1.37 if z else 1.20, hand],
                )
            ]
            self.parts["thigh_" + side] = [
                box(
                    0.078 * self.gross,
                    [0, 0, -0.5 * thigh],
                    [1.72 if z else 1.6, 1.67 if z else 1.54, thigh - 0.52],
                )
            ]
            self.parts["shin_" + side] = [
                box(
                    0.082 * self.gross,
                    [0, 0, -0.49 * shin],
                    [1.78 if z else 1.68, side_width - 0.16, shin - 0.53],
                )
            ]
            self.parts["foot_" + side] = [
                box(0.029 * self.gross, [1.0, 0, -ankle + 0.70], [foot, side_width, 1.4])
            ]
        for p in mechanical.layout(key):
            if p.group == "kit":
                continue
            sign = 1 if p.name.endswith("_l") else -1
            if p.group == "rcs":
                p.limit = self.rcs / 6
                if p.name == "rcs_pelvis":
                    p.pos[2] = -0.76
                elif p.name.startswith("rcs_chest"):
                    p.pos[0] = 1.56 if z else 1.33
                elif p.name.startswith("rcs_pack"):
                    p.pos = [-2.92, sign * 0.78, shoulder - 0.44]
                elif p.name.startswith("rcs_dorsal"):
                    p.pos = [-2.0, sign * 0.78, shoulder + 0.86]
                elif p.name.startswith("rcs_side"):
                    p.pos = [0, sign * (1.62 if z else 0.76), 0]
                elif p.name.startswith("rcs_cap"):
                    p.pos = [0, sign * 0.52, 0.78 if z else 0.40]
                elif p.name.startswith("rcs_outside"):
                    p.pos = [0, (side_width * 0.5 + 0.05) * sign, -shin * 0.5]
                elif p.name.startswith("rcs_front"):
                    p.pos = [1.0 + foot / 2 + 0.07, 0, -ankle + 0.7]
                elif p.name.startswith("rcs_rear"):
                    p.pos = [1.0 - foot / 2 - 0.07, 0, -ankle + 0.7]
                elif p.name.startswith("rcs_base"):
                    p.pos = [0.35, 0, -ankle - 0.1]
                elif p.name.startswith(("rcs_knee", "rcs_heel")):
                    p.pos[0] = np.sign(p.pos[0]) * 0.97
            elif p.group == "main":
                p.limit = self.prop * 11 / 28
                p.pos[2] = shoulder - 2.22
            else:
                p.limit = self.prop * 3 / 14 / (6 if z else 8)
                if p.group == "sole":
                    p.pos[2] = -ankle - 0.04
                else:
                    p.pos[2] = -shin * 0.79
            self.ports.append(p)

    def ball(self):
        # Datum from the Ver.Ka side drawing. The asymmetric fore claw
        # envelope is represented by separate upper and lower fingers.
        m = self.gross
        self.parts["hull"] = [
            box(0.0, [0, 0, 0], [5.94] * 3),
            box(0.035 * m, [0, 0, 4.24], [4.0, 1.89, 2.54]),
            box(0.025 * m, [4.58, 0, 5.98], [12.38, 0.70, 1.22]),
        ]
        for d, s in ((1, "l"), (-1, "r")):
            self.joint(
                "pitch_" + s,
                "hull",
                "pitch_bearing_" + s,
                [2.25, d * 2.31, -2.94],
                [0, -1, 0],
                [-70, 115],
                62,
                70,
                0.0,
            )
            self.joint(
                "spread_" + s,
                "pitch_bearing_" + s,
                "upper_" + s,
                [0, 0, 0],
                [0, 0, d],
                [-10, 90],
                62,
                70,
                0.0,
            )
            self.joint(
                "elbow_" + s,
                "upper_" + s,
                "fore_" + s,
                [3.75, 0, -0.63],
                [0, -1, 0],
                [-70, 78],
                40.3,
                84,
                0.0,
            )
            self.parts["upper_" + s] = [box(m * 0.01575, [1.875, 0, -0.315], [3.75, 0.69, 1.05])]
            self.parts["fore_" + s] = [
                box(m * 0.007, [0.80, 0, 0.0], [1.85, 0.57, 1.24]),
                box(m * 0.00625, [2.14, 0, 1.73], [1.18, 0.54, 2.91]),
                box(m * 0.003, [3.35, 0, 3.24], [2.32, 0.54, 0.60]),
                box(m * 0.003, [2.14, 0, -1.45], [1.22, 0.54, 2.38]),
            ]
            angle = D2R * (46.27457 if self.mode == "slanted" else 0.0)
            self.nozzle("back_" + s, [-3.56, d * 1.23, -3.23], [np.sin(angle), 0, np.cos(angle)], 0.2)
        for i, p in enumerate(([1.15, 0], [0.10, 0.98], [0.10, -0.98], [-0.95, 0])):
            self.nozzle("lower_" + str(i), [*p, -3.18], [0, 0, 1], 0.15)
        self.auxiliary([2.97, 2.97, 2.97])

    def zeong(self):
        m = self.gross
        self.parts["hull"] = [
            box(0.0, [-0.63, 0, -6.95], [13.4, 12.50, 3.40]),
            box(0.143 * m, [-0.22, 0, -3.20], [9.8, 9.32, 4.10]),
            box(0.255 * m, [0.58, 0, 2.42], [6.64, 7.76, 7.14]),
            box(0.034 * m, [0.94, 0, 7.32], [3.12, 3.28, 2.66]),
        ]
        for d, s in ((1, "l"), (-1, "r")):
            self.arm(d, s, [1.05, d * 5.20, 3.96], (3.72, 4.85), 0.096, 1.90, 2350, 80, [6, 19, 36])
            self.parts["upper_" + s].append(box(0.009 * m, [0, d * 0.60, 0.03], [3.96, 2.5, 2.5]))
            self.nozzle("front_" + s, [2.25, d * 2.64, -8.85], [0, 0, 1], 0.32)
        for i, t in enumerate(np.linspace(-1.0, 1.0, 5)):
            self.nozzle("aft_" + str(i), [-4.20 + 2.35 * t * t, 4.10 * t, -8.85], [0, 0, 1], 0.072)
        self.auxiliary([6.70, 6.25, 8.65])

    def oggo(self):
        # The two static tooling configurations have the same per-link mass
        # and six-joint topology. Their difference does not describe a path.
        deployed = self.mode == "deployed"
        m = self.gross
        self.parts["hull"] = [
            box(0.0, [-0.16, 0, 0.71], [8.46, 6.44, 5.86]),
            box(0.044 * m, [0.10, 0, 4.11], [5.35, 3.6, 0.98]),
            box(0.022 * m, [-5.12, 0, -2.49], [1.56, 2.9, 1.42]),
            box(0.026 * m, [5.02, 0, -0.22], [1.36, 2.65, 2.64]),
        ]
        for d, s in ((1, "l"), (-1, "r")):
            pod = "drum_" + s
            self.joint(
                "drum_pitch_" + s, "hull", pod, [0, 6.3 * d, 0], [0, -1, 0], [-180, 180], 1180, 60, 0.0
            )
            self.parts[pod] = [
                box(0.135 * m, [-0.4, 0, 0], [8.16, 2.10, 4.28]),
                box(0.03 * m, [0, -d * 1.93, 0], [3.68, 2.74, 2.5]),
            ]
            self.joint(
                "spread_" + s, pod, "upper_" + s, [3.0, 0, -2.7], [0, 0, d], [-20, 72], 270, 80, 0.0
            )
            elbow = [0.54, 0, -4.0] if deployed else [0, -d * 3.85, 0]
            self.joint(
                "elbow_" + s, "upper_" + s, "fore_" + s, elbow, [0, 1, 0], [-50, 128], 180, 90, 0.0
            )
            if deployed:
                self.parts["upper_" + s] = [box(0.026 * m, [0.27, 0, -2.0], [0.84, 0.61, 4.26])]
                self.parts["fore_" + s] = [
                    box(0.016 * m, [4.18, 0, 0], [8.78, 0.82, 1.72]),
                    box(0.005 * m, [0.46, 0, -1.68], [1.64, 0.56, 2.44]),
                    box(0.003 * m, [9.8, 0, 0], [3.32, 0.64, 1.86]),
                ]
            else:
                self.parts["upper_" + s] = [box(0.026 * m, [0, -d * 1.92, 0], [0.62, 3.85, 0.58])]
                self.parts["fore_" + s] = [box(0.024 * m, [1.35, -d * 1.05, 0], [2.68, 1.40, 0.62])]
            self.nozzle("pod_" + s, [-4.84, 0.06 * d, 0], [1, 0, 0], 0.5, pod)
        self.auxiliary([4.4, 3.22, 3.64])

    def adjacent_links(self):
        # A three-axis hip/shoulder is represented by three co-located
        # one-axis joints. Empty intermediate axes do not separate solids.
        parent = {j.link: j.parent for j in self.joints}
        result = set()
        for link in self.parts:
            if link == "hull":
                continue
            other = parent[link]
            while other not in self.parts:
                other = parent[other]
            result.add(frozenset((other, link)))
        return result

    def compile(self, directory=None):
        dest = directory or self.base
        dest.mkdir(exist_ok=True, parents=True)
        f = dest / (self.name + ".urdf")
        urdf(self.name, self.blocks, self.ports, f, table=self.joints)
        self.xml = compile_urdf(f)
        f.with_suffix(".xml").write_text(self.xml)
        self.model = mj.MjModel.from_xml_string(self.xml)
        rest = self.extents(self.q)
        straight = self.extents(self.q * 0)
        h = self.meta["height_m"]
        target = (
            [None, None, h]
            if self.name != "oggo"
            else self.meta["deployed_estimate_m"]
            if self.mode == "deployed"
            else [11.6, 14.7, h]
        )
        for a, b in zip(straight, target, strict=True):
            if b is not None and abs(a - b) > 1e-6:
                raise ArithmeticError((self.name, self.mode, straight, target))
        self.data["extent_datum_m"] = straight.tolist()
        self.data["extent_ready_m"] = rest.tolist()
        write(dest / "rig.json", self.data)
        return self
