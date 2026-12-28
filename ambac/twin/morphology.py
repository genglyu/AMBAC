"""Three non-humanoid free-base test articles.

Only the dimension / mass / nominal static thrust entries are reference data.
Every box, lever arm, actuator and propellant distribution here is an explicit
engineering hypothesis. No polygons or animation data are used.
"""

from dataclasses import asdict, dataclass
from itertools import product

import fcl
import mujoco as mj
import numpy as np

from . import mechanical
from .build import compile_urdf, urdf, write
from .common import D2R, G0, ISP, Jet, Joint, articulated, unit
from .effort import Vehicle
from .mechanical import box
from .mobility import FOLDER

DIRECTORY = FOLDER / "morphologies"


@dataclass(frozen=True)
class Spec:
    height_m: float
    gross_kg: float
    dry_kg: float
    thrust_kgf: float
    length_m: float | None = None
    width_m: float | None = None


SPECS = {
    "zeong": Spec(17.3, 231900.0, 151200.0, 187000.0),
    "ball": Spec(12.8, 25000.0, 17200.0, 24000.0),
    "oggo": Spec(7.8, 57800.0, 31200.0, 48400.0, 11.6, 14.7),
}


class Prototype:
    def __init__(self, name, *, split=0.1, mass=None, cant=0.0, gain=1.0, arm_mass=1.0):
        self.name = name
        self.spec = spec = SPECS[name]
        self.gross = spec.gross_kg if mass is None else float(mass)
        self.thrust = spec.thrust_kgf * G0
        self.parts = {}
        self.joints = []
        self.pose = []
        self.ports = []
        self.rcs = self.thrust * split
        self.prop = self.thrust - self.rcs
        self.gain = gain
        self.arm_mass = arm_mass
        self.config = dict(split=split, mass=self.gross, cant=cant, gain=gain, arm_mass=arm_mass)
        if not 0.0 < split < 1.0 or min(self.gross, gain, arm_mass) <= 0.0:
            raise ValueError("Invalid sensitivity case")
        getattr(self, name)(cant)
        # Only a shared feed capacity is counted against the nominal budget.
        # Individual RCS jets can use 1/6 of that shared feed at a time.
        used = sum(b["mass"] for g in self.parts.values() for b in g)
        sleeve = sum(j.link not in self.parts for j in self.joints) * mechanical.SLEEVE
        self.parts["hull"][0]["mass"] += self.gross - used - sleeve
        if self.parts["hull"][0]["mass"] <= 0.0:
            raise ValueError("Negative mass")
        self.blocks = mechanical.aggregate(self.parts, self.joints, self.gross)
        self.q = np.asarray(self.pose) * D2R
        actual = sum(j.limit for j in self.ports if j.group == "main") + self.rcs
        if abs(actual - self.thrust) > 1.0e-6:
            raise ValueError("Thrust budget")
        self.data = dict(
            key=name,
            frame="X forward, Y left, Z up. SI. Site +Z is reaction. Zero = extended datum.",
            purpose="assumed free-base mass and propulsion experiment only",
            spec=asdict(spec),
            assumptions=self.config,
            budgets=dict(main_N=self.prop, rcs_total_N=self.rcs, isp_s=ISP, g0=G0),
            reference_pose_deg=self.pose,
            joints=articulated(self.joints),
            links=self.blocks,
            ports=[p.record() for p in self.ports],
        )
        self.base = DIRECTORY / name

    def joint(self, name, parent, link, origin, axis, limits, effort, speed, pose):
        self.joints.append(
            Joint(name, parent, link, origin, axis, limits, self.gain * 1000.0 * effort, speed * D2R)
        )
        self.pose.append(pose)

    def arm(self, d, s, root, lengths, fraction, width, effort, speed, angles):
        name = "upper_" + s
        bearing = "pitch_bearing_" + s
        self.joint("pitch_" + s, "hull", bearing, root, [0, -1, 0], [-70, 115], effort, speed, angles[0])
        self.joint(
            "spread_" + s, bearing, name, [0, 0, 0], [d, 0, 0], [-10, 90], effort, speed, angles[1]
        )
        self.joint(
            "elbow_" + s,
            name,
            "fore_" + s,
            [0, 0, -lengths[0]],
            [0, -1, 0],
            [-8, 140],
            0.65 * effort,
            speed * 1.2,
            angles[2],
        )
        for k, L, m in zip([name, "fore_" + s], lengths, [0.45, 0.55], strict=True):
            self.parts[k] = [
                box(self.gross * fraction * m * self.arm_mass, [0, 0, -0.5 * L], [width, width, L])
            ]

    def nozzle(self, name, origin, axis, fraction, link="hull"):
        self.ports.append(
            Jet(
                name,
                link,
                "main",
                origin,
                unit(axis).tolist(),
                self.prop * fraction,
                name,
                "assumed allocation and pivot",
            )
        )

    def auxiliary(self, extent):
        """Same abstract differential-jet geometry on a scaled frame."""
        for j in range(3):
            for sign, a, b in product((-1, 1), repeat=3):
                n = sign * np.eye(3)[j]
                p = np.roll(np.array([-sign, 0.92 * a, 0.92 * b]), j) * extent - 0.17 * n
                name = "rcs_aux_" + str(len(self.ports))
                self.ports.append(
                    Jet(
                        name,
                        "hull",
                        "rcs",
                        p.tolist(),
                        n.tolist(),
                        self.rcs / 6.0,
                        "hull",
                        "assumed distributed RCS",
                    )
                )

    def zeong(self, cant):
        m = self.gross
        self.parts["hull"] = [
            box(0.0, [0, 0, -4.65], [9.2, 10.4, 8.0]),
            box(m * 0.305, [0, 0, 3.1], [6.8, 7.6, 7.5]),
            box(m * 0.035, [0, 0, 7.75], [3.1, 3.3, 1.8]),
        ]
        for d, s in [(1, "l"), (-1, "r")]:
            self.arm(d, s, [0, d * 6.50, 4.53], (3.75, 4.75), 0.105, 1.94, 2350, 80, [6, 17, 40])
            self.nozzle("front_" + s, [1.68, d * 2.10, -8.85], [0, 0, 1], 0.32)
        for i, t in enumerate(np.linspace(-1, 1, 5)):
            self.nozzle("aft_" + str(i), [-3.48 + 1.66 * t * t, 4.24 * t, -8.85], [0, 0, 1], 0.072)
        self.auxiliary([4.6, 5.2, 8.65])

    def ball(self, cant):
        # 12.8 m is the full vertical datum, including the upper load and
        # extended manipulators. It is deliberately not the core diameter.
        m = self.gross
        self.parts["hull"] = [
            box(0.0, [0, 0, 0], [7.0, 7.0, 7.0]),
            box(0.06 * m, [0, 0, 4.4], [4.2, 1.6, 1.8]),
        ]
        for d, s in [(1, "l"), (-1, "r")]:
            self.arm(d, s, [1.8, d * 2.65, -3.95], (1.80, 1.75), 0.035, 0.50, 62, 70, [33, 8, 47])
            self.nozzle(
                "back_" + s, [-3.25, d * 2.2, -3.75], [np.sin(cant * D2R), 0.0, np.cos(cant * D2R)], 0.20
            )
        for i, p in enumerate([[2.72, 0.0], [1.35, 1.25], [1.35, -1.25], [0.0, 0.0]]):
            self.nozzle("lower_" + str(i), [*p, -3.75], [0, 0, 1], 0.15)
        self.auxiliary([3.5, 3.5, 3.5])

    def oggo(self, cant):
        # The forearm and engine share the same pitch bearing. This model
        # never moves a jet mount independently of the rotating side mass.
        self.parts["hull"] = [box(0.0, [0, 0, 0], [6.0, 6.0, 7.8])]
        for d, s in [(1, "l"), (-1, "r")]:
            pod = "drum_" + s
            self.joint(
                "drum_pitch_" + s, "hull", pod, [0, 5.65 * d, 0], [0, -1, 0], [-180, 180], 1180, 60, 0.0
            )
            self.parts[pod] = [box(0.165 * self.gross, [0, 0, 0], [4.8, 3.4, 3.40])]
            self.joint(
                "spread_" + s, pod, "upper_" + s, [2.45, 0, 0], [0, 0, d], [-20, 72], 270, 80, 7.0
            )
            self.joint(
                "elbow_" + s,
                "upper_" + s,
                "fore_" + s,
                [3.05, 0, 0],
                [0, 1, 0],
                [-50, 128],
                180,
                90,
                35.0,
            )
            for k, L, f in zip(["upper_", "fore_"], [3.05, 3.1], [0.026, 0.024], strict=True):
                self.parts[k + s] = [
                    box(f * self.gross * self.arm_mass, [L * 0.5, 0, 0], [L, 0.64, 0.64])
                ]
            self.nozzle("pod_" + s, [-2.6, 0, 0], [1.0, 0, 0], 0.5, pod)
        self.auxiliary([3.0, 3.0, 3.9])

    def compile(self, directory=None):
        dest = self.base if directory is None else directory
        dest.mkdir(exist_ok=True, parents=True)
        path = dest / (self.name + ".urdf")
        urdf(self.name, self.blocks, self.ports, path, table=self.joints)
        self.xml = compile_urdf(path)
        path.with_suffix(".xml").write_text(self.xml)
        write(dest / "rig.json", self.data)
        self.model = mj.MjModel.from_xml_string(self.xml)
        actual = self.extents(np.zeros_like(self.q))
        for a, s in zip(
            actual, (self.spec.length_m, self.spec.width_m, self.spec.height_m), strict=True
        ):
            if s is not None and abs(a - s) > 1.0e-7:
                raise ArithmeticError(f"Dimension mismatch {self.name} {actual}")
        return self

    def rig(self, variant="native", **kwargs):
        return Vehicle(
            self.name, variant, model=self.model, description=self.data, table=self.joints, **kwargs
        )

    def configuration(self, pose):
        q = self.q.copy()
        if pose == "ready":
            return q
        if pose == "extend":
            return q * 0.0
        if self.name == "oggo":
            q[[0, 3]] = D2R * np.array(
                {
                    "diagonal": [45.0, 45.0],
                    "up": [90.0, 90.0],
                    "split": [45.0, -45.0],
                    "diverge": [0.0, 90.0],
                }[pose]
            )
        else:
            q[[0, 3]] += 22.0 * D2R
            q[[2, 5]] += 34.0 * D2R
            if pose != "fold":
                raise KeyError(pose)
        return q

    def extents(self, q):
        m = self.model
        d = mj.MjData(m)
        d.qpos[7:] = q
        mj.mj_fwdPosition(m, d)
        reach = (abs(d.geom_xmat.reshape(-1, 3, 3)) @ m.geom_size[..., None])[..., 0]
        return (d.geom_xpos + reach).max(axis=0) - (d.geom_xpos - reach).min(axis=0)

    def adjacent_links(self):
        return {frozenset((j.parent, j.link)) for j in self.joints}

    def clearance(self, poses):
        """Minimum separation of non-adjacent links at the supplied samples."""
        m = self.model
        d = mj.MjData(m)
        objects = [fcl.CollisionObject(fcl.Box(*(2.0 * s))) for s in m.geom_size]
        pairs = []
        adjacent = self.adjacent_links()
        for i, a in enumerate(m.geom_bodyid):
            for j, b in enumerate(m.geom_bodyid[:i]):
                if a == b or frozenset((m.body(a).name, m.body(b).name)) in adjacent:
                    continue
                pairs.append((i, j))
        if m.npair:
            # In the physical model even neighbouring solids (e.g. an arm
            # housing and the chest) can collide away from their bearing.
            pairs = list(zip(m.pair_geom1, m.pair_geom2, strict=True))
        best = np.inf
        for q in poses:
            d.qpos[7:] = q
            mj.mj_fwdPosition(m, d)
            for obj, r, p in zip(objects, d.geom_xmat, d.geom_xpos, strict=True):
                obj.setTransform(fcl.Transform(r.reshape(3, 3).copy(), p.copy()))
            for i, j in pairs:
                distance = fcl.distance(
                    objects[i], objects[j], fcl.DistanceRequest(), fcl.DistanceResult()
                )
                if distance < 0.0:
                    raise ArithmeticError(("Contact", m.geom(i).name, m.geom(j).name, q / D2R))
                best = min(best, distance)
        return float(best)
