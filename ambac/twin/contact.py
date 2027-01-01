"""Physical self-contact for the free multibody models.

Explicit geom pairs prevent a parent filter from suppressing e.g. a shoulder
hitting the chest. Only fixed overlaps at mechanical interfaces, and pairs
belonging to one welded body, are removed. The boxes are inertial proxies.
"""

from functools import lru_cache
from itertools import combinations
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from .condition import checked, number, template

TIME_CONSTANT = 0.012
DAMPING_RATIO = 1.0
FRICTION = 0.35
SUBDIVISION = 192


def law(options=None):
    """Numerical range of this contact study. Zero friction uses a
    normal-only constraint, avoiding an ill-conditioned friction cone.
    """
    values = checked(
        {} if options is None else options,
        ("friction", "time_constant_s", "damping_ratio"),
        "contact_law",
    )
    return dict(
        friction=number(values.get("friction", FRICTION), "friction", 0.0, 2.0),
        time_constant_s=number(
            values.get("time_constant_s", TIME_CONSTANT), "time_constant_s", 0.003, 0.1
        ),
        damping_ratio=number(values.get("damping_ratio", DAMPING_RATIO), "damping_ratio", 0.3, 3.0),
    )


@lru_cache(maxsize=24)
def interfaces(name):
    p = template(name)
    m = p.model
    d = mj.MjData(m)
    d.qpos[7:] = p.q
    mj.mj_fwdPosition(m, d)
    adjacent = p.adjacent_links()
    ignore = set()
    for i, j in combinations(range(m.ngeom), 2):
        a, b = (m.body(m.geom_bodyid[k]).name for k in (i, j))
        if frozenset((a, b)) in adjacent and mj.mj_geomDistance(m, d, i, j, 1.0, None) <= 1.0e-5:
            ignore.add(tuple(sorted((m.geom(i).name, m.geom(j).name))))
    return frozenset(ignore)


def enable(craft, options=None, *, emergency=False):
    """Install an explicit pair list on this instance, leaving all templates
    and the independent no-contact path planning models untouched.
    """
    p = craft.plant
    cfg = craft.contact_law = law(options)
    mu = cfg["friction"]
    solref = f"{cfg['time_constant_s']} {cfg['damping_ratio']}"
    xml = ET.fromstring(p.xml)
    opt = xml.find("option")
    opt.find("flag").set("contact", "enable")
    opt.set("timestep", str(0.01 / SUBDIVISION))
    for joint in xml.iter("joint"):
        joint.set("solreflimit", solref)
        # The soft body-contact law can compress a narrow bearing by
        # more than its entire stroke. Begin braking in the last 5% of
        # short travel and use a faster stop than the armour contact.
        lo, hi = map(float, joint.get("range").split())
        if hi - lo <= np.deg2rad(5):
            joint.set("margin", str(0.05 * (hi - lo)))
            joint.set("solreflimit", "0.0006 1")
    opt.set("cone", "elliptic")
    opt.set("solver", "Newton")
    opt.set("iterations", "70")
    opt.set("tolerance", "1e-15")
    # Explicit pairs only. The default broad-phase masks are intentionally
    # zeroed to avoid evaluating the same pair twice.
    for geom in xml.iter("geom"):
        geom.set("contype", "0")
        geom.set("conaffinity", "0")
    section = ET.SubElement(xml, "contact")
    m = p.model
    ignore = interfaces(craft.name)
    for i, j in combinations(range(m.ngeom), 2):
        a, b = m.geom_bodyid[[i, j]]
        if m.body_weldid[a] == m.body_weldid[b]:
            continue
        pair = tuple(sorted((m.geom(i).name, m.geom(j).name)))
        if pair in ignore:
            continue
        ET.SubElement(
            section,
            "pair",
            geom1=pair[0],
            geom2=pair[1],
            condim="3" if mu else "1",
            solref=solref,
            solimp="0.92 0.98 0.002",
            friction=f"{mu} {mu} 0.001 0.0001 0.0001",
        )
    p.xml = ET.tostring(xml, encoding="unicode")
    p.model = m = mj.MjModel.from_xml_string(p.xml)
    d = mj.MjData(m)
    d.qpos[7:] = craft.q
    mj.mj_fwdPosition(m, d)
    # With this soft law a deeply intersecting imported pose would start
    # with unknown stored elastic energy. Do not invent a launch impulse.
    # A live emergency snapshot can be taken at peak compression of the
    # soft proxy (including the fast foot-to-foot test). Reject deeply
    # interpenetrating unrelated poses even in that mode.
    maximum = 0.12 if emergency else 0.02
    if d.ncon and min(x.dist for x in d.contact) < -maximum:
        raise ValueError(f"Initial penetration exceeds {maximum * 1000:g} mm in physical contact model")
    return craft


class Ledger:
    """Accumulate equal and opposite contact wrenches at RK4 stages.
    For a point pair MuJoCo reports its force on geom2 in contact coordinates.
    Each episode is one contiguous interval involving the same two geoms.
    """

    def __init__(self, rig):
        m = self.m = rig.m
        self.law = law(getattr(rig, "contact_law", None))
        self.scale = max(1, int(np.ceil(TIME_CONSTANT / self.law["time_constant_s"])))
        self.radius = np.linalg.norm(m.geom_size, axis=1)
        self.i, self.j = m.pair_geom1, m.pair_geom2
        self.events = []
        self.recent = {}
        self.normal = 0.0
        self.work = 0.0
        self.peak = 0.0
        self.depth = 0.0
        self.refined = 0
        self.max_residual = 0.0
        self.impulse = np.zeros((m.ngeom, 3))
        self.impulse_moment = np.zeros_like(self.impulse)
        self.wrench = np.empty(6)
        self.check = np.empty(m.nv)
        self.limit_impulse = np.zeros(m.nu)
        self.limit_work = 0.0
        self.limit_depth = np.zeros(m.nu)
        self.limits = rig.range

    def subdivisions(self, d, dt):
        """Small physical steps only near potential impacts, including high
        incoming angular speed. A swept sphere test precedes exact box gaps.
        """
        m = self.m
        magnitude = np.max(abs(d.qvel[3:]), initial=0.0)
        # Allow larger steps when contact is quasi-static. Angular speed is
        # bounded only for integration sizing, never clipped in the plant.
        fine = self.scale * (SUBDIVISION if magnitude > 0.09 else (48 if magnitude > 0.01 else 12))
        if d.nefc:
            return fine
        lo, hi = self.limits
        if np.any(np.minimum(d.qpos[7:] - lo, hi - d.qpos[7:]) < 0.0003 + 1.8 * dt * abs(d.qvel[6:])):
            return fine
        # Common translation and rotation cannot close a gap on this craft.
        # Subtract the hull's spatial twist at the common tree COM before
        # estimating speeds of the remaining articulated geometry.
        c = d.cvel[m.geom_bodyid] - d.cvel[1]
        linear = c[:, 3:] + np.cross(c[:, :3], d.geom_xpos - d.subtree_com[1])
        rates = np.linalg.norm(linear, axis=1) + self.radius * np.linalg.norm(c[:, :3], axis=1)
        i, j = self.i, self.j
        guard = min(0.008, 0.001 + 0.01 * magnitude) + 1.8 * dt * (rates[i] + rates[j])
        radius = self.radius[i] + self.radius[j] + guard
        delta = d.geom_xpos[i] - d.geom_xpos[j]
        for z in np.flatnonzero(np.einsum("ij,ij->i", delta, delta) <= radius**2):
            if mj.mj_geomDistance(m, d, i[z], j[z], float(guard[z]), None) < guard[z] - 1.0e-9:
                return fine
        return 4 if magnitude > 1.2 else (2 if magnitude > 0.5 else 1)

    def collect(self, d, weight):
        """Read forces after actuation and constraint solution at this exact
        stage. Called with the actual specified motor and valve commands.
        """
        if not d.nefc:
            return
        m = self.m
        self.check.fill(0)
        limit = d.efc_type == mj.mjtConstraint.mjCNSTR_LIMIT_JOINT
        if np.any(limit):
            mj.mj_mulJacTVec(m, d, self.check, np.where(limit, d.efc_force, 0.0))
            lo, hi = self.limits
            # Some experiments append an independent free payload after
            # the carrier's actuator block. It has no hinge limits.
            hinges = d.qpos[7 : 7 + len(lo)]
            self.limit_depth = np.maximum(self.limit_depth, np.maximum(lo - hinges, hinges - hi))
            self.limit_impulse += weight * self.check[6 : 6 + len(lo)]
            work = weight * float(self.check @ d.qvel)
            self.limit_work += work
            self.work += work
        for k, c in enumerate(d.contact):
            if c.efc_address < 0:
                continue
            mj.mj_contactForce(m, d, k, self.wrench)
            if self.wrench[0] <= 0:
                continue
            i, j = map(int, c.geom)
            a, b = m.geom_bodyid[[i, j]]
            f = c.frame.reshape(3, 3).T @ self.wrench[:3]
            tau = c.frame.reshape(3, 3).T @ self.wrench[3:]
            g = np.zeros(m.nv)
            mj.mj_applyFT(m, d, f, tau, c.pos, b, g)
            mj.mj_applyFT(m, d, -f, -tau, c.pos, a, g)
            self.check += g
            work = weight * float(g @ d.qvel)
            J = f * weight
            L = (np.cross(c.pos - d.subtree_com[1], f) + tau) * weight
            self.impulse[i] -= J
            self.impulse[j] += J
            self.impulse_moment[i] -= L
            self.impulse_moment[j] += L
            n = float(self.wrench[0]) * weight
            self.normal += n
            self.work += work
            self.depth = max(self.depth, -float(c.dist))
            self.peak = max(self.peak, float(self.wrench[0]))
            key = (i, j)
            prev = self.recent.get(key)
            if prev is None or d.time - prev["end_s"] > 2.01 * m.opt.timestep:
                prev = dict(
                    start_s=float(d.time),
                    end_s=float(d.time),
                    geom1=m.geom(i).name,
                    geom2=m.geom(j).name,
                    link1=m.body(a).name,
                    link2=m.body(b).name,
                    normal_Ns=0.0,
                    on_second_Ns=np.zeros(3),
                    on_second_Nms=np.zeros(3),
                    work_J=0.0,
                    depth_m=0.0,
                    peak_point_N=0.0,
                    first_point_m=c.pos.tolist(),
                )
                self.events.append(prev)
                self.recent[key] = prev
            prev["end_s"] = float(d.time)
            prev["normal_Ns"] += n
            prev["on_second_Ns"] += J
            prev["on_second_Nms"] += L
            prev["work_J"] += work
            prev["depth_m"] = max(prev["depth_m"], -float(c.dist))
            prev["peak_point_N"] = max(prev["peak_point_N"], float(self.wrench[0]))
        residual = np.max(abs(self.check - d.qfrc_constraint))
        self.max_residual = max(self.max_residual, float(residual))
        if residual > 1e-3 + 1e-8 * np.max(abs(d.qfrc_constraint)):
            raise ArithmeticError(f"Unaccounted generalized contact load: {residual}")

    def summary(self):
        def plain(row):
            return {k: v.tolist() if isinstance(v, np.ndarray) else v for k, v in row.items()}

        return dict(
            episodes=[plain(e) for e in self.events],
            limit_impulse_Nms=self.limit_impulse.tolist(),
            limit_depth_deg=np.rad2deg(self.limit_depth).tolist(),
            limit_work_J=self.limit_work,
            count=len(self.events),
            normal_Ns=float(self.normal),
            work_J=self.work,
            max_depth_m=self.depth,
            peak_point_N=self.peak,
            max_constraint_residual=self.max_residual,
            net_impulse_Ns=self.impulse.sum(axis=0).tolist(),
            net_moment_Nms=self.impulse_moment.sum(axis=0).tolist(),
            geometry=[self.m.geom(i).name for i in range(self.m.ngeom)],
            per_geom_Ns=self.impulse.tolist(),
            per_geom_Nms=self.impulse_moment.tolist(),
            substeps=self.refined,
            **self.law,
            subdivision=SUBDIVISION * self.scale,
        )
