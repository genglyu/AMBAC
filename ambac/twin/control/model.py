"""Physical request, frame conversions, snapshots, scoring and momentum accounting."""

from dataclasses import dataclass

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from ..common import D2R
from ..condition import Craft, assemble, checked, number
from ..installed import LAYOUT
from ..ms_model import REVISIONS

BODY = (
    "vehicle",
    "com_m",
    "velocity_m_s",
    "attitude_wxyz",
    "attitude_zyx_deg",
    "omega_body_deg_s",
    "joints",
    "limbs",
    "ports",
    "right_hand",
    "loadout",
    "left_shield_kg",
    "nozzle_axes",
    "rear_deploy",
    "plume_used",
)
WEIGHTS = dict(time=1.0, fuel=1.0, work=0.25, travel=0.25)
BOUNDS = ("time_s", "fuel_kg", "work_kJ", "distance_m", "min_margin")
ZERO = np.zeros(3)


class NoSolution(ArithmeticError):
    """An unsatisfied physical constraint or no verified candidate."""

    def __init__(self, reason, *, trials=()):
        super().__init__(reason)
        self.trials = list(trials)


def vector(x, n, label):
    if not isinstance(x, (list, tuple, np.ndarray)) or np.shape(x) != (n,):
        raise ValueError(f"{label}: expected {n} components")
    return np.array([number(y, label) for y in x])


def rotation(obj, default):
    names = set(obj) & {"attitude_wxyz", "attitude_zyx_deg"}
    if len(names) > 1:
        raise ValueError("Use one attitude representation")
    if not names:
        return default
    key = next(iter(names))
    if key == "attitude_zyx_deg":
        return Rotation.from_euler("ZYX", vector(obj[key], 3, key), degrees=True)
    q = vector(obj[key], 4, key)
    if not np.isclose(np.linalg.norm(q), 1.0, atol=0.0001):
        raise ValueError("Expect unit quaternion w,x,y,z")
    return Rotation.from_quat(q, scalar_first=True)


def cycle_vector(relative, count):
    """Equal increments on the principal arc, resolving a half-turn's sign.

    Within 1e-12 radians of pi both signs give the same final attitude at
    instrument precision. Prefer positive z, then y, then x in the starting
    body frame, independent of the supplied quaternion's sign.
    """
    vec = relative.as_rotvec()
    if abs(np.linalg.norm(vec) - np.pi) <= 1e-12:
        sign = next(component for component in vec[::-1] if abs(component) > 1e-12)
        if sign < 0:
            vec = -vec
        vec = vec / np.linalg.norm(vec) * np.pi
    return vec / count


def option(data, k, value, choices):
    x = data.get(k, value)
    if x not in choices:
        raise ValueError(f"{k}: choose from {choices}")
    return x


@dataclass
class Request:
    craft: Craft
    position: np.ndarray
    velocity: np.ndarray
    attitude: Rotation
    omega: np.ndarray
    target: Rotation
    cruise: np.ndarray
    mode: str
    supply: str
    strategy: str
    weights: dict
    bounds: dict
    gains: list
    search: str
    closed: bool
    self_contact: str
    emergency: bool
    passive_policy: str
    contact_response: str
    allocation: str = "bounded"
    posture: str = "free"
    nozzle_axes: dict | None = None
    rear_deploy: bool = False
    plume: str = "strict"
    plume_used: dict | None = None
    saturate_torque: bool = False
    control_ms: int = 40
    cycles: int = 1

    @classmethod
    def parse(cls, job, *, online=False):
        checked(job, ("state", "goal", "options"), "request")
        state = checked(job.get("state"), BODY, "state")
        goal = checked(
            job.get("goal", {}),
            ("attitude_wxyz", "attitude_zyx_deg", "relative_rotvec_deg", "velocity_m_s"),
            "goal",
        )
        o = checked(
            job.get("options", {}),
            (
                "mode",
                "supply",
                "strategy",
                "weights",
                "bounds",
                "gains",
                "search",
                "closed",
                "cycles",
                "self_contact",
                "contact_law",
                "contact_response",
                "emergency",
                "saturate_torque",
                "control_ms",
                "passive_policy",
                "allocation",
                "posture",
                "vectoring",
                "plume",
            ),
            "options",
        )
        revised = isinstance(state.get("vehicle"), str) and (
            state["vehicle"] in REVISIONS or state["vehicle"] in LAYOUT
        )
        physical = (
            online
            or revised
            or "plume" in o
            or "plume_used" in state
            or o.get("emergency")
            or "contact_law" in o
            or "contact_response" in o
            or o.get("passive_policy") == "coast"
            or o.get("posture", "free") != "free"
        )
        contact = option(o, "self_contact", "allow" if physical else "avoid", ("allow", "avoid"))
        policy = option(o, "passive_policy", "reserve", ("reserve", "coast", "momentum"))
        if policy == "coast" and (contact != "allow" or o.get("closed")):
            raise ValueError("Free swing to the stop needs physical contact and open posture")
        emergency = o.get("emergency", False)
        if type(emergency) is not bool:
            raise ValueError("emergency must be a boolean")
        period = o.get("control_ms", 40)
        if type(period) is not int or period not in (20, 40):
            raise ValueError("Expected a control period of 20 or 40 ms")
        if period != 40 and (not emergency or contact != "allow"):
            raise ValueError("The 20 ms clock is for closed-loop physical emergency recovery")
        saturate = o.get("saturate_torque", False)
        if type(saturate) is not bool or (saturate and (not emergency or contact != "allow")):
            raise ValueError("Torque saturation is available only for a physical emergency recovery")
        if "right_hand" in state and not isinstance(state["right_hand"], dict):
            raise ValueError("right_hand must specify an item and its mass")
        if "loadout" in state and not isinstance(state["loadout"], str):
            raise ValueError("loadout must specify the carried weapon")
        if "left_shield_kg" in state and state["left_shield_kg"] is None:
            raise ValueError("Omit left_shield_kg after releasing the shield")
        c = assemble(
            state.get("vehicle"),
            physical=contact == "allow",
            emergency=emergency,
            contact_law=o.get("contact_law"),
            **{
                k: state[k]
                for k in ("joints", "limbs", "ports", "right_hand", "left_shield_kg", "loadout")
                if k in state
            },
        )
        start = rotation(state, Rotation.identity())
        target = rotation(goal, Rotation.identity())
        if "relative_rotvec_deg" in goal:
            if any(k in goal for k in ("attitude_wxyz", "attitude_zyx_deg")):
                raise ValueError("Request either an absolute or a relative target")
            target = start * Rotation.from_rotvec(
                vector(goal["relative_rotvec_deg"], 3, "relative_rotvec_deg") * D2R
            )
        weights = WEIGHTS.copy()
        for k, v in checked(o.get("weights", {}), WEIGHTS, "weights").items():
            weights[k] = number(v, k, 0.0)
        if not any(weights.values()):
            raise ValueError("At least one positive cost weight required")
        bounds = {
            k: number(v, k, 0.0, 0.5 if k == "min_margin" else np.inf)
            for k, v in checked(
                o.get("bounds", {}),
                (*BOUNDS, "peak_power_kW") if o.get("search") == "spline" else BOUNDS,
                "bounds",
            ).items()
        }
        gains = o.get("gains", [0.15, 0.5, 0.8, 1.0])
        if not isinstance(gains, list) or not 1 <= len(gains) <= 32:
            raise ValueError("Expected 1–32 joint gains")
        if type(o.get("closed", False)) is not bool:
            raise ValueError("closed must be a boolean")
        cycles = o.get("cycles", 1)
        if type(cycles) is not int or not 1 <= cycles <= 6:
            raise ValueError("cycles must be an integer in [1, 6]")
        if cycles > 1 and not (
            o.get("search") == "spline" and o.get("mode") == "ambac" and o.get("closed")
        ):
            raise ValueError("Repeating a shape requires a closed AMBAC spline")
        if o.get("closed") and o.get("mode") == "assist":
            raise ValueError("A single assisted stroke cannot return to its initial posture")
        posture = option(o, "posture", "free", ("free", "unmask", "unmask_one", "replan", "balanced"))
        if type(state.get("rear_deploy", False)) is not bool:
            raise ValueError("rear_deploy must be a boolean")
        default = (
            "main"
            if "nozzle_axes" in state
            or c.name in ("rx78", "zaku", "zeong")
            or c.name.startswith(("zeong_ms_wire", "rx78_ms_grille", "zaku_ms_outer"))
            else "off"
        )
        if state.get("rear_deploy"):
            default = "deploy"
        steering = option(o, "vectoring", default, ("off", "main", "deploy"))
        if state.get("rear_deploy") and steering != "deploy":
            raise ValueError("A deployed rear housing needs deploy mode")
        nozzle_axes = None
        if steering != "off":
            from ..ms_vector import validate

            nozzle_axes = validate(c, state.get("nozzle_axes", {}), steering == "deploy")
        elif "nozzle_axes" in state:
            raise ValueError("A measured nozzle_axes state requires main vectoring")
        from ..plume import Budget

        if "plume_used" in state and state["plume_used"] is None:
            raise ValueError("Expected plume_used with jet_s and full_s")
        plume = option(o, "plume", "brief" if "plume_used" in state else "strict", ("strict", "brief"))
        used = (
            Budget(state.get("plume_used")).export()
            if plume == "brief" or "plume_used" in state
            else None
        )
        if posture != "free" and (
            o.get("closed") or o.get("mode", "auto") != "auto" or contact != "allow"
        ):
            raise ValueError("Unmask requires auto mode, open posture and physical feedback")
        return cls(
            c,
            vector(state.get("com_m", ZERO), 3, "com_m"),
            vector(state.get("velocity_m_s", ZERO), 3, "velocity_m_s"),
            start,
            vector(state.get("omega_body_deg_s", ZERO), 3, "omega_body_deg_s") * D2R,
            target,
            vector(goal.get("velocity_m_s", ZERO), 3, "goal.velocity_m_s"),
            option(o, "mode", "auto", ("auto", "ambac", "rcs", "assist")),
            option(o, "supply", "native" if revised else "rcs", ("rcs", "native")),
            option(o, "strategy", "parallel", ("parallel", "serial", "compare")),
            weights,
            bounds,
            sorted({number(g, "gain", 1e-5, 1.0) for g in gains}),
            option(o, "search", "standard", ("fast", "standard", "extended", "spline")),
            o.get("closed", False),
            contact,
            emergency,
            policy,
            option(o, "contact_response", "separate", ("separate", "brief", "natural")),
            option(o, "allocation", "bounded", ("bounded", "legacy")),
            posture,
            nozzle_axes,
            steering == "deploy",
            plume,
            used,
            saturate,
            period,
            cycles,
        )

    def export(self):
        """Canonical SI/degree request with every default filled in."""
        return dict(
            state=dict(
                **self.craft.snapshot(self.craft.q, self.craft.dq),
                com_m=self.position.tolist(),
                velocity_m_s=self.velocity.tolist(),
                attitude_wxyz=self.attitude.as_quat(scalar_first=True).tolist(),
                omega_body_deg_s=(self.omega / D2R).tolist(),
                **({"nozzle_axes": self.nozzle_axes.copy()} if self.nozzle_axes is not None else {}),
                **({"rear_deploy": True} if self.rear_deploy else {}),
                **({"plume_used": self.plume_used.copy()} if self.plume_used is not None else {}),
            ),
            goal=dict(
                attitude_wxyz=self.target.as_quat(scalar_first=True).tolist(),
                velocity_m_s=self.cruise.tolist(),
            ),
            options=dict(
                mode=self.mode,
                supply=self.supply,
                strategy=self.strategy,
                search=self.search,
                weights=self.weights.copy(),
                bounds=self.bounds.copy(),
                gains=self.gains.copy(),
                closed=self.closed,
                **({"cycles": self.cycles} if self.cycles > 1 else {}),
                self_contact=self.self_contact,
                contact_response=self.contact_response,
                allocation=self.allocation,
                **(
                    {"vectoring": "deploy" if self.rear_deploy else "main"}
                    if self.nozzle_axes is not None
                    else {"vectoring": "off"}
                    if self.craft.name in ("rx78", "zaku", "zeong")
                    or self.craft.name.startswith(("zeong_ms_wire", "rx78_ms_grille", "zaku_ms_outer"))
                    else {}
                ),
                **({"plume": self.plume} if self.plume_used is not None else {}),
                **({"posture": self.posture} if self.posture != "free" else {}),
                **({"contact_law": self.craft.contact_law.copy()} if self.craft.contact_law else {}),
                emergency=self.emergency,
                **({"control_ms": self.control_ms} if self.control_ms != 40 else {}),
                **({"saturate_torque": True} if self.saturate_torque else {}),
                passive_policy=self.passive_policy,
            ),
        )


@dataclass
class Snapshot:
    pos: np.ndarray
    vel: np.ndarray
    com: np.ndarray
    v: np.ndarray
    H: np.ndarray

    @property
    def R(self):
        return Rotation.from_quat(self.pos[3:7], scalar_first=True)

    @property
    def w(self):
        return self.vel[3:6]

    @property
    def q(self):
        return self.pos[7:]

    @property
    def dq(self):
        return self.vel[6:]

    @classmethod
    def start(cls, request, rig):
        m = rig.m
        d = mj.MjData(m)
        d.qpos[3:7] = request.attitude.as_quat(scalar_first=True)
        d.qpos[7:] = request.craft.q
        d.qvel[3:6] = request.omega
        d.qvel[6:] = request.craft.dq
        mj.mj_fwdPosition(m, d)
        d.qpos[:3] += request.position - d.subtree_com[1]
        mj.mj_fwdPosition(m, d)
        mj.mj_fwdVelocity(m, d)
        mj.mj_subtreeVel(m, d)
        # A moving limb contributes to COM velocity. qvel[:3] is the base,
        # not the COM. Correct it once when constructing the initial state.
        d.qvel[:3] += request.velocity - request.cruise - d.subtree_linvel[1]
        mj.mj_fwdVelocity(m, d)
        mj.mj_subtreeVel(m, d)
        return cls(
            d.qpos.copy(),
            d.qvel.copy(),
            d.subtree_com[1].copy(),
            d.subtree_linvel[1].copy(),
            d.subtree_angmom[1].copy(),
        )

    @classmethod
    def last(cls, z):
        return cls(*(z[k][-1].copy() for k in ("qpos", "qvel", "com", "velocity", "H")))

    def load(self, m, d):
        d.qpos[:] = self.pos
        d.qvel[:] = self.vel

    def export(self, request, t):
        return dict(
            **request.craft.snapshot(self.q, self.dq),
            **(
                {"nozzle_axes": request.nozzle_axes.copy()}
                if request.search == "spline" and request.nozzle_axes is not None
                else {}
            ),
            com_m=(self.com + request.cruise * t).tolist(),
            velocity_m_s=(self.v + request.cruise).tolist(),
            attitude_wxyz=self.R.as_quat(scalar_first=True).tolist(),
            omega_body_deg_s=(self.w / D2R).tolist(),
        )


def record_state(craft, series, index):
    """Read a world-frame sample, including limb motion, from a compatible
    MuJoCo record. The caller supplies the matching joint and valve topology.
    COM pose and speed are independently reconstructed from the free base.
    """
    m = craft.plant.model
    d = mj.MjData(m)
    pos, vel = series["qpos"][index], series["qvel"][index]
    if pos.shape != (m.nq,) or vel.shape != (m.nv,):
        raise ValueError("Record does not match the supplied topology")
    if not np.isfinite(np.r_[pos, vel]).all():
        raise ValueError("Nonfinite recorded state")
    d.qpos[:] = pos
    d.qvel[:] = vel
    mj.mj_fwdPosition(m, d)
    mj.mj_fwdVelocity(m, d)
    mj.mj_subtreeVel(m, d)
    for key, value in (
        ("com", d.subtree_com[1]),
        ("velocity", d.subtree_linvel[1]),
        ("H", d.subtree_angmom[1]),
    ):
        if key in series and not np.allclose(value, series[key][index], rtol=1e-8, atol=1e-6):
            raise ValueError(f"Recorded {key} is inconsistent with the supplied topology")
    extra = {}
    if "steer_deploy" in series:
        from ..ms_vector import validate

        deployed = bool(series["steer_deploy"][index])
        names = validate(craft, {}, deployed)
        axes = dict(zip(names, series["gimbal"][index].tolist(), strict=True))
        extra["nozzle_axes"] = validate(craft, axes, deployed)
        if deployed:
            extra["rear_deploy"] = True
    if "edge_used" in series:
        from ..plume import Budget

        totals = dict(zip(("jet_s", "full_s"), series["edge_used"][index].tolist(), strict=True))
        extra["plume_used"] = Budget(totals).export()
    current = craft.snapshot(pos[7:], vel[6:])
    if "failed" in series:
        lost = series["failed"][index]
        ports = craft.plant.ports
        if lost.shape != (len(ports),) or lost.dtype.kind != "b":
            raise ValueError("Invalid valve loss history")
        current["ports"].update({ports[j].name: 0.0 for j in np.flatnonzero(lost)})
    return dict(
        **current,
        **extra,
        com_m=d.subtree_com[1].tolist(),
        velocity_m_s=d.subtree_linvel[1].tolist(),
        attitude_wxyz=pos[3:7].tolist(),
        omega_body_deg_s=(vel[3:6] / D2R).tolist(),
    )


def performance(req, rig, final, t, fuels, W, D, *, peak_power_kW=None):
    """Score one observed rollout and apply the same hard limits in both solvers."""
    loss = req.weights
    score = (
        loss["time"] * t / 10
        + loss["fuel"] * fuels / (0.001 * rig.mass)
        + loss["work"] * W / 1000
        + loss["travel"] * D / 50
    )
    lo, hi = rig.range
    margin = float((np.minimum(final.q - lo, hi - final.q) / (hi - lo)).min(initial=1.0))
    metrics = dict(time_s=t, fuel_kg=fuels, work_kJ=W, distance_m=D, min_margin=margin)
    if req.search == "spline":
        if peak_power_kW is None or not np.isfinite(peak_power_kW) or peak_power_kW < 0:
            raise NoSolution("Missing positive power measurement")
        metrics["peak_power_kW"] = float(peak_power_kW)
    for key, bound in req.bounds.items():
        if (key == "min_margin" and metrics[key] < bound - 1e-7) or (
            key != "min_margin" and metrics[key] > bound + 1e-8
        ):
            raise NoSolution(f"Exceeded {key} constraint")
    return metrics, float(score)


def measured_momentum(rig, x):
    rig.at(x.q)
    B = rig.M[3:6, 3:] - rig.M[3:6, :3] @ np.linalg.solve(rig.M[:3, :3], rig.M[:3, 3:])
    base = B[:, :3] @ x.w
    internal = B[:, 3:] @ x.dq
    if not np.allclose(x.R.apply(base + internal), x.H, rtol=1e-8, atol=1e-6):
        raise AssertionError("Angular momentum decomposition")
    return dict(
        locked_body_Nms=base.tolist(),
        limb_body_Nms=internal.tolist(),
        total_world_Nms=x.H.tolist(),
        total_norm_Nms=float(np.linalg.norm(x.H)),
        relative_speed_m_s=float(np.linalg.norm(x.v)),
        omega_body_deg_s=(x.w / D2R).tolist(),
    )
