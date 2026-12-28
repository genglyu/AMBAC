"""State-aware AMBAC and jet control for the calibrated free-floating plants.

Public requests use degrees, metres, seconds, kg and scalar-first quaternions.
The solver operates in a Galilean frame following the requested final velocity.
No state component is reset between capture and the main manoeuvre.
"""

import argparse
import json
from dataclasses import dataclass, replace
from pathlib import Path
from time import perf_counter

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from .build import write
from .common import D2R
from .condition import Craft, assemble, checked, number
from .flight import PERIOD, flight
from .morph_turn import DiscreteTurn
from .ms_model import REVISIONS
from .path import Ref
from .profile_attitude import joint_plan
from .recovery import Recovery, choose
from .slew import CAP, Inverse, Stroke, step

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
    "left_shield_kg",
    "nozzle_axes",
    "rear_deploy",
    "plume_used",
)
WEIGHTS = dict(time=1.0, fuel=1.0, work=0.25, travel=0.25)
BOUNDS = ("time_s", "fuel_kg", "work_kJ", "distance_m", "min_margin")
FREQ = 6
ZERO = np.zeros(3)


class NoSolution(ArithmeticError):
    """An unsatisfied physical constraint or no verified candidate."""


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
        revised = isinstance(state.get("vehicle"), str) and state["vehicle"] in REVISIONS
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
        if "left_shield_kg" in state and state["left_shield_kg"] is None:
            raise ValueError("Omit left_shield_kg after releasing the shield")
        c = assemble(
            state.get("vehicle"),
            physical=contact == "allow",
            emergency=emergency,
            contact_law=o.get("contact_law"),
            **{
                k: state[k]
                for k in ("joints", "limbs", "ports", "right_hand", "left_shield_kg")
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
            for k, v in checked(o.get("bounds", {}), BOUNDS, "bounds").items()
        }
        gains = o.get("gains", [0.15, 0.5, 0.8, 1.0])
        if not isinstance(gains, list) or not 1 <= len(gains) <= 32:
            raise ValueError("Expected 1–32 joint gains")
        if type(o.get("closed", False)) is not bool:
            raise ValueError("closed must be a boolean")
        if o.get("closed") and o.get("mode") == "assist":
            raise ValueError("A single assisted stroke cannot return to its initial posture")
        posture = option(o, "posture", "free", ("free", "unmask", "unmask_one", "replan", "balanced"))
        if type(state.get("rear_deploy", False)) is not bool:
            raise ValueError("rear_deploy must be a boolean")
        default = (
            "main"
            if "nozzle_axes" in state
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
            from .ms_vector import validate

            nozzle_axes = validate(c, state.get("nozzle_axes", {}), steering == "deploy")
        elif "nozzle_axes" in state:
            raise ValueError("A measured nozzle_axes state requires main vectoring")
        from .plume import Budget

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
            option(o, "search", "standard", ("fast", "standard", "extended")),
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
                self_contact=self.self_contact,
                contact_response=self.contact_response,
                allocation=self.allocation,
                **(
                    {"vectoring": "deploy" if self.rear_deploy else "main"}
                    if self.nozzle_axes is not None
                    else {"vectoring": "off"}
                    if self.craft.name.startswith(("zeong_ms_wire", "rx78_ms_grille", "zaku_ms_outer"))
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
        from .ms_vector import validate

        deployed = bool(series["steer_deploy"][index])
        names = validate(craft, {}, deployed)
        axes = dict(zip(names, series["gimbal"][index].tolist(), strict=True))
        extra["nozzle_axes"] = validate(craft, axes, deployed)
        if deployed:
            extra["rear_deploy"] = True
    if "edge_used" in series:
        from .plume import Budget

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


class Catch:
    """Cubic velocity taper with zero acceleration at both ends.

    The base is not driven. Its actual motion and angular momentum are measured
    from MuJoCo and passed on. Each moving axis has its own braking time.
    """

    def __init__(self, x, intervals):
        self.x = x
        self.interval = intervals
        self.T = float(intervals.max())

    def sample(self, t, T):
        x = self.x
        u = np.minimum(t[:, None] / self.interval, 1.0)
        q = x.q + self.interval * x.dq * (u - u**3 + 0.5 * u**4)
        dq = x.dq * (1 - 3 * u**2 + 2 * u**3)
        ddq = x.dq * (6 * u**2 - 6 * u) / self.interval
        zeros = np.zeros((len(t), 3))
        return Ref(
            x.com + t[:, None] * x.v,
            x.v + zeros,
            zeros,
            x.R * Rotation.from_rotvec(t[:, None] * x.w),
            x.w + zeros,
            zeros,
            q,
            dq,
            ddq,
        )


@dataclass
class Checkpoint:
    start: Snapshot
    x: Snapshot
    z: dict | None
    stats: dict
    intervals: np.ndarray | None

    @property
    def T(self):
        return self.stats["total_s"]


def capture(craft, rig, start, *, intervals=None, res=FREQ):
    if intervals is None and np.max(abs(start.dq), initial=0.0) < 1e-10:
        return Checkpoint(
            start,
            start,
            None,
            dict(
                total_s=0.0,
                work_kJ=0.0,
                torque_frac=0.0,
                speed_frac=0.0,
                P_error_Ns=0.0,
                H_error_Nms=0.0,
                energy_error_J=0.0,
            ),
            None,
        )
    lo, hi = rig.range
    if intervals is None:
        # Joint travels 0.5 * dq0 * braking time. Leave a small numerical guard
        # and shorten only the axes at risk of running out of stroke.
        space = np.where(start.dq >= 0, hi - start.q, start.q - lo)
        longest = np.divide(
            1.99 * space, abs(start.dq), out=np.full(len(lo), 10.0), where=abs(start.dq) > 1e-12
        )
        if np.any(longest < PERIOD):
            raise NoSolution("capture: joint limit reached in less than one control tick")
        attempts = [
            np.minimum(n, np.floor(longest / PERIOD)) * PERIOD
            for n in (2, 3, 5, 8, 13, 20, 32, 48, 80, 120, 1)
        ]
    else:
        attempts = [intervals]
    failures = []
    for span in attempts:
        plan = Catch(start, span)
        try:
            z, s = flight(
                rig, plan, plan.T, resolution=res, settle=0, coast=0, passive=True, preload=start.load
            )
            end = Snapshot.last(z)
            if z["u"].any() or np.max(abs(end.dq), initial=0.0) > 2e-6:
                raise ArithmeticError("residual joint motion")
            if max(s["P_error_Ns"], s["H_error_Nms"]) > 0.002:
                raise ArithmeticError("momentum balance")
            if not craft.audit(z["qpos"][:, 7:], False)["passed"]:
                raise ArithmeticError("self-contact")
            return Checkpoint(start, end, z, s, span.copy())
        except (ArithmeticError, AssertionError) as err:
            if isinstance(err, AssertionError) and str(err) != "Hardware limit":
                raise
            failures.append(str(err))
    raise NoSolution("capture: no verified braking profile (" + ", ".join(sorted(set(failures))) + ")")


def inverse(craft, rig, q):
    if not len(q):
        return None
    cap = CAP if len(craft.measured) == 20 else np.full(len(craft.measured), 75.0 * D2R)
    return Inverse(rig, learned=False, q0=q, cap=cap[craft.mask])


def direct(craft, inv, vec):
    """One shape change, conditioned on the current posture. No neural
    prediction from the old neutral pose is reused for a damaged plant.
    """
    if inv is None or len(inv.q0) < 3:
        raise NoSolution("Too few free axes for a general single stroke")
    if np.linalg.norm(vec) < 3.1 * D2R:
        try:
            delta = inv.correct(vec, inv.K @ vec, n=64)[0]
            craft.plant.clearance(inv.q0 + np.linspace(0, 1, 81)[:, None] * delta)
            return delta
        except ArithmeticError:
            pass
    delta = inv.optimize(vec, n=14)[0]
    delta = inv.correct(vec, delta, n=96)[0]
    craft.plant.clearance(inv.q0 + np.linspace(0, 1, 121)[:, None] * delta)
    return delta


class Oriented:
    """Place a relative SO(3) path in the measured inertial frame."""

    def __init__(self, path, start, origin):
        self.path = path
        self.start = start
        self.origin = origin

    def sample(self, t, T):
        ref = self.path.sample(t, T)
        return replace(ref, R=self.start * ref.R, p=ref.p + self.origin)


class Shape:
    """Optional simultaneous change of shape during pointing."""

    def __init__(self, path, delta, start, duration):
        self.path = path
        self.delta = delta
        self.start = start
        self.duration = duration

    def sample(self, t, T):
        ref = self.path.sample(t, T)
        s, v, a = step(np.clip((t[:, None] - self.start) / self.duration, 0.0, 1.0))
        return replace(
            ref,
            q=ref.q + s * self.delta,
            dq=v * self.delta / self.duration,
            ddq=a * self.delta / self.duration**2,
        )


@dataclass
class Candidate:
    name: str
    rig: object
    path: object
    T: float
    settle: float
    passive: bool
    res: int
    detail: dict


def passive_candidate(req, checkpoint, rig, inv, *, loop=False):
    x = checkpoint.x
    rotation_error = x.R.inv() * req.target
    vec = rotation_error.as_rotvec()
    if np.linalg.norm(vec) < 1e-7:
        base = DiscreteTurn(x.q, ZERO)
        duration = 2 * PERIOD
        kind = "hold"
    elif loop:
        from copy import copy

        p = copy(req.craft.plant)
        p.q = x.q
        if inv is None or len(x.q) < 3:
            raise NoSolution("Insufficient free axes for this search")
        base = joint_plan(p, inv, vec, not req.closed)
        duration = base.T
        kind = "loop"
    else:
        delta = direct(req.craft, inv, vec)
        base = Stroke(rig, inv.conn, [delta], rotation_error, q0=x.q)
        duration = base.T
        kind = "single"
    return Candidate(
        "ambac-" + kind,
        rig,
        Oriented(base, x.R, x.com),
        duration,
        0.0,
        True,
        12 if rig.key == "zeong" else FREQ,
        dict(stroke=kind),
    )


def separated_candidate(req, checkpoint, rig, inv):
    """Retry a rejected passive path with explicit clearance constraints."""
    from .contact_path import search

    if not rig.m.npair or inv is None or len(inv.q0) < 3:
        raise NoSolution("No contact search on this topology")
    x = checkpoint.x
    vec = (x.R.inv() * req.target).as_rotvec()
    base, detail = search(req.craft.plant, inv, vec, not req.closed)
    return Candidate(
        "ambac-separated",
        rig,
        Oriented(base, x.R, x.com),
        base.T,
        0.0,
        True,
        12 if rig.key == "zeong" else FREQ,
        dict(stroke="separated", **detail),
    )


def powered_candidate(
    req, checkpoint, rig, inv, *, parallel=True, gain=0.0, dilation=1.0, reference=None
):
    x = checkpoint.x
    if not rig.usable.any():
        raise NoSolution("No surviving enabled jets")
    if reference is not None:
        spin = True
        d, a, b = [
            round(np.ceil((t * dilation - 1e-10) / PERIOD) * PERIOD, 8)
            for t in (reference.despin, reference.align, reference.brake)
        ]
        raw = Recovery(x.q, d, a, b, parallel, omega=x.w, velocity=x.v, initial=x.R, target=req.target)
        path = Oriented(raw, Rotation.identity(), x.com)
        T = raw.T
        vec = raw.turn.rv
        settle = 1.6
        note = dict(despin_s=d, align_s=a, brake_s=b, brake_start_s=raw.at)
    else:
        spin = False
        vec = (x.R.inv() * req.target).as_rotvec()
        raw = DiscreteTurn(x.q, vec)
        path = Oriented(raw, x.R, x.com)
        _, v, acc = step(np.linspace(0, 1, 49))
        peak = max(
            rig.allocate(rig.at(x.q, omega=w * vec, alpha=alpha * vec), peak=True)[1]
            for w, alpha in zip(v, acc, strict=True)
        )
        ticks = max(4, int(np.ceil(np.sqrt(peak / 0.80) / PERIOD)) + 1)
        T = PERIOD * int(np.ceil(ticks * dilation))
        settle = 0.0
        d, a = 0.0, T
        note = dict(align_s=T)
    if gain:
        if inv is None:
            raise NoSolution("No free joints")
        delta = np.clip(inv.K @ vec, inv.lo, inv.hi) * gain
        if np.max(abs(delta), initial=0.0) < 1.0e-8:
            raise NoSolution("No admissible shape stroke")
        scan = x.q + np.linspace(0, 1, 181)[:, None] * delta
        rig = req.craft.vehicle(req.supply, q=x.q, scan=scan)
        path = Shape(path, delta, d, a)
        note.update(gain=gain, delta_deg=(delta / D2R).tolist())
    prefix = "assist" if gain else "jets"
    kind = ("parallel" if parallel else "serial") if spin else "slew"
    return Candidate(f"{prefix}-{kind}-{gain:g}", rig, path, T, settle, False, 2, note)


def performance(req, rig, final, t, fuels, W, D):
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
    for key, bound in req.bounds.items():
        if (key == "min_margin" and metrics[key] < bound - 1e-7) or (
            key != "min_margin" and metrics[key] > bound + 1e-8
        ):
            raise NoSolution(f"Exceeded {key} constraint")
    return metrics, float(score)


def evaluate(req, checkpoint, candidate, *, fine=False):
    x = checkpoint.x
    p = candidate
    rig = p.rig
    try:
        z, s = flight(
            rig,
            p.path,
            p.T,
            resolution=p.res * (2 if fine else 1),
            settle=p.settle,
            passive=p.passive,
            preload=x.load,
            reserve=0.92,
        )
    except AssertionError as err:
        if str(err) == "Hardware limit":
            raise NoSolution("Torque, speed or valve limit") from err
        raise
    if not np.array_equal(z["qpos"][0], x.pos) or not np.array_equal(z["qvel"][0], x.vel):
        raise AssertionError("State reset between phases")
    if p.passive and z["u"].any():
        raise AssertionError("Uncommanded thrust")
    coast = np.searchsorted(z["t"], s["total_s"] - 1e-9)
    target_error = float(
        (req.target.inv() * Rotation.from_quat(z["qpos"][coast:, 3:7], scalar_first=True))
        .magnitude()
        .max()
        / D2R
    )
    if not s["hold_pass"] or target_error > 0.001:
        raise NoSolution("Free coast exceeded tolerance")
    # FCL checks the actual poses, with failed geometry removed. The interval
    # endpoints both count when a valve closes at the next control tick.
    enabled = z["u"] > 1.0e-7
    enabled[1:] |= enabled[:-1].copy()
    if not req.craft.audit(z["qpos"][:, 7:], enabled)["passed"]:
        raise NoSolution("Geometry or plume overlap")
    if req.closed and np.max(abs(z["qpos"][-1, 7:] - x.q), initial=0.0) > 0.001 * D2R:
        raise NoSolution("Requested post-capture posture not restored")
    capture_stats = checkpoint.stats
    start = checkpoint.start
    t = checkpoint.T + s["total_s"]
    final = Snapshot.last(z)
    P = rig.mass * (final.v - start.v) - z["integrals"][-1, :3]
    H = final.H - start.H - z["integrals"][-1, 3:6]
    balance = max(s["P_error_Ns"], s["H_error_Nms"], np.linalg.norm(P), np.linalg.norm(H))
    if balance > 0.002:
        raise NoSolution("Momentum integration residual")
    W = capture_stats["work_kJ"] + s["work_kJ"]
    D = float(np.linalg.norm(z["com"][: coast + 1] - req.position, axis=1).max())
    if checkpoint.z is not None:
        D = max(D, float(np.linalg.norm(checkpoint.z["com"] - req.position, axis=1).max()))
    fuels = s["fuel_kg"]
    metrics, score = performance(req, rig, final, t, fuels, W, D)
    return dict(
        name=p.name,
        score=float(score),
        **metrics,
        **p.detail,
        capture_s=checkpoint.T,
        route_s=p.T,
        settle_s=p.settle,
        step_s=s["step_s"],
        coast_s=s["drift_s"],
        target_error_deg=target_error,
        velocity_error_m_s=s["hold_speed_m_s"],
        hold_rate_deg_s=s["hold_rate_deg_s"],
        joint_drift_deg=s["joint_drift_deg"],
        hold_error_m=s["hold_error_m"],
        peak_jet=s["jet_frac"],
        peak_torque=max(s["torque_frac"], capture_stats["torque_frac"]),
        peak_rate=max(s["speed_frac"], capture_stats["speed_frac"]),
        max_P_error_Ns=float(max(s["P_error_Ns"], capture_stats["P_error_Ns"], np.linalg.norm(P))),
        max_H_error_Nms=float(max(s["H_error_Nms"], capture_stats["H_error_Nms"], np.linalg.norm(H))),
        position_end_m=(z["com"][coast] + req.cruise * t).tolist(),
        blocked=list(rig.blocked),
        fuel_by_group=s["by_group"],
    ), z


@dataclass
class Solution:
    report: dict
    trajectory: dict
    xml: str

    def save(self, folder):
        folder = Path(folder)
        folder.mkdir(exist_ok=True, parents=True)
        write(folder / "solution.json", self.report)
        write(folder / "request.json", self.report["request"])
        write(folder / "next_state.json", self.report["next_state"])
        (folder / "plant.xml").write_text(self.xml)
        np.savez_compressed(folder / "flight.npz", **self.trajectory)


def join_series(req, check, z):
    """Keep the unique controller sample at the splice and transform back
    out of the target velocity frame. Preserve the measured joint rates.
    """
    series = {}
    for key in (
        "t",
        "qpos",
        "qvel",
        "com",
        "velocity",
        "u",
        "tau",
        "H",
        "integrals",
        "force",
        "moment",
        "energy",
    ):
        data = z[key].copy()
        if check.z is not None:
            prefix = check.z[key]
            if key in ("t", "integrals"):
                data += prefix[-1]
            data = np.concatenate((prefix[:-1], data), axis=0)
        series[key] = data
    shift = series["t"][:, None] * req.cruise
    # Transform work and kinetic energy consistently with the world-frame
    # velocities, including when two manoeuvres share a cruising velocity.
    series["integrals"][:, 8] += series["integrals"][:, :3] @ req.cruise
    series["energy"] = series["energy"][:, 0] + req.craft.plant.gross * (
        series["velocity"] @ req.cruise + 0.5 * req.cruise @ req.cruise
    )
    series["qpos"][:, :3] += shift
    series["com"] += shift
    series["qvel"][:, :3] += req.cruise
    series["velocity"] += req.cruise
    if not np.all(np.diff(series["t"]) > 0):
        raise AssertionError("Duplicate servo tick")
    return series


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


def solve_contact(req):
    """Feedback prediction with force-transmitting contacts. Recompute the
    full causal control sequence at a second resolution before returning it.
    """
    from .feedback_flight import rollout

    begin = perf_counter()
    if req.strategy != "parallel":
        raise ValueError("Use parallel feedback with physical contacts")
    timeout = max(req.control_ms / 1000.0, req.bounds.get("time_s", 45.0))
    a = rollout(req.export(), timeout=timeout)
    b = rollout(req.export(), resolution=2, cut_at=a.report["cutoff_s"], timeout=timeout)

    def metrics(run):
        r = run.report
        data = {
            k: r[k]
            for k in (
                "score",
                "time_s",
                "fuel_kg",
                "work_kJ",
                "distance_m",
                "min_margin",
                "target_error_deg",
                "hold_rate_deg_s",
                "joint_drift_deg",
                "step_s",
                "coast_s",
                "fuel_by_group",
                "overspeed_until_s",
                "rated_speed_exceeded",
                "energy_error_J",
            )
        }
        data.update(
            name="feedback-" + req.self_contact,
            velocity_error_m_s=r["hold_speed_m_s"],
            peak_torque=r["torque_frac"],
            peak_jet=r["jet_frac"],
            peak_rate=r["speed_frac"],
            max_H_error_Nms=r["H_error_Nms"],
            max_P_error_Ns=r["P_error_Ns"],
            collision_impulse_Ns=r["contact"]["normal_Ns"] if r["contact"] else 0.0,
        )
        if "saturation" in r:
            data["saturation"] = r["saturation"]
        return data

    chosen = metrics(a)
    report = dict(
        valid=True,
        request=req.export(),
        state=req.export()["state"],
        goal=req.export()["goal"],
        mode=req.mode,
        strategy=req.strategy,
        supply=req.supply,
        bounds=req.bounds,
        weights=req.weights,
        initial_momentum=a.report["initial_momentum"],
        **({"posture_search": a.report["posture_search"]} if "posture_search" in a.report else {}),
        chosen=chosen,
        refined=metrics(b),
        trials=[dict(passed=True, **chosen)],
        contact=a.report["contact"],
        refined_contact=b.report["contact"],
        **(
            {"gimbal": a.report["gimbal"], "refined_gimbal": b.report["gimbal"]}
            if req.nozzle_axes is not None
            else {}
        ),
        **(
            {
                "plume_exposure": a.report["plume_exposure"],
                "refined_plume_exposure": b.report["plume_exposure"],
            }
            if req.plume == "brief"
            else {}
        ),
        control=dict(
            period_s=a.report["control_s"],
            joint_names=a.report["joint_names"],
            port_names=a.report["port_names"],
            initial_torque_Nm=a.series["tau"][0].tolist(),
            initial_thrust_N=a.series["u"][0].tolist(),
            median_ms=a.report["median_ms"],
            p95_ms=a.report["p95_ms"],
        ),
        next_state=a.report["next_state"],
        wall_ms=(perf_counter() - begin) * 1000,
    )
    return Solution(report, a.series, a.xml)


def solve(job):
    """Plan, forward-integrate and independently re-integrate the chosen path."""
    begin = perf_counter()
    req = Request.parse(job)
    if (
        req.emergency
        or req.craft.passive.any()
        or req.posture != "free"
        or req.nozzle_axes is not None
        or req.plume_used is not None
    ):
        return solve_contact(req)
    if req.self_contact == "avoid":
        return smooth_plan(req, begin)
    if req.strategy != "parallel":
        raise ValueError("Physical contact uses parallel feedback")
    # A latched joint can change the body rate without imparting angular
    # momentum. Don't discard a free stroke just because the hull is turning.
    analytic = None
    rejected = []
    x = Snapshot.start(req, req.craft.vehicle(req.supply))
    if req.mode in ("auto", "ambac") and np.linalg.norm(x.H) < 0.002 and np.linalg.norm(x.v) < 1.0e-7:
        try:
            analytic = smooth_plan(replace(req, mode="ambac"), begin)
        except (ValueError, ArithmeticError) as exc:
            rejected.append(dict(name="ambac-smooth", passed=False, reason=str(exc)[:180]))
    if analytic is not None:
        from .contact import Ledger

        a = analytic.report
        a.update(request=req.export(), mode=req.mode, contact=Ledger(req.craft.vehicle()).summary())
        a["refined_contact"] = a["contact"]
        for record in (a["chosen"], a["refined"]):
            record["collision_impulse_Ns"] = 0.0
        if req.mode == "ambac" or req.search == "fast":
            return analytic
    try:
        feedback = solve_contact(req)
    except (ValueError, ArithmeticError) as exc:
        if analytic is None:
            if rejected:
                raise NoSolution(rejected[0]["reason"] + " / " + str(exc)) from exc
            raise
        analytic.report["trials"].append(
            dict(name="feedback-allow", passed=False, reason=str(exc)[:180])
        )
        analytic.report["wall_ms"] = (perf_counter() - begin) * 1000
        return analytic
    result = feedback
    if analytic is not None:
        if analytic.report["chosen"]["score"] <= feedback.report["chosen"]["score"]:
            result = analytic
        result.report["trials"] = analytic.report["trials"] + feedback.report["trials"]
    else:
        result.report["trials"] = rejected + result.report["trials"]
    result.report["wall_ms"] = (perf_counter() - begin) * 1000
    return result


def smooth_plan(req, begin):
    """Candidate search for a path with no impulse events."""
    craft = req.craft
    unfiltered = craft.vehicle(req.supply)
    start = Snapshot.start(req, unfiltered)
    check = capture(craft, unfiltered, start)
    x = check.x
    rig = craft.vehicle(req.supply, q=x.q)
    inv = inverse(craft, rig, x.q)
    actual = measured_momentum(rig, start)
    reduced = measured_momentum(rig, x)
    # This is a numerical admission gate, not the final accuracy test.
    moving = np.linalg.norm(x.w) > 2e-7 or np.linalg.norm(x.v) > 1.0e-7
    tested = []
    valid = []
    best = None
    planning_s = perf_counter() - begin
    failures = (ArithmeticError, ValueError)

    def reject(name, exc):
        msg = str(exc)
        if "Contact" in msg:
            msg = "Self-contact"
        tested.append(dict(name=name, passed=False, reason=msg[:145]))

    def attempt(name, make):
        nonlocal planning_s, best
        start_time = perf_counter()
        try:
            p = make()
        except failures as ex:
            reject(name, ex)
            return False
        finally:
            planning_s += perf_counter() - start_time
        try:
            if check.T + p.T + p.settle > req.bounds.get("time_s", np.inf) + 1e-7:
                raise NoSolution("Exceeded time_s constraint")
            m, z = evaluate(req, check, p)
        except failures as ex:
            if str(ex) == "Free coast exceeded tolerance" and not p.passive:
                p = replace(p, settle=p.settle + 0.8)
                try:
                    m, z = evaluate(req, check, p)
                except failures as exc:
                    reject(name, exc)
                    return False
            else:
                reject(name, ex)
                return False
        tested.append(dict(passed=True, **m))
        valid.append((m, p))
        if best is None or m["score"] < best[0]["score"]:
            best = m, p, z
        return True

    if req.mode in ("auto", "ambac"):
        if moving:
            reject("ambac", "Remaining angular momentum or linear momentum requires external impulse")
        else:
            single = not req.closed and attempt(
                "ambac-single", lambda: passive_candidate(req, check, rig, inv)
            )
            if not single and (req.closed or req.mode == "ambac" or req.search == "extended"):
                separated = (
                    craft.plant.model.npair
                    and req.allocation == "bounded"
                    and attempt("ambac-separated", lambda: separated_candidate(req, check, rig, inv))
                )
                if not separated:
                    attempt("ambac-loop", lambda: passive_candidate(req, check, rig, inv, loop=True))

    if req.mode != "ambac" and not (valid and req.search == "fast"):
        strategies = (
            [True, False] if req.strategy == "compare" and moving else [req.strategy != "serial"]
        )
        for parallel in strategies:
            ref = None
            if moving:
                started = perf_counter()
                try:
                    ref = choose(
                        rig, x.q, parallel, omega=x.w, velocity=x.v, initial=x.R, target=req.target
                    )
                except failures as ex:
                    reject("recovery-" + ("parallel" if parallel else "serial"), ex)
                    continue
                finally:
                    planning_s += perf_counter() - started
            gains = [] if req.mode == "assist" else [0.0]
            if req.mode in ("auto", "assist") and not req.closed and inv is not None:
                gains.extend(req.gains)
            for gain in gains:

                def build(dilation, parallel=parallel, gain=gain, ref=ref):
                    return powered_candidate(
                        req,
                        check,
                        rig,
                        inv,
                        parallel=parallel,
                        gain=gain,
                        dilation=dilation,
                        reference=ref,
                    )

                for dilation in (1.0, 1.12, 1.35, 1.7):
                    name = f"{'parallel' if parallel else 'serial'}-{gain:g}-{dilation:g}"
                    if attempt(name, lambda d=dilation, make=build: make(d)):
                        break
                    if tested[-1]["reason"].startswith(
                        ("Exceeded", "Self-contact", "Collision", "No admissible")
                    ):
                        break
                    if gain and req.search != "extended":
                        break
                if valid and req.search == "fast":
                    break
    if not valid:
        if not tested:
            raise NoSolution("No candidate fits requested mode and mechanism")
        raise NoSolution("No verified plan. " + " / ".join(dict.fromkeys(r["reason"] for r in tested)))
    fine_check = capture(craft, unfiltered, start, intervals=check.intervals, res=FREQ * 2)
    for _candidate, p in sorted(valid, key=lambda item: item[0]["score"]):
        try:
            refined, _ = evaluate(req, fine_check, p, fine=True)
            if best[1] is p:
                chosen, _, z = best
            else:
                chosen, z = evaluate(req, check, p)
        except failures as ex:
            reject("refine-" + p.name, ex)
            continue
        break
    else:
        raise NoSolution("Final integration at half step failed")
    series = join_series(req, check, z)
    T = chosen["time_s"] + chosen["coast_s"]
    input_info = craft.info(craft.vehicle(req.supply, q=start.q), start.q)
    post_info = craft.info(p.rig, x.q)
    final = Snapshot.last(z)
    report = dict(
        valid=True,
        request=req.export(),
        state=start.export(req, 0),
        goal=dict(
            attitude_wxyz=req.target.as_quat(scalar_first=True).tolist(),
            velocity_m_s=req.cruise.tolist(),
        ),
        before=input_info,
        after_capture=post_info,
        initial_momentum=actual,
        captured_momentum=reduced,
        after_capture_state=x.export(req, check.T),
        capture_intervals_s=[] if check.intervals is None else check.intervals.tolist(),
        capture_work_kJ=check.stats["work_kJ"],
        capture_step_s=0 if check.z is None else check.stats["step_s"],
        strategy=req.strategy,
        mode=req.mode,
        search=req.search,
        weights=req.weights,
        bounds=req.bounds,
        supply=req.supply,
        chosen=chosen,
        refined=refined,
        trials=tested,
        control=dict(
            period_s=PERIOD,
            joint_names=post_info["joint_names"],
            port_names=p.rig.names,
            enabled=p.rig.usable.tolist(),
            initial_torque_Nm=series["tau"][0].tolist(),
            initial_thrust_N=series["u"][0].tolist(),
            limits_N=p.rig.caps.tolist(),
        ),
        next_state=final.export(req, T),
        plan_ms=planning_s * 1e3,
        wall_ms=(perf_counter() - begin) * 1e3,
    )
    return Solution(report, series, craft.plant.xml)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("request", type=Path, help="JSON containing state, goal and optional controls")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    try:
        job = json.loads(args.request.read_text())
        result = solve(job)
    except (ValueError, ArithmeticError) as ex:
        parser.error(str(ex))
    result.save(args.output)
    print(json.dumps(result.report["chosen"], indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
