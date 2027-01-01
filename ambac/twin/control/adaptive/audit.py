"""Simulation evidence. Data collected here is unavailable to the local policy."""

from copy import deepcopy

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from ...common import HOLD
from ...contact import enable
from ...design_data import DATA
from ...motor_power import budget, usage
from ..evidence import Findings, coast_readings, peak
from ..spline import SETTINGS
from .body import STEP

WINDOW = 0.24
CONTACT_ANGLE = 0.05
CONTACT_RATE = 0.05
MIN_FORCE = 5.0


class Trace:
    """Instrument the simulation (or one isolated model branch) on its own clock."""

    def __init__(self, body):
        self.rows = []
        self.body = body

    def read(self):
        body = self.body
        d = body.d
        momentum = body.momentum()
        length, force = 0.0, 0.0
        line = np.zeros(3)
        if body.fixture.contact:
            line = d.site("line_end").xpos - d.site("line_origin").xpos
            length = float(np.linalg.norm(line))
            sign = 1 if body.fixture.kind == "cable" else -1
            extension = sign * (length - body.fixture.length_m)
            force = sign * body.fixture.stiffness_N_m * max(0.0, extension)
            if body.fixture.damping_Ns_m:
                force = -float(d.qfrc_passive[-6:-3] @ (line / length))
        self.rows.append(
            dict(
                t=float(d.time),
                qpos=d.qpos.copy(),
                qvel=d.qvel.copy(),
                tau=d.actuator_force.copy(),
                request=d.ctrl.copy(),
                com=d.subtree_com[0].copy(),
                velocity=d.subtree_linvel[0].copy(),
                H=momentum[3:],
                u=0.0,
                line=line,
                distance_m=length,
                force_N=force,
            )
        )

    def advance(self, *, steps=None, camera=None):
        """One observation per integration step, no motor commands in this function."""
        b = self.body
        sensor_interval = round(STEP / b.m.opt.timestep) if camera else None
        for i in range(steps or 1):
            self.read()
            mj.mj_step(b.m, b.d, nstep=1 if steps else b.stride)
            if b.d.warning.number.any():
                raise ArithmeticError("Unexpected integration warning")
            if camera and (i + 1) % sensor_interval == 0:
                camera()

    def complete(self, *, fine):
        b = self.body
        b.d.ctrl.fill(0)
        if not b.fixture.contact:
            count = round(HOLD / b.m.opt.timestep)
            if count % b.stride:
                raise ValueError("Coast is off the command grid")
            if fine:
                self.advance(steps=count)
            else:
                for _ in range(count // b.stride):
                    self.advance()
        self.read()
        return {k: np.asarray([r[k] for r in self.rows]) for k in self.rows[0]}


def sampled_clearance(craft, angles):
    """Rebuild all registered box pairs, including neighbours that can collide.

    At a pose with no candidates within the 100 mm broad margin this returns
    that cutoff as a lower bound. No cached optimizer distances are used.
    """
    model = enable(deepcopy(craft)).plant.model
    model.pair_margin[:] = 0.1
    data = mj.MjData(model)
    gap = 0.1
    for q in angles:
        data.qpos[7:] = q
        mj.mj_fwdPosition(model, data)
        if data.ncon:
            gap = min(gap, float(data.contact.dist.min()))
    return gap


def evaluate(body, z, goal, cutoff, *, step, kind, force_goal=None):
    """Only the verifier receives the execution plant. Never relax a failed coast."""
    f = Findings()
    n = body.n
    times = z["t"]
    if not all(np.isfinite(v).all() for v in z.values()) or len(times) < 2:
        raise ArithmeticError("Incomplete dynamics evidence")
    duration = cutoff + (0 if body.fixture.contact else HOLD)
    f.require(
        "history",
        "time",
        abs(times[-1] - duration) < 1e-8 and np.allclose(np.diff(times), step, rtol=0, atol=1e-9),
    )
    f.require("history", "interaction", kind == body.fixture.kind)
    if force_goal is not None:
        f.require("target", "contact", body.fixture.contact)
    f.require("history", "applied_torque", np.array_equal(z["request"], z["tau"]))
    q = z["qpos"][:, 7 : 7 + n]
    dq = z["qvel"][:, 6 : 6 + n]
    speed = float(np.max(abs(dq / body.speed)))
    gap = float(np.min(np.minimum(q - body.low, body.high - q)))
    f.require("constraints", "joint_angle", gap > 0)
    f.require("constraints", "joint_rate", speed <= 1)
    rig = budget(DATA[body.craft.name]["generator_kW"])
    _, fraction = usage(rig, z["tau"][:-1], dq[:-1], dq[1:])
    f.require("constraints", "drive_power", fraction.max() <= 1)
    f.metrics.update(drive_power_frac=float(fraction.max()))
    f.require("constraints", "clearance", body.craft.audit(q, False)["passed"])
    if body.craft.name in SETTINGS:
        distance = sampled_clearance(body.craft, q)
        f.require("constraints", "registered_boxes", distance > 0)
        f.metrics.update(box_gap_capped_m=distance)
    work = np.sum(np.maximum(0, z["tau"][:-1] * np.diff(q, axis=0)))
    values = dict(
        P_error_Ns=peak(body.mass * (z["velocity"] - z["velocity"][0])),
        H_error_Nms=peak(z["H"] - z["H"][0]),
        jet_frac=0.0,
        torque_frac=float(np.max(abs(z["tau"] / body.effort))),
    )
    f.metrics.update(
        positive_work_J=float(work),
        joint_travel_rad=float(abs(np.diff(q, axis=0)).sum()),
        min_margin_rad=gap,
        speed_frac=speed,
        end_s=float(times[-1]),
        cutoff_s=float(cutoff),
    )
    if body.fixture.contact:
        f.check(
            values,
            omit=(
                "target_error_deg",
                "hold_rate_deg_s",
                "joint_drift_deg",
                "hold_speed_m_s",
                "hold_position_m",
            ),
        )
        recent = times >= cutoff - WINDOW - 1e-9
        f.require("history", "active_window", abs(times[recent][0] - cutoff + WINDOW) < 1e-8)
        actual = Rotation.from_quat(z["qpos"][recent, 3:7], scalar_first=True)
        error = float(np.rad2deg((goal.inv() * actual).magnitude().max()))
        rate = float(np.rad2deg(peak(z["qvel"][recent, 3:6])))
        sign = 1 if kind == "cable" else -1
        force = float(np.min(sign * z["force_N"]))
        normal = z["line"][0] / max(z["distance_m"][0], 1e-9)
        dv = float(-sign * (z["qvel"][-1, -6:-3] - z["qvel"][0, -6:-3]) @ normal)
        f.require("target", "attitude", error <= CONTACT_ANGLE)
        f.require("constraints", "rate", rate <= CONTACT_RATE)
        f.require("history", "engaged", force >= MIN_FORCE)
        if body.fixture.damping_Ns_m:
            f.require(
                "history", "loaded_side", min(sign * (z["distance_m"] - body.fixture.length_m)) > 0
            )
        if force_goal is not None:
            force_error = float(np.max(abs(sign * z["force_N"][recent] - force_goal)))
            f.require("target", "load", force_error <= 0.10 * force_goal)
            f.metrics["force_error_N"] = force_error
        f.require("target", "directed_impulse", dv > 0)
        f.metrics.update(
            active_error_deg=error,
            active_rate_deg_s=rate,
            min_load_N=force,
            signed_object_delta_v_m_s=dv,
            active_window_s=WINDOW,
        )
    else:
        cut = round((cutoff - times[0]) / step)
        reference = dict(attitude_wxyz=goal.as_quat(scalar_first=True), velocity_m_s=np.zeros(3))
        coast = coast_readings(z, reference, cut, len(times) - 1)
        f.require("history", "unpowered", coast["unpowered"])
        f.require(
            "history",
            "coast",
            abs(times[cut] - cutoff) < 1e-8 and abs(times[-1] - times[cut] - HOLD) < 1e-8,
        )
        f.check(values | coast)
        f.metrics.update(coast_samples=coast["coast_samples"])
    return f
