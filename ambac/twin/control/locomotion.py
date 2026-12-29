"""Weftlark locomotion using assembled running primitives and measured foot loads."""

from dataclasses import asdict, dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from ..common import G0
from ..condition import assemble, number
from ..ms_course import KEYS, TUNING, WALL, clearance, measure, paces, plan, steps
from ..ms_gravity import model
from ..ms_stride import EFFORT, RATE, evaluate, execute, regulator, vehicle
from .evidence import Findings
from .ground import CourseExecution, CourseResult, assess_course
from .placement import PROFILES, SwingFoot
from .primitives import COURSE, Balance, Recipe

# Fixed before the paired evaluation on the two calibrated chassis.
PLACEMENT = {"rx78": 0.19, "zaku": 0.65}


@dataclass(frozen=True)
class Push:
    """Apply a lateral force at the hull for a finite interval in simulation only."""

    time_s: float
    delta_v_m_s: float
    duration_s: float = 0.08

    def history(self, m, end):
        dt = m.opt.timestep
        time = number(self.time_s, "time_s", 0.0, end)
        duration = number(self.duration_s, "duration_s", dt, end - time)
        start, n = round(time / dt), round(duration / dt)
        if abs(start * dt - time) > 1e-9 or abs(n * dt - duration) > 1e-9:
            raise ValueError("Lateral disturbance must align with the integration grid")
        delta = number(self.delta_v_m_s, "delta_v_m_s")
        forces = np.zeros((round(end / dt) + 1, 3))
        forces[start : start + n, 1] = m.body_mass.sum() * delta / duration
        return forces


@dataclass(frozen=True)
class Prepared:
    body: object
    recipe: Recipe
    ref: dict
    gain: np.ndarray
    servo: float
    walls: tuple

    @property
    def loaded(self):
        return not isinstance(self.body, str)

    @property
    def key(self):
        return self.body.key if self.loaded else self.body


def prepare(name, sequence=str(COURSE)):
    recipe = Recipe.parse(sequence)
    if name in KEYS:
        run, fast = paces(name)
        x, f, walls = recipe.compose(run, fast, plan(name), WALL)
        ref = evaluate(run, x, f, np.arange(4 * (len(f) - 1) + 1) * 0.005)
        strength, servo = TUNING[name]
        gain = regulator(run, ref, strength=strength)
        return Prepared(name, recipe, ref, gain, servo, tuple(walls))
    from ..ms_carrier import CASES
    from ..ms_carry import GAINS, prepare_case

    if name not in CASES or recipe != COURSE:
        raise ValueError("Loaded trials require a calibrated name and the complete course")
    body = CASES[name]
    ref, gain = prepare_case(body)
    return Prepared(body, recipe, ref, gain, GAINS[body.key][1], (WALL,))


def segments(recipe, stances):
    """Map each speed request to its own stride window, excluding connectors."""
    pos = 0
    for block in recipe.blocks:
        if block.primitive in ("run", "sprint"):
            sprint = block.primitive == "sprint"
            start = round((stances[pos].center - (0.2 if sprint else 0.24)) / 0.02) * 0.02
            end = start + block.steps * (0.68 if sprint else 0.80)
            yield block.primitive, start, end
        pos += block.steps


def measure_sequence(program, m, z, stances, goal):
    """Independent measurement of all requested steps, contact gaps and links."""
    t = z["t"]
    dt = t[1]
    mass = m.body_mass.sum()
    speed = z["velocity"]
    com = z["com"]
    q = z["qpos"][:, 7:]
    loads = z["force"][:, :, 2] / (mass * G0)
    vertical = loads.sum(1)
    contacts = steps(t, loads, z["feet"], centres=np.array([s.center for s in stances]))
    flight = np.flatnonzero(np.diff(np.r_[0, vertical < 1.0e-6, 0])).reshape(-1, 2)
    f = Findings()
    f.require("target", "duration", abs(t[-1] - goal["duration_s"]) < 1e-8)
    motion = []
    for i, (role, start, end) in enumerate(segments(program.recipe, stances)):
        a, b = round(start / dt), round(end / dt)
        if a < 0 or b >= len(t) or b <= a:
            raise ArithmeticError("Missing segment endpoints")
        v = float((com[b, 0] - com[a, 0]) / (t[b] - t[a]))
        motion.append(dict(phase=role, start_s=float(t[a]), end_s=float(t[b]), avg_m_s=v))
        f.require("target", f"speed_{i}", abs(v - goal[role + "_m_s"]) <= goal["tolerance_m_s"])
    jumps = []
    for i, leg in enumerate(stances):
        if leg.role != "takeoff":
            continue
        wall = program.walls[len(jumps)]
        spans = [
            (a, b)
            for a, b in flight
            if b < len(t) and t[a] >= leg.center and t[b] <= stances[i + 1].center
        ]
        if not spans:
            f.require("target", f"jump_{i}", False)
            continue
        a, b = max(spans, key=lambda pair: pair[1] - pair[0])
        gap = clearance(m, z["qpos"], dt, wall=wall)
        crosses = com[a, 0] < wall[0] and com[b, 0] > wall[0] + wall[1]
        air = float(t[b] - t[a])
        f.require("target", f"jump_{i}", crosses and np.isfinite(gap) and gap > 0 and air > 1.7)
        jumps.append(
            dict(
                wall_m=list(wall),
                wall_gap_m=float(gap) if np.isfinite(gap) else None,
                lift_s=float(t[a]),
                land_s=float(t[b]),
                flight_s=air,
            )
        )
    ground = z["force"][:-1].sum((0, 1)) * dt / mass
    applied = z["external_N"][:-1].sum(0) * dt / mass if "external_N" in z else np.zeros(3)
    error = float(np.linalg.norm(speed[-1] - speed[0] - m.opt.gravity * t[-1] - ground - applied))
    margin = float(np.rad2deg(np.minimum(q - m.jnt_range[1:, 0], m.jnt_range[1:, 1] - q).min()))
    torque = float(np.max(abs(z["request"]) / EFFORT))
    rate = float(np.max(abs(z["qvel"][:, 6:]) / RATE))
    collision = assemble(model(program.key)[0]).audit(q, False)
    f.require(
        "history",
        "support",
        len(contacts) == goal["steps"]
        and all(
            s["foot"] == "LR"[i % 2] and s["support_BWs"] > 0.35 and s["other_BWs"] < 0.1
            for i, s in enumerate(contacts)
        ),
    )
    f.require("history", "torque", torque < 1.0)
    f.require("history", "speed", rate < 1.0)
    f.require("history", "impulse", error < 0.03)
    f.require("constraints", "clearance", collision["passed"])
    f.require("constraints", "joint_margin", margin > 0.0)
    travel = float(com[-1, 0] - com[0, 0])
    f.metrics.update(
        travel_m=travel, stances=len(contacts), motion=motion, jumps=jumps, impulse_error_m_s=error
    )
    return dict(
        duration_s=float(t[-1]),
        travel_m=travel,
        stances=contacts,
        segments=motion,
        hurdles=jumps,
        torque=dict(ratio=torque),
        rate=dict(ratio=rate),
        min_margin_deg=margin,
        impulse_error_m_s=error,
        self_contact=collision,
        positive_work_MJ=float(np.maximum(z["tau"][:-1] * np.diff(q, axis=0), 0).sum() * 1e-6),
    ), f


def assessment(program, m, z, control, goal):
    if program.recipe == COURSE:
        row = measure(program.key, m, z)
        if program.loaded:
            from ..ms_carry import mesh_check, metrics

            row["equipment"] = metrics(program.body, m, z)
            if goal["check_mesh"]:
                row["mesh"] = mesh_check(program.body, z["qpos"][:: round(0.005 / m.opt.timestep)])
        f = assess_course(row, goal)
    else:
        row, f = measure_sequence(program, m, z, control.phase.stances, goal)
    # Use the applied reference and measured motion, independently of the
    # controller's error or success flag.
    actual = Rotation.from_quat(z["qpos"][:, 3:7], scalar_first=True)
    reference = Rotation.from_quat(z["q_cmd"][:, 3:7], scalar_first=True)
    tilt = (actual.inv() * reference).magnitude()
    spin = np.linalg.norm(z["dq_cmd"][:, 3:6] - z["qvel"][:, 3:6], axis=1)
    angle, rate = float(np.rad2deg(tilt.max())), float(np.rad2deg(spin.max()))
    f.require("constraints", "attitude", angle <= goal["max_tilt_error_deg"])
    f.require("constraints", "balance_rate", rate <= goal["max_rate_error_deg_s"])
    f.require(
        "history",
        "error_trace",
        np.allclose(z["posture_error"], np.column_stack((tilt, spin)), rtol=0, atol=1e-8),
    )
    f.require(
        "history", "support_transitions", control.phase.complete and control.phase.index == goal["steps"]
    )
    lateral = z["qpos"][:, 1] - z["q_cmd"][:, 1]
    info = dict(
        mode=control.mode,
        angle_deg=angle,
        rate_deg_s=rate,
        max_shift_m=float(abs(z["balance_offset"][:, 0]).max()),
        peak_lateral_error_m=float(abs(lateral).max()),
        end_lateral_error_m=float(abs(lateral[-1])),
        applied_delta_v_m_s=0.0
        if "external_N" not in z
        else float(z["external_N"][:-1, 1].sum() * m.opt.timestep / m.body_mass.sum()),
    )
    if control.foot is not None:
        active, _, _, effort = z["swing_foot"].T
        info.update(
            swing_observations=int(active.sum()),
            swing_corrections=int(np.count_nonzero(effort)),
            peak_swing_BW=float(effort.max()),
        )
        f.require(
            "history", "swing_limit", np.all((effort >= 0) & (effort <= control.foot.profile.maximum_BW))
        )
    f.metrics.update(info)
    row["balance"] = info | dict(
        transitions=control.phase.transitions,
        stances=[asdict(s) for s in control.phase.stances],
        terminal_contact_BW_s=control.phase.handoff,
        drift=[asdict(d) for d in control.drifts],
    )
    return row, f


def perform(program, *, step_us=500, mode="sensed", push=None, supervision=None):
    if step_us not in (125, 250, 500):
        raise ValueError("Use a course grid of 125, 250 or 500 microseconds")
    dt = step_us / 1e6
    m = vehicle(program.body, dt)
    controller = Balance(
        program.recipe,
        program.ref,
        dt,
        m.body_mass.sum(),
        mode=mode,
        lead=PLACEMENT[program.key],
        decay=1.0,
    )
    if mode == "sensed" and program.loaded and program.body.name in PROFILES:
        controller.foot = SwingFoot(
            m,
            PROFILES[program.body.name],
            1 - controller.phase.stances[-1].foot,
            count=round(program.ref["t"][-1] / dt) + 1,
            dt=dt,
            weight=controller.weight,
        )
    external = push.history(m, program.ref["t"][-1]) if push else None
    run = CourseExecution(
        program.body,
        m,
        program.ref,
        program.gain,
        servo=program.servo,
        wall=program.walls,
        supervision=supervision,
        direction_feedback=program.loaded,
        check_mesh=program.loaded and step_us == 250,
        balance=controller,
        stimulus=asdict(push) if push else None,
    )
    with run.run():
        z = execute(
            m,
            program.ref,
            program.gain,
            dt,
            servo=program.servo,
            execution=run,
            balance=controller,
            external=external,
        )
        row, findings = assessment(program, m, z, controller, run.request["goal"])
        row["weftlark"] = run.verify(z, row, findings=findings)
        row["passed"] = row["weftlark"]["outcome"] == "success"
        return CourseResult(row, z, run.journal, run.binary)


def move(name, *, sequence=str(COURSE), step_us=500, mode="sensed", push=None, supervision=None):
    return perform(
        prepare(name, sequence), step_us=step_us, mode=mode, push=push, supervision=supervision
    )
