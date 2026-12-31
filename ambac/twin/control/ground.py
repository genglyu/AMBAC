"""One scoped torque write per ground integration step, including the final contact sample."""

import hashlib
from dataclasses import asdict, dataclass
from pathlib import Path

import mujoco as mj
import numpy as np

from ..build import write
from ..fleet import save_reference
from ..ms_stride import RATE
from .biped_sensors import FUSION_GAINS, HORIZON_NS, BalanceSensors
from .evidence import Findings
from .gate import ControlError, Journal, digest, series_digest
from .packet import frozen, torque_values, words
from .packet import torque_axes as axes
from .platform import NS, Session
from .sensing import Inputs


def assess_course(report, goal):
    """Apply the original course criteria to measured loads and progress.

    The final goal is motion, so no zero-rate or free-flight coast is required.
    """
    f = Findings()
    jump = report["hurdle"]
    f.require("target", "duration", abs(report["duration_s"] - goal["duration_s"]) < 1e-8)
    for segment in ("run", "sprint"):
        speed = report[segment]["avg_m_s"]
        f.require("target", segment, abs(speed - goal[segment + "_m_s"]) <= goal["tolerance_m_s"])
        f.metrics[segment + "_m_s"] = float(speed)
    f.require("target", "hurdle", jump["wall_gap_m"] > 0 and jump["flight_s"] > 1.7)
    f.require("constraints", "joint_margin", report["min_margin_deg"] > 0)
    f.require("constraints", "self_contact", report["self_contact"]["passed"])
    stances = report["stances"]
    f.require(
        "history",
        "support",
        len(stances) == 16
        and all(
            s["foot"] == "LR"[i % 2] and s["support_BWs"] > 0.35 and s["other_BWs"] < 0.1
            for i, s in enumerate(stances)
        ),
    )
    f.require("history", "impulse", report["impulse_error_m_s"] < 0.03)
    f.require("history", "torque", report["torque"]["ratio"] < 1)
    f.require("history", "speed", report["rate"]["ratio"] < 1)
    if goal["check_mesh"]:
        mesh = report.get("mesh")
        f.require("constraints", "mesh", not mesh["intersections"] if mesh else None)
    if goal["direction_feedback"]:
        equipment = report.get("equipment")
        f.require(
            "constraints",
            "direction",
            equipment["p95_deg"] < 1 and equipment["peak_deg"] < 2 if equipment else None,
        )
    f.require("history", "native", report["passed"])
    f.metrics.update(
        travel_m=float(report["travel_m"]),
        wall_gap_m=float(jump["wall_gap_m"]),
        impulse_error_m_s=float(report["impulse_error_m_s"]),
        stances=len(stances),
    )
    return f


def controller_digest(ref, gain):
    series = {k: ref[k] for k in ("t", "q", "dq", "tau", "forces", "com")}
    return series_digest(series | {"gain": gain})


class CourseExecution(Session):
    def __init__(
        self,
        body,
        model,
        ref,
        gain,
        *,
        servo,
        wall,
        supervision=None,
        direction_feedback=False,
        check_mesh=False,
        balance=None,
        stimulus=None,
        sensors=None,
        seed=0,
        blackout=None,
    ):
        dt = model.opt.timestep
        tick_ns = round(dt * NS)
        ticks = round(ref["t"][-1] / dt) + 1
        if tick_ns <= 0 or abs(dt * NS - tick_ns) > 1e-7 or abs((ticks - 1) * dt - ref["t"][-1]) > 1e-9:
            raise ValueError("Course requires whole servo intervals on the local clock")
        model_bytes = np.empty(mj.mj_sizeModel(model), np.uint8)
        mj.mj_saveModel(model, buffer=model_bytes)
        self.binary = model_bytes.tobytes()
        self.caps = model.actuator_ctrlrange[:, 1].copy()
        if (
            model.nu != len(RATE)
            or not np.array_equal(model.actuator_trnid[:, 0], np.arange(1, model.nu + 1))
            or not np.array_equal(-model.actuator_ctrlrange[:, 0], self.caps)
        ):
            raise ValueError("Unexpected course actuator map")
        names = [model.joint(i + 1).name for i in range(model.nu)]
        loaded = not isinstance(body, str)
        goal = dict(
            wall_m=list(wall),
            duration_s=float(ref["t"][-1]),
            run_m_s=10.0,
            sprint_m_s=16.0,
            tolerance_m_s=0.2 if loaded else 0.05,
            direction_feedback=direction_feedback,
            check_mesh=check_mesh,
        )
        request = dict(
            state=dict(
                vehicle=body if not loaded else body.name,
                payload=asdict(body) if loaded else None,
                qpos=ref["q"][0].tolist(),
                qvel=ref["dq"][0].tolist(),
            ),
            goal=goal,
            options=dict(
                servo=servo,
                controller_sha256=controller_digest(ref, gain),
            ),
        )
        spec = dict(
            mass_kg=float(model.body_mass.sum()),
            gravity_m_s2=model.opt.gravity.tolist(),
            joint_names=names,
            limits_rad=model.jnt_range[1:].tolist(),
            efforts_Nm=self.caps.tolist(),
            velocities_rad_s=RATE.tolist(),
        )
        self.balance = balance
        experiment = dict(contact_sample_at_end=True)
        self.sensors = None
        if sensors is not None:
            if balance is None:
                raise ValueError("Biped sensing requires a balance controller")
            self.sensors = BalanceSensors(model, sensors, ticks, seed, blackout, request["state"])
            request["options"]["sensors"] = dict(
                calibration=asdict(sensors),
                tick_ns=tick_ns,
                horizon_ns=HORIZON_NS,
                gains=FUSION_GAINS.copy(),
            )
            experiment.update(seed=seed, optical_blackout_ns=self.sensors.ports.blackout)
        elif blackout is not None or seed:
            raise ValueError("Seed or optical blackout requires biped sensors")
        if balance is not None:
            goal.update(
                sequence=str(balance.recipe),
                steps=len(balance.recipe.roles),
                walls_m=goal.pop("wall_m"),
                max_tilt_error_deg=12.0,
                max_rate_error_deg_s=65.0,
            )
            request["options"].update(
                feedback=balance.mode,
                placement_gain=balance.lead,
                decay_s=balance.decay,
                touch_confirmation_s=balance.confirm_s,
            )
            if balance.foot is not None:
                request["options"].update(
                    placement_gain=None, landing_profile=asdict(balance.foot.profile)
                )
            if balance.follow is not None:
                request["options"]["follow_profile"] = asdict(balance.follow.profile)
            experiment.update(stimulus=stimulus)
            spec["pressure_interval_ns"] = tick_ns
        binary = hashlib.sha256(self.binary).hexdigest()
        binding = dict(
            profile="ambac.ground.v2",
            skill="stride",
            revision="1",
            mode="joint.torque",
            criterion="ambac.course.v1",
            epoch=1,
            context=digest([binary, spec, request])[:32],
        )
        if balance is not None:
            binding.update(
                profile="ambac.inertial.v2" if self.sensors else "ambac.biped.v2",
                skill="locomotion",
                criterion="ambac.sequence.v1",
            )
        super().__init__(
            task="locomotion" if balance else "course",
            identity=binding,
            request=request,
            tick_ns=tick_ns,
            ticks=ticks,
            profile=axes(names, self.caps),
            inputs=Inputs.ground(names, pressure=balance is not None, inertial=self.sensors is not None),
            model_sha256=binary,
            capability=spec,
            supervision=supervision,
            experiment=experiment,
            sensor="imu.biped.v1"
            if self.sensors
            else "ideal.biped.v2"
            if balance
            else "ideal.ground.v2",
            verifier="ideal.sequence.v1" if balance else "ideal.course.v1",
        )
        if self.sensors:
            self.journal.manifest["seed"] = seed
        self.end_state = None

    def configuration(self):
        data = super().configuration()
        if self.balance:
            # At least the pressure covers the preceding interval. The
            # oldest required measurement governs expiry, even after fusion.
            data["ttl_ns"] = str(HORIZON_NS if self.sensors else 3 * self.tick_ns)
        return data

    def observe(self, m, d, previous_load=None):
        self.boundary(d.time)
        if not self.available():
            raise ControlError("Course needs a fresh state")
        first = None
        sensed = ()
        details = {}
        extra = ()
        if self.balance:
            try:
                if self.sensors:
                    d, previous_load, first, sensed, details = self.sensors.sample(
                        self.sample, self.gate.now, d.sensordata, previous_load
                    )
                elif previous_load is not None:
                    first = self.gate.now - self.tick_ns
                self.balance.observe(
                    self.sample, float(d.time), previous_load, d.subtree_linvel[1], d.subtree_com[1, 2]
                )
            except ControlError:
                self.requests += 1
                self.gate.send(
                    "ask",
                    reason="support_review",
                    request=self.requests,
                    until_ns=str(min(self.deadline, self.gate.now + 3 * self.tick_ns)),
                )
                self.gate.send("revoke")
                raise
            valid = previous_load is not None
            extra = (previous_load if valid else np.zeros(2), [valid])
            details.update(
                previous_load_N=previous_load.tolist() if valid else None,
                interval_start_ns=str(self.gate.now - self.tick_ns) if valid else None,
                phase=self.balance.phase.phase,
                stance=self.balance.phase.index,
            )
        if not np.isfinite(d.qpos).all() or not np.isfinite(d.qvel).all():
            raise ControlError("Invalid ground state")
        clear = bool(
            np.all(d.qpos[7:] > m.jnt_range[1:, 0])
            and np.all(d.qpos[7:] < m.jnt_range[1:, 1])
            and np.all(abs(d.qvel[6:]) < RATE)
        )
        if not self.sensors:
            extra = ([d.ncon], *extra)
            details["contacts"] = d.ncon
        self.record_sample(
            self.inputs.read(
                d.qpos[3:7],
                d.qvel[3:6],
                d.subtree_com[1],
                d.subtree_linvel[1],
                d.qpos[7:],
                d.qvel[6:],
                d.qpos[:3],
                d.qvel[:3],
                *extra,
                *sensed,
            ),
            dict(
                qpos=d.qpos.tolist(),
                qvel=d.qvel.tolist(),
                com_m=d.subtree_com[1].tolist(),
                velocity_m_s=d.subtree_linvel[1].tolist(),
                **details,
            ),
            clear=clear,
            since_ns=first,
        )
        return d

    def dispatch(self, requested):
        torque = frozen(requested, self.caps.shape)
        if (abs(torque) >= self.caps).any():
            raise ControlError("Course torque exceeds native limit")
        data = dict(tau_Nm=torque.tolist())
        if self.balance:
            y, vy = self.balance.offsets[-1]
            data.update(phase=self.balance.phase.phase, lateral_m=float(y), lateral_m_s=float(vy))
            if self.balance.foot is not None:
                active, z, speed, effort = self.balance.foot.log[self.balance.phase.last]
                if active:
                    data.update(
                        sole_height_m=float(z), sole_speed_m_s=float(speed), swing_BW=float(effort)
                    )
            if self.balance.follow is not None:
                active, z, speed, effort = self.balance.follow.log[self.balance.phase.last]
                if active:
                    data.update(
                        sole_height_m=float(z), sole_speed_m_s=float(speed), follow_BW=float(effort)
                    )
        key = words(data)
        self.commit(key + torque_values(torque), data)
        return torque

    def complete(self, d):
        # The original dataset samples contact at both endpoints. The step
        # producing its last force sample also needs a grant and a receipt.
        self.boundary(d.time)
        if self.writes != self.ticks:
            raise ControlError("Incomplete ground course")
        if not np.isfinite(d.qpos).all() or not np.isfinite(d.qvel).all():
            raise ControlError("Missing ground handoff state")
        self.finish()
        d.ctrl.fill(0)
        self.end_state = dict(time_ns=str(self.gate.now), qpos=d.qpos.tolist(), qvel=d.qvel.tolist())

    def verify(self, z, report, *, findings=None):
        if self.end_state is None or self.gate.state["cause"] != "finished":
            raise ControlError("No ground handoff state")
        f = findings if findings is not None else assess_course(report, self.request["goal"])
        f.require(
            "history",
            "complete_grid",
            len(z["t"]) == self.ticks
            and np.allclose(np.diff(z["t"]), self.tick_ns / NS, rtol=0, atol=1e-10),
        )
        f.require("history", "applied_torque", np.array_equal(z["request"], z["tau"]))
        low, high = np.asarray(self.journal.manifest["capability"]["limits_rad"]).T
        terminal = np.array(self.end_state["qpos"][7:])
        f.require(
            "constraints",
            "handoff",
            np.all(terminal > low)
            and np.all(terminal < high)
            and np.all(np.abs(self.end_state["qvel"][6:]) < RATE),
        )
        f.metrics["handoff"] = self.end_state
        self.submit(f, ready=True)
        return self.summarize(series_sha256=series_digest(z))


@dataclass
class CourseResult:
    report: dict
    series: dict
    execution: Journal
    model: bytes
    sensors: dict | None = None

    def save(self, folder):
        path = Path(folder)
        path.mkdir(parents=True, exist_ok=True)
        save_reference(path, self.execution.manifest["request"], self.model)
        write(path / "course.json", self.report)
        write(path / "request.json", self.execution.manifest["request"])
        np.savez(path / "course.npz", **self.series)
        artifacts = ["course.json", "request.json", "course.npz", "model.json"]
        if self.sensors is not None:
            np.savez(path / "sensors.npz", **self.sensors)
            artifacts.append("sensors.npz")
        self.execution.save(path, artifacts=artifacts)


def course(name, *, step_us=250, ablate=False, supervision=None):
    """Run a saved numerical plan without touching study reports or render inputs."""
    from ..ms_course import KEYS, TUNING, prepare, run_course

    if step_us not in (125, 250, 500):
        raise ValueError("Use a course grid of 125, 250 or 500 microseconds")
    dt = step_us / 1e6
    if name in KEYS:
        if ablate:
            raise ValueError("Ablation requires a loaded course")
        ref, gain = prepare(name)
        return run_course(name, ref, gain, dt, servo=TUNING[name][1], supervision=supervision)
    from ..ms_carrier import CASES
    from ..ms_carry import GAINS, prepare_case

    if name not in CASES:
        raise ValueError(f"Unknown ground case {name}")
    body = CASES[name]
    ref, gain = prepare_case(body, direction_feedback=not ablate)
    return run_course(
        body,
        ref,
        gain,
        dt,
        servo=GAINS[body.key][1],
        supervision=supervision,
        direction_feedback=not ablate,
        check_mesh=step_us == 250,
    )
