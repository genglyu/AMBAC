"""Weftlark adapter for the original H-12 and 16-axis waypoint simulators.

Only the public execution path uses this adapter. Candidate searches remain
ordinary forward simulations with no access to the selected plant.
"""

import hashlib
import json
from copy import copy
from dataclasses import asdict, dataclass
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from ...flight import FlightController
from ...simulate import initial_data
from ...spatial import pod_names, set_motor_limits
from ..fleet import save_reference
from .evidence import Findings
from .gate import ControlError, digest, encode, series_digest
from .packet import MICRO, WORD, frozen, words
from .sensing import Inputs
from .session import NS, Session


@dataclass(frozen=True)
class Interval:
    index: int
    motion: np.ndarray
    envelope: np.ndarray
    brake: np.ndarray
    slope: float
    brake_slope: float
    pod_cap: float

    @classmethod
    def read(cls, ctrl, index):
        grid = slice(index * 2, index * 2 + 3)
        return cls(
            index,
            frozen(ctrl.path[:, grid], (3, 3, len(ctrl.limits))),
            frozen(ctrl.envelope[grid], (3,)),
            frozen(ctrl.brake[grid], (3,)),
            float(ctrl.slope[index]),
            -1.0 / ctrl.period,
            0.0 if ctrl.jets.off else float(ctrl.jets.limit),
        )

    def export(self):
        return dict(
            q_rad=self.motion[0].tolist(),
            dq_rad_s=self.motion[1].tolist(),
            ddq_rad_s2=self.motion[2].tolist(),
            envelope=self.envelope.tolist(),
            brake=self.brake.tolist(),
            slope=self.slope,
            brake_slope=self.brake_slope,
            pod_cap_N=self.pod_cap,
        )


class AuthorizedController(FlightController):
    slot = None

    def sample_index(self, i):
        slot = self.slot
        if slot is None or not 0 <= i - 2 * slot.index <= 2:
            raise ControlError("Uncommitted inner-loop sample")
        return i - 2 * slot.index

    def reference_at(self, i):
        k = self.sample_index(i)
        return self.slot.motion[:, k]

    def apply_jets(self, m, d, i):
        k = self.sample_index(i)
        slot = self.slot
        # The last state is measured on a copy at the discontinuity, after cutoff.
        terminal = self.step == self.steps
        if slot.pod_cap != (0 if self.jets.off else self.jets.limit):
            raise ControlError("Pod settings changed after commit")
        self.jets.apply(
            m,
            d,
            (
                slot.envelope[k],
                0.0 if terminal else slot.slope,
                slot.brake[k],
                0.0 if terminal else slot.brake_slope,
            ),
        )
        return 0.0 if self.jets.off else self.jets.scalar_thrust


def axes(names, capacity, rate):
    v = int(np.ceil(np.deg2rad(rate) * MICRO * 1.000001))
    cap = int(np.ceil(capacity * 1000))
    if not 0 < 2 * v <= WORD or not 0 < cap <= WORD:
        raise ControlError("Unsupported articulated limits")
    result = [
        dict(name=f"program{i}", unit="word31", min=0, max=WORD, max_step=WORD, initial=0)
        for i in range(4)
    ]
    result.append(dict(name="pod_cap", unit="mN", min=0, max=cap, max_step=cap, initial=0))
    result.extend(
        dict(name=name, unit="urad_s", min=-v, max=v, max_step=2 * v, initial=0) for name in names
    )
    return result


def assess_turn(run, request):
    """Check the 21 actual hold readings with the historical SO(3) limits."""
    a = run.data
    hold = a["hold"]
    nq = a["qpos"].shape[1]
    expected = np.linspace(0, request["goal"]["dwell_s"], 21)
    if (
        hold.shape != (21, 2 * nq)
        or not np.isfinite(hold).all()
        or not np.allclose(hold[:, 0], expected, atol=1e-8, rtol=0)
    ):
        raise ControlError("Incomplete articulated hold")
    f = Findings()
    f.require(
        "history", "cutoff_continuity", np.array_equal(hold[0, 1:], np.r_[a["qpos"][-1], a["qvel"][-1]])
    )
    target = Rotation.from_quat(request["goal"]["attitude_wxyz"], scalar_first=True)
    actual = Rotation.from_quat(hold[:, 4:8], scalar_first=True)
    values = dict(
        hold_error_deg=float(np.rad2deg((target.inv() * actual).magnitude().max())),
        hold_omega_deg_s=float(np.rad2deg(np.linalg.norm(hold[:, nq + 4 : nq + 7], axis=1).max())),
        hold_joint_drift_deg=float(np.rad2deg(abs(hold[:, 8 : nq + 1] - hold[:1, 8 : nq + 1]).max())),
    )
    for key, value in values.items():
        f.require("target" if key == "hold_error_deg" else "constraints", key, value <= 0.001)
    f.metrics.update(**values, hold_samples=len(hold))
    if request["options"]["selected_mode"] == "ambac":
        f.require("history", "no_thrust", not a["jet_force"].any())
    f.require("history", "supply", run.stats["peak_jet_N"] <= request["options"]["pod_limit"] + 1e-6)
    f.require("history", "rates", run.stats["peak_rate_deg_s"] <= request["options"]["rate"] * 1.000001)
    f.require(
        "history", "momenta", max(run.stats["momentum_rel"], run.stats["linear_impulse_rel"]) <= 2e-6
    )
    f.require("history", "energy", run.stats["energy_rel"] <= 2e-5)
    return f


class ArticulatedSession(Session):
    controller = AuthorizedController

    def __init__(self, m, initial, plan, mission, ticks, dwell, previous, supervision):
        self.t0 = float(initial.time)
        self.dt = float(m.opt.timestep)
        period = round(self.dt * NS)
        if period < 1:
            raise ControlError("Integration step below clock resolution")
        self.rate = np.deg2rad(mission.options.rate)
        self.coast_samples = 0
        self.root = m.body("trunk").id
        names = [m.actuator(i).name for i in range(m.nu)]
        if names != [m.joint(i + 1).name for i in range(m.nu)]:
            raise ControlError("Ambiguous articulated actuator order")
        binary = np.empty(mj.mj_sizeModel(m), np.uint8)
        mj.mj_saveModel(m, buffer=binary)
        self.model = binary.tobytes()
        checksum = hashlib.sha256(self.model).hexdigest()
        selected = mission.selected.kind
        params = dict(**asdict(mission.options), selected_mode=selected, plan=asdict(plan))
        if hasattr(mission, "layout"):
            params.update(
                layout=asdict(mission.layout),
                lock_twist=mission.lock_twist,
                reserve=mission.reserve,
                gap=mission.gap,
                bias=mission.bias,
            )
        request = dict(
            state=dict(
                vehicle=f"articulated-{m.nu}",
                time_s=self.t0,
                qpos=initial.qpos.tolist(),
                qvel=initial.qvel.tolist(),
                previous_run=previous,
            ),
            goal=dict(attitude_wxyz=list(plan.goal), dwell_s=dwell, closed=bool(plan.closed)),
            options=params,
        )
        request = json.loads(json.dumps(request, allow_nan=False, default=lambda x: x.tolist()))
        spec = dict(
            joint_names=names,
            limits_rad=m.jnt_range[1:].tolist(),
            efforts_Nm=m.actuator_ctrlrange[:, 1].tolist(),
            pods=list(pod_names(m)),
            pod_cap_N=mission.options.pod_limit,
            step_s=self.dt,
        )
        binding = dict(
            profile="ambac.articulated.v1",
            skill=selected,
            revision="1",
            mode="joint.pod.slice",
            criterion="ambac.articulated.hold.v1",
            epoch=1,
            context=digest([checksum, spec, request])[:32],
        )
        super().__init__(
            task="turn",
            identity=binding,
            request=request,
            tick_ns=period,
            ticks=ticks,
            profile=axes(names, mission.options.pod_limit, mission.options.rate),
            inputs=Inputs(names, ("base", "xyz", "mm", 1000), ("base_velocity", "xyz", "um_s", MICRO)),
            model_sha256=checksum,
            capability=spec,
            supervision=supervision,
            experiment=dict(
                steps=ticks,
                clock_scale=period / (self.dt * NS),
                elapsed_difference_ns=ticks * (period - self.dt * NS),
            ),
            sensor="ideal.articulated.v1",
            verifier="ideal.articulated.hold.v1",
            clock="mujoco.steps.ns",
        )
        if plan.mount == "off":
            self.upper[4] = 0

    def step_boundary(self, d, i):
        if abs(d.time - self.t0 - i * self.dt) > 1e-7:
            raise ControlError("Articulated integration clock changed")
        self.boundary(i * self.tick_ns / NS)

    def dispatch(self, m, d, control, i):
        self.step_boundary(d, i)
        if not self.available():
            raise ControlError("Articulated turn needs a fresh state")
        mj.mj_fwdPosition(m, d)
        mj.mj_fwdVelocity(m, d)
        mj.mj_subtreeVel(m, d)
        q, v = d.qpos, d.qvel
        com, velocity = d.subtree_com[self.root], d.subtree_linvel[self.root]
        clear = bool(
            (q[7:] >= m.jnt_range[1:, 0] - 2e-7).all()
            and (q[7:] <= m.jnt_range[1:, 1] + 2e-7).all()
            and (abs(v[6:]) <= self.rate * 1.000001).all()
        )
        self.record_sample(
            self.inputs.read(q[3:7], v[3:6], com, velocity, q[7:], v[6:], q[:3], v[:3]),
            dict(
                time_s=d.time,
                qpos=q.tolist(),
                qvel=v.tolist(),
                com_m=com.tolist(),
                velocity_m_s=velocity.tolist(),
            ),
            clear=clear,
        )
        slot = Interval.read(control, i)
        data = slot.export()
        terminal = np.rint(slot.motion[1, -1] * MICRO).astype(np.int64).tolist()
        self.commit([*words(data), round(slot.pod_cap * 1000), *terminal], data)
        control.slot = slot

    def cutoff(self, d):
        self.step_boundary(d, self.ticks)
        if self.writes != self.ticks:
            raise ControlError("Unaccounted articulated control interval")
        self.finish()
        d.ctrl.fill(0)
        d.qfrc_applied.fill(0)
        d.xfrc_applied.fill(0)

    def check_unpowered(self, d):
        if d.ctrl.any() or d.qfrc_applied.any() or d.xfrc_applied.any():
            raise ControlError("Powered articulated hold")
        self.coast_samples += 1

    def verify(self, run):
        findings = assess_turn(run, self.request)
        findings.require("history", "unpowered", self.coast_samples == 21)
        self.gate.now += round(run.data["hold"][-1, 0] * NS)
        self.submit(findings, ready=self.coast_samples == 21)
        if findings.failed:
            raise ControlError(f"Articulated verification failed: {findings.failed}")
        run.stats["weftlark"] = self.summarize(series_sha256=series_digest(run.data))

    def save(self, folder, run, *, rich=False):
        folder = Path(folder)
        folder.mkdir(parents=True, exist_ok=True)
        save_reference(folder, self.request, self.model)
        (folder / "request.json").write_bytes(encode(self.request) + b"\n")
        if not rich:
            np.savez_compressed(folder / "trace.npz", **run.data)
        artifacts = ["request.json", "model.json", "trace.npz"]
        if rich:
            artifacts.append("flight.json")
        self.journal.save(folder, artifacts=artifacts)


def execute(mission, forecast, steps, dwell, *, plant=None, state=None, previous=None, supervision=None):
    """Delegate only the selected candidate. Never resume candidate search on a veto."""
    plan = forecast.plan
    m = copy(mission.conn.m) if plant is None else plant
    ticks = plan.cycles * steps
    m.opt.timestep = plan.duration / ticks
    set_motor_limits(m, mission.options.cap)
    initial = initial_data(m, plan) if state is None else state
    runtime = ArticulatedSession(m, initial, plan, mission, ticks, dwell, previous, supervision)
    with runtime.run():
        kwargs = {} if hasattr(mission, "layout") else dict(plant=m)
        run = mission.verify(
            mission.selected, plan.name, steps, dwell, state=state, execution=runtime, **kwargs
        )
        runtime.verify(run)
    return run, runtime
