"""Weftlark execution of a bounded sensor-only re-identification experiment."""

import json
from dataclasses import dataclass, replace
from pathlib import Path
from time import perf_counter

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from ...build import write
from ...condition import checked, number
from ...fleet import save_reference
from ..gate import ControlError, Journal, digest, encode, series_digest
from ..model import rotation, vector
from ..packet import frozen, torque_axes, torque_values, words
from ..records import fingerprint, preflight, sources
from ..sensing import Inputs
from ..session import NS, Session
from ..spline import SETTINGS
from .adviser import Adviser, nominate
from .audit import MIN_FORCE, Trace, evaluate
from .body import PERIOD, STEP, Sample, calibrated, scene_body
from .excitation import NPROBE, check_profile, excite_contact, probes, review_required
from .experience import prior, read, recommend, signature
from .identify import Estimate, InsufficientEvidence, fit_survey, precision_check
from .load_track import DAMPED_UPDATES, MAX_REVISION, UPDATES, MomentumObserver
from .neighbour import SinglePassBook
from .parallel import ForecastPool
from .path import MAX_TICKS, PathBook
from .path import feedback as controller_for
from .policy import repertoire
from .rehearse import rehearse
from .sensors import Instruments, Probe, Tracker, estimate_state, locked


def parse(job):
    checked(job, ("state", "goal"), "adaptive request")
    state = checked(job.get("state"), ("vehicle", "attitude_wxyz", "attitude_zyx_deg"), "state")
    goal = checked(
        job.get("goal"), ("relative_rotvec_deg", "attitude_wxyz", "attitude_zyx_deg", "force_N"), "goal"
    )
    vehicle = state.get("vehicle")
    if not isinstance(vehicle, str) or vehicle not in SETTINGS:
        raise ValueError("Unsupported calibrated vehicle")
    initial = rotation(state, Rotation.identity())
    if "relative_rotvec_deg" in goal:
        if set(goal) - {"relative_rotvec_deg", "force_N"}:
            raise ValueError("Use either a relative or an absolute goal")
        target = initial * Rotation.from_rotvec(
            vector(goal["relative_rotvec_deg"], 3, "turn"), degrees=True
        )
    else:
        target = rotation(goal, initial)
    force = number(goal["force_N"], "force_N", MIN_FORCE, 100000) if "force_N" in goal else None
    return vehicle, initial, target, force


def public_profile(body):
    return dict(
        vehicle=body.craft.name,
        nominal_xml_sha256=fingerprint(body.xml.encode()),
        joint_names=body.names,
        effort_Nm=body.effort.tolist(),
        rate_rad_s=body.speed.tolist(),
        limits_rad=np.column_stack((body.low, body.high)).tolist(),
        calibration="markers.v1",
        command_s=PERIOD,
        camera_s=STEP,
        at_rest=True,
        mass_review_s=list(UPDATES),
        damped_mass_review_s=list(DAMPED_UPDATES),
        max_load_revision=MAX_REVISION,
        policy_sha256=digest(
            sources(
                "adaptive/body.py",
                "adaptive/sensors.py",
                "adaptive/execution.py",
                "adaptive/load_track.py",
                "adaptive/policy.py",
                "adaptive/identify.py",
                "adaptive/excitation.py",
                "adaptive/compliance.py",
                "adaptive/rehearse.py",
                "adaptive/parallel.py",
                "adaptive/adviser.py",
                "adaptive/features.py",
                "adaptive/experience.py",
            )
        ),
    )


class AdaptiveSession(Session):
    def __init__(self, request, nominal, profile, environment, *, supervision, memory, reference, pool):
        binding = dict(
            profile="ambac.optical.v1",
            skill="adapt",
            revision="1",
            mode="joint.torque",
            criterion="ambac.adaptation.v1",
            epoch=1,
            context=digest([profile, request])[:32],
        )
        longest = max(c.ticks for contact in (False, True) for c in repertoire(contact))
        paths = (environment["scenario"]["adviser"] or {}).get("mode") == "paths"
        super().__init__(
            task="adapt",
            identity=binding,
            request=request,
            tick_ns=round(PERIOD * NS),
            ticks=MAX_TICKS if paths else NPROBE + 1 + longest,
            profile=torque_axes(nominal.names, nominal.effort),
            inputs=Inputs.optical(nominal.names),
            model_sha256=fingerprint(environment["plant"]),
            capability=profile,
            supervision=supervision,
            experiment=environment["scenario"],
            sensor="accelerometer.optical.v1",
            verifier="simulation.adaptation.v1",
        )
        self.nominal = nominal
        self.pool = pool
        self.environment = environment
        self.journal.manifest["seed"] = environment["scenario"]["seed"]
        self.behavior = dict(
            skill=dict(
                sources=sources(
                    "adaptive/policy.py",
                    "adaptive/identify.py",
                    "adaptive/excitation.py",
                    "adaptive/compliance.py",
                    "adaptive/load_track.py",
                    "adaptive/sensors.py",
                    "adaptive/execution.py",
                ),
                nominal_allocation=reference,
                fixed_probes=environment["scenario"]["fixed_probes"],
                probe_profile=environment["scenario"]["probe_profile"],
            ),
            monitor=sources("adaptive/execution.py", "session.py", "sensing.py", "packet.py"),
            verifier=sources("adaptive/audit.py", "evidence.py", "../clearance.py"),
            planner=dict(
                source=sources(
                    "adaptive/rehearse.py",
                    "adaptive/experience.py",
                    "adaptive/parallel.py",
                    "adaptive/adviser.py",
                    "adaptive/features.py",
                ),
                adviser=environment["scenario"]["adviser"],
            ),
            arbiter=sources("records.py", "gate.py"),
            model=nominal.xml.encode(),
            memory=memory,
        )

        if environment["scenario"].get("common"):
            self.behavior["planner"]["source"].update(sources("adaptive/common.py"))
            self.behavior["planner"]["common"] = environment["scenario"]["common"]
        if nominal.craft.name in SETTINGS:
            self.behavior["verifier"].update(sources("../contact.py", "spline.py"))
        if paths:
            self.behavior["skill"]["sources"].update(
                sources(
                    "adaptive/path.py",
                    "adaptive/preview.py",
                    "adaptive/deform.py",
                    "spline_clock.py",
                    "../pace.py",
                    "../contact.py",
                    "../authority.py",
                    "../../spatial.py",
                    "../../steering.py",
                )
            )

    def delegate(self):
        self.environment["runtime"]["receiver_sha256"] = self.journal.manifest["receiver_sha256"]
        self.lock = preflight(self, self.behavior, self.environment)
        super().delegate()

    def observe(self, picture, imu, *, clear=True, since_ns=None):
        self.boundary(picture.t)
        if not self.available():
            raise ControlError("A fresh optical measurement is required")
        seen = np.array(picture.visible)
        zero = np.zeros(3)
        ok = (
            clear
            and (picture.angles[seen] > self.nominal.low[seen]).all()
            and (picture.angles[seen] < self.nominal.high[seen]).all()
        )
        values = self.inputs.read(
            picture.attitude,
            picture.base,
            imu,
            picture.angles,
            seen,
            [picture.tip is not None, picture.target is not None],
            zero if picture.tip is None else picture.tip,
            zero if picture.target is None else picture.target,
        )
        self.record_sample(
            values,
            picture.export() | dict(acceleration_m_s2=imu.tolist()),
            clear=bool(ok),
            since_ns=since_ns,
        )

    def dispatch(self, requested, phase, *, review=None):
        torque = frozen(requested, self.nominal.effort.shape)
        if (abs(torque) > self.nominal.effort).any():
            raise ControlError("Torque exceeds calibrated envelope")
        data = dict(phase=phase, tau_Nm=torque.tolist())
        if review is not None:
            data["load_review"] = review
        self.commit(words(data) + torque_values(torque), data)
        return torque

    def ask(self, pulses, frames):
        return self.query(
            "model_review",
            dict(pulses=[p.export() for p in pulses], frames=[p.export() for p in frames]),
        )

    def query(self, reason, evidence):
        self.requests += 1
        until = min(self.deadline, self.gate.now + 3 * self.tick_ns)
        self.gate.send(
            "ask",
            reason=reason,
            request=self.requests,
            until_ns=str(until),
            data=evidence,
        )
        return dict(
            pin=self.lock["pin"],
            run=self.gate.scope["run"],
            task=self.task,
            generation=1,
            request=self.requests,
            goal=self.goal,
            issued_ns=str(self.gate.now),
            until_ns=str(until),
        )

    def advise(self, choice, plan):
        if installed := self.environment["scenario"].get("common"):
            from .common import check

            check(plan, installed)
            if plan["selected"] != choice.name:
                raise ControlError("Unexpected common strategy")
        query = plan["packets"][-1]["query"]
        if (
            self.gate.now >= int(query["until_ns"])
            or query["request"] != self.requests
            or self.gate.state["phase"] != "waiting"
            or query["pin"] != self.lock["pin"]
            or query["run"] != self.gate.scope["run"]
            or query["goal"] != self.goal
        ):
            raise ControlError("Obsolete model review")
        self.gate.send(
            "advise",
            request=self.requests,
            goal=self.goal,
            hint=choice.name,
            context=self.identity["context"],
            data=dict(forecast=digest(plan["packets"][-1])),
        )

    def abandon_transfer(self):
        self.requests += 1
        self.gate.send(
            "ask",
            reason="load_review",
            request=self.requests,
            until_ns=str(min(self.deadline, self.gate.now + 3 * self.tick_ns)),
        )
        self.gate.send("revoke")


@dataclass
class Adaptation:
    report: dict
    series: dict
    execution: Journal
    xml: str
    observations: dict
    feedback: list
    plan: dict
    model_xml: str

    def save(self, folder):
        path = Path(folder)
        path.mkdir(parents=True, exist_ok=True)
        save_reference(path, self.execution.manifest["request"], self.xml, estimate=self.model_xml)
        write(path / "adaptation.json", self.report)
        write(path / "request.json", self.execution.manifest["request"])
        write(path / "observations.json", self.observations)
        write(path / "feedback.json", self.feedback)
        write(path / "forecast.json", self.plan)
        np.savez_compressed(path / "trace.npz", **self.series)
        self.execution.save(
            path,
            artifacts=[
                "adaptation.json",
                "request.json",
                "observations.json",
                "feedback.json",
                "forecast.json",
                "model.json",
                "trace.npz",
            ],
        )


def survey(run, trace, sensors, frames, entries, *, fixed_probes, probe_profile):
    pulses = []
    old = np.zeros(run.nominal.n)
    table = probes(run.nominal)
    dense = False
    extra = None
    prepared = None
    checking_ms = 0.0
    while True:
        i = len(pulses)
        if i == 2 and not fixed_probes:
            extra = excite_contact(
                run.nominal, frames, pulses[0].before, sensors.noise, profile=probe_profile
            )
            if extra is not None:
                table[2:] += extra.torque
        # Start after the last optical frame, before acquiring the corresponding IMU.
        received = perf_counter()
        before = sensors.acceleration()
        picture = frames[-1]
        if i == 0:
            dense = picture.target is not None and np.linalg.norm(before) > max(
                1e-5, 8 * sensors.noise.get("accel_m_s2", 0.0)
            )
        run.observe(picture, before)
        if i == NPROBE and extra and review_required(extra.record):
            begin = perf_counter()
            try:
                prepared, decision = precision_check(
                    run.nominal.craft.name,
                    pulses,
                    frames,
                    prior(entries, pulses),
                    sensors.noise,
                    check_speed=extra.record.get("check_speed", False),
                )
            except InsufficientEvidence:
                run.ask(pulses, frames)
                run.gate.send("revoke")
                raise
            checking_ms = 1000 * (perf_counter() - begin)
            extra.record["precision"] = decision
            if decision["extra_ticks"]:
                table = np.vstack((table, np.zeros_like(table[: decision["extra_ticks"]])))
        if i == len(table):
            break
        tau = run.dispatch(table[i], "probe" if i < NPROBE else "observe_load")
        trace.body.d.ctrl[:] = tau[sensors.address]
        # With no motor edge there is only one accelerometer measurement.
        after = sensors.acceleration() if i <= NPROBE else before
        samples = []

        def capture(batch=samples, dense=dense):
            frame = sensors.picture()
            frames.append(frame)
            if dense and (len(frames) - 1) % round(PERIOD / STEP):
                batch.append((frame.t, sensors.acceleration(interior=True)))

        trace.advance(steps=trace.body.stride, camera=capture)
        pulses.append(Probe(picture, before, after, locked(tau - old), tuple(samples)))
        old = tau
    return pulses, extra.record if extra else None, prepared, checking_ms, received


def decide(
    scope,
    vehicle,
    history,
    entries,
    turn,
    target,
    noise,
    force,
    prepared,
    pool,
    adviser,
    *,
    common=False,
):
    pulses, frames = history
    proposal = prior(entries, pulses)
    travel = isinstance(adviser, PathBook) and adviser.travel and frames[0].target is None
    estimated = prepared or fit_survey(vehicle, pulses, frames, proposal, noise, travel=travel)
    if common:
        estimated.record["marker_angle_sigma_rad"] = noise.get("angle_rad", 0.0)
    state = estimate_state(
        frames,
        estimated.indices,
        contact=estimated.body.fixture.contact,
        smooth=bool(estimated.body.fixture.damping_Ns_m),
    )
    suggested = recommend(entries, estimated, turn, pulses) if adviser is None else None
    observations = dict(
        vehicle=vehicle,
        noise=noise,
        prior=None if proposal is None else dict(missing=proposal["missing"], part=proposal["part"]),
        pulses=[p.export() for p in pulses],
        frames=[p.export() for p in frames],
    )
    if travel:
        observations["travel"] = True
    snapshot = dict(
        observations=digest(observations),
        target_wxyz=target.as_quat(scalar_first=True).tolist(),
        calibration=vehicle,
        history_s=state.t,
        force_N=force,
    )
    begin = perf_counter()
    search = None
    if type(adviser) is SinglePassBook:
        # Numerical forecasts will be created within rehearse(), with a
        # lifetime limited to this snapshot and no external result input.
        primary, record = None, None
        search = (adviser, turn)
    else:
        primary, record = nominate(adviser, estimated, state, target, force, turn)
    proposal_ms = 1000 * (perf_counter() - begin) if adviser else 0.0
    if record:
        snapshot["adviser"] = record
    strategy, plan = rehearse(
        scope,
        snapshot,
        estimated,
        state,
        target,
        suggested,
        force,
        pool=pool,
        primary=primary,
        search=search,
        common=common,
    )
    plan.setdefault("proposal_ms", proposal_ms)
    return estimated, state, strategy, plan, observations


def valid_feedback(tracker, frame):
    body = tracker.body
    if tracker.max_innovation > 0.025 or np.any(abs(tracker.state.v[6 : 6 + body.n]) > body.speed):
        return False
    if body.fixture.contact:
        if frame.target is None or frame.tip is None:
            return False
        sign = 1 if body.fixture.kind == "cable" else -1
        gap = sign * (np.linalg.norm(frame.target - frame.tip) - body.fixture.length_m)
        force = gap * body.fixture.stiffness_N_m
        if body.fixture.damping_Ns_m:
            body.load(tracker.state)
            line = frame.target - frame.tip
            force = -sign * float(body.d.qfrc_passive[-6:-3] @ (line / np.linalg.norm(line)))
        if gap <= 0 or force < MIN_FORCE:
            return False
    return True


def nominal_state(nominal, x, indices):
    """Ablation only. Retain observed poses, assume rest for the unobserved axes."""
    q = nominal.craft.q.copy()
    q[indices] = x.q[7 : 7 + len(indices)]
    v = np.zeros(nominal.n)
    v[indices] = x.v[6 : 6 + len(indices)]
    return Sample(np.r_[x.q[:7], q], np.r_[x.v[:6], v], x.t)


def contact_parameters(body):
    return dict(
        interaction=body.fixture.kind,
        payload_kg=body.payload,
        stiffness_N_m=body.fixture.stiffness_N_m,
        damping_Ns_m=body.fixture.damping_Ns_m,
        neutral_length_m=body.fixture.length_m,
    )


def revise(transfer, review, frame, tracker, controller, anchor, *, reference):
    """Apply only a local correction, or request another isolated forecast."""
    if review is None:
        return None
    if "contact" not in review:
        transfer.tentative = None
        return None
    contact_update = review.get("contact", {}).get("updated", False)
    elastic = not transfer.robot.fixture.damping_Ns_m
    changed_law = elastic and tracker.body.fixture.damping_Ns_m > 0
    discovery = transfer.speed_evidence() if elastic and not changed_law and not reference else None
    if not (discovery or review["updated"] or contact_update):
        return None
    # A static optical refit cannot overwrite an already reviewed speed term.
    fixture = tracker.body.fixture if changed_law or not contact_update else transfer.fixture
    if discovery:
        fixture = replace(
            fixture,
            length_m=discovery["length_m"],
            stiffness_N_m=discovery["stiffness_N_m"],
            damping_Ns_m=discovery["damping_Ns_m"],
        )
    tracker.body = body = transfer.model(fixture)
    if not valid_feedback(tracker, frame):
        raise InsufficientEvidence("Revised load model loses contact")
    # This anchor changes only after a new forecast. Successive local
    # corrections cannot move the allowed envelope.
    supplemental = discovery
    if discovery:
        trigger = "velocity_response"
    elif abs(body.payload - anchor) > MAX_REVISION * anchor:
        if reference:
            raise InsufficientEvidence("Moving mass outside the reviewed envelope")
        trigger = "moving_mass"
        if not elastic and transfer.direct and not contact_update:
            supplemental = transfer.with_acceleration()
            if supplemental.get("reason") in ("force_mismatch", "incomplete_force"):
                raise InsufficientEvidence("Replanning force evidence unavailable or inconsistent")
            if supplemental["updated"]:
                fixture = replace(
                    body.fixture,
                    length_m=supplemental["length_m"],
                    stiffness_N_m=supplemental["stiffness_N_m"],
                    damping_Ns_m=supplemental["damping_Ns_m"],
                )
                tracker.body = transfer.model(fixture)
                if not valid_feedback(tracker, frame):
                    raise InsufficientEvidence("Revised force estimate loses contact")
    else:
        trigger = None if reference else controller.revise_load(body)
    if not trigger:
        return None
    # Only the inferred model is visible to the planning branches.
    return trigger, Estimate(
        tracker.body,
        tracker.indices,
        dict(
            **contact_parameters(tracker.body),
            part=tracker.body.damage[0] if tracker.body.damage else None,
            loss_fraction=tracker.body.damage[1] if tracker.body.damage else 0.0,
            review=review,
            acceleration_fit=supplemental,
        ),
    )


def renew(run, previous, feedback, state, revision, target, force):
    trigger, estimate = revision
    review = feedback[-1]["load_review"]
    observation = dict(
        trigger=trigger,
        review=review,
        feedback=digest(feedback),
        previous=digest(previous["packets"][-1]),
    )
    scope = run.query("load_review", observation)
    snapshot = dict(
        observations=digest(observation),
        target_wxyz=target.as_quat(scalar_first=True).tolist(),
        calibration=estimate.body.craft.name,
        history_s=state.t,
        force_N=force,
        **observation,
    )
    begin = perf_counter()
    try:
        choice, plan = rehearse(
            scope,
            snapshot,
            estimate,
            state,
            target,
            None,
            force,
            pool=run.pool,
            common=bool(run.environment["scenario"].get("common")),
        )
        if run.gate.now + (choice.ticks + 1) * run.tick_ns >= run.deadline:
            raise InsufficientEvidence("Revised transfer would exceed the original grant")
    except InsufficientEvidence:
        run.gate.send("revoke")
        raise
    run.advise(choice, plan)
    return choice, plan | dict(
        proposal_offset=run.writes,
        at_ns=run.gate.now,
        trigger=trigger,
        decision_ms=1000 * (perf_counter() - begin),
    )


def follow(run, trace, sensors, estimate, start, choice, target, reference, force, frames, plan):
    """Reobserve after the advice. Derive every torque locally from new evidence."""
    tracker = Tracker(
        estimate, start, tracking_window=choice.tracking_window if "self_model" in plan else None
    )
    active = estimate.body.fixture.contact
    transfer = MomentumObserver(estimate, sensors.noise) if active else None
    if transfer is not None:
        transfer.append(frames)
    controller = None
    last = np.zeros(estimate.body.n)
    feedback = []
    revisions = []
    anchor = estimate.body.payload
    i = 0
    while i <= choice.ticks:
        images = []
        trace.advance(
            steps=trace.body.stride, camera=lambda batch=images: batch.append(sensors.picture())
        )
        received = perf_counter()
        x = tracker.advance(images, last, settling=i - choice.slew_ticks if not active else 0)
        imu = sensors.acceleration()
        discrepancy = float(np.linalg.norm(imu - tracker.acceleration))
        feedback.append(
            dict(
                t_s=x.t,
                frames=[p.export() for p in images],
                accel_m_s2=imu.tolist(),
                accel_error_m_s2=discrepancy,
                estimated_qpos=x.q.tolist(),
                estimated_qvel=x.v.tolist(),
            )
        )
        if i == choice.ticks:
            break
        limit = max(0.003, 8 * sensors.noise.get("accel_m_s2", 0), 0.08 * np.linalg.norm(imu))
        run.observe(
            images[-1],
            imu,
            clear=discrepancy < limit and valid_feedback(tracker, images[-1]),
            since_ns=round(images[0].t * NS),
        )
        try:
            if transfer is not None:
                transfer.read_force(tracker, imu, sensors.noise)
            review = transfer.append(images) if transfer is not None else None
            if review is not None:
                feedback[-1]["load_review"] = review
            revision = revise(
                transfer, review, images[-1], tracker, controller, anchor, reference=reference
            )
        except InsufficientEvidence:
            run.abandon_transfer()
            raise
        if revision is not None:
            choice, revised = renew(
                run, revisions[-1] if revisions else plan, feedback, x, revision, target, force
            )
            revised["frame_to_advice_ms"] = 1000 * (perf_counter() - received)
            revisions.append(revised)
            anchor = tracker.body.payload
            # The last write has ended. The next integration interval is
            # passive, and the new policy needs a fresh post-advice sample.
            trace.body.d.ctrl.fill(0)
            last = np.zeros(estimate.body.n)
            controller = None
            i = 0
            continue
        state = nominal_state(run.nominal, x, estimate.indices) if reference else x
        if controller is None:
            controller = controller_for(
                run.nominal if reference else tracker.body,
                state,
                target,
                choice,
                force=None if reference else force,
            )
        started = perf_counter()
        command = controller.action(i, state)
        if getattr(controller, "last_review", None) is not None:
            feedback[-1]["preview_ms"] = 1000 * (perf_counter() - started)
            feedback[-1]["preview"] = controller.last_review
        if reference:
            u = command
        else:
            u = np.zeros(run.nominal.n)
            u[estimate.indices] = command
        tau = run.dispatch(u, choice.name, review=review)
        trace.body.d.ctrl[:] = tau[sensors.address]
        last = tau[estimate.indices]
        i += 1
    return tracker, feedback, revisions, choice


def adapt(
    job,
    scene,
    *,
    memory=None,
    step=STEP,
    seed=0,
    noise=None,
    occluded=(),
    reference=False,
    fixed_probes=False,
    probe_profile="standard",
    supervision=None,
    pool: ForecastPool | None = None,
    adviser: Adviser | PathBook | None = None,
    common=False,
):
    """Start one isolated simulation at rest. The scene is private to simulation and scoring.

    A reference trial keeps the same sensory estimate, strategy and supervision
    but allocates torque against the unmodified nominal body, for comparison.
    An optional active ForecastPool only handles batches of independent numerical predictions.
    """
    job = json.loads(encode(job))
    scene = json.loads(encode(scene))
    memory = json.loads(encode(memory))
    vehicle, initial, target, force = parse(job)
    check_profile(probe_profile, fixed_probes)
    if pool is not None:
        pool.check()
    if adviser is not None and (
        reference or fixed_probes or not isinstance(adviser, (Adviser, PathBook))
    ):
        raise ValueError("Use an Adviser with ordinary adaptive feedback")
    if (
        step not in (STEP, STEP / 2)
        or type(seed) is not int
        or seed < 0
        or type(reference) is not bool
        or type(fixed_probes) is not bool
    ):
        raise ValueError("Invalid integration step, random seed or comparison")
    noise = checked({} if noise is None else noise, ("position_m", "angle_rad", "accel_m_s2"), "noise")
    noise = {k: number(v, k, 0.0) for k, v in noise.items()}
    nominal = calibrated(vehicle)
    if not set(occluded) <= set(nominal.names) | {"tip", "object"}:
        raise ValueError("Unknown optical channel")
    profile = public_profile(nominal)
    calibration = digest(profile)
    entries = read(memory, calibration)
    plant = scene_body(vehicle, initial, scene, step=step)
    sensors = Instruments(plant, nominal, seed=seed, noise=noise, occluded=occluded)
    environment = dict(
        runtime=dict(engine=mj.__version__, numpy=np.__version__),
        adapter=sources("adaptive/sensors.py", "adaptive/body.py"),
        transport=sources("session.py", "gate.py"),
        plant=plant.xml.encode(),
        calibration=profile,
        scenario=dict(
            seed=seed,
            step_s=step,
            noise=noise,
            scene_sha256=digest(scene),
            occluded=list(occluded),
            request=job,
            reference=reference,
            fixed_probes=fixed_probes,
            probe_profile=probe_profile,
            forecast_workers=pool.count if pool else 1,
            adviser=adviser.record() if adviser else None,
        ),
    )
    if common:
        from .common import binding

        if adviser is not None or pool is not None or reference:
            raise ValueError("Common review requires the serial adaptive feedback catalogue")
        environment["scenario"]["common"] = binding()
    run = AdaptiveSession(
        job,
        nominal,
        profile,
        environment,
        supervision=supervision,
        memory=memory,
        reference=reference,
        pool=pool,
    )
    trace = Trace(plant)
    turn = (initial.inv() * target).as_rotvec(degrees=True)
    with run.run():
        frames = [sensors.picture()]
        pulses, excitation, prepared, checking_ms, received = survey(
            run, trace, sensors, frames, entries, fixed_probes=fixed_probes, probe_profile=probe_profile
        )
        scope = run.ask(pulses, frames)
        decision_begin = perf_counter()
        try:
            estimate, start, choice, plan, observations = decide(
                scope,
                vehicle,
                (pulses, frames),
                entries,
                turn,
                target,
                noise,
                force,
                prepared,
                run.pool,
                adviser,
                common=common,
            )
        except InsufficientEvidence:
            run.gate.send("revoke")
            raise
        run.advise(choice, plan)
        decision_ms = 1000 * (perf_counter() - decision_begin)
        frame_to_advice_ms = 1000 * (perf_counter() - received)
        plant.d.ctrl.fill(0)
        tracker, feedback, revisions, final_choice = follow(
            run, trace, sensors, estimate, start, choice, target, reference, force, frames, plan
        )
        cutoff = float(plant.d.time)
        run.boundary(cutoff)
        run.finish()
        z = trace.complete(fine=True)
        f = evaluate(
            plant, z, target, cutoff, step=step, kind=estimate.record["interaction"], force_goal=force
        )
        first = revisions[-1]["proposal_offset"] if revisions else len(pulses)
        f.require("history", "writes", run.writes == first + final_choice.ticks)
        f.require(
            "history",
            "passive_survey",
            not z["tau"][NPROBE * plant.stride : len(pulses) * plant.stride].any(),
        )
        review_ticks = [len(pulses)] + [entry["at_ns"] // run.tick_ns for entry in revisions]
        f.require(
            "history",
            "passive_review",
            all(
                not z["tau"][tick * plant.stride : (tick + 1) * plant.stride].any()
                for tick in review_ticks
            )
            and abs(cutoff - (run.writes + len(review_ticks)) * PERIOD) < 1e-8,
        )
        run.gate.now = round(plant.d.time * NS)
        run.submit(f, ready=True)
        summary = run.summarize(series_sha256=series_digest(z))
    # Compare the selected branch only, on the same post-review grid.
    evidence_step = STEP if common or plant.craft.name in SETTINGS else PERIOD
    stride = round(evidence_step / step)
    matched = {k: v[(review_ticks[-1] + 1) * plant.stride :: stride] for k, v in z.items()}
    measured = evaluate(
        plant,
        matched,
        target,
        cutoff,
        step=evidence_step,
        kind=estimate.record["interaction"],
        force_goal=force,
    ).metrics
    final_plan = revisions[-1] if revisions else plan
    forecast = next(
        r
        for r in final_plan["predictions"]
        if r["candidate"] == final_choice.name and r["condition"] == "identified"
    )
    diff = {k: float(measured[k] - forecast["metrics"][k]) for k in measured if k in forecast["metrics"]}
    report = dict(
        request=job,
        calibration=calibration,
        common=common,
        estimate=estimate.record,
        excitation=excitation,
        final_estimate=contact_parameters(tracker.body),
        load_reviews=[row["load_review"] for row in feedback if "load_review" in row],
        selected=choice.name,
        completed_with=final_choice.name,
        replans=[
            {
                k: p[k]
                for k in (
                    "at_ns",
                    "trigger",
                    "selected",
                    "proposal_offset",
                    "decision_ms",
                    "frame_to_advice_ms",
                )
            }
            for p in revisions
        ],
        precision_ms=checking_ms,
        frame_to_advice_ms=frame_to_advice_ms,
        decision_ms=decision_ms,
        total_decision_ms=checking_ms + decision_ms + sum(p["decision_ms"] for p in revisions),
        suggested=plan["suggested"],
        adviser=plan["snapshot"].get("adviser"),
        proposal_ms=plan["proposal_ms"],
        forecast_ms=sum(p["forecast_ms"] for p in (plan, *revisions)),
        forecasts=sum(len(p["predictions"]) for p in (plan, *revisions)),
        turn_deg=turn.tolist(),
        response=signature(pulses).tolist(),
        reference=reference,
        fixed_probes=fixed_probes,
        probe_profile=probe_profile,
        maximum_optical_innovation_rad=tracker.max_innovation,
        comparison=diff,
        weftlark=summary,
    )
    return Adaptation(
        report,
        z,
        run.journal,
        plant.xml,
        observations,
        feedback,
        plan | dict(replans=revisions),
        estimate.body.xml,
    )
