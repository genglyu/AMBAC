"""Offline reconstruction from the original sensor channels and public job.

Recreate probes, fit, isolated predictions and feedback. No live session, receiver,
actual actuator mapping or post-execution assessment participates in this path.
"""

import json
from dataclasses import dataclass

import numpy as np

from ...condition import checked, number
from ..gate import digest, series_digest
from ..model import vector
from ..session import NS
from .adviser import nominate
from .body import PERIOD, STEP, calibrated
from .excitation import NPROBE, check_profile, excite_contact, probes, review_required
from .execution import contact_parameters, nominal_state, parse, public_profile, revise, valid_feedback
from .experience import prior, read, recommend
from .identify import SURVEY_TICKS, InsufficientEvidence, fit_survey, precision_check
from .load_track import MomentumObserver
from .path import Motion, PathBook
from .path import feedback as controller_for
from .policy import repertoire
from .rehearse import forecast
from .sensors import Picture, Probe, Tracker, estimate_state, locked

STRIDE = round(PERIOD / STEP)
OPTICAL = (
    "time_s",
    "base_m",
    "attitude_wxyz",
    "angle_rad",
    "visible",
    "tip_m",
    "object_m",
)


def measurements(observations, feedback):
    """Project both new and saved recordings onto a whitelist of raw channels."""

    def optical(rows):
        return [{k: p[k] for k in OPTICAL} for p in rows]

    return dict(
        vehicle=observations["vehicle"],
        noise=observations["noise"],
        frames=optical(observations["frames"]),
        pulses=[
            dict(
                accel_before_m_s2=p["accel_before_m_s2"],
                accel_after_m_s2=p["accel_after_m_s2"],
                samples=[dict(time_s=s["time_s"], accel_m_s2=s["accel_m_s2"]) for s in p["samples"]],
            )
            for p in observations["pulses"]
        ],
        feedback=[dict(frames=optical(row["frames"]), accel_m_s2=row["accel_m_s2"]) for row in feedback],
    )


def load_channels(folder):
    job, observations, feedback = [
        json.loads((folder / name).read_text())
        for name in ("request.json", "observations.json", "feedback.json")
    ]
    return job, measurements(observations, feedback)


def images(raw, n):
    for item in raw:
        checked(item, OPTICAL, "optical frame")
        frame = Picture.restore(item)
        if not frame.calibrated(n) or not np.isfinite(frame.t):
            raise InsufficientEvidence("Invalid optical evidence")
        yield frame


def recreate_probes(nominal, frames, pulses, noise, fixed, probe_profile="standard"):
    """No logged torque, estimated axis list or prior hypothesis is an input."""
    if len(pulses) not in SURVEY_TICKS or len(frames) != len(pulses) * STRIDE + 1:
        raise InsufficientEvidence("Incomplete probe history")
    table = np.zeros((len(pulses), nominal.n))
    table[:NPROBE] = probes(nominal)
    result = []
    change = None
    previous = np.zeros(nominal.n)
    for i, p in enumerate(pulses):
        checked(p, ("accel_before_m_s2", "accel_after_m_s2", "samples"), "accelerometer")
        if i == 2 and not fixed:
            change = excite_contact(
                nominal, frames[: i * STRIDE + 1], result[0].before, noise, profile=probe_profile
            )
            if change is not None:
                table[2:NPROBE] += change.torque
        middle = tuple(
            (number(s["time_s"], "probe time"), vector(s["accel_m_s2"], 3, "accelerometer"))
            for s in p["samples"]
        )
        result.append(
            Probe(
                frames[i * STRIDE],
                vector(p["accel_before_m_s2"], 3, "initial acceleration"),
                vector(p["accel_after_m_s2"], 3, "response"),
                locked(table[i] - previous),
                middle,
            )
        )
        previous = table[i]
    return result, table, change.record if change else None


def predict(estimate, state, target, force, suggestion, primary=None, *, common=False):
    """Repeat the numerical ranking without accepting any recorded advice."""
    choices = list(repertoire(estimate.body.fixture.contact))
    if common:
        from .common import evaluate_grid, rank

        strategies = {c.name: c for c in choices}
        method, rows = evaluate_grid(estimate, state, target, force, strategies)
        selected = rank(method, rows)["selected"]
        if selected is None:
            raise InsufficientEvidence("No reproducible common prediction")
        return strategies[selected], {r["candidate"] + "@" + r["condition"]: r for r in rows}
    first = next((c for c in choices if c.name == suggestion), None)
    short = [
        c
        for c in choices
        if not first or c == first or (c.slew_ticks == first.slew_ticks and c.allocation == "energy")
    ]
    if primary is not None:
        short = [primary]
    predictions = {}
    reserve = primary.slower(state) if isinstance(primary, Motion) else None
    batches = [short] + ([[reserve]] if reserve else []) + [[c for c in choices if c not in short]]
    for batch in batches:
        passed = []
        for c in batch:
            try:
                row = forecast(estimate.body, state, target, c, force)
            except (InsufficientEvidence, ArithmeticError, np.linalg.LinAlgError) as exc:
                row = dict(outcome="failure", reason=str(exc))
            predictions[c.name] = row
            if row["outcome"] == "success":
                passed.append(c)
        if passed:
            return min(passed, key=lambda c: predictions[c.name]["cost"]), predictions
    raise InsufficientEvidence("No reproducible prediction")


@dataclass(frozen=True)
class Reconstruction:
    arrays: dict
    selected: str
    predictions: dict
    estimate: dict
    reviews: list
    replans: list
    final_estimate: dict
    excitation: dict | None
    adviser: dict | None
    previews: list

    def phase(self, offset):
        if offset < NPROBE:
            return "probe"
        if self.excitation and offset < NPROBE + self.excitation.get("precision", {}).get(
            "extra_ticks", 0
        ):
            return "observe_load"
        for review in reversed(self.replans):
            if offset >= review["proposal_offset"]:
                return review["selected"]
        return self.selected

    def report(self):
        return dict(
            strategy=self.selected,
            excitation=self.excitation,
            adviser=self.adviser,
            previews=self.previews,
            completed_with=self.phase(len(self.arrays["at_ns"]) - 1),
            replans=[r | {"predictions": list(r["predictions"])} for r in self.replans],
            predictions=list(self.predictions),
            proposals=len(self.arrays["at_ns"]),
            estimate=self.estimate,
            final_estimate=self.final_estimate,
            load_reviews=self.reviews,
            series_sha256=series_digest(self.arrays),
        )


def derive(
    job,
    raw,
    *,
    memory=None,
    reference=False,
    fixed_probes=False,
    adviser=None,
    probe_profile="standard",
    common=False,
):
    """Recompute unquantized, nominal-slot proposals. Never authorize or apply one."""
    checked(raw, ("vehicle", "noise", "frames", "pulses", "feedback"), "sensor streams")
    vehicle, origin, target, force = parse(job)
    check_profile(probe_profile, fixed_probes)
    if common and (reference or adviser is not None):
        raise ValueError("Common review requires the adaptive feedback catalogue")
    if adviser is not None and (reference or fixed_probes):
        raise ValueError("Use an Adviser with ordinary adaptive feedback")
    if raw["vehicle"] != vehicle or type(reference) is not bool or type(fixed_probes) is not bool:
        raise ValueError("Incompatible calibration or experiment mode")
    noise = checked(raw["noise"], ("angle_rad", "position_m", "accel_m_s2"), "noise")
    noise = {k: number(v, k, 0) for k, v in noise.items()}
    nominal = calibrated(vehicle)
    entries = read(memory, digest(public_profile(nominal)))
    frames = list(images(raw["frames"], nominal.n))
    pulses, table, excitation = recreate_probes(
        nominal, frames, raw["pulses"], noise, fixed_probes, probe_profile
    )
    proposal = prior(entries, pulses[:NPROBE])
    expected = NPROBE
    estimate = None
    if review_required(excitation):
        estimate, decision = precision_check(
            vehicle,
            pulses[:NPROBE],
            frames[: NPROBE * STRIDE + 1],
            proposal,
            noise,
            check_speed=excitation.get("check_speed", False),
        )
        excitation["precision"] = decision
        expected += decision["extra_ticks"]
    if len(pulses) != expected:
        raise InsufficientEvidence("Observation count disagrees with the six-pulse decision")
    if estimate is None:
        travel = isinstance(adviser, PathBook) and adviser.travel and frames[0].target is None
        estimate = fit_survey(vehicle, pulses, frames, proposal, noise, travel=travel)
    ix = estimate.indices
    if common:
        estimate.record["marker_angle_sigma_rad"] = noise.get("angle_rad", 0.0)
    active = estimate.body.fixture.contact
    start = estimate_state(frames, ix, contact=active, smooth=bool(estimate.body.fixture.damping_Ns_m))
    turn = (origin.inv() * target).as_rotvec(degrees=True)
    primary, info = nominate(adviser, estimate, start, target, force, turn)
    suggestion = recommend(entries, estimate, turn, pulses) if adviser is None else None
    choice, predictions = predict(estimate, start, target, force, suggestion, primary, common=common)
    selected = choice.name
    anchor = estimate.body.payload
    revisions = []
    observer = MomentumObserver(estimate, noise) if active else None
    if observer is not None:
        observer.append(frames)
    tracker = Tracker(estimate, start, tracking_window=choice.tracking_window if common else None)
    servo = None
    previous = np.zeros(len(ix))
    proposals = list(table)
    times = [round(p.picture.t * NS) for p in pulses]
    poses, velocities, errors = [], [], []
    previews = []
    i = 0
    for offset, row in enumerate(raw["feedback"]):
        checked(row, ("frames", "accel_m_s2"), "feedback")
        batch = list(images(row["frames"], nominal.n))
        x = tracker.advance(batch, previous, settling=0 if active else i - choice.slew_ticks)
        imu = vector(row["accel_m_s2"], 3, "feedback acceleration")
        errors.append(float(np.linalg.norm(imu - tracker.acceleration)))
        poses.append(x.q)
        velocities.append(x.v)
        if i == choice.ticks:
            if offset != len(raw["feedback"]) - 1:
                raise InsufficientEvidence("Extra feedback intervals")
            break
        view = batch[-1]
        visible = np.array(view.visible)
        angles = view.angles[visible]
        limit = max(0.003, 8 * noise.get("accel_m_s2", 0), 0.08 * np.linalg.norm(imu))
        if (
            errors[-1] >= limit
            or not valid_feedback(tracker, view)
            or (angles <= nominal.low[visible]).any()
            or (angles >= nominal.high[visible]).any()
        ):
            raise InsufficientEvidence("Feedback contradicts the predicted motion")
        if observer is not None:
            observer.read_force(tracker, imu, noise)
            review = observer.append(batch)
            revision = revise(observer, review, view, tracker, servo, anchor, reference=reference)
            if revision is not None:
                trigger, replacement = revision
                choice, branches = predict(replacement, x, target, force, None, common=common)
                revisions.append(
                    dict(
                        at_ns=round(view.t * NS),
                        trigger=trigger,
                        proposal_offset=len(proposals),
                        selected=choice.name,
                        estimate=replacement.record,
                        predictions=branches,
                    )
                )
                anchor = replacement.body.payload
                previous = np.zeros(len(ix))
                i = 0
                servo = None
                continue
        state = nominal_state(nominal, x, ix) if reference else x
        if servo is None:
            body = nominal if reference else tracker.body
            servo = controller_for(body, state, target, choice, force=None if reference else force)
        command = np.zeros(nominal.n)
        command[slice(None) if reference else ix] = servo.action(i, state)
        if getattr(servo, "last_review", None) is not None:
            previews.append(servo.last_review)
        if not np.isfinite(command).all() or np.any(abs(command) > nominal.effort):
            raise InsufficientEvidence("Invalid feedback torque")
        previous = command[ix]
        proposals.append(command)
        times.append(round(view.t * NS))
        i += 1
    else:
        raise InsufficientEvidence("Missing feedback intervals")
    arrays = dict(
        at_ns=np.array(times, dtype=np.int64),
        tau_Nm=np.array(proposals),
        estimated_qpos=np.array(poses),
        estimated_qvel=np.array(velocities),
        accel_error_m_s2=np.array(errors),
    )
    return Reconstruction(
        arrays,
        selected,
        predictions,
        {k: v for k, v in estimate.record.items() if k != "fit_ms"},
        observer.checks if observer else [],
        revisions,
        contact_parameters(tracker.body),
        excitation,
        info,
        previews,
    )
