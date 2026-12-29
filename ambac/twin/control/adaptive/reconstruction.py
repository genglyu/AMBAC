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
from .body import PERIOD, STEP, calibrated
from .execution import nominal_state, parse, public_profile, valid_feedback
from .experience import prior, read, recommend
from .identify import NPROBE, InsufficientEvidence, excite_contact, identify, probes
from .load_track import MomentumObserver
from .policy import Feedback, repertoire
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


def recreate_probes(nominal, frames, pulses, noise, fixed):
    """No logged torque, estimated axis list or prior hypothesis is an input."""
    if len(pulses) != NPROBE or len(frames) != NPROBE * STRIDE + 1:
        raise InsufficientEvidence("Incomplete probe history")
    table = probes(nominal)
    result = []
    previous = np.zeros(nominal.n)
    for i, p in enumerate(pulses):
        checked(p, ("accel_before_m_s2", "accel_after_m_s2", "samples"), "accelerometer")
        if i == 2 and not fixed:
            change = excite_contact(nominal, frames[: i * STRIDE + 1], result[0].before, noise)
            if change is not None:
                table[2:] += change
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
    return result, table


def predict(estimate, state, target, force, suggestion):
    """Repeat the numerical ranking without accepting any recorded advice."""
    choices = list(repertoire(estimate.body.fixture.contact))
    first = next((c for c in choices if c.name == suggestion), None)
    short = [
        c
        for c in choices
        if not first or c == first or (c.slew_ticks == first.slew_ticks and c.allocation == "energy")
    ]
    predictions = {}
    for batch in (short, [c for c in choices if c not in short]):
        passed = []
        for c in batch:
            try:
                row = forecast(estimate, state, target, c, force)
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

    def report(self):
        return dict(
            strategy=self.selected,
            predictions=list(self.predictions),
            proposals=len(self.arrays["at_ns"]),
            estimate=self.estimate,
            load_reviews=self.reviews,
            series_sha256=series_digest(self.arrays),
        )


def derive(job, raw, *, memory=None, reference=False, fixed_probes=False):
    """Recompute unquantized, nominal-slot proposals. Never authorize or apply one."""
    checked(raw, ("vehicle", "noise", "frames", "pulses", "feedback"), "sensor streams")
    vehicle, origin, target, force = parse(job)
    if raw["vehicle"] != vehicle or type(reference) is not bool or type(fixed_probes) is not bool:
        raise ValueError("Incompatible calibration or experiment mode")
    noise = checked(raw["noise"], ("angle_rad", "position_m", "accel_m_s2"), "noise")
    noise = {k: number(v, k, 0) for k, v in noise.items()}
    nominal = calibrated(vehicle)
    entries = read(memory, digest(public_profile(nominal)))
    frames = list(images(raw["frames"], nominal.n))
    pulses, table = recreate_probes(nominal, frames, raw["pulses"], noise, fixed_probes)
    estimate = identify(
        vehicle,
        pulses,
        frames,
        prior=prior(entries, pulses),
        accel_sigma=noise.get("accel_m_s2", 0.0),
        position_sigma=noise.get("position_m", 0.0),
        angle_sigma=noise.get("angle_rad", 0.0),
    )
    ix = estimate.indices
    active = estimate.body.fixture.contact
    start = estimate_state(frames, ix, contact=active, smooth=bool(estimate.body.fixture.damping_Ns_m))
    turn = (origin.inv() * target).as_rotvec(degrees=True)
    choice, predictions = predict(
        estimate, start, target, force, recommend(entries, estimate, turn, pulses)
    )
    if len(raw["feedback"]) != choice.ticks + 1:
        raise InsufficientEvidence("Missing or extra feedback intervals")
    observer = MomentumObserver(estimate, noise) if active else None
    if observer is not None:
        observer.append(frames)
    tracker = Tracker(estimate, start)
    servo = None
    previous = np.zeros(len(ix))
    proposals = list(table)
    times = [round(p.picture.t * NS) for p in pulses]
    poses, velocities, errors = [], [], []
    for i, row in enumerate(raw["feedback"]):
        checked(row, ("frames", "accel_m_s2"), "feedback")
        batch = list(images(row["frames"], nominal.n))
        x = tracker.advance(batch, previous, settling=0 if active else i - choice.slew_ticks)
        imu = vector(row["accel_m_s2"], 3, "feedback acceleration")
        errors.append(float(np.linalg.norm(imu - tracker.acceleration)))
        poses.append(x.q)
        velocities.append(x.v)
        if i == choice.ticks:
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
        review = observer.append(batch) if observer is not None else None
        if review and (review["updated"] or review.get("contact", {}).get("updated")):
            tracker.body = observer.model()
            if not valid_feedback(tracker, view):
                raise InsufficientEvidence("Revised load model loses contact")
            if not reference:
                servo.revise_load(tracker.body)
        state = nominal_state(nominal, x, ix) if reference else x
        if servo is None:
            body = nominal if reference else estimate.body
            servo = Feedback(body, state, target, choice, force=None if reference else force)
        command = np.zeros(nominal.n)
        command[slice(None) if reference else ix] = servo.action(i, state)
        if not np.isfinite(command).all() or np.any(abs(command) > nominal.effort):
            raise InsufficientEvidence("Invalid feedback torque")
        previous = command[ix]
        proposals.append(command)
        times.append(round(view.t * NS))
    arrays = dict(
        at_ns=np.array(times, dtype=np.int64),
        tau_Nm=np.array(proposals),
        estimated_qpos=np.array(poses),
        estimated_qvel=np.array(velocities),
        accel_error_m_s2=np.array(errors),
    )
    return Reconstruction(
        arrays,
        choice.name,
        predictions,
        {k: v for k, v in estimate.record.items() if k != "fit_ms"},
        observer.checks if observer else [],
    )
