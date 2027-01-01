"""Estimate mass independently of the spring law, then recheck that law."""

from dataclasses import replace

import mujoco as mj
import numpy as np
from scipy.integrate import cumulative_trapezoid

from .body import MAX_MASS, PERIOD, STEP, Body
from .compliance import reconsider
from .compliance import update as update_damping
from .identify import InsufficientEvidence, reconstruct
from .sensors import Picture

# Last whole command interval is withheld each time. All checks precede
# the shortest transfer's 1.4 s cutoff.
UPDATES = (0.8, 0.96, 1.2)
# A velocity term needs a second range of speeds. Use another four
# complete optical intervals during the approach to steady contact.
DAMPED_UPDATES = UPDATES + (1.36,)
MAX_REVISION = 0.25


class MomentumObserver:
    """In a closed system the *combined* centre of mass travels on a line.

    Given robot mass M and two optical tracks r(t), x(t), fit
    r(t) + (m / M) x(t) = a + b t. No known initial object velocity,
    spring law, inferred contact force or predicted accelerations enter
    this second measurement. The robot COM uses the fitted link inertias.
    """

    def __init__(self, estimate, noise):
        self.robot = estimate.body
        self.indices = estimate.indices
        self.kinematics = mj.MjData(self.robot.m)
        self.mass = estimate.record["robot_mass_kg"]
        self.prior = self.current = estimate.record["payload_kg"]
        self.fixture = self.robot.fixture
        self.updates = DAMPED_UPDATES if self.fixture.damping_Ns_m else UPDATES
        self.initial_sigma = self.mass_sigma = (
            estimate.record["mass_optical_relative_sigma"] * self.prior
        )
        self.stiffness_sigma = float("inf")
        self.noise = max(noise.get("position_m", 0), 5 * noise.get("angle_rad", 0), 1e-7)
        self.times = []
        self.channels = None
        self.base = []
        self.object = []
        self.hand = []
        self.direct = []
        self.tentative = None
        self.checks = []

    def read_force(self, tracker, imu, noise):
        """Keep acceleration evidence separate from the purely optical reviews."""
        if tracker.radial is None or tracker.state.t > UPDATES[-1] + 1e-8:
            return
        gain, predicted = tracker.radial
        leverage = np.linalg.norm(gain)
        if leverage < 1e-8:
            return
        force = predicted + float((imu - tracker.acceleration) @ gain) / (leverage * leverage)
        deviation = max(1.0, noise.get("accel_m_s2", 0) / leverage, 0.02 * abs(force))
        self.direct.append((round(tracker.state.t / STEP), force, deviation))

    def append(self, frames):
        m, d = self.robot.m, self.kinematics
        count = round(PERIOD / STEP)
        if not frames or (self.times and len(frames) != count):
            raise InsufficientEvidence("Incomplete transfer interval")
        if self.channels is None:
            self.channels = len(frames[0].visible)
        for pic in frames:
            if not pic.calibrated(self.channels) or self.channels <= max(self.indices):
                raise InsufficientEvidence("Uncalibrated transfer frame")
            if abs(pic.t - len(self.times) * STEP) > 1e-8:
                raise InsufficientEvidence("Missing or repeated transfer frame")
            if pic.target is None or pic.tip is None or not all(pic.visible[j] for j in self.indices):
                raise InsufficientEvidence("Incomplete transfer markers")
            d.qpos[:3] = pic.base
            d.qpos[3:7] = pic.attitude
            d.qpos[7 : 7 + self.robot.n] = pic.angles[self.indices]
            mj.mj_kinematics(m, d)
            mj.mj_comPos(m, d)
            self.times.append(pic.t)
            self.base.append(d.subtree_com[1].copy())
            self.object.append(pic.target)
            self.hand.append(pic.tip)
        if len(self.checks) >= len(self.updates):
            return None
        due = self.updates[len(self.checks)]
        if self.times[-1] < due - 1e-8:
            return None
        if abs(self.times[-1] - due) > 1e-8:
            raise InsufficientEvidence("Misaligned transfer review")
        row = self.check()
        self.checks.append(row)
        return row

    def tracks(self):
        times = np.array(self.times)
        robot = np.asarray(self.base)
        target = np.asarray(self.object)
        split = len(times) - round(PERIOD / STEP)
        T = np.column_stack((np.ones(len(times)), times))

        # Fit intercept and velocity only on earlier frames, then extrapolate
        # through the independent check interval.
        def detrend(channel):
            fit = np.linalg.lstsq(T[:split], channel[:split], rcond=None)[0]
            return channel - T @ fit

        return times, robot, target, split, detrend

    def with_acceleration(self):
        """New evidence for a replan, leaving earlier optical estimates immutable."""
        times, _, target, split, detrend = self.tracks()
        return self.compliance(times, target, detrend(target), detrend, split, self.direct)

    def speed_evidence(self):
        self.tentative, confirmed = reconsider(
            self.tentative,
            self.direct,
            self.fixture,
            self.robot.fixture,
            self.current,
            self.noise,
            self.tracks(),
            self.hand,
        )
        return confirmed

    def check(self):
        times, robot, target, split, detrend = self.tracks()
        base = detrend(robot)
        load = detrend(target)
        curvature = float(np.linalg.norm(load[:split]))
        row = dict(
            t_s=float(times[-1]),
            fit_frames=split,
            check_frames=len(times) - split,
            previous_kg=float(self.current),
            updated=False,
        )
        if curvature <= 10 * self.noise:
            return row | dict(reason="weak_curvature")
        ratio = float(-np.sum(base[:split] * load[:split]) / curvature**2)
        observed = ratio * self.mass
        residual = base + ratio * load
        fit = float(np.linalg.norm(residual[:split]) / np.sqrt(split))
        held = float(np.linalg.norm(residual[split:]) / np.sqrt(len(times) - split))
        uncertainty = max(self.noise, fit / np.sqrt(3)) * self.mass / curvature
        row.update(
            payload_kg=observed,
            fit_rms_m=fit,
            check_rms_m=held,
            optical_sigma_kg=float(uncertainty),
        )
        if (
            not 1 <= observed <= MAX_MASS
            or max(fit, held) > 6 * self.noise
            or uncertainty > 0.04 * self.current
        ):
            return row | dict(reason="unresolved_motion")
        # A precise new measurement may justify a forecast outside the local
        # envelope. A contradiction with the original evidence still revokes.
        delta = abs(observed - self.prior)
        if delta > MAX_REVISION * self.prior and (
            delta > min(0.5 * self.prior, 4 * np.hypot(self.initial_sigma, uncertainty))
            or uncertainty > 0.04 * observed
        ):
            raise InsufficientEvidence("Moving mass outside the reviewed envelope")
        if uncertainty < self.mass_sigma:
            row["updated"] = True
            self.current = observed
            self.mass_sigma = uncertainty
        else:
            row["reason"] = "no_precision_gain"
        row["contact"] = self.compliance(times, target, load, detrend, split)
        row["system_com_world_m"] = ((robot[-1] + ratio * target[-1]) / (1 + ratio)).tolist()
        return row

    def compliance(self, times, target, motion, detrend, split, direct=()):
        """Fit force at the starting distance and the slope from optical curvature.

        Integrate both force basis vectors twice. Remove the same unknown
        intercept and velocity as for the measured object. Lack of variation
        can identify mass without identifying stiffness.
        """
        delta = target - self.hand
        distance = np.linalg.norm(delta, axis=1)
        if distance.min() < 0.05:
            raise InsufficientEvidence("Degenerate transfer direction")
        unit = delta / distance[:, None]
        law = np.column_stack((np.ones(len(times)), distance - distance[0]))
        if self.fixture.damping_Ns_m:
            review = update_damping(
                self.fixture,
                self.robot.fixture,
                self.current,
                self.noise,
                self.stiffness_sigma,
                times,
                motion,
                unit,
                distance,
                detrend,
                split,
                direct,
            )
            if direct:
                return review
            if review["updated"]:
                self.fixture = replace(
                    self.fixture,
                    length_m=review["length_m"],
                    stiffness_N_m=review["stiffness_N_m"],
                    damping_Ns_m=review["damping_Ns_m"],
                )
                self.stiffness_sigma = review["optical_sigma_N_m"]
            return review
        integrated = unit[:, :, None] * law[:, None, :]
        for _ in range(2):
            integrated = cumulative_trapezoid(integrated, times, axis=0, initial=0)
        basis = detrend(integrated.reshape(len(times), -1)).reshape(-1, 2)
        sample = basis[: 3 * split]
        y = -motion.ravel() * self.current
        coeff, _, rank, _ = np.linalg.lstsq(sample, y[: 3 * split], rcond=1e-8)
        if rank != 2:
            return dict(updated=False, reason="weak_extension")
        residual = ((basis @ coeff - y) / self.current).reshape(-1, 3)
        train = float(np.sqrt(np.mean(residual[:split] ** 2)))
        check = float(np.sqrt(np.mean(residual[split:] ** 2)))
        scale = self.current * max(self.noise, train)
        sigma = float(scale * np.linalg.norm(np.linalg.pinv(sample)[1]))
        initial, stiffness = map(float, coeff)
        sign = 1 if self.fixture.kind == "cable" else -1
        original = self.robot.fixture.stiffness_N_m
        if (
            not 10 <= stiffness <= 1e5
            or not 0.5 <= stiffness / original <= 2
            or sigma >= min(0.12 * stiffness, self.stiffness_sigma)
            or max(train, check) > 4 * self.noise
            or min(sign * (law @ coeff)) <= 0
        ):
            return dict(updated=False, reason="unresolved_compliance")
        rest = float(distance[0] - initial / stiffness)
        if not 1 <= rest <= 50:
            return dict(updated=False, reason="unsupported_length")
        self.stiffness_sigma = sigma
        self.fixture = replace(self.fixture, stiffness_N_m=stiffness, length_m=rest)
        return dict(
            updated=True,
            stiffness_N_m=stiffness,
            length_m=rest,
            optical_sigma_N_m=sigma,
            fit_rms_m=train,
            check_rms_m=check,
        )

    def model(self, fixture=None):
        """Only replace the local observer's replica. Keep the original forecast frozen."""
        b = self.robot
        return Body(b.craft, fixture or self.fixture, self.current, damage=b.damage)


def recheck(observations, feedback):
    """Read just the original sensor file and the subsequent optical frames."""
    estimate = reconstruct(observations)
    if not estimate.body.fixture.contact:
        return []
    observer = MomentumObserver(estimate, observations["noise"])
    observer.append([Picture.restore(p) for p in observations["frames"]])
    for group in feedback:
        observer.append([Picture.restore(p) for p in group["frames"]])
    if len(observer.checks) != len(observer.updates):
        raise InsufficientEvidence("Incomplete moving mass review")
    return observer.checks
