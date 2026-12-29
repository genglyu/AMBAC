"""Fit an effective body from accelerometer jumps and a causal optical history.

The estimator accepts no simulation instance, true payload parameters, actuator
failure list, or true velocities. All replicas start from the public calibration.
"""

from dataclasses import dataclass
from itertools import combinations
from time import perf_counter

import mujoco as mj
import numpy as np
from scipy.integrate import cumulative_trapezoid
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from ...condition import limb_roots
from ..gate import ControlError
from .body import MAX_MASS, PERIOD, RADIUS, STEP, Body, Fixture, calibrated, tool
from .compliance import rates, resistance_fit
from .excitation import NPROBE
from .sensors import estimate_state

SCALE = 10_000.0
SURVEY_TICKS = (NPROBE, NPROBE + 2, NPROBE + 4)


class InsufficientEvidence(ControlError):
    """The response could not distinguish a safe local model."""


class LowPrecision(InsufficientEvidence):
    """Only an unresolved parameter can justify a longer passive measurement."""

    def __init__(self, message, parameter, relative_sigma):
        super().__init__(message)
        self.parameter = parameter
        self.relative_sigma = float(relative_sigma)


def locate(nominal, picture):
    """Recover a rigid marker offset from the observed relative pose."""
    d = nominal.d
    d.qpos[:3] = picture.base
    d.qpos[3:7] = picture.attitude
    d.qpos[7:] = picture.angles
    mj.mj_kinematics(nominal.m, d)
    wrist = nominal.m.body("fore_r").id
    offset = d.xmat[wrist].reshape(3, 3).T @ (picture.target - d.xpos[wrist])
    return tuple(offset.tolist())


def inertia(m, d, body, offset=None):
    """Mass-matrix contribution at an optically reconstructed joint pose."""
    J = np.empty((3, m.nv))
    W = np.empty_like(J)
    if offset is None:
        mj.mj_jacBodyCom(m, d, J, W, body)
        basis = d.ximat[body].reshape(3, 3)
        inertia = (basis * m.body_inertia[body]) @ basis.T
        return m.body_mass[body] * (J.T @ J) + W.T @ inertia @ W
    point = d.xpos[body] + d.xmat[body].reshape(3, 3) @ offset
    mj.mj_jac(m, d, J, W, point, body)
    return J.T @ J + (0.4 * RADIUS**2) * (W.T @ W)


@dataclass
class Candidate:
    missing: tuple
    part: str
    matrix: np.ndarray
    load: np.ndarray
    directions: np.ndarray
    response: np.ndarray
    initial: np.ndarray
    lower: float

    def residual(self, x):
        mass = self.matrix + np.einsum("i,ipjk->pjk", x, self.directions)
        return np.linalg.solve(mass, self.load[..., None])[:, :3, 0] - self.response

    def optimize(self):
        # M depends linearly on each lumped inertia, but its inverse does not.
        cache = None

        def compute(x):
            nonlocal cache
            if cache is None or not np.array_equal(cache[0], x):
                mass = self.matrix + np.einsum("i,ipjk->pjk", x, self.directions)
                dv = np.linalg.solve(mass, self.load[..., None])[..., 0]
                residual = (dv[:, :3] - self.response).ravel()
                rhs = np.einsum("ipjk,pk->pji", self.directions, dv)
                jac = -np.linalg.solve(mass, rhs)[:, :3].reshape(len(residual), len(x))
                cache = (x.copy(), residual[:-3], jac[:-3])
            return cache

        bounds = np.array([0.8, MAX_MASS / SCALE])[: len(self.initial)]
        fit = least_squares(
            lambda x: compute(x)[1],
            self.initial,
            jac=lambda x: compute(x)[2],
            bounds=(0, bounds),
            ftol=1e-12,
            xtol=1e-12,
            gtol=1e-14,
            max_nfev=18,
        )
        absolute = np.linalg.norm(fit.fun)
        return float(absolute), fit.x


def possible(body, indices, missing, history, offset, part=None):
    m, d = body.m, body.d
    parts = [i for i in range(1, m.nbody) if m.body_mass[i] > 1 and (not part or m.body(i).name == part)]
    if not parts:
        return []
    matrix = []
    shape = []
    load = []
    payload = []
    response = []
    for r in history:
        d.qpos[7:] = r.picture.angles[indices]
        mj.mj_fwdPosition(m, d)
        mj.mj_fullM(m, d, body.M)
        matrix.append(body.M.copy())
        shape.append([-inertia(m, d, i) for i in parts])
        if offset is not None:
            payload.append(SCALE * inertia(m, d, m.body("fore_r").id, offset))
        load.append(np.r_[np.zeros(6), r.change[indices]])
        response.append(r.after - r.before)
    M = np.asarray(matrix)
    u = np.asarray(load)
    y = np.asarray(response)
    out = []
    # A heavy rigid mass can reverse a small-signal derivative at zero load.
    # Rank from multiple mass scales before the constrained nonlinear fit.
    for base in (0.0, 0.1, 0.5, 1.5) if payload else (0.0,):
        M0 = M + np.asarray(payload) * base if payload else M
        dv = np.linalg.solve(M0, u[..., None])[..., 0]
        delta = (y - dv[:, :3])[:-1].ravel()
        inv = np.linalg.inv(M0)[:, :3, :]
        for index, (i, D) in enumerate(zip(parts, np.asarray(shape).swapaxes(0, 1), strict=True)):
            cols = np.array([D, payload] if payload else [D])
            tangent = -np.einsum("pab,ipbc,pc->pai", inv, cols, dv)[:-1].reshape(len(delta), len(cols))
            fit = np.linalg.lstsq(tangent, delta, rcond=1e-9)[0]
            if payload:
                fit[1] += base
            trial = np.clip(fit, 0, [0.8, MAX_MASS / SCALE][: len(fit)])
            target = M + np.einsum("i,ipjk->pjk", trial, cols)
            lower = float(np.linalg.norm((np.linalg.solve(target, u[..., None])[:, :3, 0] - y)[:-1]))
            option = Candidate(missing, m.body(i).name, M, u, cols, y, trial, lower)
            if index >= len(out):
                out.append(option)
            elif lower < out[index].lower:
                out[index] = option
    return out


def optical_refit(
    hypothesis, start, craft, offset, frames, indices, accel_sigma, angle_sigma, *, fixed=False
):
    """Fit free or rigid-load inertia using the observed joint travel.

    The loss and ballast can induce nearly parallel accelerometer responses.
    Predict the joints on an independent model, with one unknown constant
    offset per marker. Use a piecewise constant inertia for the local
    sensitivity only. Score each update by nonlinear forward integration.
    The last probe and its image interval are reserved for validation.
    """
    h = hypothesis
    rigid = offset is not None
    width = 2 if rigid else 1
    fixture = Fixture("rigid", "fore_r", offset) if rigid else Fixture()
    observed = np.stack([p.angles[indices] for p in frames])
    times = np.array([p.t for p in frames])
    starts = np.arange(NPROBE) * PERIOD
    learn = times <= starts[-1] + 1e-9
    # Displacement due to a unit acceleration over each command interval.
    lag = times[:, None] - starts
    weights = 0.5 * (np.maximum(lag, 0) ** 2 - np.maximum(lag - PERIOD, 0) ** 2)
    commands = h.load.cumsum(axis=0)
    loads = np.stack((h.load, commands), axis=-1)
    accel_scale = max(np.sqrt(2) * accel_sigma, 1e-7)
    angle_scale = max(angle_sigma, 1e-7)

    def evaluate(params):
        replica = Body(craft, fixture, params[1] * SCALE if rigid else 0.0, damage=(h.part, params[0]))
        d = replica.d
        d.qpos[7:] = observed[0]
        poses = [d.qpos[7:].copy()]
        for command in commands:
            d.ctrl[:] = command[6:]
            for _ in range(replica.stride):
                mj.mj_step(replica.m, d)
                poses.append(d.qpos[7:].copy())
        if d.warning.number.any():
            raise InsufficientEvidence("Unstable optical calibration")
        error = np.asarray(poses) - observed
        error -= error[learn].mean(axis=0)

        mass = h.matrix + np.einsum("i,ipjk->pjk", params, h.directions)
        acceleration = np.linalg.solve(mass, loads)
        rhs = np.einsum("ipjk,pka->pjia", h.directions, acceleration)
        derivative = -np.linalg.solve(mass, rhs.reshape(*rhs.shape[:2], -1)).reshape(rhs.shape)
        travel = np.einsum("tp,pki->tki", weights, derivative[:, 6:, :, 1])
        travel -= travel[learn].mean(axis=0)
        jumps = acceleration[:-1, :3, 0] - h.response[:-1]
        residual = np.r_[jumps.ravel() / accel_scale, error[learn].ravel() / angle_scale]
        jac = np.vstack(
            (
                derivative[:-1, :3, :, 0].reshape(-1, width) / accel_scale,
                travel[learn].reshape(-1, width) / angle_scale,
            )
        )
        return residual, jac, error

    current = start.copy()
    best = None
    for _ in range(5):
        residual, jac, error = evaluate(current)
        score = float(np.linalg.norm(residual))
        if best is not None and score >= best[0]:
            break
        best = (score, current, error)
        if fixed:
            break
        # Leave an unresolved partial loss at zero.
        first = 1 if rigid and start[0] == 0 else 0
        change, _, rank, _ = np.linalg.lstsq(jac[:, first:], residual, rcond=1e-9)
        if rank < len(change):
            raise InsufficientEvidence("Indistinguishable inertia contributions")
        update = current.copy()
        update[first:] -= change
        update = np.clip(update, [0, 1 / SCALE][:width], [0.8, MAX_MASS / SCALE][:width])
        if np.linalg.norm(update - current) < 1e-6:
            break
        current = update

    _, params, error = best
    fit, check = (float(np.sqrt(np.mean(error[mask] ** 2))) for mask in (learn, ~learn))
    if rigid and max(fit, check) > max(2e-6, 5 * angle_sigma):
        raise InsufficientEvidence("Rigid model contradicts optical displacement")
    return params, dict(
        **(
            dict(preliminary_payload_kg=float(start[1] * SCALE))
            if rigid
            else dict(joint_chi2=best[0] ** 2)
        ),
        joint_fit_rms_rad=fit,
        joint_check_rms_rad=check,
        joint_fit_frames=int(learn.sum()),
        joint_check_frames=int((~learn).sum()),
    )


def force_samples(bare, indices, pulses, frames, sigma):
    """Resolve the unmodelled acceleration along the observed contact line.

    Average the pre/post measurements after removing the known motor response
    for each. A tilted hull uses the body-frame accelerometer gain.
    """
    d, m = bare.d, bare.m
    applied = np.zeros(bare.n)
    loads = []
    jumps = []

    def measure(pic, accel, velocity, torque, change=None):
        delta = pic.target - pic.tip
        length = float(np.linalg.norm(delta))
        if length < 0.05:
            raise InsufficientEvidence("Indeterminate contact direction")
        d.qpos[:3] = pic.base
        d.qpos[3:7] = pic.attitude
        d.qpos[7:] = pic.angles[indices]
        d.qvel[:] = velocity
        d.ctrl[:] = torque
        bare.forward()
        residual = accel - d.sensor("inertial").data
        mj.mj_fullM(m, d, bare.M)
        R = Rotation.from_quat(pic.attitude, scalar_first=True)
        J = np.empty((3, m.nv))
        mj.mj_jac(m, d, J, None, pic.tip, m.body("fore_r").id)
        motion = np.linalg.solve(bare.M, J.T @ (delta / length))
        gain = R.inv().apply(motion[:3])
        if change is not None:
            jumps.append(-motion[6:] @ change)
        if np.linalg.norm(gain) < 1e-8:
            raise InsufficientEvidence("No measured force leverage")
        force = float(gain @ residual / (gain @ gain))
        if np.linalg.norm(residual - force * gain) > max(
            1e-4, 6 * sigma, 0.03 * np.linalg.norm(residual)
        ):
            raise InsufficientEvidence("Unexplained force direction")
        loads.append((length, force, max(sigma, 1e-7) / np.linalg.norm(gain)))

    stride = round(PERIOD / STEP)
    times = np.arange(stride + 1) * STEP
    basis = np.column_stack((np.ones(len(times)), times, times**2))
    for index, p in enumerate(pulses):
        du = p.change[indices]
        if p.samples:
            # Use only the current constant-torque interval to smooth optical
            # derivatives. The sixth interval cannot leak into earlier fits.
            local = frames[index * stride : (index + 1) * stride + 1]
            rotations = Rotation.from_quat([r.attitude for r in local], scalar_first=True)
            pose = np.column_stack(
                (
                    [r.base for r in local],
                    (rotations[0].inv() * rotations).as_rotvec(),
                    [r.angles[indices] for r in local],
                )
            )
            polynomial = np.linalg.lstsq(basis, pose, rcond=None)[0]
            rates = polynomial[1] + (2 * times[:, None]) * polynomial[2]
            velocity = rates[0] if index else np.zeros(m.nv)
        else:
            velocity = (
                estimate_state(frames[: index * stride + 1], indices).v if index else np.zeros(m.nv)
            )
        measure(p.picture, 0.5 * (p.before + p.after), velocity, applied + 0.5 * du, du)
        applied += du
        for j, (_, data) in enumerate(p.samples or (), 1):
            measure(local[j], data, rates[j], applied)
    return np.asarray(loads), np.asarray(jumps)


def interaction(bare, indices, pulses, frames, accel_sigma, position_sigma):
    """Estimate compliance from IMU residuals, inertia from optical curvature.

    The last probe is held out. Fit a free intercept and initial velocity to
    avoid amplifying noise on the very first observation of the object.
    """
    if any(p.tip is None or p.target is None for p in frames):
        raise InsufficientEvidence("Incomplete moving-object observation")
    loads, jumps = force_samples(bare, indices, pulses, frames, accel_sigma)
    distance, force, sigma = loads.T
    time = np.array([p.t for p in frames])
    t = time - time[0]
    target = np.stack([p.target for p in frames])
    delta = target - np.stack([p.tip for p in frames])
    length = np.linalg.norm(delta, axis=1)
    n = 1 + len(pulses[0].samples or ())
    train = slice(None, -n)
    if (
        np.min(length) < 0.05
        or np.ptp(distance[train]) < max(0.001, 15 * position_sigma)
        or abs(force[0]) < 5
    ):
        raise InsufficientEvidence("Insufficient change in contact force or distance")
    direction = delta / length[:, None]
    C = np.column_stack((np.ones(len(distance)), distance - distance[0]))
    design = C[train] / sigma[train, None]
    coefficients = np.linalg.lstsq(design, force[train] / sigma[train], rcond=None)[0]
    initial, stiffness = map(float, coefficients)
    slope_sigma = float(np.linalg.norm(np.linalg.pinv(design)[1]))
    loaded = resistance_fit(length, force, sigma, n, position_sigma, coefficients, jumps)
    damping, details = 0.0, {}
    force_error = abs(C @ coefficients - force)
    if loaded is not None:
        initial, stiffness, damping, fitted_force, force_error, uncertainty = loaded
        slope_sigma = float(uncertainty[1])
        if not 0 < damping <= 10000:
            raise InsufficientEvidence("Unsupported damping range")
        details.update(damping_noise_Ns_m=float(uncertainty[2]), elastic_preload_N=initial)
    if not 10 <= stiffness <= 1e5:
        raise InsufficientEvidence("Contact stiffness unresolved")
    if np.max(force_error) > max(
        6 * sigma.max(),
        0.02 * abs(initial),
        10 * stiffness * position_sigma,
        10 * damping * position_sigma / PERIOD,
    ):
        raise InsufficientEvidence("Force outside the supported response model")
    rest = float(distance[0] - initial / stiffness)
    if not damping:
        fitted_force = stiffness * (length - rest)
    elif np.min(np.sign(initial) * (length - rest)) <= 0:
        raise InsufficientEvidence("Lost spring engagement")
    if not 1 <= rest <= 50 or np.min(np.sign(initial) * fitted_force) <= 0:
        raise InsufficientEvidence("Unconfirmed unilateral engagement")
    if stiffness < 3 * slope_sigma:
        raise LowPrecision("Contact stiffness unresolved", "stiffness", slope_sigma / stiffness)

    def integrate(signal):
        first = cumulative_trapezoid(signal, t, axis=0, initial=0)
        return cumulative_trapezoid(first, t, axis=0, initial=0)

    A = np.column_stack(
        (
            np.tile(np.eye(3), (len(time), 1)),
            (t[:, None, None] * np.eye(3)).reshape(-1, 3),
            -integrate(fitted_force[:, None] * direction).ravel(),
        )
    )
    values = (target - target[0]).ravel()
    split = 3 * np.searchsorted(time, pulses[-1].picture.t + 1e-9)
    fit, _, rank, _ = np.linalg.lstsq(A[:split], values[:split], rcond=1e-10)
    if rank < 7 or fit[-1] <= 0:
        raise InsufficientEvidence("Object motion is not identifiable")
    mass = float(1 / fit[-1])
    residual = A @ fit - values
    error = float(np.linalg.norm(residual[:split]) / np.sqrt(split / 3))
    held = float(np.linalg.norm(residual[split:]) / np.sqrt((len(residual) - split) / 3))
    sensitivity = float(np.sqrt(np.linalg.inv(A[:split].T @ A[:split])[-1, -1]))
    relative_sigma = mass * max(position_sigma, error / np.sqrt(3)) * sensitivity
    if not 1 <= mass <= MAX_MASS or max(error, held) > max(1e-5, 5 * position_sigma):
        raise InsufficientEvidence("Uncertain mass or unsupported object response")
    if relative_sigma > 0.20:
        raise LowPrecision("Uncertain mass or unsupported object response", "mass", relative_sigma)
    fixture = Fixture(
        "cable" if initial > 0 else "push", "fore_r", tool(bare.craft), rest, stiffness, damping
    )
    return (
        fixture,
        mass,
        dict(
            initial_force_N=initial if not damping else float(fitted_force[0]),
            **details,
            object_fit_rms_m=error,
            object_check_rms_m=held,
            force_check_N=float(np.max(force_error[-n:])),
            load_fit_samples=len(distance) - n,
            load_check_samples=n,
            stiffness_noise_N_m=slope_sigma,
            mass_optical_relative_sigma=float(relative_sigma),
            initial_velocity_m_s=fit[3:6].tolist(),
        ),
    )


@dataclass
class Estimate:
    body: Body
    indices: np.ndarray
    record: dict


def fit_survey(vehicle, pulses, frames, proposal, noise, *, travel=False):
    return identify(
        vehicle,
        pulses,
        frames,
        prior=proposal,
        travel=travel,
        accel_sigma=noise.get("accel_m_s2", 0.0),
        position_sigma=noise.get("position_m", 0.0),
        angle_sigma=noise.get("angle_rad", 0.0),
    )


def precision_check(vehicle, pulses, frames, proposal, noise, *, check_speed=False):
    """At 240 ms, decide once whether to wait for more load evidence.

    A well determined fit can be used directly. A contradiction, lost
    contact or invalid measurement must propagate without a new attempt.
    """
    if len(pulses) != NPROBE:
        raise InsufficientEvidence("Expected the original six survey intervals")
    try:
        estimate = fit_survey(vehicle, pulses, frames, proposal, noise)
    except LowPrecision as exc:
        decision = dict(extra_ticks=4, parameter=exc.parameter, relative_sigma=exc.relative_sigma)
        return None, decision
    record = estimate.record
    relative = float(record["stiffness_noise_N_m"] / record["stiffness_N_m"])
    parameter = "stiffness"
    if record["damping_Ns_m"]:
        # A marginal velocity term can severely bias even a precise stiffness fit.
        # Use the same relative error budget on both coefficients.
        uncertainty = float(record["damping_noise_Ns_m"] / record["damping_Ns_m"])
        if uncertainty > relative:
            relative, parameter = uncertainty, "damping"
    elif check_speed and len(pulses[0].samples or ()) == round(PERIOD / STEP) - 1:
        # A velocity term can hide in the estimated elastic slope when
        # displacement and speed are nearly collinear. Use the variance
        # inflation of the augmented linear model to price that ambiguity.
        # As in resistance_fit, withhold one full interval.
        length = np.array([np.linalg.norm(p.target - p.tip) for p in frames])
        n = round(PERIOD / STEP)
        speed = rates(length, n)
        cols = np.column_stack((length, speed))[: -n - 1]
        cols -= cols.mean(axis=0)
        x, v = cols.T
        if v @ v > 1e-12 and x @ x > 1e-12:
            r2 = float((x @ v) ** 2 / ((x @ x) * (v @ v)))
            exposed = relative / np.sqrt(max(1e-8, 1 - r2))
            if relative <= 0.20 < exposed:
                relative, parameter = float(exposed), "confounded_stiffness"
    count = 2 if relative > 0.20 else 0
    return None if count else estimate, dict(
        extra_ticks=count, parameter=parameter, relative_sigma=relative
    )


def identify(
    vehicle,
    pulses,
    frames,
    *,
    prior=None,
    accel_sigma=0.0,
    position_sigma=0.0,
    angle_sigma=0.0,
    travel=False,
):
    """Inputs are public calibration, previous experience and sensor history only."""
    start = perf_counter()
    count = len(pulses)
    if count not in SURVEY_TICKS or len(frames) < count + 1:
        raise InsufficientEvidence("Need independently excited optical observations")
    if (
        not np.allclose([p.picture.t for p in pulses], np.arange(count) * PERIOD, atol=1e-9, rtol=0)
        or abs(frames[0].t) > 1e-9
        or abs(frames[-1].t - count * PERIOD) > 1e-9
        or np.any(np.diff([f.t for f in frames]) <= 0)
    ):
        raise InsufficientEvidence("Invalid calibration interval")
    nominal = calibrated(vehicle)
    if len(frames) != count * round(PERIOD / STEP) + 1 or not np.allclose(
        np.diff([f.t for f in frames]), STEP, rtol=0, atol=1e-9
    ):
        raise InsufficientEvidence("Missing optical samples during identification")
    for pulse in pulses:
        if (
            pulse.before.shape != (3,)
            or pulse.after.shape != (3,)
            or pulse.change.shape != (nominal.n,)
            or not any(
                pulse.picture.export() == frame.export()
                for frame in frames
                if frame.t == pulse.picture.t
            )
        ):
            raise InsufficientEvidence("Probe is not bound to an optical observation")
    if any(not f.calibrated(nominal.n) for f in frames):
        raise InsufficientEvidence("Uncalibrated optical observation")
    initial = frames[0]
    if initial.target is None and any(f.target is not None for f in frames):
        raise InsufficientEvidence("Object appears during identification")
    if initial.target is not None and any(f.target is None for f in frames):
        raise InsufficientEvidence("Object track interrupted")
    visible = initial.target is not None
    moving = np.linalg.norm(pulses[0].before) > max(1e-5, 8 * accel_sigma)
    if moving and not visible:
        raise InsufficientEvidence("Initial acceleration with no tracked object")
    if visible and initial.tip is None:
        raise InsufficientEvidence("No contact marker")
    if count > NPROBE:
        applied = np.cumsum([p.change for p in pulses], axis=0)
        if (
            not moving
            or not pulses[0].samples
            or not np.allclose(applied[NPROBE:], 0, rtol=0, atol=1e-7)
            or any(not np.array_equal(p.after, p.before) for p in pulses[NPROBE + 1 :])
        ):
            raise InsufficientEvidence("Expected a passive observation of a moving load")
    # Old recordings predate intermediate IMU samples. A new run must
    # retain the complete advertised channel on every interval.
    if any(p.samples is not None for p in pulses):
        expected = round(PERIOD / STEP) - 1 if moving else 0
        for pulse in pulses:
            if (
                pulse.samples is None
                or len(pulse.samples) != expected
                or any(
                    abs(t - pulse.picture.t - j * STEP) > 1e-9
                    or not np.isfinite(t)
                    or data.shape != (3,)
                    for j, (t, data) in enumerate(pulse.samples, 1)
                )
            ):
                raise InsufficientEvidence("Missing or repeated accelerometer sample")
    offset = locate(nominal, initial) if visible and not moving else None
    refine = offset is not None and max(position_sigma, angle_sigma, accel_sigma) > 0
    if refine:
        offsets = [locate(nominal, p) for p in frames if p.t <= pulses[-1].picture.t + 1e-9]
        offset = tuple(np.mean(offsets, axis=0).tolist())
    options = list(limb_roots(nominal.craft.plant))
    models = {(): nominal}
    attempts = []
    searched = 0
    # Never promote the sixth motor edge to a training point. Only the
    # contact fit can use the extra intervals and move its holdout forward.
    norm = float(np.linalg.norm([p.after - p.before for p in pulses[: NPROBE - 1]]))
    if norm < 1e-5:
        raise InsufficientEvidence("No motor excitation")
    threshold = max(2e-6, accel_sigma * 12, norm * 1e-5)
    if threshold > 0.05 * norm:
        raise InsufficientEvidence("Accelerometer noise obscures motor response")

    def branches(missing, part=None):
        if missing not in models:
            models[missing] = calibrated(vehicle, missing)
        bare = models[missing]
        craft = bare.craft
        bare.d.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
        if not bare.n or (visible and "fore_r" in craft.absent):
            return []
        ix = np.array([nominal.names.index(n) for n in bare.names])
        return possible(bare, ix, missing, pulses[:NPROBE], offset, part)

    def test(h):
        nonlocal searched
        err, x = h.optimize()
        searched += 1
        attempts.append((err, h, x))

    reused = False
    if prior and set(prior.get("missing", ())) <= set(options):
        known = branches(tuple(prior["missing"]), prior["part"] or "hull")
        if known:
            test(known[0])
            reused = attempts[0][0] <= threshold
    if not reused:
        remaining = []
        for count in (0, 1, 2):
            for missing in combinations(options, count):
                hypotheses = branches(missing)
                if not hypotheses:
                    continue
                ranked = sorted(hypotheses, key=lambda c: c.lower)
                remaining.extend(ranked[3:])
                for h in ranked[:3]:
                    test(h)
                    if attempts[-1][0] <= threshold:
                        break
                if attempts[-1][0] <= threshold:
                    break
            if attempts and min(x[0] for x in attempts) <= threshold:
                break
        # The first-order ranking can be unreliable for large losses.
        # Exhaust the remaining calibrated link hypotheses before refusing.
        if not attempts or min(x[0] for x in attempts) > threshold:
            for h in sorted(remaining, key=lambda c: c.lower):
                test(h)
                if attempts[-1][0] <= threshold:
                    break
    if not attempts:
        raise InsufficientEvidence("No compatible body model")
    error, best, x = min(attempts, key=lambda r: r[0])
    if error > threshold:
        if not all(initial.visible):
            raise InsufficientEvidence(
                f"Unobserved joints and unmatched acceleration residual {error:.3g} m/s²"
            )
        raise InsufficientEvidence(f"Unsupported acceleration residual {error:.3g} m/s²")
    # Prefer an unmodified link if the data cannot resolve a partial loss.
    base = x.copy()
    base[0] = 0
    undamaged = float(np.linalg.norm(best.residual(base)[:-1]))
    if undamaged <= threshold:
        error, x = undamaged, base
    craft = models[best.missing].craft
    indices = np.array([nominal.names.index(n) for n in models[best.missing].names])
    if not all(p.visible[j] for p in frames for j in indices):
        raise InsufficientEvidence("A predicted surviving joint is not observed")
    if any(p.visible[j] for j in set(range(nominal.n)) - set(indices) for p in frames):
        raise InsufficientEvidence("A suspected missing link remains observable")
    extra = {}
    if travel and not visible:
        # Rank only with the first five jumps and first 41 images. The last
        # jump and all eight following images remain independent checks.
        reports = []
        for h in branches(best.missing):
            if h.lower > max(5 * threshold, 0.05 * norm) and h.part != best.part:
                continue
            _, guess = h.optimize()
            params, stats = optical_refit(
                h, guess, craft, None, frames, indices, accel_sigma, angle_sigma
            )
            reports.append((stats["joint_chi2"], h, params, stats))
        score, best, x, extra = min(reports, key=lambda r: r[0])
        # Do not assign a damaged link for a small improvement attributable
        # to measurement noise. This margin is a heuristic, not a p-value.
        base = np.zeros(1)
        if np.linalg.norm(best.residual(base)[:-1]) <= threshold:
            _, zero = optical_refit(
                best, base, craft, None, frames, indices, accel_sigma, angle_sigma, fixed=True
            )
            if zero["joint_chi2"] <= score + 16:
                x, extra = base, zero
        error = float(np.linalg.norm(best.residual(x)[:-1]))
        if error > threshold or max(extra["joint_fit_rms_rad"], extra["joint_check_rms_rad"]) > max(
            2e-6, 5 * angle_sigma
        ):
            raise InsufficientEvidence("Free-body acceleration and optical displacement disagree")
        extra["joint_trials"] = len(reports)
    if refine and x[1] * SCALE >= 1:
        x, extra = optical_refit(best, x, craft, offset, frames, indices, accel_sigma, angle_sigma)
        error = float(np.linalg.norm(best.residual(x)[:-1]))
        if error > threshold:
            raise InsufficientEvidence("Accelerometer and optical motion disagree")
    holdout = float(np.linalg.norm(best.residual(x)[-1]))
    if holdout > threshold:
        raise InsufficientEvidence("Held-out accelerometer response disagrees")
    fraction = float(x[0]) if x[0] > 1e-6 else 0.0
    damage = (best.part, fraction) if fraction else None
    bare = Body(craft, damage=damage) if damage else models[best.missing]
    fixture, mass = Fixture(), 0.0
    if moving:
        fixture, mass, extra = interaction(bare, indices, pulses, frames, accel_sigma, position_sigma)
    elif visible:
        mass = float(x[1] * SCALE)
        if mass < 1:
            raise InsufficientEvidence("Unexcited object or unproved attachment")
        fixture = Fixture("rigid", "fore_r", offset)
        d = bare.d
        wrist = bare.m.body("fore_r").id
        for pic in frames[::4]:
            d.qpos[:3] = pic.base
            d.qpos[3:7] = pic.attitude
            d.qpos[7:] = pic.angles[indices]
            mj.mj_kinematics(bare.m, d)
            rel = d.xpos[wrist] + d.xmat[wrist].reshape(3, 3) @ offset - pic.target
            if np.linalg.norm(rel) > max(1e-4, 8 * position_sigma + 50 * angle_sigma):
                raise InsufficientEvidence("Unconfirmed rigid coupling")
    predicted = Body(craft, fixture, mass, damage=damage) if visible else bare
    state = estimate_state(frames, indices, contact=fixture.contact, smooth=bool(fixture.damping_Ns_m))
    predicted.reset(state)
    orientation = Rotation.from_quat(state.q[3:7], scalar_first=True)
    com_local = orientation.inv().apply(predicted.d.subtree_com[1] - state.q[:3])
    M, _ = predicted.dynamics(state)
    inertia_com = M[3:6, 3:6] - M[3:6, :3] @ np.linalg.solve(M[:3, :3], M[:3, 3:6])
    record = dict(
        missing=list(best.missing),
        part=best.part if fraction else None,
        loss_fraction=fraction,
        robot_mass_kg=float(bare.mass),
        loss_kg=float(nominal.mass - bare.mass),
        com_time_s=float(state.t),
        body_com_local_m=com_local.tolist(),
        system_com_world_m=predicted.d.subtree_com[0].tolist(),
        body_inertia_kg_m2=inertia_com.tolist(),
        additional_loss_resolved=bool(fraction),
        payload_kg=mass,
        interaction=fixture.kind,
        stiffness_N_m=fixture.stiffness_N_m,
        damping_Ns_m=fixture.damping_Ns_m,
        neutral_length_m=fixture.length_m,
        acceleration_residual_m_s2=error,
        held_out_accel_m_s2=holdout,
        threshold_m_s2=threshold,
        hypotheses=searched,
        prior_accepted=reused,
        fit_ms=(perf_counter() - start) * 1000,
        **extra,
    )
    return Estimate(predicted, indices, record)


def reconstruct(observations):
    """Repeat the estimate with just the calibration and recorded input channels."""
    from ...condition import checked, number
    from .sensors import Picture, Probe

    checked(observations, ("vehicle", "noise", "prior", "pulses", "frames", "travel"), "sensor history")
    if type(observations.get("travel", False)) is not bool:
        raise ValueError("Invalid observation model")
    pulses = [Probe.restore(p) for p in observations["pulses"]]
    frames = [Picture.restore(p) for p in observations["frames"]]
    noise = checked(observations["noise"], ("angle_rad", "accel_m_s2", "position_m"), "noise")
    noise = {k: number(v, k, 0.0) for k, v in noise.items()}
    return identify(
        observations["vehicle"],
        pulses,
        frames,
        prior=observations["prior"],
        travel=observations.get("travel", False),
        accel_sigma=noise.get("accel_m_s2", 0.0),
        position_sigma=noise.get("position_m", 0.0),
        angle_sigma=noise.get("angle_rad", 0.0),
    )
