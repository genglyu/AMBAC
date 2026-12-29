"""MuJoCo forward verification. Only joint torques and physical nozzle forces.

Outer loop updates the jet allocation at 25 Hz, with a zero-order hold. Inner
loop recomputes torque at RK4 stages and never writes positions or velocities.
"""

from dataclasses import asdict
from time import perf_counter

import mujoco as mj
import numpy as np

from ..dynamics import motor_effort
from ..simulate import _CALLBACK_LOCK
from ..spatial import rotation
from .common import G0, ISP
from .control.sensing import Observation
from .effort import Vehicle
from .path import Course, Path, schedule

PERIOD = 0.04
HOLD = 2.0
SETTLE = 3.0


class AllocationError(ValueError):
    """The requested instantaneous wrench could not be allocated."""


def norm(x):
    return np.linalg.norm(x, axis=-1)


def tracking(q, r):
    return np.rad2deg((rotation(q).inv() * r).magnitude())


class Motor:
    """Servos drive the joints at every RK4 stage against real jet loads."""

    def __init__(self, rig, ref, dt):
        self.rig = rig
        self.levels = np.zeros(rig.ng)
        self.dt = dt
        self.offset = 0.0
        self.mass = np.empty((rig.m.nv, rig.m.nv))
        self.total = np.zeros(10)
        self.weights = np.array([1.0, 2.0, 2.0, 1.0]) * dt / 6
        self.sub = 0
        self.effort_frac = 0.0
        self.motor_peaks = np.zeros(rig.m.nu)
        self.peak_watts = 0.0
        self.peak_rate = 0.0
        self.range_excess = 0.0
        self.low, self.high = rig.range
        self.step = 0
        self.joint_target = ref
        self.joint_start = 0
        self.frequency = 20.0
        self.steering = None
        self.moment_origin = None

    def __call__(self, m, d):
        if m.npair and d.nefc:
            # A smooth reference ceases to certify the trajectory at contact.
            # The state solver re-simulates from the measurement with the
            # compliant contact loop and records the actual impulse.
            raise ArithmeticError("Smooth path needs contact feedback")
        stage = self.sub
        self.sub += 1
        i = self.step * 2 + (0, 1, 1, 2)[stage]
        ref = self.joint_target
        k = i - self.joint_start
        if self.steering is not None:
            self.rig.steering_axes = self.steering[k]
        p, F = self.rig.fire(d, self.levels)
        omega = self.frequency
        acc = ref.ddq[k] + 2.0 * omega * (ref.dq[k] - d.qvel[6:]) + omega**2 * (ref.q[k] - d.qpos[7:])
        tau = motor_effort(m, d, acc, self.mass)
        d.ctrl[:] = tau
        self.effort_frac = max(self.effort_frac, float(np.max(abs(tau) / self.rig.effort, initial=0.0)))
        np.maximum(self.motor_peaks, abs(tau), out=self.motor_peaks)
        self.peak_rate = max(
            self.peak_rate, float(np.max(abs(d.qvel[6:]) / self.rig.speed, initial=0.0))
        )
        self.range_excess = max(
            self.range_excess,
            float((d.qpos[7:] - self.high).max(initial=0.0)),
            float((self.low - d.qpos[7:]).max(initial=0.0)),
        )
        # Stage quadrature for impulse, angular impulse and work.
        h = self.weights[stage]
        power = tau * d.qvel[6:]
        watts = float(np.maximum(power, 0.0).sum())
        self.peak_watts = max(self.peak_watts, watts)
        self.total[:3] += h * F.sum(0)
        origin = d.subtree_com[1] if self.moment_origin is None else self.moment_origin
        self.total[3:6] += h * np.cross(p - origin, F).sum(0)
        self.total[6] += h * power.sum()
        self.total[7] += h * watts
        self.total[8] += h * (d.qfrc_applied @ d.qvel)
        self.total[9] += h * self.levels.sum()
        if stage == 0:
            self.tau = tau.copy()


def servo(rig, frame, now, mid, *, reserve=1.0, permitted=None, minimum=None, allocator=None):
    R = rotation(frame.attitude)
    dr = R.inv() * now.R
    w = frame.omega
    alpha = mid.alpha + 10.0 * (dr.apply(now.w) - w) + 25.0 * dr.as_rotvec()
    # Advance the measured orientation by the reference increment to localize
    # the force at the middle of the upcoming hold, then correct COM errors.
    A = R * now.R.inv() * mid.R
    acc = mid.a + 16.0 * (now.p - frame.com) + 8.0 * (now.v - frame.velocity)
    x = rig.at(mid.q, mid.dq, mid.ddq, mid.w, alpha, A.inv().apply(acc))
    allocate = rig.allocate if allocator is None else allocator
    return allocate(x, reserve=reserve, permitted=permitted, minimum=minimum)[0]


def flight(
    rig,
    path,
    T,
    *,
    resolution=1,
    period=PERIOD,
    settle=SETTLE,
    coast=HOLD,
    preload=None,
    passive=False,
    reserve=1.0,
    gates=None,
    allocator=None,
    diagnostics=None,
    execution=None,
):
    """Continuous integration, followed by unpowered free drift. No resets.

    Forecasts use the numerical model alone. During execution only a committed
    interval can reach Motor, including during joint capture and pure AMBAC.
    """
    m = rig.m
    d = mj.MjData(m)
    dt = 0.01 / resolution
    m.opt.timestep = dt
    factors = np.array([T, period, settle, coast]) / dt
    if np.max(abs(factors - np.rint(factors))) > 1.0e-7:
        raise ValueError("Clock not aligned to integration grid")
    nr, stride, ns, nh = np.rint(factors).astype(int)
    cut = nr + ns
    if min(stride, nr) < 1 or cut % stride != 0:
        raise ValueError("Cutoff must be a control tick")
    jet_start = round(getattr(path, "jet_start", 0.0) / dt)
    jet_cut = round(getattr(path, "jet_cut", cut * dt) / dt)
    if not 0 <= jet_cut <= cut or jet_cut % stride:
        raise ValueError("Jet cutoff must align to the outer loop")
    count = cut + nh + 1
    pauses = [(round(a / dt), round(b / dt)) for a, b in getattr(path, "idle", ())]
    releases = {a for a, _ in pauses}
    resumes = {b for _, b in pauses}
    if any(not (0 < a < b < cut) or (not passive and a < jet_cut) for a, b in pauses):
        raise ValueError("A free-drift interval must follow jet cutoff")
    t = np.arange(count) * dt
    ref = path.sample(np.arange(2 * (count - 1) + 1) * (dt * 0.5), T)
    d.qpos[3:7] = ref.R[0].as_quat(scalar_first=True)
    d.qpos[7:] = ref.q[0]
    mj.mj_fwdPosition(m, d)
    d.qpos[:3] -= d.subtree_com[1]
    if preload is not None:
        preload(m, d)
    if gates is not None and gates.shape != (cut // stride, rig.ng):
        raise ValueError("Each valve needs an enable flag per control interval")
    motor = Motor(rig, ref, dt)
    if execution:
        from .control.packet import Motion

        if execution.tick_ns != round(period * 1e9) or any(a % stride or b % stride for a, b in pauses):
            raise ValueError("Flight phases must align to the granted clock")
        offset = execution.gate.now / 1e9
        motor.joint_target = None
    z = dict(t=t)
    steering = None
    if rig.steering is not None:
        steering = rig.steering.directions(np.arange(2 * (count - 1) + 1) * (dt * 0.5))
        z["gimbal"] = np.empty_like(steering[::2]) if execution else steering[::2]
        if execution:
            rig.steering_axes = steering[0]
        else:
            motor.steering = steering
    for name, size in [
        ("qpos", m.nq),
        ("qvel", m.nv),
        ("com", 3),
        ("velocity", 3),
        ("H", 3),
        ("tau", m.nu),
        ("u", rig.ng),
        ("integrals", 10),
        ("energy", 1),
        ("force", 3),
        ("moment", 3),
        ("com_body", 3),
    ]:
        z[name] = np.zeros((count, size))
    z["axes"] = np.empty((count, rig.ng, 3))
    times = []
    start = perf_counter()
    with _CALLBACK_LOCK:
        previous = mj.get_mjcb_control()
        try:
            mj.set_mjcb_control(motor)
            powered = True
            for i in range(count):
                if i == cut or i in releases:
                    powered = False
                    mj.set_mjcb_control(None)
                    d.ctrl.fill(0)
                    d.qfrc_applied.fill(0)
                    d.xfrc_applied.fill(0)
                    motor.levels = np.zeros(rig.ng)
                mj.mj_fwdPosition(m, d)
                if m.npair and d.nefc:
                    # No motor callback runs on an unpowered hold. A new
                    # contact or joint stop also invalidates that hold.
                    raise ArithmeticError("Smooth path needs contact feedback")
                mj.mj_fwdVelocity(m, d)
                mj.mj_subtreeVel(m, d)
                if i == jet_cut:
                    motor.levels = np.zeros(rig.ng)
                if i in resumes:
                    powered = True
                    mj.set_mjcb_control(motor)
                boundary = execution and i <= cut and i % stride == 0
                if boundary:
                    execution.boundary(offset + d.time)
                    if i < cut:
                        frame = execution.observe(d)
                    elif coast:
                        execution.finish()
                levels = motor.levels
                if jet_start <= i < jet_cut and i % stride == 0 and not passive:
                    if steering is not None:
                        measured_axes = rig.steering_axes
                        rig.steering_axes = steering[2 * i + stride]
                    a = perf_counter()
                    try:
                        levels = servo(
                            rig,
                            frame if boundary else Observation.read(d),
                            ref[2 * i],
                            ref[2 * i + stride],
                            reserve=reserve,
                            allocator=allocator,
                            permitted=gates[i // stride] if gates is not None else None,
                            minimum=path.minimum.get(i // stride) if hasattr(path, "minimum") else None,
                        )
                    except ValueError as e:
                        raise AllocationError(f"{rig.key} allocation failed at t={d.time:.4f}s") from e
                    finally:
                        if steering is not None:
                            rig.steering_axes = measured_axes
                    times.append(perf_counter() - a)
                if boundary and powered and i < cut:
                    motion = Motion.tracking(rig, levels, ref, i, stride, steering)
                    accepted = execution.dispatch(rig, motion, passive=passive)
                    motor.joint_target = accepted
                    motor.joint_start = 2 * i
                    motor.levels = accepted.levels
                    motor.steering = accepted.directions
                else:
                    motor.levels = levels
                z["qpos"][i] = d.qpos
                z["qvel"][i] = d.qvel
                z["com"][i] = c = d.subtree_com[1]
                z["com_body"][i] = d.xmat[1].reshape(3, 3).T @ (c - d.qpos[:3])
                z["velocity"][i] = d.subtree_linvel[1]
                z["H"][i] = d.subtree_angmom[1]
                z["u"][i] = motor.levels
                if steering is not None:
                    if execution:
                        # Read back the actual endpoint, including while released.
                        z["gimbal"][i] = rig.steering_axes
                    else:
                        rig.steering_axes = steering[2 * i]
                z["axes"][i] = rig.axes(d)
                F = z["axes"][i] * motor.levels[:, None]
                z["force"][i] = F.sum(0)
                z["moment"][i] = np.cross(d.site_xpos[rig.ids] - c, F).sum(0)
                z["integrals"][i] = motor.total
                mj.mj_fullM(m, d, motor.mass)
                z["energy"][i, 0] = 0.5 * d.qvel @ motor.mass @ d.qvel
                if i < count - 1:
                    motor.step = i
                    motor.sub = 0
                    mj.mj_step(m, d)
                    if powered:
                        if motor.sub != 4:
                            raise AssertionError("Expected four motor stages")
                        z["tau"][i] = motor.tau
            if np.any(d.warning.number) or abs(d.time - t[-1]) > 1.0e-7:
                raise ArithmeticError("MuJoCo rollout failed")
        finally:
            mj.set_mjcb_control(previous)
            rig.steering_axes = None
    z.update(
        p_cmd=ref.p[::2],
        v_cmd=ref.v[::2],
        r_cmd=ref.R[::2].as_quat(scalar_first=True),
        w_cmd=ref.w[::2],
        q_cmd=ref.q[::2],
    )
    if not all(np.isfinite(a).all() for a in z.values()):
        raise ArithmeticError("NaN in telemetry")
    summary = analyze(rig, z, cut, nr, motor, pauses)
    summary.update(
        sim_seconds=perf_counter() - start,
        period_s=period,
        step_s=dt,
        update_ms=float(1.0e3 * np.median(times)) if times else 0.0,
        p95_ms=float(1.0e3 * np.quantile(times, 0.95)) if times else 0.0,
    )
    if diagnostics is not None:
        diagnostics.update(motor_peak_Nm=motor.motor_peaks.copy())
    return z, summary


def analyze(rig, z, cut, route, motor, pauses=()):
    dt = z["t"][1]
    integral = z["integrals"]
    delta = z["com"] - z["p_cmd"]
    theta = tracking(z["qpos"][:, 3:7], rotation(z["r_cmd"]))
    impulses = z["u"][:cut].sum(0) * dt
    cost = {
        g: float(impulses[rig.groups == g].sum() / (ISP * G0))
        for g in ["main", "sole", "calf", "kit", "rcs"]
    }
    rate = norm(z["qvel"][:, 3:6])
    speed = norm(z["velocity"])
    arc = np.r_[0.0, np.cumsum(norm(np.diff(z["com"], axis=0)))]
    z["arc"] = arc
    P = rig.mass * (z["velocity"] - z["velocity"][0]) - integral[:, :3]
    H = z["H"] - z["H"][0] - integral[:, 3:6]
    E = z["energy"][:, 0] - z["energy"][0, 0] - integral[:, 6] - integral[:, 8]
    checks = []
    for a, b in [*pauses, (cut, len(z["t"]) - 1)]:
        if z["u"][a:b].any() or z["tau"][a:b].any():
            raise AssertionError("Powered hold")
        hold = slice(a, b + 1)
        checks.append(
            dict(
                start_s=float(z["t"][a]),
                end_s=float(z["t"][b]),
                hold_error_m=float(norm(delta[hold]).max()),
                hold_speed_m_s=float(speed[hold].max()),
                hold_error_deg=float(theta[hold].max()),
                hold_rate_deg_s=float(np.rad2deg(rate[hold].max())),
                joint_drift_deg=float(
                    np.rad2deg(abs(z["qpos"][hold, 7:] - z["qpos"][a, 7:]).max(initial=0.0))
                ),
                posture_change_deg=float(
                    np.rad2deg(abs(z["qpos"][a, 7:] - z["qpos"][0, 7:]).max(initial=0.0))
                ),
            )
        )
    miss, residual, err, omega, drift = (
        max(c[k] for c in checks)
        for k in (
            "hold_error_m",
            "hold_speed_m_s",
            "hold_error_deg",
            "hold_rate_deg_s",
            "joint_drift_deg",
        )
    )
    vals = z["qpos"][: cut + 1, 7:]
    margin = np.minimum(vals - rig.range[0], rig.range[1] - vals) / (rig.range[1] - rig.range[0])
    act = z["u"][:cut]
    use = np.divide(act, rig.caps, out=np.zeros_like(act), where=rig.caps > 0)
    ef = motor.effort_frac
    bank = act[:, rig.aux].sum(1).max() / max(1.0, rig.bank)
    load = max(use.max(), bank)
    if (act[:, ~rig.usable] > 0.001).any():
        raise AssertionError("Inactive jet fired")
    if max(ef, motor.peak_rate, load) > 1.000001 or motor.range_excess > 1.0e-7:
        raise AssertionError("Hardware limit")
    passed = miss <= 0.0001 and residual <= 1.0e-5 and max(err, omega, drift) <= 0.001
    return dict(
        key=rig.key,
        variant=rig.variant,
        route_s=float(z["t"][route]),
        total_s=float(z["t"][cut]),
        drift_s=float(z["t"][-1] - z["t"][cut]),
        distance_m=float(arc[cut]),
        position=z["com"][cut].tolist(),
        speed_m_s=float(speed.max()),
        peak_rate_deg_s=float(np.rad2deg(rate.max())),
        path_error_m=float(norm(delta[: cut + 1]).max()),
        path_error_deg=float(theta[: cut + 1].max()),
        hold_error_m=miss,
        hold_error_deg=err,
        hold_rate_deg_s=omega,
        hold_speed_m_s=residual,
        joint_drift_deg=drift,
        hold_pass=bool(passed),
        **(dict(coasts=checks) if pauses else {}),
        joint_error_deg=float(np.rad2deg(abs(z["qpos"][:, 7:] - z["q_cmd"]).max(initial=0.0))),
        torque_frac=ef,
        speed_frac=motor.peak_rate,
        jet_frac=float(load),
        reserve=float(margin.min(initial=1.0)),
        peak_power_kW=motor.peak_watts * 0.001,
        work_kJ=float(integral[-1, 7] * 0.001),
        fuel_kg=float(integral[-1, -1] / (ISP * G0)),
        by_group=cost,
        impulse_Ns=impulses.tolist(),
        peak_thrust_N=float(act.sum(1).max()),
        P_error_Ns=float(norm(P).max()),
        H_error_Nms=float(norm(H).max()),
        energy_error_J=float(abs(E).max()),
        limb_sweep_deg=np.rad2deg(np.ptp(vals, axis=0)).tolist(),
    )


def run(key, variant="native", course=None, *, T=None, blocked=(), resolution=1):
    course = course or Course()
    rig = Vehicle(key, variant, blocked)
    path = Path(key, course)
    if T is None:
        T = schedule(rig, path)
    z, s = flight(rig, path, T, resolution=resolution)
    s.update(course=asdict(course), gates_s=(path.gates * T).tolist(), blocked=list(blocked))
    return z, s
