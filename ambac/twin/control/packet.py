"""One local, immutable command slot for all hinges and nozzles of a body.

The wire exposes driven hinge speeds, valve forces and steerable directions.
The slot and fingerprint select the exact high-rate program. Never reconstruct
individual valve commands or RK4 references from rounded envelope values.
"""

from dataclasses import dataclass

import numpy as np

from .gate import ControlError, digest

MICRO = 1_000_000
WORD = 2**31 - 1


def frozen(array, shape):
    a = np.asarray(array, dtype=np.float64)
    if a.shape != shape or not np.isfinite(a).all():
        raise ControlError("Malformed actuator program")
    return np.frombuffer(a.tobytes(), dtype=np.float64).reshape(shape)


@dataclass(frozen=True)
class Motion:
    levels: np.ndarray
    ddq: np.ndarray
    q: np.ndarray | None = None
    dq: np.ndarray | None = None
    steering: np.ndarray | None = None
    directions: np.ndarray | None = None

    @classmethod
    def tracking(cls, rig, levels, ref, i, stride, directions=None):
        rows = slice(2 * i, 2 * (i + stride) + 1)
        shape = (2 * stride + 1, rig.m.nu)
        return cls(
            frozen(levels, (rig.ng,)),
            frozen(ref.ddq[rows], shape),
            frozen(ref.q[rows], shape),
            frozen(ref.dq[rows], shape),
            directions=(
                frozen(directions[rows], (2 * stride + 1, len(rig.steering.ids), 3))
                if directions is not None
                else None
            ),
        )

    @classmethod
    def feedback(cls, rig, cmd):
        drive = rig.swivel
        steering = None
        if drive:
            steering = frozen([drive.start, drive.end], (2, len(drive.ids), 2))
        return cls(frozen(cmd.levels, (rig.ng,)), frozen(cmd.ddq, (rig.m.nu,)), steering=steering)

    def export(self):
        data = {"levels_N": self.levels.tolist(), "ddq_rad_s2": self.ddq.tolist()}
        if self.q is not None:
            data.update(q_rad=self.q.tolist(), dq_rad_s=self.dq.tolist())
        if self.steering is not None:
            data["steering_coordinates"] = self.steering.tolist()
        if self.directions is not None:
            data["directions_xyz"] = self.directions.tolist()
        return data


def words(data):
    """Four non-negative i32 words tie the wire proposal to its exact local payload."""
    h = digest(data)
    return [int(h[i : i + 8], 16) & WORD for i in range(0, 32, 8)]


def capability(rig, vehicle):
    drive = rig.steering
    return dict(
        vehicle=vehicle,
        mass_kg=float(rig.mass),
        joint_names=[j.name for j in rig.table],
        limits_rad=rig.range.tolist(),
        velocities_rad_s=rig.speed.tolist(),
        efforts_Nm=rig.effort.tolist(),
        passive=rig.passive.tolist(),
        port_names=list(rig.names),
        valve_N=rig.caps.tolist(),
        usable=rig.usable.tolist(),
        auxiliary=rig.aux.tolist(),
        bank_N=float(rig.bank),
        steering=[] if not drive else [rig.names[i] for i in drive.ids],
        steering_rate_rad_s=[] if not drive else drive.rate.tolist(),
        steering_limit_deg=[]
        if not drive
        else (drive.half if rig.swivel else np.rad2deg(drive.half)).tolist(),
    )


def axes(rig, ticks, control_ms, *, emergency):
    def axis(name, unit, lo, hi, initial=0, step=None):
        return dict(name=name, unit=unit, min=lo, max=hi, initial=initial, max_step=step or hi - lo)

    result = [
        axis("slice", "tick", 0, ticks, step=1),
        axis("peak_valve", "ppm", 0, MICRO + 10),
        axis("aux_bank", "ppm", 0, MICRO + 10),
        axis("total", "cN", 0, max(1, int(np.ceil(100 * rig.caps.sum() * 1.00001)))),
    ]
    result.extend(axis(f"program{i}", "word31", 0, WORD) for i in range(4))
    for i in np.flatnonzero(~rig.passive):
        # Emergency recovery explicitly permits an initial overspeed. Its
        # non-growth check is applied to measured steps in InnerLoop.
        limit = WORD // 2 if emergency else int(np.ceil(rig.speed[i] * MICRO * 1.00001))
        result.append(axis(rig.table[i].name, "urad_s", -limit, limit))
    # No placeholder command for a permanently disabled port. Its availability
    # is still a measured input and the exact local slot must keep it at zero.
    for i in np.flatnonzero(rig.usable):
        limit = int(np.ceil(rig.caps[i] * 100 * 1.00001))
        result.append(axis("valve." + rig.names[i], "cN", 0, limit))
    if drive := rig.steering:
        start = drive.directions(drive.end) if rig.swivel else drive.directions(0.0)[0]
        for index, direction, rate in zip(drive.ids, start, drive.rate, strict=True):
            name = rig.names[index]
            step = int(np.ceil(rate * control_ms / 1000 * MICRO)) + 1
            for component, value in zip("xyz", direction, strict=True):
                result.append(
                    axis(
                        f"gimbal.{name}.{component}",
                        "ppm",
                        -MICRO,
                        MICRO,
                        round(float(value) * MICRO),
                        step,
                    )
                )
    if any(max(a["max"], a["max_step"]) > WORD for a in result):
        raise ControlError("Unsupported actuator integer range")
    return result


def velocities(dq, rig):
    return np.rint(dq[~rig.passive] * MICRO).astype(np.int64).tolist()


def proposal(motion, rig, measured, tick_s, seq, data, passive, disabled):
    levels = motion.levels
    if (levels < 0).any() or levels[~rig.usable].any() or (passive and levels.any()):
        raise ControlError("Unavailable or negative thrust")
    if any(levels[rig.names.index(name)] for name in disabled):
        raise ControlError("Disabled valve in proposal")
    fractions = np.divide(levels, rig.caps, where=rig.caps > 0, out=np.zeros_like(levels))
    peak = float(fractions.max())
    bank = float(levels[rig.aux].sum()) / max(1.0, rig.bank)
    if max(peak, bank) > 1.00001:
        raise ControlError("Thrust limit")
    directions = []
    if drive := rig.swivel:
        if motion.steering is None or not np.array_equal(motion.steering[0], drive.end):
            raise ControlError("Steering program starts at a different direction")
        delta = np.linalg.norm(motion.steering[1] - motion.steering[0], axis=1)
        if np.any(delta > drive.rate * tick_s + 1e-9):
            raise ControlError("Steering rate limit")
        directions = (
            np.rint(drive.directions(motion.steering[1]) * MICRO).astype(np.int32).ravel().tolist()
        )
    elif drive := rig.steering:
        trace = motion.directions
        if trace is None or not np.allclose(trace[0], rig.steering_axes, rtol=0, atol=1e-12):
            raise ControlError("Gimbal trace is discontinuous")
        nominal = drive.basis[:, :, 2]
        radius = 2 * np.sin(drive.half / 2)
        step = tick_s / (len(trace) - 1)
        if (
            not np.allclose(np.linalg.norm(trace, axis=-1), 1, rtol=0, atol=1e-9)
            or np.any(np.linalg.norm(trace - nominal, axis=-1) > radius + 1e-9)
            or np.any(np.linalg.norm(np.diff(trace, axis=0), axis=-1) > drive.rate * step + 1e-9)
        ):
            raise ControlError("Gimbal trace exceeds its envelope")
        directions = np.rint(trace[-1] * MICRO).astype(np.int32).ravel().tolist()
    if motion.q is None:
        terminal = measured + tick_s * motion.ddq
    else:
        if (
            np.any(motion.q < rig.range[0] - 1e-7)
            or np.any(motion.q > rig.range[1] + 1e-7)
            or np.any(abs(motion.dq) > rig.speed * 1.00001)
        ):
            raise ControlError("Invalid joint trajectory")
        terminal = motion.dq[-1]
    return [
        seq,
        round(peak * MICRO),
        round(bank * MICRO),
        round(float(levels.sum()) * 100),
        *words(data),
        *velocities(terminal, rig),
        *np.rint(levels[rig.usable] * 100).astype(np.int64).tolist(),
        *directions,
    ]


def torque_axes(names, caps):
    # The full command, in N m, stays in the local slot. dNm fits even for
    # the high-torque experimental hip and knee actuators.
    limits = np.ceil(caps * 10).astype(np.int64)
    if len(names) != len(limits) or np.any(limits <= 0) or 2 * max(limits) > WORD:
        raise ControlError("Unsupported torque actuator limits")
    channels = [
        dict(name=f"program{i}", unit="word31", min=0, max=WORD, initial=0, max_step=WORD)
        for i in range(4)
    ]
    for name, lim in zip(names, limits.tolist(), strict=True):
        channels.append(dict(name=name, unit="dNm", min=-lim, max=lim, initial=0, max_step=2 * lim))
    return channels


def torque_values(torque):
    return np.rint(torque * 10).astype(np.int64).tolist()
