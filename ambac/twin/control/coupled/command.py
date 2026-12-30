"""Replay a fixed sequence of held valve levels and joint accelerations.

Only the ordinary joint torque loop sees measured joint states. The nozzle
program is open loop. Hull and COM references are diagnostics, never commands.
"""

from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from ...common import G0, ISP
from ...flight import PERIOD, flight
from ...ms_aperture import fired, replay
from ...ms_comparison import ASSETS, scenario
from ...ms_trim_mesh import mesh
from ...path import Ref
from .correct import factors
from .transcribe import curve, profile


@dataclass
class Program:
    # Rows are ordered by physical motor / nozzle. Include disabled channels at zero.
    ticks: np.ndarray
    ddq: np.ndarray
    levels: np.ndarray

    @classmethod
    def from_proposal(cls, plan, rig, ids):
        ticks = np.rint(plan.dt / PERIOD).astype(int)
        if np.max(np.abs(plan.dt - PERIOD * ticks)) > 1.0e-6:
            raise ValueError("Unaligned control blocks")
        full = np.zeros((rig.ng, len(ticks)))
        full[ids] = plan.force
        return cls(ticks, plan.accel, full)

    @property
    def seconds(self):
        return round(int(self.ticks.sum()) * PERIOD, 8)

    def export(self):
        return dict(
            ticks=self.ticks.tolist(), accel_rad_s2=self.ddq.tolist(), valves_N=self.levels.tolist()
        )

    @classmethod
    def read(cls, values):
        if not isinstance(values["ticks"], list) or not all(type(t) is int for t in values["ticks"]):
            raise ValueError("Integer block lengths required")
        return cls(*(np.asarray(values[x]) for x in ("ticks", "accel_rad_s2", "valves_N")))

    def validate(self, rig, mode):
        n = len(self.ticks)
        if (
            not 1 <= n <= 40
            or self.ticks.shape != (n,)
            or self.ticks.dtype.kind not in "iu"
            or self.ticks.min() < 1
            or self.ticks.max() > 2250
            or self.seconds > 90
            or self.ddq.shape != (rig.m.nu, n + 1)
            or self.levels.shape != (rig.ng, n)
            or not np.isfinite(self.ddq).all()
            or not np.isfinite(self.levels).all()
            or np.any(self.ddq[:, [0, -1]])
            or mode not in ("jets", "limbs", "both")
        ):
            raise ValueError("Invalid program")
        if (
            np.any(self.levels < 0)
            or np.any(self.levels[~rig.usable])
            or np.any(self.levels > 0.99 * rig.caps[:, None] + 1.0e-6)
            or np.any(self.levels[rig.aux].sum(0) > 0.99 * rig.bank + 1.0e-6)
        ):
            raise ValueError("Valve or manifold limit")
        if mode == "jets" and self.ddq.any() or mode == "limbs" and self.levels.any():
            raise ValueError("Wrong actuation set")
        _, v, _ = factors(self.ticks * PERIOD)
        if np.max(abs(self.ddq @ v[-1])) > 1.0e-8:
            raise ValueError("Reference does not finish at rest")


class Reference:
    def __init__(self, program, check, target):
        self.program = program
        self.stamps = np.r_[0, np.cumsum(program.ticks)] * PERIOD
        Q, V, _ = factors(program.ticks * PERIOD)
        self.q = check.x.q[None, :] + Q @ program.ddq.T
        self.v = V @ program.ddq.T
        self.a = program.ddq.T
        self.start = check.x.R
        self.origin = check.x.com
        self.rv = (self.start.inv() * target).as_rotvec()
        self.series = np.repeat(program.levels.T, program.ticks, axis=0)
        self.cursor = 0

    def stretch_unpowered(self, ticks):
        """Uniformly dilate a pure joint motion, preserving its geometric path.

        Internal acceleration knots may be between outer-loop ticks. There are
        no valve transitions. The new cutoff must still be on the outer clock.
        """
        if (
            type(ticks) is not int
            or not self.program.ticks.sum() <= ticks <= 2250
            or self.program.levels.any()
            or self.cursor
        ):
            raise ValueError("Invalid passive time dilation")
        scale = ticks / self.program.ticks.sum()
        self.stamps = np.r_[0, np.cumsum(self.program.ticks)] * (PERIOD * scale)
        _, V, _ = factors(self.program.ticks * PERIOD)
        self.v = (V @ self.program.ddq.T) / scale
        self.a = self.program.ddq.T / scale**2
        self.series = np.zeros((ticks, self.series.shape[1]))

    def allocate(self, *_args, **_kwargs):
        # Scheduled on the physical controller clock. servo's desired
        # instantaneous wrench plays no part in this experiment.
        levels = self.series[self.cursor]
        self.cursor += 1
        return levels, 0.0

    def sample(self, t, T):
        k = np.searchsorted(self.stamps[1:-1], t, side="right")
        dt = np.diff(self.stamps)[k, None]
        s = np.minimum(1, (t - self.stamps[k])[:, None] / dt)
        q, v, a = curve(self.q[k], self.v[k], self.a[k], self.a[k + 1], dt, s)
        z = np.zeros((len(t), 3))
        R = self.start * Rotation.from_rotvec(profile(np.clip(t / T, 0, 1))[:, None] * self.rv)
        return Ref(z + self.origin, z, z, R, z, z, q, v, a)


def forward(key, case, mode, program, res, *, power_kw=None, com_limit=0.0001, passive_ticks=None):
    req, ch, c = case
    r = c.rig
    program.validate(r, mode)
    motion = Reference(program, ch, req.target)
    T = program.seconds
    if passive_ticks is not None:
        if mode != "limbs":
            raise ValueError("Dilation is only defined for a closed valve program")
        motion.stretch_unpowered(passive_ticks)
        T = round(passive_ticks * PERIOD, 8)
    z, s = flight(
        r,
        motion,
        T,
        resolution=res,
        settle=0,
        preload=ch.x.load,
        passive=mode == "limbs",
        allocator=motion.allocate,
    )
    hold = z["t"] >= T - 1.0e-8
    live = ~hold
    if (
        s["drift_s"] < 2 - 1.0e-8
        or not np.isclose(s["total_s"], T, atol=1.0e-10, rtol=0)
        or not np.allclose(ch.x.pos, z["qpos"][0], atol=1e-10, rtol=0)
        or not np.array_equal(ch.x.vel, z["qvel"][0])
        or z["u"][hold].any()
        or z["tau"][hold].any()
        or not np.array_equal(z["u"][live], np.repeat(motion.series, 4 * res, axis=0))
    ):
        raise ArithmeticError("Unexpected start, command, cutoff or coast")
    error = np.rad2deg(
        (req.target.inv() * Rotation.from_quat(z["qpos"][hold, 3:7], scalar_first=True)).magnitude()
    ).max()
    if not s["hold_pass"] or error > 0.001:
        raise ArithmeticError("Free coast out of tolerance")
    if max(s["P_error_Ns"], s["H_error_Nms"]) > 0.002 or s["reserve"] < 0.01 - 1e-6:
        raise ArithmeticError("Momentum or joint margin")
    if s["peak_thrust_N"] > scenario(key)[2] * G0 + 0.001 or s["jet_frac"] > 0.990001:
        raise ArithmeticError("Supply limit")
    if power_kw is not None and s["peak_power_kW"] > power_kw + 1e-6:
        raise ArithmeticError("Power budget")
    if s["path_error_m"] > com_limit:
        raise ArithmeticError("COM excursion")
    moved = np.max(s["limb_sweep_deg"])
    if mode == "jets" and moved > 1e-6:
        raise ArithmeticError("Unexpected articulation")
    geom = req.craft.audit(z["qpos"][:, 7:], fired(z["u"]))
    if not geom["passed"]:
        raise ArithmeticError("Envelope intersection")
    if s["peak_thrust_N"] > 0:
        audit = replay(req.craft.plant, mesh(ASSETS, key), z, [])
        if not audit["measured_clear"] or not audit["supplement_clear"]:
            raise ArithmeticError("Exhaust intercepted")
    impulse = sum(s["impulse_Ns"])
    if not np.isclose(impulse, s["fuel_kg"] * (G0 * ISP), rtol=1.0e-8, atol=1.0e-7):
        raise ArithmeticError("Disagreement in impulse accounting")
    row = dict(
        time_s=T,
        error_deg=float(error),
        scalar_Ns=impulse,
        kg_2000=impulse / (G0 * 2000),
        sweep_deg=float(moved),
        samples=len(hold),
        **{
            k: s[k]
            for k in (
                "step_s",
                "drift_s",
                "path_error_m",
                "hold_error_m",
                "hold_speed_m_s",
                "hold_rate_deg_s",
                "joint_drift_deg",
                "torque_frac",
                "speed_frac",
                "jet_frac",
                "reserve",
                "peak_power_kW",
                "work_kJ",
                "peak_thrust_N",
                "P_error_Ns",
                "H_error_Nms",
            )
        },
    )
    return row, z


def verify(key, case, mode, program, **limits):
    a, _ = forward(key, case, mode, program, 12, **limits)
    b, z = forward(key, case, mode, program, 24, **limits)
    if not all(
        np.isclose(a[k], b[k], rtol=1.0e-3, atol=1.0e-5) for k in ("scalar_Ns", "work_kJ", "torque_frac")
    ):
        raise ArithmeticError("Resolution sensitivity")
    return [a, b], z
