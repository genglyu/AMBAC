"""Independent readings from the simulated instruments, in the world frame.

Both the online verifier and the offline archive checker use the same limits.
Neither the controller's stop flag nor the final pose is a success certificate.
"""

from dataclasses import dataclass, field

import numpy as np
from scipy.spatial.transform import Rotation

from ..common import HOLD

CRITERION = "ambac.coast.v1"
LIMITS = {
    "target": {"target_error_deg": 0.001, "hold_speed_m_s": 1e-5},
    "constraints": {"hold_rate_deg_s": 0.001, "joint_drift_deg": 0.001, "hold_position_m": 1e-4},
    "history": {"P_error_Ns": 0.002, "H_error_Nms": 0.002, "jet_frac": 1.00001, "torque_frac": 1.00001},
}


@dataclass
class Findings:
    failed: list[str] = field(default_factory=list)
    missing: list[str] = field(default_factory=list)
    metrics: dict = field(default_factory=dict)

    def require(self, section, name, condition):
        if condition is None:
            self.missing.append(f"{section}.{name}")
        elif not condition:
            self.failed.append(f"{section}.{name}")

    def check(self, values, label="", *, omit=()):
        for section, limits in LIMITS.items():
            for key, upper in limits.items():
                if key in omit:
                    continue
                v = values.get(key)
                known = type(v) in (float, int) and np.isfinite(v)
                strict = key in ("P_error_Ns", "H_error_Nms")
                passed = known and (0 <= v < upper if strict else 0 <= v <= upper)
                self.require(section, label + key, passed if known else None)
                if known:
                    self.metrics[label + key] = v

    def grades(self):
        def grade(section):
            if any(k.startswith(section + ".") for k in self.failed):
                return "fail"
            if any(k.startswith(section + ".") for k in self.missing):
                return "unknown"
            return "pass"

        return {k: grade(k) for k in LIMITS}

    def report(self):
        grades = self.grades()
        result = "failure" if self.failed else "unknown" if self.missing else "success"
        return dict(
            outcome=result, grades=grades, failed=self.failed, missing=self.missing, metrics=self.metrics
        )


def peak(vectors):
    return float(np.linalg.norm(vectors, axis=1).max())


def readings(z, goal, cutoff_s, step_s, mass_kg, *, capture_s=0.0, capture_step_s=0.0):
    """Reconstruct the full unpowered interval, including its first and last sample.

    A braking prefix can have a different integration grid. Attitude is wxyz,
    body angular velocity in the flight record is rad/s. Translation is relative
    to the requested cruise velocity, not relative to a stationary lab.
    """
    t = z["t"]
    if not all(
        np.isfinite(z[k]).all()
        for k in ("t", "com", "velocity", "qpos", "qvel", "u", "tau", "H", "integrals")
    ):
        raise ValueError("Nonfinite instrument readings")
    if (
        step_s <= 0
        or cutoff_s < capture_s
        or capture_s < 0
        or mass_kg <= 0
        or (capture_s and capture_step_s <= 0)
    ):
        raise ValueError("Invalid grid or mass")
    prefix = round(capture_s / capture_step_s) if capture_s else 0
    cut = prefix + round((cutoff_s - capture_s) / step_s)
    count = cut + round(HOLD / step_s) + 1
    if len(t) != count or any(
        len(z[k]) != count for k in ("com", "velocity", "qpos", "qvel", "u", "tau", "H", "integrals")
    ):
        raise ValueError("Incomplete trajectory")
    if (
        abs(t[0]) > 1e-10
        or abs(t[cut] - cutoff_s) > 1e-9
        or abs(t[-1] - cutoff_s - HOLD) > 1e-9
        or not np.allclose(np.diff(t[: prefix + 1]), capture_step_s, rtol=0, atol=1e-10)
        or not np.allclose(np.diff(t[prefix:]), step_s, rtol=0, atol=1e-10)
    ):
        raise ValueError("Discontinuous instrument clock")
    measured = coast_readings(z, goal, cut, count - 1)
    impulse = z["integrals"]
    measured.update(
        P_error_Ns=peak(mass_kg * (z["velocity"] - z["velocity"][0]) - impulse[:, :3]),
        H_error_Nms=peak(z["H"] - z["H"][0] - impulse[:, 3:6]),
    )
    return measured


def coast_readings(z, goal, start, end):
    """State includes both endpoints. Controls at resumption belong to the next interval."""
    window = slice(start, end + 1)
    commands = slice(start, end if end + 1 < len(z["t"]) else end + 1)
    q = z["qpos"][window]
    if not np.allclose(np.linalg.norm(q[:, 3:7], axis=1), 1, rtol=0, atol=1e-6):
        raise ValueError("Non-unit base attitude")
    target = Rotation.from_quat(goal["attitude_wxyz"], scalar_first=True)
    actual = Rotation.from_quat(q[:, 3:7], scalar_first=True)
    cruise = np.asarray(goal["velocity_m_s"])
    origin = goal.get("com_m", z["com"][start])
    offset = z["com"][window] - origin - (z["t"][window] - z["t"][start])[:, None] * cruise
    return dict(
        coast_samples=len(q),
        unpowered=not (z["u"][commands].any() or z["tau"][commands].any()),
        target_error_deg=float(np.rad2deg((target.inv() * actual).magnitude().max())),
        hold_rate_deg_s=float(np.rad2deg(peak(z["qvel"][window, 3:6]))),
        joint_drift_deg=float(np.rad2deg(abs(q[:, 7:] - q[0, 7:]).max(initial=0.0))),
        hold_speed_m_s=peak(z["velocity"][window] - cruise),
        hold_position_m=peak(offset),
    )


def assess(z, request, metrics, rig, *, capture_step_s=0.0):
    """Called only after native integration, geometry, load and budget checks."""
    f = Findings()
    r = readings(
        z,
        request["goal"],
        metrics["time_s"],
        metrics["step_s"],
        rig.mass,
        capture_s=metrics.get("capture_s", 0.0),
        capture_step_s=capture_step_s,
    )
    f.require("history", "unpowered", r["unpowered"])
    f.require("history", "passive_motors", not z["tau"][:, rig.passive].any())
    f.require("history", "disabled_valves", not z["u"][:, ~rig.usable].any())
    if request["options"]["mode"] == "ambac":
        f.require("history", "no_thrust", not z["u"].any())
    if request["options"].get("search") == "spline":
        bounds = request["options"]["bounds"]
        limit = bounds.get("peak_power_kW", np.inf)
        sample = float(np.maximum(0.0, z["tau"] * z["qvel"][:, 6:]).sum(axis=1).max() / 1000)
        peak_power = metrics.get("peak_power_kW")
        if (
            peak_power is None
            or not np.isfinite(peak_power)
            or peak_power < 0
            or not np.isfinite(sample)
        ):
            f.require("history", "peak_power", None)
        else:
            power = max(peak_power, sample)
            f.metrics["peak_power_kW"] = power
            f.require("history", "peak_power", power <= limit + 1e-8)
        angles = z["qpos"][:, 7:]
        if request["options"].get("closed"):
            # Spline trials are admitted only at rest, without a braking prefix.
            coast = angles[-r["coast_samples"] :]
            error = float(np.rad2deg(abs(coast - angles[0]).max()))
            f.metrics["return_error_deg"] = error
            f.require("target", "joint_return", error <= 0.001)
            count = request["options"].get("cycles", 1)
            if count > 1:
                # Infer the requested intermediate frames from the task.
                # Do not trust the cycle duration or rotation saved by the planner.
                last = len(angles) - r["coast_samples"]
                f.require("history", "cycle_clock", last % count == 0 and last > 0)
                k = np.arange(1, count)
                t = k * (last // count)
                start = Rotation.from_quat(request["state"]["attitude_wxyz"], scalar_first=True)
                end = Rotation.from_quat(request["goal"]["attitude_wxyz"], scalar_first=True)
                from .model import cycle_vector

                ref = start * Rotation.from_rotvec(cycle_vector(start.inv() * end, count) * k[:, None])
                actual = Rotation.from_quat(z["qpos"][t, 3:7], scalar_first=True)
                for name, value in (
                    ("cycle_error_deg", (ref.inv() * actual).magnitude().max()),
                    ("cycle_joint_deg", abs(angles[t] - angles[0]).max()),
                    ("cycle_spin_deg_s", peak(z["qvel"][t, 3:6])),
                ):
                    value = float(np.rad2deg(value))
                    f.metrics[name] = value
                    f.require("target", name, value <= 0.001)
        lo, hi = rig.range
        margin = float((np.minimum(angles - lo, hi - angles) / (hi - lo)).min())
        f.metrics["path_margin"] = margin
        required = max(0.01, bounds.get("min_margin", 0))
        f.require("history", "path_margin", margin >= required - 1.0e-6)
        axes = request["state"].get("nozzle_axes")
        if axes is not None:
            f.require(
                "history",
                "fixed_axes",
                None
                if "gimbal" not in z
                else np.isfinite(z["gimbal"]).all()
                and z["gimbal"].shape == (len(angles), len(axes), 3)
                and (z["gimbal"] == np.array(list(axes.values()))).all(),
            )
    if "failed" in z:
        f.require("history", "failed_valves", not z["u"][z["failed"]].any())
    if not request["options"]["emergency"]:
        f.require("history", "joint_speed", (abs(z["qvel"][:, 6:]) <= rig.speed * 1.00001).all())
    load = np.divide(z["u"], rig.caps, out=np.zeros_like(z["u"]), where=rig.caps > 0)
    # Instrument samples cover the saved grid. Native maxima include all RK
    # stages between samples. Either source can disqualify the run.
    r["jet_frac"] = float(
        max(
            load.max(),
            z["u"][:, rig.aux].sum(1).max() / max(rig.bank, 1),
            metrics.get("jet_frac", metrics.get("peak_jet", 0)),
        )
    )
    r["torque_frac"] = float(
        max(
            (abs(z["tau"]) / rig.effort).max(initial=0.0),
            metrics.get("torque_frac", metrics.get("peak_torque", 0)),
        )
    )
    f.check(r)
    f.metrics.update(coast_samples=r["coast_samples"], unpowered=r["unpowered"])
    return f
