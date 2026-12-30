"""Independent torque-driven MuJoCo checks, including closure and free drift."""

import numpy as np
from scipy.spatial.transform import Rotation

from ...common import G0, ISP
from ...flight import flight
from ...ms_aperture import fired, replay
from ...ms_comparison import ASSETS, scenario
from ...ms_trim_mesh import mesh
from ..coupled.command import Reference
from .plant import HORIZON
from .shoot import validate


def forward(a, program, locked, res):
    validate(a, program, locked)
    if res not in (12, 24):
        raise ValueError("Unknown integration frequency")
    req, r, T = a.request, a.rig, HORIZON
    path = Reference(program, a.check, req.target)
    peak = {}
    z, s = flight(
        r,
        path,
        T,
        resolution=res,
        settle=0,
        preload=a.check.x.load,
        allocator=path.allocate,
        diagnostics=peak,
    )
    coast = z["t"] >= T - 1e-8
    if (
        not np.array_equal(z["qpos"][0], a.check.x.pos)
        or np.any(z["qvel"][0])
        or abs(s["total_s"] - T) > 1e-8
        or abs(s["drift_s"] - 2) > 1e-8
        or z["u"][coast].any()
        or z["tau"][coast].any()
        or not np.array_equal(z["u"][~coast], np.repeat(path.series, 4 * res, axis=0))
    ):
        raise ArithmeticError("Unexpected start, valve levels, cutoff or coast")
    q = z["qpos"][:, 7:-3]
    v = z["qvel"][:, 6:]
    spin = v[:, -3:]
    error = np.rad2deg(
        (req.target.inv() * Rotation.from_quat(z["qpos"][coast, 3:7], scalar_first=True)).magnitude()
    ).max()
    closure = np.rad2deg(abs(q[coast] - q[0]).max())
    rest = np.rad2deg(abs(v[coast]).max())
    sweep = np.rad2deg(np.ptp(q, axis=0)).max()
    if not s["hold_pass"] or s["path_error_m"] > 1e-4 or max(error, closure, rest) > 0.001:
        raise ArithmeticError(f"Coast out of tolerance {error=:.4g} {closure=:.4g} {rest=:.4g}")
    if (
        locked
        and sweep > 1e-6
        or not a.fraction
        and abs(spin).max() > 1e-8
        or max(s["P_error_Ns"], s["H_error_Nms"]) > 0.002
        or s["reserve"] < 0.01 - 1e-6
        or s["jet_frac"] > 0.990001
        or s["peak_thrust_N"] > scenario(a.name)[2] * G0 + 1e-3
    ):
        raise ArithmeticError("Motion, momentum, reserve or hardware check")
    if not req.craft.audit(q, fired(z["u"]))["passed"]:
        raise ArithmeticError("Envelope intersection")
    if s["peak_thrust_N"] > 0:
        test = replay(req.craft.plant, mesh(ASSETS, a.name), z | dict(qpos=z["qpos"][:, :-3]), [])
        if not test["measured_clear"] or not test["supplement_clear"]:
            raise ArithmeticError("Exhaust interception")
    impulse = float(sum(s["impulse_Ns"]))
    if not np.isclose(impulse, s["fuel_kg"] * (G0 * ISP), rtol=1e-8, atol=1e-7):
        raise ArithmeticError("Inconsistent impulse accounting")
    watts = np.maximum(z["tau"] * v, 0)
    work = watts.sum(0) * s["step_s"] / 1000
    wheel_fraction = np.max(abs(spin) / r.speed[-3:])
    row = dict(
        samples=len(coast),
        time_s=T,
        scalar_Ns=impulse,
        rcs_Ns=float(np.array(s["impulse_Ns"])[r.aux].sum()),
        kg_2000=impulse / (G0 * 2000),
        error_deg=float(error),
        sweep_deg=float(sweep),
        return_deg=float(closure),
        rest_deg_s=float(rest),
        wheel_use=float(wheel_fraction),
        wheel_torque_use=float(max(peak["motor_peak_Nm"][-3:] / r.effort[-3:])),
        limb_sample_kJ=float(sum(work[:-3])),
        wheel_sample_kJ=float(sum(work[-3:])),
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
                "peak_rate_deg_s",
            )
        },
    )
    if not all(np.isfinite(v) and v >= 0 for v in row.values()):
        raise ArithmeticError("Nonphysical reading")
    return row, z


def verify(a, program, locked):
    low, _ = forward(a, program, locked, 12)
    high, z = forward(a, program, locked, 24)
    for field in ("scalar_Ns", "work_kJ", "torque_frac", "sweep_deg"):
        if not np.isclose(low[field], high[field], rtol=1e-3, atol=1e-5):
            raise ArithmeticError(f"Resolution sensitivity in {field}")
    return [low, high], z
