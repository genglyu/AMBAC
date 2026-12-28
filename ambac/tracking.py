"""Sampled attitude feedback for the floating 16-axis model with hidden payloads.

The outer loop receives delayed samples of orientation and joint encoders.
The inner computed-torque loop receives current encoders, but its plant model
always has the nominal inertias. No mass or COM telemetry enters either loop.
"""

import argparse
from dataclasses import asdict, dataclass, replace
from pathlib import Path
from time import perf_counter_ns

import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

from .constrained import Separation
from .continuation import HI, LO, WIDTHS, Segment
from .course import read
from .flight import FlightController, fly
from .origin import Layout, dexterous
from .origin_controls import DEST
from .origin_study import write_json
from .retarget import AXES, target_vector
from .spatial import Connection, integrate, quaternion, rotation

OUT = DEST / "tracking"
# Wall-clock units of the simulated measurement/command schedule.
STEP_MS = 2
SAMPLE_MS = 40
NOMINAL_MS = 3200
SWITCH_MS = 1120
SETTLE_MS = 320
LAYOUTS = {
    "rated": Layout(),
    "light": Layout(shield=1500),
    "heavy": Layout(shield=4500),
    "tool": Layout(tool=2700),
    "pack": Layout(pack=5800),
    "shins": Layout(leg_share=0.6),
    "arms": Layout(limb_scale=1.12),
    "core": Layout(limb_scale=0.88),
    "actual": Layout(shield=3900, tool=1850, leg_share=0.49, pack=3200, gross=61250),
}

FIXED = tuple(LAYOUTS)


def hidden_layouts(seed=71829, count=24):
    """Unseen mass partitions, independent of the measurement noise."""
    r = np.random.default_rng(seed)
    return {
        f"random{i:02d}": Layout(
            shield=r.uniform(2000.0, 4000.0),
            tool=r.uniform(1100.0, 1900.0),
            leg_share=r.uniform(0.25, 0.48),
            limb_scale=r.uniform(0.92, 1.08),
            pack=r.uniform(2800.0, 4800.0),
            gross=r.uniform(58600.0, 61400.0),
        )
        for i in range(count)
    }


LAYOUTS.update(hidden_layouts())


@dataclass(frozen=True)
class Trial:
    load: str = "heavy"
    delay_ms: int = 80
    noise_deg: float = 0.0
    seed: int = 0
    offset_deg: float = 0.0
    axis: str = "diag"
    extra_ms: int = 800
    average: bool = False
    feedback: bool = True
    refine: int = 1

    @property
    def target_ms(self):
        return NOMINAL_MS + self.extra_ms

    @property
    def name(self):
        lead = "track" if self.feedback else "blind"
        suffix = f"_{self.axis}{self.offset_deg:g}" if self.offset_deg else ""
        if self.noise_deg:
            suffix += f"_n{round(1e4 * self.noise_deg)}_{self.seed}"
        if self.average:
            suffix += "_avg"
        if self.refine > 1:
            suffix += f"_x{self.refine}"
        return f"{lead}_{self.load}_{self.delay_ms}_{self.extra_ms}" + suffix


def schedule(n, seconds):
    s = np.linspace(0.0, 1.0, n + 1)
    return np.stack(
        [
            s**3 * (10 + s * (-15 + 6 * s)),
            30 * s * s * (1 - s) ** 2 / seconds,
            60 * s * (1 - s) * (1 - 2 * s) / seconds**2,
        ]
    )


class Guidance:
    """Predict the terminal attitude, then add a C² correction to future commands."""

    def __init__(self, nominal, raw, target, task, steps):
        self.mech = Connection(nominal)
        self.raw = raw
        self.target = target
        self.task = task
        self.end = steps
        self.ms = STEP_MS / task.refine
        self.interval = round(SAMPLE_MS / self.ms)
        self.delay = round(task.delay_ms / self.ms)
        self.measurements = {}
        self.history = []
        self.rng = np.random.default_rng(task.seed)
        self.guard = Separation(nominal, basis=np.ones((1, 1)), margin=0.051, terminal=0.103)
        self.drive = np.tile([0.65, 0.8, 0.46, 1.0], 4)
        self.rx = round(SWITCH_MS / self.ms)
        self.latest = self.end - 4 * self.interval
        self.prior = None
        self.sample_count = 0

    def predict(self, ref, index, sample):
        # Only measured pose and the already committed joint instructions.
        # Two subintervals per 40 ms control cycle for Lie integration.
        q, v = ref[:2, 2 * index : 2 * self.end + 1 : self.interval]
        t = (self.end - index) * self.ms / 1000.0
        model = self.mech.matrices(q)
        A = -np.linalg.solve(model[:, :, :3], model[:, :, 3:])
        w = (A @ v[..., None])[..., 0]
        # Restore the small mismatch between actual and commanded joints at
        # the delayed measurement, to first order in joint tracking error.
        inc = Rotation.from_rotvec(A[0] @ (q[0] - sample[4:]))
        end = rotation(sample[:4]) * inc * integrate(t * w)
        return end, A[-1]

    def update(self, step, current, ref):
        # A full sample period is reserved for computation. The earliest
        # modification of the original reference starts one tick from now.
        issue = step + self.interval
        if not self.task.feedback or step % self.interval or issue > self.latest:
            return
        self.measurements[step] = current.copy()
        index = step - self.delay
        if index < 0:
            return
        start = perf_counter_ns()
        sample = self.measurements.pop(index)
        if self.task.noise_deg:
            eps = self.rng.normal(size=3) * np.deg2rad(self.task.noise_deg)
            sample[:4] = quaternion(rotation(sample[:4]) * Rotation.from_rotvec(eps))
        estimated, A = self.predict(ref, index, sample)
        if self.task.average and step >= self.latest - 5 * self.interval:
            # Combine estimates of the same future attitude rather than averaging
            # raw delayed orientations from a rotating platform. Carry forward
            # the rotation predicted from the previous control update.
            self.sample_count += 1
            if self.prior is not None:
                increment = (self.prior.inv() * estimated).as_rotvec() / self.sample_count
                estimated = self.prior * Rotation.from_rotvec(increment)
        commanded = self.target if step >= self.rx else self.raw
        error = (estimated.inv() * commanded).as_rotvec()
        # Weighted right inverse of the local angular mechanical connection.
        # All subsequent measurements see the full set of pending corrections.
        weights = self.drive
        B = A.T * weights[:, None]
        delta = 0.78 * B @ np.linalg.solve(A @ B + np.eye(3) * 1e-6, error)
        span = min(
            self.end - issue,
            max(self.interval * 4, round(0.70 * (self.end - issue) / self.interval) * self.interval),
        )
        seconds = span * self.ms / 1000.0
        change = min(0.04, 0.08 * seconds**2)
        gain = min(1.0, change / max(abs(delta).max(), 1.0e-15))
        j = 2 * issue
        until = 2 * (issue + span)
        h = schedule(until - j, seconds)
        if max(abs(delta)) > 1.0e-5:
            # Guard predicted inter-link distances at 40 ms intervals.
            # Subsequent control cycles refresh the local normal planes.
            poses = ref[0, j : 2 * self.end + 1 : 2 * self.interval]
            baseline = h[0, :: 2 * self.interval]
            fraction = np.pad(baseline, (0, len(poses) - len(baseline)), constant_values=1.0)
            guard = self.guard
            guard.basis = fraction[:, None]
            guard.offset = poses
            guard.last = None
            gap, L = guard.update(np.zeros((1, len(delta))))
            lo = np.max((LO + 0.0001 - poses[1:]) / fraction[1:, None], axis=0)
            hi = np.min((HI - 0.0001 - poses[1:]) / fraction[1:, None], axis=0)
            lo = np.maximum.reduce([lo, LO + 0.105 * WIDTHS - poses[-1], np.full_like(delta, -change)])
            hi = np.minimum.reduce([hi, HI - 0.105 * WIDTHS - poses[-1], np.full_like(delta, change)])
            # Ask to recover part of a depleted planning margin. A correction
            # cannot repair a pose that is already being executed (h = 0).
            authority = np.maximum(L * lo, L * hi).sum(axis=1)
            gap = np.maximum(gap, -0.35 * authority)
            if (
                np.min(gap + L @ (gain * delta)) < 0
                or np.any(gain * delta > hi)
                or np.any(gain * delta < lo)
            ):
                aim = 0.78 * gain * error

                def goal(x):
                    residual = A @ x - aim
                    return 1.0e3 * (residual @ residual + 1.0e-5 * np.sum(x * x / weights)), 2.0e3 * (
                        residual @ A + 1.0e-5 * x / weights
                    )

                ids = (gap < 0.12) | (gap + L @ (gain * delta) < 0.0)
                constraints = [
                    dict(type="ineq", fun=lambda x: gap[ids] + L[ids] @ x, jac=lambda x: L[ids])
                ]
                opt = minimize(
                    goal,
                    np.zeros_like(delta),
                    method="SLSQP",
                    jac=True,
                    constraints=constraints,
                    bounds=list(zip(lo, hi, strict=True)),
                    options=dict(ftol=1.0e-12, maxiter=32),
                )
                delta = opt.x
                if not np.all(np.isfinite(delta)) or np.min(gap + L @ delta) < min(
                    -1.0e-6, np.min(gap) - 1.0e-6
                ):
                    delta = np.zeros_like(delta)
            else:
                delta *= gain
        else:
            delta *= gain
        ref[:, j : until + 1] += h[:, :, None] * delta
        ref[0, until + 1 :] += delta
        if self.sample_count:
            self.prior = estimated * Rotation.from_rotvec(A @ delta)
        micros = (perf_counter_ns() - start) * 1.0e-3
        self.history.append(
            dict(
                command_ms=issue * self.ms,
                receive_ms=step * self.ms,
                sample_ms=index * self.ms,
                end_ms=(issue + span) * self.ms,
                predicted_deg=np.rad2deg(np.linalg.norm(error)),
                edit_deg=np.rad2deg(max(abs(delta))),
                limit_factor=gain,
                wall_us=micros,
                delta=delta.tolist(),
            )
        )


class TrackedController(FlightController):
    def __call__(self, m, d):
        # simulate() calls mj_forward once per completed step to meter the
        # trajectory. RK4 internal stages never get extra sensor readings.
        if self.stage is None:
            self.outer.update(self.step, d.qpos[3:], self.path)
        super().__call__(m, d)


def run_controller(task, shield=None):
    if task.seed < 0 or not 0 <= task.offset_deg <= 30 or task.extra_ms > 8000 or task.delay_ms > 2000:
        raise ValueError("Invalid target, seed, latency or time budget")
    if (
        task.refine not in (1, 2, 4)
        or task.delay_ms < 0
        or task.delay_ms % SAMPLE_MS
        or task.extra_ms < 0
        or task.extra_ms % SAMPLE_MS
    ):
        raise ValueError("Invalid update grid")
    if not 0 <= task.noise_deg <= 1.0:
        raise ValueError("Noise is in degrees")
    if not task.feedback and task.offset_deg:
        raise ValueError("Mid-swing goal changes require the tracking controller")
    if task.load not in LAYOUTS or task.axis not in AXES:
        raise ValueError("Unknown load or axis")
    layout = LAYOUTS[task.load]
    if shield is not None:
        if task.load != "rated" or not 0 < shield <= 7000:
            raise ValueError("自定盾质量时请选择标称装载，质量范围为 0 至 7000 kg，不含零。")
        layout = replace(layout, shield=shield)
    actual = dexterous(layout)
    nominal = dexterous()
    original = Segment(**read(DEST / "plans/reserve20.json")["plan"])
    raw = rotation(original.goal)
    goal = raw * Rotation.from_rotvec(target_vector(AXES[task.axis], task.offset_deg))
    p = replace(original, duration=NOMINAL_MS / 1000.0, name=task.name, goal=quaternion(goal))
    n = NOMINAL_MS * task.refine // STEP_MS
    ms = STEP_MS / task.refine
    extra = round((task.extra_ms + SETTLE_MS) / ms)
    ctrl = TrackedController(actual, p, n)
    ctrl.outer = Guidance(nominal, raw, goal, task, round(task.target_ms / ms))
    run = fly(
        p,
        steps=n,
        plant=actual,
        controller=ctrl,
        nominal_servo=nominal,
        bandwidth=256.0,
        settling_steps=extra,
        check=False,
        jets_disabled=True,
    )
    s, d = run.stats, run.data
    reserve = np.min(np.minimum(d["qpos"][-1, 7:] - LO, HI - d["qpos"][-1, 7:]) / WIDTHS)
    reasons = []
    try:
        run.validate(closed=False, tracking_tol=0.25)
    except AssertionError as exc:
        reasons.append(str(exc))
    if reserve < 0.1:
        reasons.append("margin")
    if max(s["hold_omega_deg_s"], s["hold_joint_drift_deg"]) > 0.001:
        reasons.append("motion")
    if s["propellant_kg"] != 0:
        raise AssertionError("Jet used")
    if task.offset_deg:
        i = round(SWITCH_MS / ms)
        d["error_deg"][:i] = np.rad2deg((raw.inv() * rotation(d["qpos"][:i, 3:7])).magnitude())
    stats = dict(
        name=task.name,
        **asdict(task),
        arrived=not reasons and s["hold_error_deg"] <= 0.001,
        valid=not reasons,
        failures="|".join(reasons),
        reserve=reserve,
        base_error_deg=d["error_deg"][n],
        finish_error_deg=d["error_deg"][ctrl.outer.end],
        **{
            k: s[k]
            for k in (
                "duration_s",
                "hold_error_deg",
                "hold_omega_deg_s",
                "hold_joint_drift_deg",
                "peak_rate_deg_s",
                "requested_torque_Nm",
                "tracking_error_deg",
                "min_clearance_m",
                "propellant_kg",
                "final_joint_rate_deg_s",
                "H_error_Nms",
                "P_error_Ns",
                "energy_error_J",
                "max_com_drift_m",
                "positive_work_J",
                "stage_peak_power_W",
            )
        },
    )
    a = ctrl.outer.history
    times = [h["wall_us"] for h in a] or [0.0]
    stats.update(
        updates=len(a),
        median_us=np.median(times),
        p95_us=np.percentile(times, 95),
        max_us=max(times),
        overruns=sum(int(x > SAMPLE_MS * 1000) for x in times),
    )
    if shield is not None:
        stats["shield_kg"] = shield
        stats["name"] = task.name + f"_m{shield:g}"
    report = dict(
        stats=stats, layout=asdict(layout), raw=quaternion(raw), goal=quaternion(goal), history=a
    )
    return report, d


def tracking_playback(record, data):
    """Keep angular errors separate from the rounded display poses."""
    from .origin_data import motion

    layout = record["layout"]
    count = round(record["stats"]["duration_s"] * 100)
    frames = motion(data, dexterous(Layout(**layout)), count=count)
    clock = np.asarray([r[0] for r in frames])
    hold = data["hold"]
    rotation_error = np.rad2deg((rotation(record["goal"]).inv() * rotation(hold[:, 4:8])).magnitude())
    t = np.r_[data["t"][:-1], data["t"][-1] + hold[:, 0]]
    errors = np.interp(clock, t, np.r_[data["error_deg"][:-1], rotation_error])
    return dict(
        stats=record["stats"],
        frames=frames,
        goal=record["goal"],
        first=record["raw"],
        layout=layout,
        errors=errors.tolist(),
    )


def web(params):
    """Test an unannounced shield mass in the local browser. Never trust client paths."""

    def integer(key, default):
        value = float(params.get(key, default))
        if not np.isfinite(value) or not value.is_integer():
            raise ValueError("时间和随机种子必须为整数")
        return int(value)

    task = Trial(
        load="rated",
        axis=params.get("axis", "diag"),
        offset_deg=float(params.get("offset_deg", 3)),
        delay_ms=integer("delay_ms", 80),
        noise_deg=float(params.get("noise_deg", 0)),
        seed=integer("seed", 2473),
        average=bool(params.get("average", False)),
        extra_ms=integer("extra_ms", 800),
        feedback=bool(params.get("feedback", True)),
    )
    record, data = run_controller(task, float(params.get("shield", 4500)))
    if not record["stats"]["valid"]:
        raise ValueError(
            "本次动作未通过扭矩、关节行程、包络间隙或停转检查。可降低改向角度或增加修正时间。"
        )
    return tracking_playback(record, data)


def trial(task, record=False, *, out=OUT, shield=None, html=False):
    report, d = run_controller(task, shield)
    stats = report["stats"]
    if record:
        out.mkdir(parents=True, exist_ok=True)
        name = stats["name"]
        write_json(out / (name + ".json"), report)
        np.savez_compressed(
            out / (name + ".npz"),
            **{
                key: d[key]
                for key in (
                    "t",
                    "qpos",
                    "qvel",
                    "tau",
                    "power",
                    "integral",
                    "error_deg",
                    "H",
                    "com",
                    "hold",
                    "jet_force",
                )
            },
        )
        if html:
            from scripts.origin_report import custom

            custom(out / "index.html", {name: tracking_playback(report, d)}, mode="feedback")
    return stats


def main():
    p = argparse.ArgumentParser(description=__doc__)
    conf = p.add_mutually_exclusive_group()
    conf.add_argument("--load", choices=tuple(LAYOUTS), default=None)
    conf.add_argument("--shield", type=float, help="Hidden left payload in kg, fixed total of 60 t")
    p.add_argument("--html", action="store_true", help="Also produce a standalone local viewer")
    p.add_argument("--axis", choices=tuple(AXES), default="diag")
    p.add_argument("--offset-deg", type=float, default=0.0, help="Additional rotation at t=1.12 s")
    p.add_argument("--delay-ms", type=int, default=80, help="Sensor latency in multiples of 40 ms")
    p.add_argument("--extra-ms", type=int, default=800, help="Time for outer loop after 3.2 s")
    p.add_argument(
        "--noise-deg", type=float, default=0.0, help="Independent angular standard deviation per axis"
    )
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--average", action="store_true")
    p.add_argument("--refine", type=int, choices=(1, 2, 4), default=1)
    p.add_argument("--blind", action="store_false", dest="feedback", help="Disable outer loop")
    p.add_argument("--out", type=Path, default=DEST.parent / "custom" / "tracking")
    args = vars(p.parse_args())
    folder = args.pop("out")
    html = args.pop("html")
    shield = args.pop("shield")
    if args["load"] is None:
        args["load"] = "rated" if shield is not None else "heavy"
    try:
        s = trial(Trial(**args), True, out=folder, shield=shield, html=html)
    except ValueError as exc:
        p.error(str(exc))
    print(
        f"{s['name']}   {s['duration_s']:.3f} s   {s['positive_work_J'] / 1000:.1f} kJ   断控角差 {s['hold_error_deg']:.6g}°   驱动及间隙约束 {s['valid']}   达标 {s['arrived']}"
    )
    print(folder)
    if not s["valid"]:
        print(s["failures"])


if __name__ == "__main__":
    main()
