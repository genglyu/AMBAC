"""Change the target while the base and all four limbs are in motion.

The original joint command continues to completion. The new pulse is planned
from the actual mass distribution, angular momentum and attitude at handover.
The final validation integrates both control laws in ONE MuJoCo rollout.
"""

import argparse
import json
from dataclasses import asdict, dataclass, replace
from pathlib import Path

import numpy as np

from .dynamics import G0, ISP, MAX_THRUST
from .experiment import RESULTS, save_csv
from .flight import FlightController, fly
from .mission import DUTIES, Mission, Options, Weights
from .spatial import Arc, Connection, basis, model, profile, quaternion, rotation
from .spatial_export import DEST, orientation, replay, standalone
from .verify_spatial import from_record, get_records

OUT = RESULTS / "divert"


@dataclass
class Redirect:
    future_steps: int
    seconds: float
    duty: float
    impulse_shape: tuple
    ratio: float
    fuel: float
    work: float
    loss: float


class Switched(FlightController):
    def __init__(self, plant, incoming, before, count, initial_h, pulse):
        super().__init__(plant, incoming, count)
        self.before = before
        self.incoming = not self.jets.off
        self.first_moment = np.array(incoming.moment)
        self.handover_h = initial_h
        self.new_moment = np.array(pulse.impulse_shape)
        self.extend_servo(pulse.future_steps + before - count)
        n = pulse.future_steps
        f, df = profile(np.linspace(0, 1, 2 * n + 1), pulse.duty, (np.arange(n) + 0.5) / n)
        self.f = f / pulse.seconds
        self.df = np.r_[df, 0.0] / pulse.seconds**2
        self.fade = np.linspace(1, 0, 2 * n + 1)
        self.slope_h = -1 / pulse.seconds

    def apply_jets(self, m, d, i):
        if self.step < self.before:
            self.jets.off = not self.incoming
            self.jets.moment = self.first_moment
            self.jets.h0 = None
            command = (self.envelope[i], self.slope[self.step], 0.0, 0.0)
        else:
            j = i - 2 * self.before
            self.jets.off = False
            self.jets.moment = self.new_moment
            self.jets.h0 = self.handover_h
            command = (
                self.f[j],
                self.df[self.step - self.before],
                self.fade[j],
                self.slope_h if self.step < self.steps else 0.0,
            )
        self.jets.apply(m, d, command)
        return self.jets.scalar_thrust if not self.jets.off else 0.0


class Diversion:
    def __init__(self, record, goal, fraction=0.30, weights=None):
        original = from_record(record)
        if original.cycles != 1 or any(original.spin) or not original.closed:
            raise ValueError("需选择从静止出发、关节复位的单周期记录")
        self.p = original
        self.weights = weights if weights is not None else Weights(0, 0, 1)
        self.fixed = record["options"]["fixed_axes"]
        self.goal = goal
        self.cap = record["options"]["cap"]
        self.rate = record["options"]["rate"]
        self.conn = Connection()
        if not 0.02 <= fraction <= 0.98:
            raise ValueError("改向时刻须在原动作的 2% 至 98% 之间")
        with np.load(DEST / "traces" / f"{original.name}.npz") as data:
            self.count = len(data["t"]) - 1
            self.dt = original.duration / self.count
            self.before = round(fraction * self.count)
            k = self.before
            self.initial = data["qpos"][: k + 1]
            self.velocity = data["qvel"][: k + 1]
            self.attitude = rotation(self.initial[-1, 3:7])
            self.h0 = self.attitude.inv().apply(data["H"][k])
            self.fuel = data["integral"][k, 6] / (ISP * G0)
            self.work = data["integral"][k, 9]
        self.remaining = self.count - k
        self.relative = self.attitude.inv() * goal
        self.log = []

    def evaluate(self, steps, duty, n=80, guess=None):
        duration = steps * self.dt
        t = (self.before + steps * np.linspace(0, 1, n + 1)) / self.count
        trajectory = basis(np.minimum(1, t)) @ np.asarray(self.p.keys).reshape(3, -1)
        trajectory[1] *= duration / self.p.duration
        trajectory[2] *= (duration / self.p.duration) ** 2
        arc = Arc(self.conn, self.p.keys, n, duty, trajectory=trajectory).incoming(self.h0 * duration)
        moment = arc.correction(self.relative, guess)
        estimates = arc.measures(moment, fixed_axes=self.fixed)
        usage = (
            max(
                np.sqrt(estimates["force"] / MAX_THRUST),
                np.sqrt(estimates["torque"] / self.cap),
                estimates["rate"] / np.deg2rad(self.rate),
            )
            / duration
        )
        fuel = estimates["fuel"] / duration
        work = estimates["work"] / duration**2
        return Redirect(
            int(steps),
            float(duration),
            float(duty),
            tuple(moment.tolist()),
            float(usage),
            float(fuel),
            float(work),
            float(self.weights.loss(fuel, work, duration)),
        )

    def search(self):
        self.log = []
        step = 20
        lo = step * int(np.ceil(self.remaining / step))
        hi = max(3 * lo, int(70 / self.dt))
        for duty in DUTIES:
            tested = set()
            feasible = []

            def test(steps, duty=duty, feasible=feasible, tested=tested):
                steps = max(lo, int(round(steps / step) * step))
                if steps in tested:
                    return
                tested.add(steps)
                try:
                    trial = self.evaluate(steps, duty)
                except (ValueError, np.linalg.LinAlgError):
                    return
                self.log.append(trial)
                if trial.ratio <= 0.99:
                    feasible.append(trial)

            for length in np.geomspace(lo, hi, 30):
                test(length)
            for b in (1.13, 1.015):
                if feasible:
                    best = min(feasible, key=lambda c: c.loss)
                    for trial in np.linspace(best.future_steps / b, best.future_steps * b, 19):
                        test(trial)
        candidates = sorted((p for p in self.log if p.ratio <= 0.99), key=lambda p: p.loss)
        if not candidates:
            raise ValueError("在当前关节指令、推力和时间范围内没有找到改向脉冲")
        return candidates

    def verify(self, pulse):
        m = model(self.dt, self.cap)
        total = self.before + pulse.future_steps
        # The following descriptor labels the full record. The two distinct
        # commands, including the exact switch index, are saved in switch.json.
        combined = replace(
            self.p,
            name="redirect",
            duration=self.dt * total,
            goal=quaternion(self.goal),
            moment=pulse.impulse_shape,
            duty=pulse.duty,
        )
        control = Switched(m, self.p, self.before, self.count, self.h0, pulse)
        run = fly(
            combined,
            self.cap,
            self.rate,
            steps=total,
            plant=m,
            fixed_axes=self.fixed,
            controller=control,
        )
        prefix = slice(None, self.before + 1)
        np.testing.assert_allclose(run.data["qpos"][prefix], self.initial, atol=1e-10, rtol=0)
        np.testing.assert_allclose(run.data["qvel"][prefix], self.velocity, atol=1e-10, rtol=0)
        s = run.stats
        s.update(
            mode="hybrid",
            closed=True,
            lock_bends=False,
            source=self.p.name,
            switch_s=self.before * self.dt,
            remaining_s=pulse.seconds,
            switch_error_deg=np.rad2deg(self.relative.magnitude()),
            switch_H_Nms=float(np.linalg.norm(self.h0)),
            switch_body_rate_deg_s=np.rad2deg(np.linalg.norm(self.velocity[-1, 3:6])),
            switch_joint_rate_deg_s=np.rad2deg(np.abs(self.velocity[-1, 6:]).max()),
            added_fuel_kg=s["propellant_kg"] - self.fuel,
            added_work_J=s["positive_work_J"] - self.work,
            loss=self.weights.loss(s["propellant_kg"], s["positive_work_J"], s["duration_s"]),
            loss_after_switch=self.weights.loss(
                s["propellant_kg"] - self.fuel, s["positive_work_J"] - self.work, pulse.seconds
            ),
        )
        return run

    def run(self):
        for trial in self.search():
            try:
                pulse = self.evaluate(trial.future_steps, trial.duty, n=1600, guess=trial.impulse_shape)
                if pulse.ratio > 0.997:
                    continue
                return self.verify(pulse), pulse
            except (AssertionError, ValueError, np.linalg.LinAlgError):
                continue
        raise ValueError("改向候选均未通过全程验证")


def generate(source="vector", goal=(-24, 8, 55), at=0.30, weights=(0.0, 0.0, 1.0), out=OUT, html=True):
    records = get_records()
    if source not in records:
        raise ValueError("未知三轴动作记录")
    out = Path(out).resolve()
    if out == RESULTS.parent:
        raise ValueError("请选择单独输出目录")
    out.mkdir(exist_ok=True, parents=True)
    redirect = Diversion(records[source], orientation(goal), at, Weights(*weights))
    result, pulse = redirect.run()
    # Compare against finishing the previous job, then moving from rest.
    # Charge no pause at the old goal in this reference sum.
    base = records[source]["stats"]
    opts = Options(
        Weights(*weights),
        mode="auto",
        cap=redirect.cap,
        rate=redirect.rate,
        refine=36,
        fixed_axes=redirect.fixed,
    )
    sequel = Mission(redirect.goal, rotation(redirect.p.goal), opts).run("sequel", steps=2400)
    fields = ("duration_s", "positive_work_J", "propellant_kg")
    straight = {k: base[k] + sequel.stats[k] for k in fields}
    straight["loss"] = opts.weights.loss(
        straight["propellant_kg"], straight["positive_work_J"], straight["duration_s"]
    )
    s = result.stats
    details = dict(
        original=asdict(redirect.p),
        source_steps=redirect.count,
        dt_s=redirect.dt,
        switch_step=redirect.before,
        new_goal=quaternion(redirect.goal),
        weights=asdict(opts.weights),
        fixed_axes=redirect.fixed,
        initial_H_body_Nms=redirect.h0.tolist(),
        pulse=asdict(pulse),
        stats=s,
        finish_old_then_new=dict(
            total=straight, second_plan=asdict(sequel.plan), second_stats=sequel.stats
        ),
    )
    (out / "switch.json").write_text(
        json.dumps(details, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
    )
    np.savez_compressed(out / "trace.npz", **result.data)
    save_csv(
        out / "summary.csv",
        [
            dict(strategy=key, **{k: r[k] for k in (*fields, "loss")})
            for key, r in (("redirect", s), ("finish_then_turn", straight))
        ],
    )
    save_csv(
        out / "candidates.csv",
        [
            {k: v for k, v in asdict(c).items() if k != "impulse_shape"}
            for c in sorted(redirect.log, key=lambda c: c.loss)
        ],
    )
    original = records[source]["input"]["goal"]
    note = (
        f"在第 {s['switch_s']:.2f} 秒更新目标，保持原定屈伸动作。此时转速 {s['switch_body_rate_deg_s']:.2f}°/s，"
        f"再用 {s['remaining_s']:.2f} 秒到达新目标并停稳。"
    )
    item = replay(result, "途中改向 · 更新喷口指令", note, goal)
    item.update(switchAt=s["switch_s"] / s["duration_s"], priorGoal=original, priorQuat=redirect.p.goal)
    # The curve tracks error to the active target, with one jump at handover.
    previous = rotation(redirect.p.goal)
    for frame in range(item["count"] + 1):
        if frame / item["count"] >= item["switchAt"]:
            break
        i = frame * item["stride"]
        actual = rotation(item["frames"][i + 18 : i + 22])
        item["frames"][i] = round(np.rad2deg((previous.inv() * actual).magnitude()), 6)
    (out / "replay.json").write_text(
        json.dumps(item, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
    )
    if html:
        standalone(item, out / "index.html")
    print(note)
    print(f"姿态误差 {s['hold_error_deg']:.3e}°   峰值关节扭矩 {s['peak_torque_Nm'] / 1000:.3f} kN·m")
    print(
        f"合计 {s['duration_s']:.3f} s   {s['propellant_kg']:.3f} kg   {s['positive_work_J'] / 1000:.3f} kJ"
    )
    print(f"完成原任务再转向的参考总时间 {straight['duration_s']:.3f} s")
    return details


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", default="vector")
    parser.add_argument("--goal", nargs="+", type=float, default=(-24, 8, 55))
    parser.add_argument("--at", type=float, default=0.30, help="改向时刻占原动作时间的比例")
    parser.add_argument("--weights", nargs=3, type=float, default=(0.0, 0.0, 1.0))
    parser.add_argument("--out", type=Path, default=OUT)
    parser.add_argument("--no-html", dest="html", action="store_false")
    try:
        generate(**vars(parser.parse_args()))
    except ValueError as exc:
        parser.error(str(exc))
