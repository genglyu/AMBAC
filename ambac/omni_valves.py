"""Pulse-density actuation, and a stress set biased toward a loaded port."""

import argparse
from concurrent.futures import ProcessPoolExecutor

import numpy as np
from scipy.spatial.transform import Rotation

from .experiment import save_csv
from .omni_audit import record, summary
from .omni_feedback import PERIOD, Pilot, guided
from .omni_map import make, stance
from .origin_study import write_json
from .spatial import quaternion, rotation
from .verniers import OUT, unit


class Switched(Pilot):
    """A valve is either idle or at 1000 N. Each open slot lasts one full bit.

    Accumulate requested duty per outlet. Within each supply group take the
    most overdue valve, then serve the four most overdue groups. Every command
    meets the instantaneous plumbing constraints, including failed valves.
    """

    def __init__(self, flight, *args, bit_ms=2.0, **kwargs):
        super().__init__(flight, *args, **kwargs)
        slots = 1000 * PERIOD / bit_ms if bit_ms > 0 else 0
        if not slots >= 1 or not np.isclose(slots, round(slots)):
            raise ValueError("Pulse width must divide the control period")
        self.sub = flight.res * max(1, int(np.ceil(bit_ms / 10)))
        self.steps = round(slots) * self.sub
        self.credit = np.zeros_like(self.u)
        self.actual = np.zeros_like(self.u)
        self.mask = self.geom.bank.hoses.astype(bool)
        self.firings = 0

    def command(self, m, d, step):
        if step == self.count * self.steps:
            self.actual.fill(0.0)
            return self.actual
        if step % self.steps == 0:
            super().command(m, d, step)
            if self.hist[-1]["failed"]:
                self.credit[-2] = 0.0
        if step % self.sub == 0:
            self.credit += self.u
            self.actual.fill(0.0)
            self.dispatch()
        return self.actual

    def dispatch(self):
        priority = np.where(self.mask, self.credit, -np.inf)
        chosen = np.argmax(priority, axis=1)
        order = chosen[np.argsort(-self.credit[chosen], kind="stable")[:4]]
        valves = order[self.credit[order] >= 0.5]
        self.actual[valves] = 1.0
        self.credit[valves] -= 1.0
        self.firings += len(valves)


def pulsed(width, **kw):
    return guided(controller=Switched, bit_ms=width, strict=False, **kw)


def quantized(job):
    width, fault, refine = job
    f = pulsed(width, fault=fault, resolution=refine)
    s = f.stats
    forces = f.runs[0].data["jet_force"].reshape(len(f.runs[0].data["t"]), -1, 3)
    magnitude = np.linalg.norm(forces, axis=-1)
    if np.max(np.minimum(magnitude, abs(magnitude - 1000.0))) > 1.0e-6:
        raise AssertionError("Partial opening")
    return dict(
        bit_ms=width,
        fault=fault,
        resolution=refine,
        error_mm=s["error_mm"],
        error_deg=s["error_deg"],
        **record(s),
    )


def biased(jobs, seed):
    rng = np.random.default_rng(seed)
    rig, _ = make("arm")
    q, _ = stance(rig, "standby")
    axis = rig.geometry(q).force[:, -2]
    for i in range(jobs):
        start = quaternion(Rotation.random(random_state=rng))
        v = unit(axis + 0.24 * rng.normal(size=3)) * rng.uniform(0.12, 0.28)
        angles = Rotation.from_rotvec(
            unit(rng.normal(size=3)) * np.deg2rad(rng.uniform(0.5, 5.0))
        ).as_euler("ZYX", degrees=True)
        for tracking in (False, True):
            yield i, start, v, angles, tracking


def stress(job):
    i, q, v, aim, tracking = job
    start = rotation(q)
    f = guided("standby", start.apply(v), aim, start=start, fault=True, tracking=tracking, strict=False)
    s = f.stats
    j = round(s["fault_s"] / PERIOD)
    return dict(
        trial=i,
        tracking=tracking,
        qw=q[0],
        qx=q[1],
        qy=q[2],
        qz=q[3],
        dx=v[0],
        dy=v[1],
        dz=v[2],
        yaw=aim[0],
        pitch=aim[1],
        roll=aim[2],
        lost_kN=f.feedback[j]["lost_kN"],
        lost_Ns=s["lost_Ns"],
        clipped=s["clipped"],
        error_mm=s["error_mm"],
        error_deg=s["error_deg"],
        **record(s),
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workers", type=int, default=10)
    p.add_argument("--count", type=int, default=48)
    args = p.parse_args()
    seed = 45805
    jobs = [(w, f, k) for w in (10.0, 5.0, 2.0, 1.0, 0.5) for f in (False, True) for k in (1, 2)]
    with ProcessPoolExecutor(args.workers) as pool:
        data = list(pool.map(stress, biased(args.count, seed)))
        save_csv(OUT / "loaded.csv", data)
        active = [r for r in data if r["lost_kN"] > 0.01]
        out = dict(seed=seed, count=args.count, threshold_N=10, affected=len(active) // 2)
        for name, track in (("open", False), ("closed", True)):
            bits = [r for r in active if r["tracking"] == track]
            out[name] = summary(bits)
            out[name]["clipped"] = sum(r["clipped"] > 0 for r in bits)
        write_json(OUT / "loaded.json", out)
        print(out, flush=True)
        timed = list(pool.map(quantized, jobs))
        save_csv(OUT / "pulsed.csv", timed)
        for row in timed:
            if row["resolution"] == 1:
                print(
                    row["bit_ms"],
                    row["fault"],
                    row["arrived"],
                    row["hold_position_m"],
                    row["hold_velocity_m_s"],
                )


if __name__ == "__main__":
    main()
