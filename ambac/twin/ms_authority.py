"""Constructive mobility on the revised rigs including the real swept mouths.

The fan LP only proposes pointing directions. Refit *one* throttle per
physical valve at the chosen outlet positions and replay that exact wrench
with MuJoCo. Values are achievable witnesses at each sampled direction.
No claim of global optimality of a continuously steered mechanism.
"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import fcl
import mujoco as mj
import numpy as np

from .common import D2R, fk
from .condition import _configure, assemble
from .feedback import Geometry
from .installed import LAYOUT
from .mobility import sphere, statistics
from .ms_aperture import Streams, hits, skins, transform
from .ms_guard import FOLDER
from .ms_model import Surveyed
from .ms_trials import read
from .ms_trim import FLIGHT, OUT
from .ms_trim_mesh import mesh
from .ms_vector import MainDrive, validate
from .outfit import SHIELD_KG
from .state_study import write_rows
from .vector import clips

DEST = OUT / "authority"
CASES = {k + "_" + mode: (k, mode) for k in FLIGHT for mode in ("instant", "swing", "visible")}
CASES.update(
    zeong_deploy=("zeong", "deploy"),
    oggo_duct=("oggo", "duct"),
    rx78_plate=("rx78", "plate"),
    rx78_cover=("rx78", "cover"),
    rx78_holding=("rx78", "holding"),
    rx78_sealed=("rx78", "sealed"),
)


class Station:
    def __init__(self, path, key, mode, *, supply_scale=1.0, posture=None):
        _, vector, blocked = FLIGHT[key]
        if mode == "branch":
            raise ValueError("The installed shoulder mounting cannot be moved")
        armed = mode in ("plate", "cover", "holding", "sealed")
        if mode == "visible":
            # Recheck candidate mouths, including those omitted from the installed
            # subset. This raw scan is never offered as a controller profile.
            raw = Surveyed(key, LAYOUT[key])._occlusion_fixture()
            c = _configure(key, raw, physical=True)
        elif armed:
            c = assemble(key, left_shield_kg=SHIELD_KG, physical=True)
        else:
            c = assemble(key, physical=True)
        self.r = r = c.vehicle("native")
        self.p = p = c.plant
        q = c.q if posture is None else np.asarray(posture)
        if armed:
            if posture is not None:
                raise ValueError("Shield trials specify their own stance")
            which = "rcs" if mode == "holding" else "ambac"
            q = (
                p.q
                if mode == "plate"
                else np.array(read(FOLDER / "results.json")[which]["end_deg"]) * D2R
            )
        # Rescale the individual valve limits AND the shared RCS manifold
        # before constructing the steering LP. Geometry and joint ratings stay fixed.
        if not np.isfinite(supply_scale) or supply_scale <= 0:
            raise ValueError("Supply scale must be positive and finite")
        r.caps *= supply_scale
        r.cap = r.caps * 0.001
        r.bank *= supply_scale
        self.q = q
        self.pose = fk(p.joints, q)
        self.streams = e = Streams(p)
        self.objects = o = skins(mesh(path, key), p, split=True)
        for k in o.keys() & self.pose.keys():
            transform(o[k], *self.pose[k])
        o.move(self.pose)
        if armed:
            piece = p.parts["fore_l"][-1]
            o["shield"] = fcl.CollisionObject(fcl.Box(*piece["size"]))
            x, A = self.pose["fore_l"]
            transform(o["shield"], x + A @ piece["center"], A)
        self.geometry = Geometry(c, r)
        self.n = np.array([j.axis for j in p.ports])
        self.x = np.array([j.pos for j in p.ports])
        self.dynamic = {p.ports[j].name for j in e.steer}
        self.ids = np.array([], int)
        self.drive = None
        if vector == "main":
            self.drive = MainDrive(r, validate(c, {}), mode == "deploy")
            self.ids = self.drive.ids
        self.fixed = ~np.isin(np.arange(r.ng), self.ids)
        self.delay = 0.0 if mode == "instant" else 2.0 if mode == "deploy" else 0.5
        self.flags = r.usable & ~np.isin(r.names, blocked)
        if mode == "visible":
            self.flags &= np.isin(r.names, list(e.marks))
        if mode == "sealed":
            self.flags &= ~np.isin(r.names, ["shoulder_fore_l", "shoulder_aft_l"])
        self.statics = {}
        x = r.at(q)
        if r.d.ncon:
            raise ArithmeticError("Overlapping analytical pose")
        self.enabled = self.gate()
        self.planner = None
        if self.drive and self.delay:
            self.fan(x)
        self.peak_error = 0.0
        self.refits = 0
        self.max_delay = 0.0
        self.max_ratio = 0.0

    def gate(self):
        """Check the frozen pose, including other moving housings and the tool."""
        r = self.r
        e = self.streams
        mask = self.flags.copy()
        if self.drive:
            n = r.steering_axes
            self.n[self.ids] = n
            self.x[self.ids] = self.drive.sites(n)
            mask[self.ids] &= self.drive.clear(self.drive.coordinates(n))
        e.replace_shells(self.objects, self.n)
        mask &= ~self.geometry.shadow(r.d, mask)
        for j in np.flatnonzero(mask):
            valve = self.p.ports[j]
            if self.fixed[j] and j in self.statics:
                plume, blocked = self.statics[j]
            else:
                plume = e.jet(j, self.n[j], self.x[j], self.pose[valve.link])
                blocked = any(
                    hits(plume, obj) for k, obj in self.objects.items() if k not in self.dynamic
                )
                if self.fixed[j]:
                    self.statics[j] = plume, blocked
            if blocked or any(hits(plume, self.objects[b]) for b in self.dynamic):
                mask[j] = False
        return mask

    def fan(self, x):
        r = self.r
        drive = self.drive
        origin = drive.coordinates(drive.initial)
        variants = [drive.initial]
        for n in drive.fan_axes.transpose(1, 0, 2):
            variants.append(
                drive.directions(origin + clips(drive.coordinates(n) - origin, drive.rate * self.delay))
            )
        # These moving stations are all on the hull. Append each permitted
        # physical ray once and retain one shared supply constraint per valve.
        if r.ancestor[:, self.ids].any():
            raise ArithmeticError("Mounted on a moving limb")
        j0 = np.flatnonzero(self.fixed & self.enabled)
        tag = list(j0)
        w = list(x.B[:, j0].T)
        seen = set()
        for n in variants:
            r.steering_axes = n
            gate = self.gate()
            for j in self.ids[gate[self.ids]]:
                key = (int(j), *self.n[j].round(9))
                if key in seen:
                    continue
                seen.add(key)
                tag.append(j)
                w.append(np.r_[self.n[j], np.cross(self.x[j] - x.c, self.n[j])])
        r.steering_axes = drive.initial.copy()
        self.tag = tag = np.array(tag, int)
        w = np.array(w)
        self.force = w[:, :3]
        self.select = tag[None, :] == self.ids[:, None]
        B = w.T
        # Every moving valve is on the hull, hence no direct joint load.
        G = r.M[6:, :3] @ B[:3] / r.mass - x.D[:, tag]
        self.planner = np.vstack([B, r.aux[tag], self.select, G])
        self.cost = np.r_[np.zeros(len(tag)), -1.0]
        self.cap = np.r_[r.cap[tag], np.inf]
        self.lo = np.r_[np.zeros(6), np.full(len(self.ids) + 1, -np.inf), -r.effort * 0.001]
        self.hi = np.r_[np.zeros(6), r.bank * 0.001, r.cap[self.ids], r.effort * 0.001]

    def point(self, direction):
        r = self.r
        if self.planner is None:
            return self.enabled
        drive = self.drive
        col = np.zeros(len(self.lo))
        col[:3] = -direction
        plan = r.lp.solve(self.cost, np.column_stack((self.planner, col)), self.lo, self.hi, self.cap)
        resultant = self.select @ (np.maximum(0.0, plan[:-1])[:, None] * self.force)
        amplitude = np.linalg.norm(resultant, axis=1)
        fired = amplitude > 1.0e-8
        n = r.steering_axes = drive.initial.copy()
        n[fired] = resultant[fired] / amplitude[fired, None]
        travel = (
            np.linalg.norm(drive.coordinates(n) - drive.coordinates(drive.initial), axis=1) / drive.rate
        )
        self.max_delay = max(self.max_delay, float(travel.max()))
        if travel.max() > self.delay + 1.0e-7:
            raise ArithmeticError("Ray beyond pre-aim interval")
        if np.any(
            np.linalg.norm(drive.coordinates(n), axis=1)
            > np.where(
                np.isin(np.arange(len(n)), drive.pitch), drive.half * D2R, np.tan(drive.half * D2R)
            )
            + 1e-7
        ):
            raise ArithmeticError("Ray beyond steering envelope")
        allowed = self.gate()
        if np.any(fired & ~allowed[self.ids]):
            self.refits += 1
        return allowed

    def sample(self, axis):
        r = self.r
        allowed = self.point(axis)
        x = r.at(self.q, accel=axis)
        u, a = r.capacity(x, permitted=allowed)
        tau = a * x.tau - x.D @ u
        if np.any(u[~allowed] > 1.0e-7):
            raise ArithmeticError("Inhibited jet fired")
        d = r.d
        r.fire(d, u)
        d.ctrl[:] = tau
        mj.mj_forward(r.m, d)
        expected = np.r_[axis * a, np.zeros(r.m.nv - 3)]
        delta = float(abs(d.qacc - expected).max())
        if delta > 2e-6 or d.ncon or np.any(d.warning.number):
            raise ArithmeticError(("Bad forward witness", delta, d.ncon))
        self.peak_error = max(self.peak_error, delta)
        actual = np.divide(u, r.caps, out=np.zeros_like(u), where=r.caps > 0)
        self.max_ratio = max(
            self.max_ratio,
            float(actual.max()),
            float(u[r.aux].sum() / r.bank),
            float(np.max(abs(tau) / r.effort)),
        )
        return float(a), u, tau, self.n[self.ids].copy(), self.x[self.ids].copy(), allowed


def run(args):
    path, case, level, folder = args
    key, mode = CASES[case]
    task = Station(path, key, mode)
    r = task.r
    directions, _, weights = sphere(level)
    raw = list(zip(*(task.sample(n) for n in directions), strict=True))
    z = dict(zip(("a", "u", "tau", "axes", "sites", "permitted"), map(np.asarray, raw), strict=True))
    a = z["a"]
    cardinals = np.vstack((np.eye(3), -np.eye(3)))
    card = a[(cardinals @ directions.T).argmax(1)]
    row = dict(
        id=case,
        vehicle=key,
        mode=mode,
        samples=len(a),
        mass_kg=float(r.mass),
        lead_s=task.delay,
        available=int(z["permitted"].any(0).sum()),
        nonzero=int((a > 1e-7).sum()),
        min_m_s2=float(a.min()),
        max_m_s2=float(a.max()),
        **statistics(a, weights),
        **dict(zip(("forward", "left", "up", "back", "right", "down"), card.tolist(), strict=True)),
        max_used_delay_s=task.max_delay,
        peak_ratio=task.max_ratio,
        forward_residual=task.peak_error,
        redirected=task.refits,
    )
    print(case, row["nonzero"], *[round(v, 4) for v in (a.min(), a.max(), row["mean_m_s2"])], flush=True)
    np.savez_compressed(folder / (case + ".npz"), **z, names=np.asarray(r.names), q=task.q, ids=task.ids)
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("--workers", type=int, default=7)
    parser.add_argument("--level", type=int, choices=range(1, 6), default=4)
    parser.add_argument("--output", type=Path, default=DEST)
    args = parser.parse_args()
    if args.level != 4 and args.output == DEST:
        parser.error("Use --output for an alternative grid")
    args.output.mkdir(parents=True, exist_ok=True)
    direction, triangles, weight = sphere(args.level)
    np.savez_compressed(
        args.output / "grid.npz", direction=direction, triangles=triangles, weight=weight
    )
    with ProcessPoolExecutor(args.workers) as pool:
        rows = list(pool.map(run, [(args.archive, k, args.level, args.output) for k in CASES]))
    write_rows("summary", rows, args.output)


if __name__ == "__main__":
    main()
