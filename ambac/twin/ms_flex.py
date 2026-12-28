"""One-way finite-mass cable experiment driven by recorded socket motion.

A moving material grid feeds the guide, while its other end is fastened
to the hand. A backward Euler step is a convex, tension-only chain solve.
These node reactions are diagnostic. They do not retrospectively change
the original MuJoCo trajectory, its controller, or its pass/fail decision.
"""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from scipy.interpolate import CubicHermiteSpline
from scipy.linalg import solveh_banded
from scipy.spatial.transform import Rotation

from .build import write
from .common import D2R, unit
from .ms_lines import dot, margin_bound, norm
from .ms_turn import OUT
from .state_study import write_rows


def kinematics(z, side, t):
    def interpolate(x, v):
        f = CubicHermiteSpline(z["t"], x, v)
        return f(t), f(t, nu=1)

    def endpoint(q, v, p):
        R = Rotation.from_quat(q[:, 3:7], scalar_first=True)
        return interpolate(p, v[:, :3] + np.cross(R.apply(v[:, 3:6]), p - q[:, :3]))

    a, va = endpoint(z["qpos"], z["qvel"], z["tip_" + side])
    b, vb = endpoint(z["pod_" + side], z["vel_" + side], z["end_" + side])
    paid, rate = interpolate(z["line_" + side], z["speed_" + side])
    return a, b, va, vb, paid, rate


class Span:
    """Equal rest-length cells with a material coordinate fixed to the eye.

    Nodes store inertial position and *material* velocity. At payout L, the
    grid samples xi=(u-1)L. Thus remapping a new u to the previous u uses
    1+(u-1)L_new/L_old, and a short linear extrapolation at the fairlead.
    """

    def __init__(self, n, density, dt, k, c):
        if n < 3 or min(density, dt, k) <= 0 or c < 0:
            raise ValueError("Bad finite-mass cable properties")
        self.n = n
        self.u = np.linspace(0.0, 1.0, n + 1)
        self.density = density
        self.dt = dt
        self.k = k
        self.c = c
        # Three Cartesian coordinates per free node. Each row of the
        # symmetric Hessian couples only the two adjacent material cells.
        ix = np.arange(3 * (n - 1)).reshape(-1, 3)
        a, b = np.tril_indices(3)
        self.diagonal = (a - b, ix[:, b])
        self.off = (3 + np.arange(3)[:, None] - np.arange(3), ix[:-1, None, :])
        self.band = np.zeros((6, 3 * (n - 1)))
        self.eye = np.eye(3)

    def solve(self, stiffness, rhs):
        J = self.band
        D = stiffness[:-1] + stiffness[1:]
        J[self.diagonal] = D[:, *np.tril_indices(3)]
        J[self.off] = -stiffness[1:-1]
        J[0] += self.mass_term
        return solveh_banded(J, rhs.reshape(-1), lower=True, check_finite=False).reshape(-1, 3)

    def set_start(self, a, b, va, vb, length, rate):
        self.length = length
        self.x = a + self.u[:, None] * (b - a)
        self.velocity = (
            va + self.u[:, None] * (vb - va) + (1 - self.u[:, None]) * (rate / length) * (b - a)
        )
        self.extension = np.full(self.n, max(0.0, norm(b - a) - length))
        self.residual = 0.0
        self.iterations = 0

    def advance(self, a, b, L):
        if L <= 0:
            raise ValueError("Cable end crossed the eye")
        n, h = self.n, self.dt
        self.mass_term = self.density * L / n / (h * h)
        # Remap both position and velocity before applying the new
        # Dirichlet conditions. The end of the cable has no through-flow.
        s = n * (1 + (self.u - 1) * (L / self.length))
        j = np.clip(np.floor(s).astype(int), 0, n - 1)
        w = (s - j)[:, None]
        if s[1] < -1:
            raise ValueError("Subdivide to resolve payout")
        prior = (1 - w) * self.x[j] + w * self.x[j + 1]
        predict = prior + h * ((1 - w) * self.velocity[j] + w * self.velocity[j + 1])
        prev = np.interp(0.5 * (s[:-1] + s[1:]) - 0.5, np.arange(n), self.extension)
        # Each series element contributes k*N and c*N. Lag the smooth
        # activation of the dashpot one step. Compression has zero force.
        damp = self.c / h * np.minimum(1.0, prev / 0.002)
        k = n * (self.k + damp)
        free = (L + damp * prev / (self.k + damp)) / n
        x = predict.copy()
        x[0], x[-1] = a, b

        def energy(y):
            stretch = np.maximum(0.0, norm(np.diff(y, axis=0)) - free)
            return 0.5 * (
                self.mass_term * np.sum((y[1:-1] - predict[1:-1]) ** 2) + (k * stretch) @ stretch
            )

        for _it in range(60):
            edge = np.diff(x, axis=0)
            lengths = norm(edge)
            d = edge / lengths[:, None]
            stretched = lengths - free
            tension = k * np.maximum(0.0, stretched)
            F = d * tension[:, None]
            rhs = F[1:] - F[:-1] - self.mass_term * (x[1:-1] - predict[1:-1])
            residual = float(abs(rhs).max())
            if residual < 1.0e-5:
                break
            axial = k * (stretched > 0.0)
            cross = tension / lengths
            K = (axial - cross)[:, None, None] * d[:, :, None] * d[:, None, :] + cross[
                :, None, None
            ] * self.eye
            step = self.solve(K, rhs)
            scale = 1.0
            before = energy(x)
            slope = float(np.sum(step * rhs))
            trial = x.copy()
            while True:
                trial[1:-1] = x[1:-1] + scale * step
                if energy(trial) <= before - 0.0001 * scale * slope + 1.0e-10 * (1.0 + before):
                    break
                scale *= 0.5
                if scale < 1.0e-12:
                    raise ArithmeticError("Chain line search stalled")
            x = trial
        else:
            raise ArithmeticError(("Cable did not converge", residual, L))
        self.length = L
        self.extension = np.maximum(n * lengths - L, 0.0)
        self.velocity = (x - prior) / h
        self.x = x
        self.iterations = max(self.iterations, _it + 1)
        self.residual = max(self.residual, residual)
        return tension, d


def solve(z, config, side, n, density, sub):
    t0 = z["t"]
    t = np.linspace(t0[0], t0[-1], (len(t0) - 1) * sub + 1)
    h = t[1] - t[0]
    a, b, va, vb, paid, rate = kinematics(z, side, t)
    model = Span(n, density, h, config["stiffness"], config["damping"])
    model.set_start(a[0], b[0], va[0], vb[0], paid[0], rate[0])
    shape = np.empty((len(t), n + 1, 3))
    axial = np.empty((len(t), n))
    shape[0] = model.x
    axial[0] = z["tension_" + side][0]
    for i in range(1, len(t)):
        axial[i], _ = model.advance(a[i], b[i], paid[i])
        shape[i] = model.x
    np.testing.assert_allclose(shape[::sub, 0], z["tip_" + side], atol=1.0e-9, rtol=0)
    np.testing.assert_allclose(shape[::sub, -1], z["end_" + side], atol=1.0e-9, rtol=0)
    chord = b - a
    length = norm(chord)
    axis = unit(chord)
    delta = shape - a[:, None, :]
    offset = delta - dot(delta, axis[:, None, :])[:, :, None] * axis[:, None, :]
    bow = norm(offset).max(1)
    edges = np.diff(shape, axis=1)
    dirs = unit(edges)
    tangent = dot(dirs, axis[:, None, :])
    sloped = np.arccos(np.clip(tangent, -1.0, 1.0)) / D2R
    force = dirs[:, -1] * axial[:, -1, None]
    lateral = norm(force - axis * dot(axis, force)[:, None])
    j = np.argmax(bow)
    return (
        t,
        shape,
        dict(
            side=side,
            segments=n,
            kg_m=density,
            dt_s=h,
            peak_mass_kg=float(paid.max() * density),
            max_bow_mm=float(bow[j] * 1000),
            peak_s=float(t[j]),
            length_m=float(length[j]),
            peak_tension_N=float(axial.max()),
            max_extra_N=float(np.max(abs(axial[::sub, -1] - z["tension_" + side]))),
            max_transverse_N=float(lateral.max()),
            max_slope_deg=float(sloped.max()),
            max_guide_delta_deg=float(sloped[:, 0].max()),
            max_eye_delta_deg=float(sloped[:, -1].max()),
            solver_residual_N=model.residual,
            max_iterations=model.iterations,
            monotone=bool(tangent.min() > 0),
        ),
        dict(bow=bow, transverse=lateral, guide=axial[:, 0], eye=axial[:, -1], slope=sloped.max(1)),
    )


def densify(z, t):
    """Only braced poses, without synthesising intermediate valve commands."""
    from scipy.spatial.transform import Slerp

    def pose(q, v):
        positions = CubicHermiteSpline(z["t"], q[:, :3], v[:, :3])(t)
        spin = Slerp(z["t"], Rotation.from_quat(q[:, 3:7], scalar_first=True))(t)
        return np.column_stack(
            (
                positions,
                spin.as_quat(scalar_first=True),
                np.broadcast_to(q[0, 7:], (len(t), q.shape[1] - 7)),
            )
        )

    out = dict(t=t, qpos=pose(z["qpos"], z["qvel"]))
    if "gimbal" in z:
        out["gimbal"] = z["gimbal"]
    for side in "lr":
        out["pod_" + side] = pose(z["pod_" + side], z["vel_" + side])
        a, b, _, _, paid, _ = kinematics(z, side, t)
        out.update(
            {"tip_" + side: a, "end_" + side: b, "range_" + side: norm(b - a), "line_" + side: paid}
        )
    return out


def calculate(args):
    from copy import copy
    from dataclasses import replace

    from .ms_lines import swept_mesh, tube_points
    from .ms_rendezvous import Moving
    from .ms_turn import parse
    from .ms_wire_mesh import verify_wire
    from .ms_wire_study import skin

    name, n, density, sub, archive, root = args
    folder = OUT / name
    cfg = json.loads((folder / "result.json").read_text())
    if not cfg["strict_pass"]:
        raise ValueError("Need a completed release-to-lock flight")
    with np.load(folder / "flight.npz") as f:
        z = dict(f)
    record = {}
    samples = {}
    worst_pad = 0.0
    for side in "lr":
        t, x, r, channels = solve(z, cfg["config"], side, n, density, sub)
        record[side] = r
        # Tube covers every material point, including any axial deviations
        # from a uniform chord parameter. Taking the same u at both ends
        # of each step preserves the bound under linear interpolation.
        chord = x[:, :1] + np.linspace(0, 1, n + 1)[None, :, None] * (x[:, -1:] - x[:, :1])
        pad = float(norm(x - chord).max())
        worst_pad = max(worst_pad, pad)
        r["pad_m"] = pad
        for k, v in channels.items():
            samples[k + "_" + side] = v[::sub]
        if (name == "turn" or name.startswith("via/")) and n == 24 and density == 1:
            samples["nodes_" + side] = x[::sub]
        if name.startswith("via/"):
            order = cfg["change"]["order"]
            after = t >= order["activate_s"] - 1e-6
            before = after & (t <= order["via_s"] + 1e-6)
            r["after_switch_mm"] = float(1000 * channels["bow"][after].max())
            r["to_waypoint_mm"] = float(1000 * channels["bow"][before].max())
            # Triangle inequality, retaining the guide/eye frame measured
            # in the rigid-body run. This estimate applies to sampled times.
            r["sampled_bend_bound_deg"] = float(
                max(
                    np.max(z["guide_deg_" + side]) + r["max_guide_delta_deg"],
                    np.max(z["eye_deg_" + side]) + r["max_eye_delta_deg"],
                )
            )
        k = t >= cfg["schedule_s"][side]["end"] - 1.0e-6
        r["dark_bow_mm"] = float(channels["bow"][k].max() * 1000.0)
    dense = densify(z, t)
    task, drive = parse(json.loads((folder / "input.json").read_text()))
    sim = Moving(task, cfg=drive)
    # Inflate the wire in *independent* copies for shell and plume tests.
    expanded = copy(sim)
    radius = sim.cfg.wire_radius + worst_pad
    expanded.cfg = replace(sim.cfg, wire_radius=radius)
    pair, _ = tube_points(sim, dense)
    bound = margin_bound(*pair["l"], *pair["r"], radius, radius)
    if archive:
        mesh = skin(archive)
        swept = swept_mesh(mesh, expanded, dense)
        surfaces = verify_wire(mesh, expanded.cfg, z)
        clear = swept["clear"] and not surfaces["hits"]
    else:
        swept = surfaces = clear = None
    row = dict(
        id=name,
        segments=n,
        kg_m=density,
        dt_ms=round(1000 * t[1], 6),
        enlargement_mm=worst_pad * 1000.0,
        gap_m=float(bound.min()),
        geometry_clear=clear,
        monotone=all(d["monotone"] for d in record.values()),
        left_mm=record["l"]["max_bow_mm"],
        right_mm=record["r"]["max_bow_mm"],
        **{
            k: max(d[k] for d in record.values())
            for k in (
                "max_slope_deg",
                "max_transverse_N",
                "peak_tension_N",
                "max_extra_N",
                "dark_bow_mm",
                "solver_residual_N",
            )
        },
    )
    if name.startswith("via/"):
        for key in ("after_switch_mm", "to_waypoint_mm", "sampled_bend_bound_deg"):
            row[key] = max(r[key] for r in record.values())
    stem = f"{name.replace('/', '_')}_{n}_{int(1000 * density)}"
    write(root / (stem + ".json"), dict(**row, sides=record, swept=swept, skin=surfaces))
    np.savez_compressed(root / (stem + ".npz"), t=z["t"], **samples)
    print(stem, round(row["left_mm"], 3), round(row["right_mm"], 3), clear, flush=True)
    return row


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--archive", type=Path)
    ap.add_argument("--output", type=Path)
    ap.add_argument("--workers", type=int, default=6)
    family = ap.add_mutually_exclusive_group()
    family.add_argument(
        "--returning", action="store_true", help="Replay the two late redirects with finite cable mass"
    )
    family.add_argument(
        "--via", action="store_true", help="Check finite-mass tether motion during both re-extensions"
    )
    a = ap.parse_args()
    if not (a.archive or a.output):
        ap.error("Choose --archive or a separate --output without skins")
    if a.via:
        family_name = "via/flex"
        cases = ("via/h01/via", "via/margin/u01/via")
    elif a.returning:
        family_name = "reserve/flex"
        cases = ("bridge/medium_268", "reserve/large_308")
    else:
        family_name = "flex"
        cases = ("turn", "wide", "split")
    dest = a.output or OUT / family_name
    dest.mkdir(exist_ok=True, parents=True)
    tests = [
        (key, n, rho, n // 6, a.archive, dest)
        for key in cases
        for rho in (0.25, 1.0, 4.0)
        for n in (
            (12, 24, 48)
            if key in ("turn", "reserve/large_308", "via/margin/u01/via") and rho == 1
            else (12, 24)
        )
    ]
    with ProcessPoolExecutor(a.workers) as pool:
        rows = list(pool.map(calculate, tests))
    write_rows("summary", rows, dest)


if __name__ == "__main__":
    main()
