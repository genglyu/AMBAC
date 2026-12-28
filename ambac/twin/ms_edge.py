"""Independent line-of-sight and momentum sensitivity of the MS-06 foot graze.

Map the actual triangles into the expanding round plume's unit disk. A
streamline with coordinates (u,v) passes each axial distance z at offset
(r0 + z tan(alpha)) (u,v). Perspective projection keeps edges straight.
A radial sweep integrates the union of visible triangles, counting even
overlapping surfaces only once. No scattering or heating law is inferred.
"""

import argparse
from functools import lru_cache
from pathlib import Path

import numpy as np

from .build import write
from .clearance import frames
from .common import D2R, fk
from .condition import assemble
from .ms_aperture import load_mesh
from .ms_trials import read
from .ms_trim import OUT

DEST = OUT / "edge"
CASE = OUT / "zaku_reverse_brief"


def det(a, b):
    return a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]


@lru_cache(maxsize=8)
def radials(samples):
    theta = (np.arange(samples) + 0.5) * (2 * np.pi / samples)
    return np.column_stack([np.cos(theta), np.sin(theta)])


def intervals(faces, samples):
    """Clip [0,1] against triangle half-planes and merge overlapping radii."""
    e = np.roll(faces, -1, axis=1) - faces
    area = det(e[:, 0], e[:, 1])
    good = np.abs(area) > 1.0e-13
    edge = e[good] * np.sign(area[good])[:, None, None]
    origin = det(edge, faces[good])
    # The closest point of the supporting half-plane is outside the disk.
    keep = (origin < np.linalg.norm(edge, axis=-1)).all(1)
    poles = radials(samples)
    if not keep.any():
        return None
    edge = edge[keep]
    origin = origin[keep]
    lo = np.zeros((len(edge), samples))
    hi = np.ones_like(lo)
    for j in range(3):
        a = det(edge[:, j, None], poles)
        b = origin[:, j, None]
        val = b / np.where(a == 0.0, 1.0, a)
        lo = np.maximum(lo, np.where(a > 0.0, val, 0.0))
        hi = np.minimum(hi, np.where(a < 0.0, val, 1.0))
        hi[(a == 0.0) & (b > 0.0)] = 0.0
    at = np.flatnonzero((lo < hi).any(0))
    if not len(at):
        return None
    lo, hi = lo[:, at], hi[:, at]
    hi[hi <= lo] = 0.0
    sort = np.argsort(lo, axis=0)
    lo = np.take_along_axis(lo, sort, axis=0)
    hi = np.take_along_axis(hi, sort, axis=0)
    lo[1:] = np.maximum(lo[1:], np.maximum.accumulate(hi, axis=0)[:-1])
    j, k = np.nonzero(hi > lo)
    return lo[j, k], hi[j, k], poles[at[k]]


def weights(faces, samples):
    """Return the blocked fraction and first moments for two radial profiles."""
    result = intervals(faces, samples)
    if result is None:
        return np.zeros((2, 3))
    u, v, e = result
    # p=1 or p=2(1-rho^2). Both integrate to one on the unit disk
    # with normalized area dA/pi. The moments weight transverse momentum.
    uniform = np.r_[np.sum(v**2 - u**2), 2.0 / 3.0 * (v**3 - u**3) @ e]
    centre = 2.0 * uniform - np.r_[np.sum(v**4 - u**4), 4.0 / 5.0 * (v**5 - u**5) @ e]
    return np.stack([uniform, centre]) / samples


class Foot:
    def __init__(self, archive):
        p = self.p = assemble("zaku_ms_outer", physical=True).plant
        v, f, labels, links = load_mesh(archive, "zaku")
        group = np.array([links[x] for x in labels])
        faces = f[(group[f] == "foot_l").all(1)]
        root = fk(p.joints, p.q * 0)["foot_l"][0]
        self.triangles = v[faces] - root
        self.jet = next(i for i, j in enumerate(p.ports) if j.name == "main_l")
        self.radius = p.ports[self.jet].radius_m

    def projection(self, x, R, mouth, axis, alpha):
        basis = frames(-axis[None])[0]
        uv = (self.triangles @ R.T + x - mouth) @ basis
        depth = uv[:, :, 2:]
        if depth.min() < 0.032 or depth.max() > 34.0:
            raise ValueError("Only applies to a foot entirely inside the axial window")
        uv = uv[:, :, :2] / (self.radius + np.tan(alpha * D2R) * depth)
        delta = uv - np.roll(uv, 1, axis=1)
        a = np.sum(uv * delta, axis=-1) / np.maximum(np.sum(delta**2, axis=-1), 1.0e-20)
        gap = np.linalg.norm(uv - np.clip(a, 0.0, 1.0)[:, :, None] * delta, axis=-1).min()
        return uv, basis, float(gap)


def sample(foot, cfg, res, alpha, points):
    z = np.load(CASE / ("flight.npz" if res == 1 else "refined_mesh.npz"))
    t = z["t"]
    h = 0.01 / res
    j = cfg["gimbal"]["ids"].index(foot.jet)
    u = z["u"][:, foot.jet]
    on = np.flatnonzero(u[:-1] > 1.0e-7)
    rows = []
    mass = np.zeros((len(t), 2))
    for i in np.unique(np.r_[on, on + 1]):
        x, A = fk(foot.p.joints, z["qpos"][i, 7:])["foot_l"]
        faces, _, gap = foot.projection(x, A, z["lip"][i, j], z["gimbal"][i, j], alpha)
        w = weights(faces, points)
        mass[i] = w[:, 0]
        if np.any(mass[i] > 0.0) or gap < 1.03:
            rows.append(
                dict(t_s=float(t[i]), closest_radius=gap, uniform=float(w[0, 0]), centre=float(w[1, 0]))
            )
    # Valves are piecewise constant. Do not average across a valve edge.
    value = h * u[:-1] @ (0.5 * (mass[:-1] + mass[1:]))
    return dict(
        dt_s=h,
        alpha_deg=alpha,
        angular_samples=points,
        uniform_impulse_Ns=float(value[0]),
        centre_impulse_Ns=float(value[1]),
        peak_uniform=float(mass[:, 0].max()),
        peak_centre=float(mass[:, 1].max()),
        frames=rows,
    )


class Absorb:
    """Apply the blocked momentum along its line of action at each RK stage.

    All rays share a virtual apex. Applying the resultant there on the foot
    yields exactly the force and moment of the intercepted rays. No pressure
    feedback from the foot to the nozzle or thermal model is postulated.
    """

    def __init__(self, foot, profile, points=2048):
        self.foot = foot
        self.profile = profile
        self.samples = points
        self.peak = 0.0
        self.axial = 0.0
        self.occupied = 0.0
        self.clock = [np.inf, 0.0]

    def __call__(self, r, d, levels, points, forces, h):
        j = self.foot.jet
        level = levels[j]
        if level <= 1.0e-7:
            return None
        body = r.m.body("foot_l").id
        axis = forces[j] / level
        uv, basis, distance = self.foot.projection(
            d.xpos[body], d.xmat[body].reshape(3, 3), points[j], axis, 5.0
        )
        w = weights(uv, self.samples)[self.profile]
        if w[0] <= 1.0e-13:
            return None
        slope = np.tan(5.0 * D2R)
        load = level * (basis @ np.r_[slope * w[1:], w[0]])
        self.peak = max(self.peak, np.linalg.norm(load))
        self.axial += h * w[0] * level
        self.occupied += h
        self.clock = [min(d.time, self.clock[0]), max(d.time, self.clock[1])]
        return body, points[j] + axis * self.foot.radius / slope, load


def rerun(args):
    from scipy.spatial.transform import Rotation

    from .feedback_flight import rollout
    from .ms_aperture import replay

    archive, index, res = args
    name = ("uniform", "centre")[index] + "_" + str(res)
    foot = Foot(archive)
    absorb = Absorb(foot, index)
    flight = rollout(read(CASE / "input.json"), resolution=res, plume_load=absorb)
    flight.save(DEST / name)
    s = flight.report
    z = flight.series
    audit = replay(foot.p, load_mesh(archive, "zaku"), z, s["gimbal"]["ids"])
    if not audit["exposure"]["brief_ok"] or set(audit["exposure"]["pairs"]) != {"main_l/foot_l"}:
        raise ValueError("Unexpected secondary contact")
    base = np.load(CASE / ("flight.npz" if res == 1 else "refined_mesh.npz"))
    index0 = int(round(0.6 / s["step_s"]))
    view = slice(index0, index0 + 1)
    q = z["qpos"][view]
    b = base["qpos"][view]
    rot = (
        Rotation.from_quat(q[:, 3:7], scalar_first=True)
        * Rotation.from_quat(b[:, 3:7], scalar_first=True).inv()
    )
    summary = {
        k: s[k]
        for k in (
            "cutoff_s",
            "fuel_kg",
            "work_kJ",
            "target_error_deg",
            "hold_rate_deg_s",
            "P_error_Ns",
            "H_error_Nms",
            "energy_error_J",
            "hold_speed_m_s",
            "step_s",
        )
    }
    summary.update(
        id=name,
        axial_impulse_Ns=float(absorb.axial),
        peak_force_N=float(absorb.peak),
        flight_window_s=absorb.clock,
        occupied_s=absorb.occupied,
        skin=audit,
        delta_angle_at_exit_deg=float(rot.magnitude()[0] / D2R),
        delta_joint_at_exit_deg=float(abs(q[:, 7:] - b[:, 7:]).max() / D2R),
        secondary_P_Ns=float(np.linalg.norm(z["plume_transfer"][-1, :3])),
        secondary_H_Nms=float(np.linalg.norm(z["plume_transfer"][-1, 3:])),
        secondary_dv_m_s=float(np.linalg.norm(z["plume_transfer"][-1, :3]) / s["mass_kg"]),
    )
    print(name, absorb.axial, absorb.peak, s["cutoff_s"], s["fuel_kg"], flush=True)
    write(DEST / name / "result.json", summary)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    a = parser.parse_args()
    foot = Foot(a.archive)
    DEST.mkdir(exist_ok=True, parents=True)
    rows = []
    for res in (1, 2):
        cfg = read(CASE / ("feedback.json" if res == 1 else "refined.json"))
        for alpha, points in [(3.0, 2048), (5.0, 1024), (5.0, 4096), (5.0, 16384)]:
            r = sample(foot, cfg, res, alpha, points)
            print(
                res,
                alpha,
                points,
                len(r["frames"]),
                r["peak_uniform"],
                r["uniform_impulse_Ns"],
                flush=True,
            )
            rows.append(r)
    write(DEST / "coverage.json", rows)
    from concurrent.futures import ProcessPoolExecutor

    with ProcessPoolExecutor(4) as pool:
        records = list(pool.map(rerun, [(a.archive, i, res) for i in (0, 1) for res in (1, 2)]))
    write(DEST / "response.json", records)


if __name__ == "__main__":
    main()
