"""RX-78 shoulder tracking, shield occlusion, and free-base counter-motion.

Use the existing idealised left forearm mount and a 3 tonne shield. This
payload is a separate experiment from the five matched bare vehicle runs.
"""

import argparse
from copy import deepcopy
from itertools import combinations
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace

import fcl
import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from .build import compile_urdf, urdf, write
from .clearance import audit
from .common import D2R, fk
from .contact import enable
from .counterstroke import Manipulation
from .effort import Vehicle
from .flight import PERIOD, AllocationError, flight
from .mechanical import SLEEVE, aggregate
from .ms_aperture import Streams, fired, gap, hits, load_mesh, skins, transform
from .ms_model import Surveyed
from .ms_trim import FLIGHT, OUT
from .payload import Load, articulated_elbow, with_roll

# Left pitch, elevation, upper-arm twist, elbow flexion, forearm roll.
# A direct interpolation hits the body. Swing the plate clear laterally first.
VIA = (68.0, 80.0, -6.0, 98.0, 42.0)
GOAL = (68.0, -2.0, 44.0, 100.6, 114.0)
FOLDER = OUT / "guard"
LOUVRES = ("shoulder_fore_l", "shoulder_aft_l")


def setup(dest, mass=3000.0, *, shared_only=False):
    p = Surveyed("rx78", "ms_grille")
    if shared_only:
        # Kinematic sensitivity: both shell and port follow the common
        # shoulder swing, before the upper arm's own axial twist. Change
        # neither inertial proxies nor the shared pressure budget.
        p.scan = deepcopy(p.scan)
        for side, cap in p.scan["armour"].items():
            link = cap["link"] = "shoulder_out_" + side + "_bearing"
            for jet in p.ports:
                if jet.name.startswith("shoulder_") and jet.name.endswith("_" + side):
                    jet.link = jet.mounting = link
                    next(m for m in p.registration if m["name"] == jet.name)["link"] = link
        p.data["ports"] = [j.record() for j in p.ports]
    p.joints = articulated_elbow(p.joints)
    p.q = with_roll(p.q)
    pc = Load(shield_kg=mass).pieces()[0]
    p.parts["fore_l"].append(pc)
    # The small coaxial bearing already belongs to the original mass budget.
    p.parts["hull"][0]["mass"] -= SLEEVE
    p.gross += pc["mass"]
    p.blocks = aggregate(p.parts, p.joints, p.gross)
    path = dest / "guard.urdf"
    urdf(p.name, p.blocks, p.ports, path, table=p.joints)
    p.xml = compile_urdf(path)
    p.model = mj.MjModel.from_xml_string(p.xml)
    enable(SimpleNamespace(plant=p, q=p.q, name=p.profile))
    path.with_suffix(".xml").write_text(p.xml)
    r = Vehicle(p.name, model=p.model, description=p.data, table=p.joints)
    return p, r


def plan(p, r, kind):
    keys = np.array([GOAL] if kind == "direct" else [VIA, GOAL]) * D2R
    # Relative joint mobility. Keep a little hip abduction reserve by
    # projecting the preferred outward motion into the null space.
    w = np.array(
        [96.0, 56.0, 56.0, 72.0, 45.0, 25.0, 32.0, 35.0, 20.0, 24.0, 45.0, 25.0, 32.0, 35.0, 20.0, 24.0]
    )

    def posture(q):
        v = 0.12 * (p.q - q)
        v[[10, 16]] += 0.3 * np.exp(-q[[10, 16]] / (8 * D2R))
        return v

    return Manipulation(r, p.q, np.arange(5), keys, w if kind == "ambac" else None, bias=posture)


def cover(centre, A, size):
    """Fraction of a 2.7 x 4.5 m window with a plate in front of it.

    The grid is only a diagnostic for frontal projection. It does not
    imply a hit probability or an estimate of ballistic protection.
    """
    y, z = np.meshgrid(np.linspace(-1.345, 1.345, 270), np.linspace(0.255, 4.745, 450))
    points = np.stack([np.full_like(y, 1.18), y, z], -1).reshape(-1, 3)
    a = (points - centre) @ A
    u = np.where(abs(A[0]) < 1.0e-12, 1.0e-12, A[0])
    d0 = (-np.array(size) * 0.5 - a) / u
    d1 = (np.array(size) * 0.5 - a) / u
    return float(np.mean(np.maximum(0.0, np.minimum(d0, d1).max(1)) <= np.maximum(d0, d1).min(1)))


class Survey:
    def __init__(self, mesh, p, r):
        self.p = p
        self.r = r
        self.objects = skins(mesh, p, split=True)
        self.pc = p.parts["fore_l"][-1]
        self.shield = fcl.CollisionObject(fcl.Box(*self.pc["size"]))
        self.jets = Streams(p)
        self.n = np.array([j.axis for j in p.ports])
        self.jets.replace_shells(self.objects, self.n)
        self.flags = r.aux & r.usable & ~np.isin(r.names, FLIGHT["rx78"][2])
        self.left = [r.names.index(s) for s in LOUVRES]
        self.moving = [j for j in self.objects if j not in ("main_l", "main_r")]
        adjacent = p.adjacent_links()
        # Adjacent visual shells meet at the shoulder pivot at rest.
        # Retain all shield, exhaust and non-neighbour checks.
        for side, cap in p.scan["armour"].items():
            adjacent.update(frozenset((cap["link"], k)) for k in ("hull", "upper_" + side))
        self.checks = [
            (k, l) for k, l in combinations(self.moving, 2) if frozenset([k, l]) not in adjacent
        ]
        self.last = {}

    def frame(self, q):
        pose = fk(self.p.joints, q)
        for k in self.moving:
            transform(self.objects[k], *pose[k])
        x, A = pose["fore_l"]
        centre = x + A @ self.pc["center"]
        transform(self.shield, centre, A)
        return pose, centre, A

    def blocked(self, pose, j):
        m = self.p.ports[j]
        vol = self.jets.jet(j, self.n[j], np.array(m.pos), pose[m.link])
        result = [str(k) for k, v in self.objects.items() if hits(vol, v)]
        if hits(vol, self.shield):
            result.append("shield")
        return result

    def gating(self, path, T, settle):
        """Enclose the complete nominal valve tick, with 10 ms padding.

        Impose both the visual surface and the analytical proxy constraints.
        A second pass on the integrated trajectory is required below.
        """
        t = np.arange(round((T + settle) / PERIOD) * 4 + 1) * PERIOD / 4
        q = path.sample(t, T).q
        clear = np.broadcast_to(self.flags, (len(t), len(self.flags))).copy()
        for i, row in enumerate(q):
            if t[i] > T:
                clear[i] = clear[i - 1]
                continue
            pose, _, _ = self.frame(row)
            for j in np.flatnonzero(self.flags):
                clear[i, j] = not self.blocked(pose, j)
        # Two simple proxy cones can extend beyond the actual openings.
        # Screen those as well, resolving every affected interval.
        from .plume import Exposure

        track = Exposure(t)
        audit(
            self.p.name, q, clear, prototype=self.p, exposure=(track, clear.astype(float), self.r.caps)
        )
        for (name, _), steps in track.samples.items():
            j = self.r.names.index(name)
            idx = np.array(list(steps), int)
            clear[idx, j] = False
            clear[idx + 1, j] = False
        return np.array([clear[max(0, i - 1) : i + 6].all(0) for i in range(0, len(t) - 1, 4)])

    def inspect(self, z):
        q = z["qpos"][:, 7:]
        shots = fired(z["u"])
        mask = np.empty((len(q), 2), bool)
        lower = np.inf
        closest = None
        pairs = {}
        flame = {}

        def hit(record, k, i):
            record.setdefault(k, float(z["t"][i]))

        for i, row in enumerate(q):
            pose, centre, A = self.frame(row)
            for k, obj in self.objects.items():
                g = gap(self.shield, obj)
                if g < lower:
                    lower, closest = g, str(k)
                if g <= 0 or hits(self.shield, obj):
                    hit(pairs, "shield/" + k, i)
            for k, l in self.checks:
                if hits(self.objects[k], self.objects[l]):
                    hit(pairs, k + "/" + l, i)
            for j in set(self.left) | set(np.flatnonzero(shots[i])):
                contacts = self.blocked(pose, j)
                if j in self.left:
                    mask[i, self.left.index(j)] = not contacts
                if shots[i, j]:
                    for link in contacts:
                        hit(flame, self.r.names[j] + "/" + link, i)
        z["left_clear"] = mask
        x, B = fk(self.p.joints, q)[self.p.ports[self.left[0]].link]
        z["shoulder_reaction"] = np.stack([B @ self.n[j] for j in self.left], axis=1)
        z["shoulder_mouth"] = np.stack([x + B @ self.p.ports[j].pos for j in self.left], axis=1)
        proxy = audit(self.p.name, q, shots, prototype=self.p)
        both = mask.all(1)
        last = np.flatnonzero(~both)
        first = 0 if not len(last) else last[-1] + 1
        rotation = Rotation.from_quat(z["qpos"][-1, 3:7], scalar_first=True).as_matrix()
        return dict(
            self_contact=pairs,
            plume_contact=flame,
            proxy=proxy,
            minimum_shield_gap_m=float(lower),
            closest_link=closest,
            first_continuously_clear_s=float(z["t"][first]) if first < len(q) else None,
            left_clear_start=mask[0].tolist(),
            left_clear_end=mask[-1].tolist(),
            left_impulse_Ns=(z["u"][:-1, self.left].sum(0) * (z["t"][1] - z["t"][0])).tolist(),
            final_centre_m=centre.tolist(),
            final_plate_normal=A[:, 1].tolist(),
            frontal_cover=cover(centre, A, self.pc["size"]),
            initial_direction_cover=cover(rotation @ centre, rotation @ A, self.pc["size"]),
        )


def direct(p, r, mesh):
    """Purely geometric rejected reference, no interpenetrating replay."""
    t = np.linspace(0.0, 4.0, 401)
    q = plan(p, r, "direct").sample(t, 4.0).q
    s = Survey(mesh, p, r)
    raw = {}
    physical = {}
    for i, row in enumerate(q):
        s.frame(row)
        for k, v in s.objects.items():
            if hits(s.shield, v):
                raw.setdefault(str(k), float(t[i]))
        r.at(row)
        for c in r.d.contact:
            name = "/".join(r.m.geom(j).name for j in (c.geom1, c.geom2))
            physical.setdefault(name, float(t[i]))
    return dict(samples=len(q), raw_first_s=raw, proxy_first_s=physical)


def run(mesh, p, r, kind, T, dest, *, resolution=1, path=None, save=True):
    if path is None:
        path = plan(p, r, kind)
    survey = Survey(mesh, p, r)
    powered = kind == "rcs"
    settle = 3.0 if powered else 0.4
    gates = survey.gating(path, T, settle) if powered else None
    z, stats = flight(r, path, T, settle=settle, passive=not powered, gates=gates, resolution=resolution)
    result = survey.inspect(z)
    stats.update(
        result,
        kind=kind,
        end_deg=(z["qpos"][-1, 7:] / D2R).tolist(),
        peak_angle_deg=max(stats["path_error_deg"], stats["hold_error_deg"]),
        actual_end_angle_deg=float(
            Rotation.from_quat(z["qpos"][-1, 3:7], scalar_first=True).magnitude() / D2R
        ),
    )
    stats["clear"] = (
        not result["self_contact"] and not result["plume_contact"] and result["proxy"]["passed"]
    )
    stats["on_target"] = bool(stats["clear"] and stats["hold_pass"] and all(result["left_clear_end"]))
    if resolution == 1 and save:
        np.savez_compressed(dest / (kind + ".npz"), **z)
    return stats


def sensitivity(mesh, p, r):
    """Reuse one feed-forward stroke, then re-solve using the actual payload."""
    nominal = plan(p, r, "ambac")
    rows = []
    for mass in (2400.0, 3600.0):
        with TemporaryDirectory() as tmp:
            body, rig = setup(Path(tmp), mass)
        for label, path in (("frozen", nominal), ("updated", plan(body, rig, "ambac"))):
            s = run(mesh, body, rig, "ambac", 4.0, None, path=path, save=False, resolution=2)
            rows.append(
                dict(
                    mass_kg=mass,
                    plan=label,
                    **{
                        k: s[k]
                        for k in (
                            "clear",
                            "on_target",
                            "peak_angle_deg",
                            "actual_end_angle_deg",
                            "work_kJ",
                            "hold_rate_deg_s",
                            "torque_frac",
                            "minimum_shield_gap_m",
                            "initial_direction_cover",
                        )
                    },
                )
            )
    return rows


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("archive", type=Path)
    cli.add_argument("--output", type=Path, default=FOLDER)
    cli.add_argument("--shared-only", action="store_true", help="Shell follows pitch and elevation only")
    args = cli.parse_args()
    dest = args.output / "branch" if args.shared_only else args.output
    dest.mkdir(parents=True, exist_ok=True)
    mesh = load_mesh(args.archive, "rx78")
    p, r = setup(dest, shared_only=args.shared_only)
    out = dict(
        plate=p.parts["fore_l"][-1],
        mass_kg=r.mass,
        shoulder_mounts={j.name: j.link for j in p.ports if j.name.startswith("shoulder_")},
        via=VIA,
        goal=GOAL,
        joints=[j.name for j in p.joints],
        ports=r.names,
        direct=direct(p, r, mesh),
    )
    out["sensitivity"] = sensitivity(mesh, p, r)
    out["matched_10s"] = {
        kind: run(mesh, p, r, kind, 10.0, dest, resolution=2, save=False)
        for kind in ("isolated", "ambac")
    }
    try:
        out["fast_rcs"] = run(mesh, p, r, "rcs", 4.0, dest, save=False)
    except AllocationError as error:
        out["fast_rcs"] = dict(on_target=False, reason=str(error))
    for kind, T in (("isolated", 4.0), ("ambac", 4.0), ("rcs", 10.0)):
        for res in (1, 2):
            row = run(mesh, p, r, kind, T, dest, resolution=res)
            print(
                kind,
                res,
                row["clear"],
                row["peak_angle_deg"],
                row["self_contact"],
                row["plume_contact"],
                row["frontal_cover"],
                flush=True,
            )
            if res == 1:
                out[kind] = row
            else:
                out[kind]["refined"] = row
    # The coarse counter-motion already has a tiny residual. Reintegrate
    # the same spline with two finer clocks to separate truncation from
    # trajectory error, without inferring extra collision certificates.
    path = plan(p, r, "ambac")
    out["convergence"] = []
    for res in (1, 2, 4, 8):
        z, s = flight(r, path, 4.0, settle=0.4, passive=True, resolution=res)
        out["convergence"].append(
            dict(
                dt_s=float(z["t"][1]),
                peak_deg=max(s["path_error_deg"], s["hold_error_deg"]),
                peak_P_Ns=float(r.mass * np.linalg.norm(z["velocity"] - z["velocity"][0], axis=1).max()),
                peak_H_Nms=float(np.linalg.norm(z["H"] - z["H"][0], axis=1).max()),
                positive_kJ=s["work_kJ"],
            )
        )
    write(dest / "results.json", out)


if __name__ == "__main__":
    main()
