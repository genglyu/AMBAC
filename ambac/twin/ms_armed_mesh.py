"""Check the measured right-hand weapon, both shoulder banks and the free plate."""

import fcl
import numpy as np
from scipy.spatial.transform import Rotation

from .common import fk
from .ms_aperture import Audit, HullExhaust, gap, hits, load_mesh, transform
from .ms_armed import local_shield
from .ms_cargo import OUT as GEAR
from .ms_cargo import equipment, placed
from .ms_guard import Survey as Guard
from .ms_separation import shell
from .ms_shield import projected, registered
from .ms_trials import read


class Survey(Guard):
    def __init__(self, source, item, craft, r):
        p = craft.plant
        v, f, b, links = load_mesh(source, "rx78")
        reg, items = equipment(source, "rx78")
        saved = read(GEAR / "rx78" / "registration.json")
        if reg["sha256"] != saved["sha256"]:
            raise ValueError("The right-hand asset differs from the inertia study")
        piece = items[item]
        # The launcher uses a rotated grip. Apply it to the wrist and
        # its hand-shell descendants even for checks against the shield.
        mask = np.isin(b, [28, 29, 30, 31, 32])
        wrist = p.pivots["elbow_r"] + reg["wrist_m"]
        v = v.copy()
        v[mask] = wrist + Rotation.from_euler("z", piece.meta["wrist_deg"], degrees=True).apply(
            v[mask] - wrist
        )
        super().__init__((v, f, b, links), p, r)
        self.registration, self.points, self.triangles = registered(source)
        np.testing.assert_allclose(self.registration["size_m"], self.pc["size"], atol=1.0e-8)
        self.shield = shell(self.points, self.triangles, np.zeros(3))
        self.fore = shell(v, f[(b[f] == reg["elbow"]).all(1)], p.pivots["elbow_r"])
        self.obj = shell(placed(piece), piece.faces, np.zeros(3))
        self.objects["equipment"] = self.obj
        self.adapter = p.parts["fore_l"][-2]
        self.objects["adapter"] = fcl.CollisionObject(fcl.Box(*self.adapter["size"]))
        self.outlets = [
            *self.left,
            *(r.names.index(n[:-1] + "r") for n in ("shoulder_fore_l", "shoulder_aft_l")),
        ]

    def check(self, z, row, *, steering=None, detached=False):
        """During braking also sweep all active jets across the spinning shield."""
        q = z["qpos"][:, 7:]
        t = z["t"]
        if steering is not None:
            engine = HullExhaust(self.p, z, self.objects, steering)
            log = Audit(t)
        center, R = local_shield(z)
        poses = fk(self.p.joints, q)
        mask = np.empty((len(t), len(self.outlets)), bool)
        shield_gap = np.full(len(t), np.inf)
        gear_gap = np.full(len(t), np.inf)
        gear_to_plate = np.full(len(t), np.inf)
        dock_gap = np.full(len(t), np.inf)
        first = {}
        closest = None

        def contact(pair, i):
            first.setdefault(pair, float(t[i]))

        for i in range(len(t)):
            pose = {link: (x[i], A[i]) for link, (x, A) in poses.items()}
            if steering is not None:
                engine.step(i)
            for link in self.moving:
                transform(self.objects[link], *pose[link])
            x, B = pose["fore_l"]
            transform(self.objects["adapter"], x + B @ self.adapter["center"], B)
            transform(self.obj, *pose["fore_r"])
            transform(self.fore, *pose["fore_r"])
            transform(self.shield, center[i], R[i])
            for left, right in self.checks:
                if hits(self.objects[left], self.objects[right]):
                    contact(left + "/" + right, i)
            for link, obj in self.objects.items():
                # FCL uses -1 as an intersection flag, not a penetration depth.
                d = max(0.0, gap(self.shield, obj))
                if d == 0 or hits(self.shield, obj):
                    contact("shield/" + link, i)
                    d = 0.0
                if link == "adapter":
                    dock_gap[i] = d
                elif d < shield_gap[i]:
                    shield_gap[i] = d
                    if closest is None or d < closest[0]:
                        closest = (float(d), str(link), float(t[i]))
                if link == "equipment":
                    gear_to_plate[i] = d
                    continue
                # The grasp is the sole excluded interface. Retain the
                # forearm surface on the same welded link as the equipment.
                other = self.fore if link == "fore_r" else obj
                d = max(0.0, gap(self.obj, other))
                if d == 0 or hits(self.obj, other):
                    contact("equipment/" + link, i)
                    d = 0.0
                gear_gap[i] = min(gear_gap[i], d)
                if link not in ("fore_l", "adapter") and hits(self.objects["adapter"], obj):
                    contact("adapter/" + link, i)
            for slot, j in enumerate(self.outlets):
                mask[i, slot] = not self.blocked(pose, j)
            if steering is not None:
                # Only the carrier geometry and its rigid weapon belong to
                # self.objects during the distance checks above.
                log.t = float(t[i])
                self.objects["shield"] = self.shield
                try:
                    engine.audit(i, log)
                finally:
                    del self.objects["shield"]
        z.update(
            shoulder_clear=mask,
            shield_gap=shield_gap,
            weapon_gap=gear_gap,
            equipment_to_shield=gear_to_plate,
            adapter_gap=dock_gap,
        )
        report = dict(
            samples=len(t),
            contacts=first,
            min_gap_m=closest[0],
            nearest=closest[1],
            nearest_s=closest[2],
            min_weapon_gap_m=float(gear_gap.min()),
            shield_weapon_gap_m=float(gear_to_plate.min()),
            adapter_gap_m=float(dock_gap.min()),
            outlets=[self.r.names[j] for j in self.outlets],
        )
        if steering is not None:
            return dict(report, clear=not first and not log.incidents, exhaust=log.summary())
        if detached:
            return dict(report, clear=not first)
        guard = int(np.argmin(abs(t - row["guard_s"])))
        shape = self.points @ R[guard].T + center[guard]
        k = row["release_index"]
        cover = (t >= row["guard_s"]) & (t <= row["guard_s"] + row["guard_hold_s"])
        return dict(
            report,
            mesh_cover=float(projected(shape, self.triangles).mean()),
            mesh_cover_half=float(projected(shape, self.triangles, step=0.005).mean()),
            post_gap_m=float(shield_gap[k:].min()) if k is not None else None,
            clear_at_guard=mask[guard].tolist(),
            clear_at_latch=mask[k].tolist() if k is not None else None,
            guard_clear=bool(mask[cover, :2].all()),
            clear=bool(not first and mask[cover, :2].all()),
        )
