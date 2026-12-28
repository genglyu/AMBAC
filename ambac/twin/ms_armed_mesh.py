"""Check the measured right-hand weapon, both shoulder banks and the free plate."""

import fcl
import numpy as np
from scipy.spatial.transform import Rotation

from .common import fk
from .ms_aperture import Audit, HullExhaust, gap, hits, load_mesh, skins, transform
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
        self.rack = rack = p.data.get("rack")
        body = f
        if rack:
            from .ms_saber import grip

            links.update({k: "palm_l" for k in range(15, 20)})
            start = rack["first"]
            post = np.zeros(len(v), bool)
            post[start + np.asarray(rack["indices"])] = True
            shaft = post[f].all(1)
            if shaft.sum() != rack["faces"] or (post[f].any(1) != shaft).any():
                raise ValueError("Left rack no longer matches the measured triangles")
            seat = ((f >= start) & (f < start + rack["count"])).all(1)
            body = f[~shaft]
            self.unseated = skins((v, f[~seat], b, links), p, split=True)["hull"]
            self.seat = shell(v, f[seat & ~shaft], np.zeros(3))
            self.grip_rest = fk(p.joints[:6], grip(p))["palm_l"]
        super().__init__((v, body, b, links), p, r)
        self.registration, self.points, self.triangles = registered(source)
        np.testing.assert_allclose(self.registration["size_m"], self.pc["size"], atol=1.0e-8)
        self.shield = shell(self.points, self.triangles, np.zeros(3))
        self.fore = shell(v, f[(b[f] == reg["elbow"]).all(1)], p.pivots["elbow_r"])
        self.obj = shell(placed(piece), piece.faces, np.zeros(3))
        self.objects["equipment"] = self.obj
        self.adapter = p.parts["fore_l"][-2]
        self.objects["adapter"] = fcl.CollisionObject(fcl.Box(*self.adapter["size"]))
        self.hilt = None
        self.gripping = "palm_l" if rack else "fore_l"
        if rack:
            self.hilt = self.objects["hilt"] = shell(v, f[shaft], np.zeros(3))
            self.left_fore = shell(
                v, f[(b[f] == rack["wrist"]).all(1)], p.pivots["elbow_l"] + rack["wrist_m"]
            )
            beam = rack["beam"]
            start = np.asarray(rack["hand_m"]) + [beam["start_m"], 0, 0]
        if "left_hilt" in p.data:
            hilt = items["hilt"]
            points = placed(hilt) - hilt.meta["held_m"] + np.asarray(p.plate["palm_m"])
            self.hilt = self.objects["hilt"] = shell(points, hilt.faces, np.zeros(3))
            self.left_fore = shell(v, f[(b[f] == p.plate["elbow"]).all(1)], p.pivots["elbow_l"])
            # The luminous extension is a massless clearance envelope. Leave a
            # 2 cm gap at the emitter so a welded face is not a collision.
            beam = p.data["left_hilt"]["beam"]
            start = np.asarray(p.plate["palm_m"]) + [beam["start_m"], 0, 0]
        if self.hilt is not None:
            self.tip = start + [beam["length_m"] / 2, 0, 0]
            self.beam = fcl.CollisionObject(fcl.Cylinder(beam["radius_m"], beam["length_m"]))
            self.axis = Rotation.from_euler("y", 90, degrees=True).as_matrix()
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
        hilt_gap = np.full(len(t), np.inf)
        beam_gap = np.full(len(t), np.inf)
        blade_to_shield = np.full(len(t), np.inf)
        blade_external = np.full(len(t), np.inf)
        blade_nearest = None
        lit = z.get("lit", np.zeros(len(t), bool))
        if lit.any() and self.hilt is None:
            raise ValueError("Missing left-hand socket for the beam")
        first = {}
        closest = None
        if self.rack:
            grasped = z["grasped"]
            withdrawn = z["withdrawn"]
            if (lit & ~withdrawn).any() or (withdrawn & ~grasped).any():
                raise ValueError("Blade sequence must be grip, then pull, then light")
            seat_gap = np.full(len(t), np.inf)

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
            if self.rack:
                x, B = pose["palm_l"]
                transform(self.left_fore, x, B)
                if grasped[i]:
                    x0, B0 = self.grip_rest
                    delta = B @ B0.T
                    transform(self.hilt, x - delta @ x0, delta)
                else:
                    transform(self.hilt, np.zeros(3), np.eye(3))
                if withdrawn[i]:
                    seat_gap[i] = max(0.0, gap(self.hilt, self.seat))
            elif self.hilt is not None:
                transform(self.hilt, x, B)
                transform(self.left_fore, x, B)
            if lit[i]:
                transform(self.beam, x + B @ self.tip, B @ self.axis)
                self.objects["beam"] = self.beam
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
                if self.hilt is not None and link != "hilt":
                    other = self.left_fore if link == self.gripping else obj
                    # While the post is in its socket, keep every other
                    # triangle on the hull in the hilt collision query.
                    if self.rack and not withdrawn[i] and link == "hull":
                        other = self.unseated
                    dh = max(0.0, gap(self.hilt, other))
                    if dh == 0 or hits(self.hilt, other):
                        contact("hilt/" + link, i)
                        dh = 0.0
                    if link != "beam":
                        hilt_gap[i] = min(hilt_gap[i], dh)
                if lit[i]:
                    if link == "beam":
                        blade_to_shield[i] = db = d
                    elif link != "hilt":
                        db = max(0.0, gap(self.beam, obj))
                        if db == 0 or hits(self.beam, obj):
                            contact("beam/" + link, i)
                            db = 0.0
                    if link != "hilt":
                        if blade_nearest is None or db < blade_nearest[0]:
                            name = "shield" if link == "beam" else str(link)
                            blade_nearest = (db, name)
                        if link != self.gripping:
                            blade_external[i] = min(blade_external[i], db)
                        beam_gap[i] = min(beam_gap[i], db)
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
            if lit[i]:
                del self.objects["beam"]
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
        if self.hilt is not None:
            z.update(hilt_gap=hilt_gap, beam_gap=np.where(lit, beam_gap, -1.0))
            report.update(
                min_hilt_gap_m=float(hilt_gap.min()),
                min_beam_gap_m=float(beam_gap.min()) if lit.any() else None,
                beam_nearest=blade_nearest[1] if blade_nearest else None,
                beam_outside_grip_m=float(blade_external.min()) if lit.any() else None,
                beam_to_shield_m=float(blade_to_shield.min()) if lit.any() else None,
            )
        if self.rack and withdrawn.any():
            report.update(seat_gap_m=float(seat_gap.min()), seat_gap_s=float(t[seat_gap.argmin()]))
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
