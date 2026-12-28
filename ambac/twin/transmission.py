"""Independent link-by-link impulse balance for an unpowered self-impact.

The tree is free, so use an inertial frame travelling with the initial COM.
Spatial vectors are ordered angular, linear and expressed on world axes. Each
edge carries the load on the child from its parent, with angular impulse about
the common COM. Free-hinge moments are also evaluated at the moving pivot.
"""

import mujoco as mj
import numpy as np


class Transmission:
    def __init__(self, m, initial, n, series):
        self.m = m
        self.x = initial
        self.parent = np.zeros((m.nbody, 6))
        self.external = np.zeros_like(self.parent)
        self.start = None
        self.joint_impulse = np.zeros(m.nu)
        self.direct = np.zeros_like(self.parent)
        self.max_P = self.max_H = self.max_force = 0.0
        self.path = series
        self.links = []
        for i in range(1, m.nbody):
            j = m.body_jntadr[i]
            self.links.append(
                dict(
                    link=m.body(i).name,
                    parent=m.body(m.body_parentid[i]).name,
                    joint=m.joint(j).name if j >= 0 else None,
                    subtree_kg=float(m.body_subtreemass[i]),
                )
            )
        self.tree = np.eye(m.nbody)
        for i in range(m.nbody - 1, 1, -1):
            self.tree[m.body_parentid[i]] += self.tree[i]
        for name in ("parent_impulse", "direct_impulse", "subtree_delta"):
            series[name] = np.zeros((n, m.nbody - 1, 6))

    def collect(self, d, weight):
        # Only valid with no external loads other than contact. This backward
        # Newton-Euler pass is independent of the contact-frame force sum.
        m = self.m
        mj.mj_rnePostConstraint(m, d)
        self.parent += weight * d.cfrc_int
        self.external += weight * d.cfrc_ext
        if m.nu:
            wrench = d.cfrc_int[m.jnt_bodyid[1:]]
            at_pivot = wrench[:, :3] - np.cross(d.xanchor[1:] - d.subtree_com[1], wrench[:, 3:])
            self.joint_impulse += weight * np.einsum("ij,ij->i", at_pivot, d.xaxis[1:])

    def sample(self, d, ledger, i):
        m = self.m
        # Reconstruct the change of each subtree's momentum from kinematics,
        # independent of both the contact forces and the parent reactions.
        p = m.body_subtreemass[:, None] * (d.subtree_linvel - self.x.v)
        offset = d.subtree_com - self.x.com - d.time * self.x.v
        h = d.subtree_angmom + np.cross(offset, p)
        momentum = np.column_stack((h, p))
        if self.start is None:
            self.start = momentum
        change = momentum - self.start
        self.direct.fill(0)
        np.add.at(self.direct[:, :3], m.geom_bodyid, ledger.impulse_moment)
        np.add.at(self.direct[:, 3:], m.geom_bodyid, ledger.impulse)
        err = (change - self.parent - self.tree @ self.direct)[1:]
        self.max_P = max(self.max_P, float(np.linalg.norm(err[:, 3:], axis=1).max()))
        self.max_H = max(self.max_H, float(np.linalg.norm(err[:, :3], axis=1).max()))
        self.max_force = max(self.max_force, float(np.max(abs(self.direct - self.external))))
        self.path["parent_impulse"][i] = self.parent[1:]
        self.path["direct_impulse"][i] = self.direct[1:]
        self.path["subtree_delta"][i] = change[1:]

    def report(self):
        if max(self.max_P, self.max_H, self.max_force) > 0.002:
            raise ArithmeticError(
                f"Subtree impulse balance failed: {self.max_P, self.max_H, self.max_force}"
            )
        for i, row in enumerate(self.links):
            for key in ("direct_impulse", "parent_impulse", "subtree_delta"):
                value = self.path[key][-1, i]
                row[key + "_Nms"] = value[:3].tolist()
                row[key + "_Ns"] = value[3:].tolist()
        return dict(
            max_subtree_P_error_Ns=self.max_P,
            max_subtree_H_error_Nms=self.max_H,
            max_direct_error=self.max_force,
            links=self.links,
            joint_names=[self.m.joint(i).name for i in range(1, self.m.njnt)],
            pivot_axis_impulse_Nms=self.joint_impulse.tolist(),
        )


def differences(actual, ghost):
    """Isolate collision-induced support reactions from centrifugal loads."""
    x, y = actual.series, ghost.series
    extra = x["parent_impulse"] - y["parent_impulse"]
    x["extra_parent_impulse"] = extra
    for i, link in enumerate(actual.report["transfer"]["links"]):
        e = extra[:, i]
        link.update(
            extra_parent_Ns=e[-1, 3:].tolist(),
            extra_parent_Nms=e[-1, :3].tolist(),
            extra_parent_norm_Ns=float(np.linalg.norm(e[-1, 3:])),
            peak_extra_parent_norm_Ns=float(np.linalg.norm(e[:, 3:], axis=1).max()),
            direct_norm_Ns=float(np.linalg.norm(link["direct_impulse_Ns"])),
        )
