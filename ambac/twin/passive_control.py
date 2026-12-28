"""Control the momentum of an unpowered hinge via the remaining actuators.

For a hinge coordinate p, h = (M s)[p]. In an inertial frame moving at the
desired final COM velocity, the hinge Euler-Lagrange equation gives

    h' = 0.5 s.T M_,p s + external_hinge_load - damping * dq[p].

A jet on the free branch may directly change h. Otherwise the other actuators
first change the quadratic term through s', so we track a second-order decay
of h. Contacts and joint stops remain loads measured via the next state.
"""

import mujoco as mj
import numpy as np


class HingeMomentum:
    def __init__(self, rig):
        self.r = rig
        self.d = mj.MjData(rig.m)
        self.M = np.empty_like(rig.M)
        self.indices = np.flatnonzero(rig.passive)
        self.gain = 1.0
        self.weight = 12.0

    def metric(self, q):
        """Use the same free-base coordinates as the controller, R = I."""
        m, d = self.r.m, self.d
        d.qpos[7:] = q
        mj.mj_kinematics(m, d)
        mj.mj_comPos(m, d)
        mj.mj_crb(m, d)
        mj.mj_fullM(m, d, self.M)
        return self.M.copy()

    def derivative(self, q, p, eps=1e-4):
        shift = np.zeros_like(q)
        shift[p] = eps
        return (self.metric(q + shift) - self.metric(q - shift)) / (2 * eps)

    def kinematics(self, v, w, dq, A, F, f, D):
        r = self.r
        # Free-base translation is expressed in axes instantaneously aligned
        # with the body. COM acceleration A is an inertial acceleration.
        K = r.M[:3, 3:] / r.mass
        twist = np.r_[w, dq]
        vel = v - K @ twist
        s = np.r_[vel, twist]
        linear = A - K[:, :3] @ F - K[:, 3:] @ D
        bias = -r.d.qfrc_bias[:3] / r.mass - K[:, :3] @ f - np.cross(w, vel)
        return s, np.vstack((linear, F, D)), np.r_[bias, f, np.zeros_like(dq)]

    def terms(self, q, dq, w, v, A, F, f, D, jet):
        r = self.r
        s, coeff, bias = self.kinematics(v, w, dq, A, F, f, D)
        gain = self.gain
        eps = 1e-4
        for p in self.indices:
            i = p + 6
            I = r.M[i, i]
            G = self.derivative(q, p)
            damping = r.m.dof_damping[i]
            h = r.M[i] @ s
            dh = 0.5 * s @ G @ s - damping * dq[p]
            if np.linalg.norm(jet[p]) > 1e-8:
                row = jet[p] / I
                target = (dh + gain * h) / I
            else:
                Gdot = (self.derivative(q + eps * dq, p) - self.derivative(q - eps * dq, p)) / (2 * eps)
                grad = G @ s
                row = (grad @ coeff - damping * D[p]) / I
                ddh0 = grad @ bias + 0.5 * s @ Gdot @ s
                target = (ddh0 + 2 * gain * dh + gain**2 * h) / I
            # Without a jet on this branch the row tends to zero with the
            # velocity. Normalize it near rest to avoid a nonzero dead band.
            factor = self.weight / np.clip(np.linalg.norm(row), 1e-5, 1.0)
            yield factor * row, factor * target
