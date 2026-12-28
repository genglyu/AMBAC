"""Differentiable reduced inverse dynamics for propellant-free yaw.

Supports NumPy arrays and PyTorch tensors, including batches of trajectories.
Arrays end in (..., time, 2). These equations are used to train the proposal
policy. Full forward tests always go through MuJoCo instead.
"""

import numpy as np


def humanoid(m, q, v, acc, xp=np, goal=None, mount="wrist", duty=0.5, loads=False):
    """Yaw rate and single-side motor torques for the symmetric robot."""
    arm, leg = m.body("arm_l"), m.body("leg_l")
    ma, ml = float(arm.mass[0]), float(leg.mass[0])
    la, ll = -float(arm.ipos[2]), -float(leg.ipos[2])
    r, s = float(arm.pos[1]), float(leg.pos[1])
    ja, jl = float(arm.inertia[0]), float(leg.inertia[1])
    da, dl = float(arm.inertia[2]) - ja, float(leg.inertia[2]) - jl
    b, g = q[..., 0], q[..., 1]
    vb, vg = v[..., 0], v[..., 1]
    ab, ag = acc[..., 0], acc[..., 1]
    sb, cb, sg, cg = xp.sin(b), xp.cos(b), xp.sin(g), xp.cos(g)
    x, y = -la * sb, ll * sg
    za, zl = -la * cb, -ll * cg
    i = float(m.body("trunk").inertia[2]) + 2 * (
        ja + da * cb**2 + ma * (r * r + x * x) + jl + dl * cg**2 + ml * (s + y) ** 2
    )
    di = 4 * ((ma * la**2 - da) * cb * sb * vb + (ml * ll * (s + y) - dl * sg) * cg * vg)
    k = 2 * ma * r * la
    w = -k * cb * vb / i
    moment = reaction = 0.0
    if goal is not None:
        # Symmetric paths have equal force arms on acceleration and braking.
        # Solve for the thrust that closes the requested angle analytically.
        # Quantized pulse edges coincide with samples of this planning grid.
        length = -float(m.site("wrist_l").pos[2])
        if mount == "wrist":
            lever = (r * r + (length * sb) ** 2) ** 0.5
        elif mount == "hull":
            lever = 0 * sb + r
        elif mount == "ankle":
            lever = s - float(m.site("ankle_l").pos[2]) * sg
        else:
            raise ValueError("Unsupported jet mount for symmetric reduction")
        count = w.shape[-1] - 1
        n_on = round(count * duty)
        if not 0 < n_on <= count / 2 or abs(n_on - count * duty) > 1e-7:
            raise ValueError("Align pulse duration with reduction grid")
        u = xp.arange(count + 1)
        cum = xp.cumsum((lever[..., 1:] + lever[..., :-1]) / count, -1)
        h = xp.concatenate([xp.zeros_like(cum[..., :1]), cum], -1)
        h = xp.minimum(xp.minimum(h, xp.flip(h, [-1])), h[..., n_on : n_on + 1])

        def trap(x):
            return ((x[..., :-1] + x[..., 1:]) / 2).mean(-1)

        scale = (goal * (np.pi / 180) - trap(w)) / trap(h / i)
        command = xp.where(u < n_on, 1.0, xp.where(u >= count - n_on, -1.0, 0.0))
        force = scale[..., None] * command
        w = w + scale[..., None] * h / i
        moment = 2 * lever * force
        if mount == "wrist":
            reaction = length * cb * r * force / lever
    dw = (moment - k * (cb * ab - sb * vb**2) - di * w) / i
    # Linear acceleration of each mass in the trunk-aligned inertial basis.
    az = la * (sb * ab + cb * vb**2)
    lz = ll * (sg * ag + cg * vg**2)
    z0 = -2 * (ma * az + ml * lz) / float(m.body_mass.sum())
    ax = -la * (cb * ab - sb * vb**2) - r * dw - w * w * x
    ly = ll * (cg * ag - sg * vg**2) - w * w * (s + y)
    lx = -(s + y) * dw - 2 * w * ll * cg * vg
    # Project rate of angular momentum about each moving joint pivot.
    shoulder = ja * ab + da * w * w * sb * cb + ma * (za * ax - x * (z0 + az))
    spread = jl * ag + dl * w * w * sg * cg + ml * (y * (z0 + lz) - zl * ly)
    hip = jl * w * vg - dl * ((cg**2 - sg**2) * vg * w + sg * cg * dw) + ml * zl * lx
    if goal is not None:
        if mount == "ankle":
            hip = hip - (-float(m.site("ankle_l").pos[2])) * cg * force
        return w, xp.stack([shoulder - reaction, hip, spread], -1), scale
    if loads:
        length = -float(m.site("wrist_l").pos[2])
        tx = -length * (cb * ab - sb * vb**2) - r * dw + w * w * length * sb
        ty = -dw * length * sb - r * w * w - 2 * w * length * cb * vb
        tz = z0 + length * (sb * ab + cb * vb**2)
        foot = -float(m.site("ankle_l").pos[2])
        fx = -(s + foot * sg) * dw - 2 * w * foot * cg * vg
        fy = foot * (cg * ag - sg * vg**2) - w * w * (s + foot * sg)
        fz = z0 + foot * (sg * ag + cg * vg**2)
        return (
            w,
            xp.stack([shoulder, hip, spread], -1),
            z0,
            (tx**2 + ty**2 + tz**2 + 1e-14) ** 0.5,
            (fx**2 + fy**2 + fz**2 + 1e-14) ** 0.5,
        )
    return w, xp.stack([shoulder, hip, spread], -1)


def platform(m, q, v, acc, xp=np):
    """Yaw rate and motor torques for a planar, off-axis 2R space arm."""
    b, f, c = (m.body(n) for n in ("boom", "forearm", "cargo"))
    total = float(m.body_mass.sum())
    r = float(b.pos[0])
    e1 = xp.exp(1j * q[..., 0])
    offset = float(2 * np.arctan2(f.quat[3], f.quat[0]))
    e2 = xp.exp(1j * (q[..., 0] + q[..., 1] + offset))
    w1, w2 = v[..., 0], v[..., 0] + v[..., 1]
    a1, a2 = acc[..., 0], acc[..., 0] + acc[..., 1]
    inertia = float(m.body("trunk").inertia[2])
    di = momentum = dh = p_sum = v_sum = a_sum = 0
    links = []
    for link, l1, l2, w, alpha in [
        (b, b.ipos[0], 0, w1, a1),
        (f, f.pos[0], f.ipos[0], w2, a2),
        (c, f.pos[0], c.pos[0], w2, a2),
    ]:
        mass, j = float(link.mass[0]), float(link.inertia[2])
        u1, u2 = float(l1) * e1, float(l2) * e2
        p = r + u1 + u2
        vel = 1j * (w1 * u1 + w2 * u2)
        a = (1j * a1 - w1 * w1) * u1 + (1j * a2 - w2 * w2) * u2
        inertia = inertia + j + mass * (p.conj() * p).real
        di = di + 2 * mass * (p.conj() * vel).real
        momentum = momentum + j * w + mass * (p.conj() * vel).imag
        dh = dh + j * alpha + mass * (p.conj() * a).imag
        p_sum, v_sum, a_sum = p_sum + mass * p, v_sum + mass * vel, a_sum + mass * a
        links.append((p, vel, a, mass, j, alpha))
    inertia = inertia - (p_sum.conj() * p_sum).real / total
    di = di - 2 * (p_sum.conj() * v_sum).real / total
    momentum = momentum - (p_sum.conj() * v_sum).imag / total
    dh = dh - (p_sum.conj() * a_sum).imag / total
    w = -momentum / inertia
    dw = -(dh + w * di) / inertia
    elbow = r + float(f.pos[0]) * e1
    tau1 = tau2 = 0
    for idx, (p, vel, a, mass, j, alpha) in enumerate(links):
        force = mass * (
            a - a_sum / total + (1j * dw - w * w) * (p - p_sum / total) + 2j * w * (vel - v_sum / total)
        )
        tau1 = tau1 + j * (dw + alpha) + ((p - r).conj() * force).imag
        if idx:
            tau2 = tau2 + j * (dw + alpha) + ((p - elbow).conj() * force).imag
    return w, xp.stack([tau1, tau2], -1)
