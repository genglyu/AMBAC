"""Verify the displayed spline and clock against both six-axis flight replays."""

from types import SimpleNamespace

import numpy as np

from ambac.twin.control.spline_clock import clamped
from ambac.twin.pace import Timed
from scripts.conference.media import FILM, OUT, pack, read


def trace():
    src = read(OUT / "data/maneuvers.json")["vehicles"]["ball"]["controls"]
    offsets = np.array(src["offsets_rad"])
    path = clamped(offsets)
    ability = np.array([r["speed_rad_s"] for r in read(FILM / "replay/ball.json")["joints"]])
    clock = Timed(
        SimpleNamespace(key="ball", course=None, gates=np.arange(2)), src["clock_coefficients"]
    )
    tracks = read(OUT / "replay/ball.json")
    out = {}
    for mode in ("uniform", "rated"):
        z = tracks[mode]
        t = np.array(z["t"])
        T = z["summary"]["time"]
        u = np.clip(t / T, 0, 1)
        phase = clock.phase(u) if mode == "rated" else u
        rate = clock.phase(u, 1) / T if mode == "rated" else np.ones_like(t) / T
        q = np.array(z["q"])
        residual = np.abs((q - q[0]) - path(phase)).max()
        print(mode, float(residual))
        if residual > 2e-5:
            raise ValueError("Inconsistent path or clock")
        velocity = np.max(np.abs(path(phase, 1) * rate[:, None]) / ability, axis=1)
        out[mode] = dict(
            phase=phase.tolist(),
            rate=np.where(t < T, rate, 0).tolist(),
            joint_speed=velocity.tolist(),
            max_angle_error_rad=float(residual),
        )
    sites = [float(np.mean(path.t[i + 1 : i + 6])) for i in range(len(path.c))]
    s = np.linspace(0, 1, 401)
    j = len(offsets) // 2
    bump = clamped(np.eye(len(offsets)))(s)[:, j]
    if max(abs(bump[[0, -1]])) > 1e-10:
        raise ValueError("Demo perturbation must preserve both endpoints")
    return dict(
        timing=out,
        phase=s.tolist(),
        sites=sites,
        control=np.rad2deg(path.c[:, 0]).tolist(),
        value=np.rad2deg(path(s)[:, 0]).tolist(),
        basis=bump.tolist(),
        index=j + 3,
    )


if __name__ == "__main__":
    pack(OUT / "data/curve.json", trace())
