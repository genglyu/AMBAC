"""Directional and signed-authority comparisons at equal thrust budgets."""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor

import mujoco as mj
import numpy as np

from .authority import DIRECTIONS
from .build import write
from .condition import assemble
from .design_data import ORDER
from .envelope import Envelope
from .mobility import evaluate, sphere
from .ms_model import CANT_DEG, FOLDER
from .state_study import write_rows

OUT = FOLDER / "envelope"
NAMES = (
    tuple(k + s for k in ORDER for s in ("", "_ms_ports", "_ms"))
    + tuple(k + "_ms_cant" for k in CANT_DEG)
    + ("oggo_ms_turn", "zeong_ms_box", "zeong_ms_free_l", "zeong_ms_free_r", "zeong_ms_free_lr")
)


def signed_bound(r, q, axis, spin):
    """Maximize magnitude directly. Homogeneous inverse loading becomes
    ill-conditioned near zero authority for parallel one-sided engines.
    Work in kN and verify each witness by MuJoCo forward dynamics.
    """
    x = r.at(q, **({"alpha": axis} if spin else {"accel": axis}))
    levels, amp = r.capacity(x)
    tau = amp * x.tau - x.D @ levels
    if max(np.max(levels - r.caps), levels[r.aux].sum() - r.bank, np.max(abs(tau) - r.effort)) > 1.0e-4:
        raise ArithmeticError("Overloaded actuator")
    np.testing.assert_allclose(x.B @ levels, amp * x.w, atol=0.0001)
    d = mj.MjData(r.m)
    d.qpos[7:] = q
    mj.mj_fwdPosition(r.m, d)
    r.fire(d, levels)
    d.ctrl[:] = tau
    mj.mj_forward(r.m, d)
    expected = np.r_[
        np.zeros(3) if spin else axis * amp, axis * amp if spin else np.zeros(3), np.zeros(r.m.nu)
    ]
    at_com = d.qacc.copy()
    at_com[:3] += np.cross(d.qacc[3:6], x.c)
    np.testing.assert_allclose(at_com, expected, atol=1e-6)
    return float(np.rad2deg(amp)) if spin else amp


def survey(name, mode):
    c = assemble(name)
    q = c.q
    aux = [v.name for v in c.plant.ports if v.group == "rcs"]
    disabled = []
    if mode == "major":
        disabled = aux
    if mode == "rims":
        visible = {v["name"] for v in c.spec["registration"]}
        disabled = [n for n in aux if n not in visible]
    r = c.vehicle("rcs" if mode == "rcs" else "native", q=q, blocked=disabled)
    y = r.at(q)
    allowed = r.usable
    # Rigid-body rank is a necessary but insufficient test for positive
    # signed authority when each valve is restricted to one sign.
    rank = int(np.linalg.matrix_rank(y.B[:, allowed])) if allowed.any() else 0
    controls = []
    for axis in DIRECTIONS:
        a = signed_bound(r, q, axis, False)
        alpha = signed_bound(r, q, axis, True)
        controls.append(dict(axis=axis.tolist(), a_m_s2=a, alpha_deg_s2=alpha))

    def minimum(label):
        return min(x[label] for x in controls)

    def count(label):
        return sum(x[label] > 1.0e-8 for x in controls)

    info = dict(
        name=name,
        mode=mode,
        rank=rank,
        available=int(allowed.sum()),
        measured_or_candidate=int(
            sum("GLB" in p["source"] for p, o in zip(r.ports, allowed, strict=True) if o)
        ),
        translation=count("a_m_s2"),
        rotation=count("alpha_deg_s2"),
        weak_translation26=minimum("a_m_s2"),
        weak_rotation26=minimum("alpha_deg_s2"),
    )
    write(
        OUT / "signed" / f"{name}_{mode}.json",
        dict(**info, active=np.array(r.names)[allowed].tolist(), axes=controls),
    )
    return info


def one(args):
    name, level, reuse = args
    c = assemble(name)
    key = name.split("_")[0]
    r = c.vehicle("native")
    modes = (
        ["native", "rcs"]
        + (["major"] if name.endswith(("_ms", "_ms_cant")) else [])
        + (["rims"] if name == "ball_ms" else [])
    )
    auth = [survey(name, mode) for mode in modes]
    x = r.at(c.q)
    M = r.M[3:6, 3:6] - r.M[3:6, :3] @ np.linalg.solve(r.M[:3, :3], r.M[:3, 3:6])
    summary = dict(
        name=name,
        key=key,
        mass_kg=float(r.mass),
        budget_N=float(r.caps[~r.aux].sum() + r.bank),
        **{f"com_{k}_m": z for k, z in zip("xyz", x.c, strict=True)},
        **{f"I{i + 1}_kgm2": z for i, z in enumerate(np.linalg.eigvalsh(M))},
    )
    for suffix, delay in (("_neutral", 0.0), ("", 0.5)):
        filename = name + suffix
        if (
            reuse
            and (OUT / "solutions" / (filename + ".json")).exists()
            and np.load(OUT / "solutions" / (filename + ".npz"))["accelerations"].size
            == len(sphere(level)[0])
        ):
            info = json.loads((OUT / "solutions" / (filename + ".json")).read_text())
        else:
            e = Envelope(r, c.q, delay=delay)
            info = evaluate(
                e, key, "ready", level, OUT / "solutions", name=filename, validate=True, peak_tol=0.003
            )
        summary.update(
            {
                k + suffix: info[k]
                for k in ("min_m_s2", "max_m_s2", "mean_m_s2", "area_05_pct", "area_1_pct")
            }
        )
        for axis, details in info["tests"].items():
            summary[axis + "_m_s2" + suffix] = details["a"]
        summary["burn_residual_m_s" + suffix] = max(t["error_m_s"] for t in info["tests"].values())
        summary["upper_m_s2" + suffix] = info["peak"]["upper_kN"] * 1000 / r.mass
        summary["restricted" + suffix] = " ".join(
            a for a, b in info["restrictions"].items() if b["limit"] < 0
        )
    return summary, auth


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--level", type=int, default=4)
    p.add_argument("--workers", type=int, default=6)
    p.add_argument("--reuse", action="store_true")
    a = p.parse_args()
    (OUT / "signed").mkdir(parents=True, exist_ok=True)
    directions, triangles, weight = sphere(a.level)
    np.savez_compressed(OUT / "grid.npz", direction=directions, triangles=triangles, weight=weight)
    with ProcessPoolExecutor(max_workers=a.workers) as pool:
        results = list(pool.map(one, [(k, a.level, a.reuse) for k in NAMES]))
    write_rows("summary", [s[0] for s in results], OUT)
    write_rows("signed", [r for s in results for r in s[1]], OUT)


if __name__ == "__main__":
    main()
