"""Paired closed-loop tests of the new pointing actuators, with fixed controls."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from .build import write
from .condition import assemble
from .feedback_flight import rollout
from .ms_audit import contact_file
from .ms_model import FOLDER, REVISIONS, Surveyed
from .state_study import write_rows

OUT = FOLDER / "trim"

# Same impulse history, valves and controller per comparison. One recovery
# is on the nominal thrust axis, one off axis, one with a roll/yaw demand.
CASES = {
    "mixed": ([-0.46, 0.18, -2.5], [2.0, -1.0, 1.0]),
    "axial": ([0.0, 0.0, -3.5], [0.0, 0.0, 0.0]),
    "reverse": ([0.86, -0.35, -1.9], [-3.5, 2.2, 3.0]),
    "lateral": ([-1.6, 0.45, -1.3], [1.3, 3.5, -4.2]),
    "spin": ([0.1, -0.1, 0.0], [5.0, -6.0, -3.0]),
}
VARIANTS = {
    "cold": ("_ms", "off"),
    "steer": ("_ms", "main"),
    "parked": ("_ms_cant", "off"),
    "warm": ("_ms_cant", "main"),
    "fixed": ("_ms_wire", "off"),
    "trim": ("_ms_wire", "main"),
    "deployed": ("_ms_wire", "deploy"),
    "rims": ("_ms_rcs", "off"),
    "duct": ("_ms_duct", "off"),
    "bracket": ("_ms_bracket", "off"),
    "crown": ("_ms_crown", "off"),
    "grille": ("_ms_grille", "off"),
    "louvres": ("_ms_grille", "main"),
    "preset": ("_ms_grille_cant", "off"),
    "shoulder": ("_ms_grille_cant", "main"),
}
FLIGHT = {
    "rx78": ("_ms_grille", "main", ["rcs_" + n + "_" + s for n in ("heel", "knee") for s in "lr"]),
    "zaku": (
        "_ms_outer",
        "main",
        ["rcs_" + n + "_" + s for n in ("heel", "outside", "cap") for s in "lr"] + ["rcs_pelvis"],
    ),
    "zeong": ("_ms_wire", "main", []),
    "oggo": ("_ms_rcs", "off", ["rcs_aux_17"]),
    "ball": ("_ms_crown", "off", ["rcs_aux_26", "rcs_aux_27"]),
}
SCREENED = ("screen", "brief", "ready", "frozen", "vented")


def variant_config(key, v):
    if v in VARIANTS:
        return (*VARIANTS[v], [])
    suffix, mode, blocked = FLIGHT[key]
    if v == "vented":
        return "_ms_duct", "off", blocked
    if v == "ready":
        return suffix + "_cant", mode, blocked
    if v == "frozen":
        return suffix, "off", blocked + ["main_l", "main_r"]
    if v not in ("screen", "brief"):
        raise ValueError(v)
    return suffix, mode, blocked


def specs():
    for test in CASES:
        for key in ("rx78", "zaku", "zeong"):
            for v in (
                ("fixed", "trim", "deployed") if key == "zeong" else ("cold", "steer", "parked", "warm")
            ):
                yield key, test, v
        for v in ("cold", "rims", "duct"):
            yield "oggo", test, v
        for v in ("bracket", "crown"):
            yield "ball", test, v
        for v in ("grille", "louvres", "preset", "shoulder"):
            yield "rx78", test, v
        for key in FLIGHT:
            for v in ("screen", "brief"):
                yield key, test, v
            if key in ("rx78", "zaku"):
                for v in ("ready", "frozen"):
                    yield key, test, v
        yield "oggo", test, "vented"


def run(spec):
    key, test, variant = spec
    suffix, mode, blocked = variant_config(key, variant)
    v, w = CASES[test]
    job = dict(
        state=dict(
            vehicle=key + suffix, velocity_m_s=v, omega_body_deg_s=w, ports=dict.fromkeys(blocked, 0.0)
        ),
        options=dict(
            supply="native",
            vectoring=mode,
            self_contact="allow",
            plume="brief" if variant == "brief" else "strict",
        ),
    )
    name = "_".join(spec)
    folder = OUT / name
    folder.mkdir(parents=True, exist_ok=True)
    entry = dict(id=name, key=key, trial=test, variant=variant)
    write(folder / "input.json", job)
    try:
        flight = rollout(job)
        r = flight.report
        ref = rollout(job, cut_at=r["cutoff_s"], resolution=2)
    except (ValueError, ArithmeticError) as exc:
        row = dict(entry, passed=False, reason=str(exc))
    else:
        flight.save(folder)
        write(folder / "refined.json", ref.report)
        if variant in SCREENED:
            np.savez_compressed(
                folder / "refined_mesh.npz",
                **{k: ref.series[k] for k in ("t", "qpos", "u", "lip", "gimbal") if k in ref.series},
            )
        p = assemble(key + suffix).plant
        I = np.sum(flight.series["u"], axis=0) * r["step_s"]
        impulse = {jet.name: float(I[j]) for j, jet in enumerate(p.ports)}
        write(folder / "impulse_Ns.json", impulse)
        row = dict(
            entry,
            passed=True,
            **{
                k: r[k]
                for k in (
                    "cutoff_s",
                    "fuel_kg",
                    "work_kJ",
                    "target_error_deg",
                    "hold_rate_deg_s",
                    "hold_speed_m_s",
                    "P_error_Ns",
                    "H_error_Nms",
                    "energy_error_J",
                    "jet_frac",
                    "torque_frac",
                    "p95_ms",
                )
            },
            max_angle_deg=max(r.get("gimbal", {}).get("angle_deg", [p.cant])),
            rate_bound_deg_s=max(r.get("gimbal", {}).get("rate_bound_deg_s", [0.0])),
            main_Ns=sum(impulse[j.name] for j in p.ports if j.group == "main"),
            chest_Ns=sum(impulse.get("chest_" + k, 0.0) for k in "lr"),
            back_Ns=sum(impulse.get("back_" + k, 0.0) for k in "lr"),
            barrel_end_Ns=sum(
                v for k, v in impulse.items() if k.startswith("barrel_") and "center" not in k
            ),
            barrel_center_Ns=sum(v for k, v in impulse.items() if k.startswith("barrel_center")),
            upper_ring_Ns=sum(v for k, v in impulse.items() if k.startswith("crown_")),
            shoulder_Ns=sum(v for k, v in impulse.items() if k.startswith("shoulder_")),
            plume_s=r.get("plume_exposure", {}).get("jet_s", 0.0),
            plume_full_s=r.get("plume_exposure", {}).get("full_s", 0.0),
            half_error_deg=ref.report["target_error_deg"],
            half_fuel_kg=ref.report["fuel_kg"],
            half_speed_m_s=ref.report["hold_speed_m_s"],
        )
    write(folder / "status.json", row)
    print(name, row.get("cutoff_s"), row.get("reason", ""), flush=True)
    return row


def rigs():
    for key, (name, mode) in REVISIONS.items():
        p = Surveyed(name, mode).compile()
        c = assemble(key, physical=True)
        contact_file(c, p.base / "physical.xml")
        r = c.vehicle("native")
        x = r.at(c.q)
        if r.d.ncon:
            raise ArithmeticError("Bad wired reset")
        write(
            p.base / "revision.json",
            dict(
                replaced_sites=p.data["replaced_sites"],
                omitted=p.data.get("non_propulsive", []),
                inhibited=p.data.get("inhibited", {}),
                rcs_budget_N=r.bank,
                mass_kg=r.mass,
                prepared_COM_m=x.c.tolist(),
                stations=p.registration,
            ),
        )


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--workers", type=int, default=6)
    cli.add_argument("--archive", type=Path, help="Optional local mesh checks")
    cli.add_argument("--audit-only", action="store_true")
    a = cli.parse_args()
    OUT.mkdir(exist_ok=True, parents=True)
    if not a.audit_only:
        rigs()
        with ProcessPoolExecutor(a.workers) as pool:
            records = list(pool.map(run, specs()))
        write_rows("summary", records, OUT)
    if a.archive:
        from .ms_trim_mesh import verify

        verify(a.archive, a.workers)


if __name__ == "__main__":
    main()
