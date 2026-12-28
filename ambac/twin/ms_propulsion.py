"""Exhaust speed sensitivities for fixed-mass AMBAC manoeuvres.

The solver outputs a sum of valve thrusts integrated over time. This is the
scalar impulse used for metering, even if two opposite jets cancel. Here we
vary effective exhaust velocity at *unchanged* thrust. The estimated kinetic
energy assumes a pressure-matched collimated jet. The power source, thermal
limits and the ability to maintain the same thrust are separate assumptions.
"""

import csv
import json
import math
from dataclasses import dataclass
from pathlib import Path

from ..experiment import save_csv
from .common import G0, ISP
from .design_data import DATA, ORDER

FILM_ISP = 2000.0
RATIO = ISP / FILM_ISP
SCENARIOS = (ISP, 900.0, FILM_ISP, 10000.0)
ROOT = Path("results/film")
ARCHIVE = Path("results/twin/profiles/ms")


@dataclass(frozen=True)
class Engine:
    isp_s: float = FILM_ISP

    def __post_init__(self):
        if not math.isfinite(self.isp_s) or self.isp_s <= 0:
            raise ValueError("Expected positive finite specific impulse")

    @property
    def speed(self):
        return self.isp_s * G0

    def kilograms(self, scalar_impulse_Ns):
        if not math.isfinite(scalar_impulse_Ns) or scalar_impulse_Ns < 0:
            raise ValueError("Sum non-negative valve impulses")
        return scalar_impulse_Ns / self.speed

    def matched_energy_J(self, scalar_impulse_Ns):
        return 0.5 * self.kilograms(scalar_impulse_Ns) * self.speed**2

    def rate(self, thrust_N, pressure_N=0.0):
        """Estimate the axial gas speed for a specified signed pressure thrust.
        For an ideal matched jet the axial and effective speeds coincide.
        """
        mass_flow = self.kilograms(thrust_N)
        if not mass_flow or not math.isfinite(pressure_N) or pressure_N >= thrust_N:
            raise ValueError("Expected a positive momentum flux")
        v = (thrust_N - pressure_N) / mass_flow
        return dict(
            isp_s=self.isp_s,
            effective_m_s=self.speed,
            thrust_N=thrust_N,
            pressure_term_N=pressure_N,
            gas_m_s=v,
            flow_kg_s=mass_flow,
            ideal_jet_W=0.5 * mass_flow * v**2,
        )


def nozzle_groups(main_Ns, foot_Ns, acs_Ns, *, main=Engine(), foot=Engine(), acs=Engine(900.0)):
    """Optional lower exhaust speed for the attitude valves."""
    return sum(
        e.kilograms(j) for e, j in zip((main, foot, acs), (main_Ns, foot_Ns, acs_Ns), strict=True)
    )


def cases():
    def read(path):
        return json.loads(path.read_text())

    def rows(path):
        with path.open() as stream:
            return list(csv.DictReader(stream))

    def ledger(r):
        return float(r["fuel_kg"]) * ISP * G0

    for r in read(ROOT / "experiment/graded/experiment.json")["winners"]:
        yield "priorities", "12dof", r["priority"], r["impulse_Ns"]
    for r in rows(ROOT / "fleet/verified.csv"):
        yield "turn", r["vehicle"], r["id"], ledger(r)
    for r in read(ROOT / "lift/fixed.json"):
        if r["step_s"] == 0.001:
            yield "vertical", r["vehicle"], r["id"], ledger(r)
    for r in read(ROOT / "lift/jump.json"):
        if r["dt_s"] == 0.00025:
            yield "jump", r["vehicle"], r["case"], ledger(r)
    for study, source in (("bound", "clearance.json"), ("crouch", "catch.json")):
        for r in read(ROOT / study / source):
            if r["dt_s"] == 0.0001:
                yield study, r["vehicle"], r["case"], r["impulse_Ns"]
    for r in rows(ARCHIVE / "departures/summary.csv")[:5]:
        yield "departure", r["profile"], r["case"], ledger(r)
    for r in rows(ARCHIVE / "turn/summary.csv"):
        if r["id"] == "turn":
            yield "tether", "zeong", "turn", float(r["total_fuel_kg"]) * ISP * G0
    for shot in ("draw", "powered", "quick"):
        for r in read(ARCHIVE / "armed" / shot / "refined.json")["crossings"]:
            yield "equipment", "rx78", f"{shot}_{r['distance_m']:g}m", ledger(r)


def main():
    out = ROOT / "propulsion"
    out.mkdir(parents=True, exist_ok=True)
    rates = [
        dict(vehicle=key, **Engine(v).rate(DATA[key]["thrust_kgf"] * G0))
        for key in ORDER
        for v in SCENARIOS
    ]
    save_csv(out / "engines.csv", rates)
    data = []
    for group, key, case, j in cases():
        outrow = dict(group=group, vehicle=key, case=case, scalar_Ns=j)
        for isp in SCENARIOS:
            engine = Engine(isp)
            outrow[f"kg_{isp:g}"] = engine.kilograms(j)
            outrow[f"jet_MJ_{isp:g}"] = engine.matched_energy_J(j) * 1e-6
        data.append(outrow)
    save_csv(out / "ledger.csv", data)


if __name__ == "__main__":
    main()
