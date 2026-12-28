"""Check the vector-pod assumption against six fixed axes per moving pod."""

from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from math import sqrt

import numpy as np

from .dynamics import MAX_THRUST
from .experiment import save_csv
from .flight import fly
from .spatial import rotation
from .spatial_export import DEST
from .verify_spatial import from_record, get_records


def compare(record):
    p = from_record(record)
    if any(p.spin):
        raise ValueError("Time scaling assumes a start at rest")
    a = fly(p, steps=1600)
    force = a.stats["fixed_axes_demand_N"]
    factor = max(1.0, 1.007 * sqrt(force / MAX_THRUST))
    b = fly(replace(p, duration=p.duration * factor), steps=1600, fixed_axes=True)
    residual = (rotation(a.data["qpos"][:, 3:7]).inv() * rotation(b.data["qpos"][:, 3:7])).magnitude()
    assert np.rad2deg(residual.max()) < 1.0e-5
    assert b.stats["propellant_kg"] * factor >= a.stats["propellant_kg"] - 1.0e-5
    assert b.stats["peak_gimbal_deg"] == 0
    return dict(
        name=p.name,
        vector_s=p.duration,
        vector_fuel_kg=a.stats["propellant_kg"],
        vector_peak_N=a.stats["peak_jet_N"],
        vector_max_deflection_deg=a.stats["peak_gimbal_deg"],
        fixed_demand_at_original_time_N=force,
        fixed_fuel_at_original_time_kg=b.stats["propellant_kg"] * factor,
        fixed_s=b.plan.duration,
        fixed_fuel_kg=b.stats["propellant_kg"],
        fixed_peak_N=b.stats["peak_jet_N"],
        fixed_hold_error_deg=b.stats["hold_error_deg"],
        max_path_error_deg=np.rad2deg(residual.max()),
    )


def study():
    records = get_records()
    names = ["vector", "sprint", "fixed", "light", "pole", "inverted", "transfer", "small"]
    with ProcessPoolExecutor(max_workers=6) as pool:
        rows = list(pool.map(compare, [records[k] for k in names]))
    save_csv(DEST / "nozzles.csv", rows)


if __name__ == "__main__":
    study()
