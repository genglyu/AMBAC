"""Independent momentum, geometry and zero-input tests for moving fuel mass."""

# ruff: noqa: E402
import json

import mujoco as mj
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

for dep in ("highspy", "fcl", "clarabel"):
    pytest.importorskip(dep, reason="Install requirements-twin.txt")

from ambac.twin.common import D2R, G0, ISP
from ambac.twin.depletion import CAPACITY, TANKS, Balance, BalancedExit, ChangingMass, Tank
from ambac.twin.depletion_study import FOLDER, SOURCE, initial
from ambac.twin.effort import Vehicle
from ambac.twin.flight import norm
from ambac.twin.mechanical import GROSS
from ambac.twin.retreat import PUSH


@pytest.mark.parametrize("name", TANKS)
def test_tank_removes_only_local_material_and_kinetic_energy(name):
    tank = Tank.from_hull(name)
    r = Vehicle("rx78")
    m = r.m
    plant = ChangingMass(r, tank)
    d = mj.MjData(m)
    d.qpos[:3] = [27.0, -14.0, 0.4]
    d.qpos[3:7] = Rotation.from_rotvec([0.5, -0.3, 0.2]).as_quat(scalar_first=True)
    d.qpos[7:] = PUSH
    d.qvel[:] = np.random.default_rng(9).normal(size=m.nv)
    initial_q, initial_v = d.qpos.copy(), d.qvel.copy()

    def measure():
        mj.mj_forward(m, d)
        mj.mj_subtreeVel(m, d)
        c = d.subtree_com[1]
        p = m.body_subtreemass[1] * d.subtree_linvel[1]
        mass = np.empty((m.nv, m.nv))
        mj.mj_fullM(m, d, mass)
        return np.r_[p, d.subtree_angmom[1] + np.cross(c, p), 0.5 * d.qvel @ mass @ d.qvel]

    zero = measure()
    com = d.subtree_com[1].copy()
    vel = d.subtree_linvel[1].copy()
    for used in (1500.0, 3700.0, CAPACITY):
        plant.drain(used, d)
        np.testing.assert_allclose(measure() + plant.carried, zero, atol=1.0e-8, rtol=1.0e-11)
        np.testing.assert_allclose(plant.virtual(d), [com, vel], atol=1.0e-12)
        np.testing.assert_array_equal(d.qpos, initial_q)
        np.testing.assert_array_equal(d.qvel, initial_v)
        assert r.mass == pytest.approx(GROSS - used)
    for invalid in (100.0, CAPACITY + 0.1, np.nan):
        with pytest.raises(ValueError):
            plant.drain(invalid)


def test_depletion_trim_recomputed_in_an_independent_reduced_plant():
    data = json.loads((FOLDER / "summary.json").read_text())
    for item in data["static"]:
        name = item["tank"]
        tank = Tank.from_hull(name)
        r = Vehicle("rx78", rcs_scale=0.0)
        plant = ChangingMass(r, tank)
        b = Balance(tank)
        used = item["used_kg"]
        plant.drain(used)
        r.steering = b.mount
        r.steering_axes = b.mount.target
        q = PUSH.copy()
        for corrected in (False, True):
            if corrected:
                q[[0, 4]] = item["trim_arm_deg"] * D2R
            x = r.at(q)
            F = x.n * r.caps[:, None] * 0.001
            predicted = np.cross(x.r - x.c, F).sum(0)
            np.testing.assert_allclose(
                predicted, [0.0, 0.0 if corrected else item["old_moment_kNm"], 0.0], atol=1.0e-6
            )
            np.testing.assert_allclose(F.sum(0), b.axis * item["balanced_force_kN"], atol=1.0e-5)
        assert item["original_gap_kN"] < 1.0e-4
        if name == "pack":
            assert item["original_force_kN"] < 436.0 and item["balanced_force_kN"] > 518.0
            assert item["old_moment_kNm"] > 108.0
            loss, _ = initial()
            with pytest.raises(ValueError, match="gimbal cone"):
                BalancedExit(b, loss, arms=False)


def test_depletion_requires_a_valid_profile_and_a_powered_boost():
    b = Balance(Tank.from_hull("waist"))
    loss, _ = initial()
    for v in (loss[1:], loss[::-1], loss * 2.0, loss * 0.0, loss * np.nan):
        with pytest.raises(ValueError):
            BalancedExit(b, v)


@pytest.mark.parametrize("name", TANKS)
def test_flight_draws_real_propellant_and_shuts_down_in_free_drift(name):
    data = json.loads((FOLDER / "summary.json").read_text())
    with np.load(SOURCE / "arc.npz") as base:
        old = base["u"].copy()
        old_axes = base["gimbal"].copy()
    for mode in ("adapt", "replay"):
        key = name + "_" + mode
        m = data["cases"][key]
        half = data["half_step"][key]
        with np.load(FOLDER / (key + ".npz")) as z:
            dt = z["t"][1]
            cut = round(m["cut_s"] / dt)
            impulses = z["u"][:-1].sum(1) * dt
            np.testing.assert_allclose(-np.diff(z["mass"]), impulses / (G0 * ISP), atol=1.0e-8)
            assert CAPACITY > GROSS - z["mass"][-1] > 3500.0
            assert not z["u"][cut:].any() and not z["tau"][cut:].any()
            v = z["velocity"]
            p = z["mass"][:, None] * v
            net = np.column_stack([p, z["H"] + np.cross(z["com"], p), z["energy"]])
            I = z["integrals"]
            balance = net + z["flux"] - np.column_stack([I[:, :6], I[:, 6] + I[:, 8]])
            np.testing.assert_allclose(balance, z["balance"], atol=1.0e-6)
            assert abs(balance[: cut + 1]).max() < 0.05
            R = Rotation.from_quat(z["qpos"][:, 3:7], scalar_first=True)
            aim = Rotation.from_quat(z["r_cmd"], scalar_first=True)
            er = (R.inv() * aim).magnitude() / D2R
            omega = norm(z["qvel"][:, 3:6]) / D2R
            assert er[-1] == pytest.approx(m["end_angle_deg"], abs=1.0e-8)
            assert omega[cut] == pytest.approx(m["cut_rate_deg_s"], abs=1.0e-8)
            if mode == "adapt":
                assert max(er[cut:].max(), omega[cut:].max()) < 0.001
                assert max(m["velocity_error_deg"], m["thrust_error_deg"]) < 0.00001
                assert m["first_limit_s"] is None and m["stable"] and half["stable"]
                assert abs(balance).max() < 0.05
                assert np.max(abs(GROSS - z["mass"][: cut + 1 : 4] - z["predicted_kg"])) < 0.02
                assert m["final_reference_m"] < 0.0001
                assert m["gate_rear_m"] > 50.0 and m["gate_cross_m"] < 3.95
            else:
                np.testing.assert_allclose(z["u"], old, atol=1.0e-9)
                np.testing.assert_allclose(z["gimbal"], old_axes, atol=1.0e-9)
                assert not m["stable"] and not half["stable"] and omega[cut] > 1.0
                if name == "pack":
                    assert 24.6 < m["first_limit_s"] < 24.8 and er[-1] > 140.0
            for k, atol in (
                ("speed_m_s", 1.0e-5),
                ("fuel_kg", 0.001),
                ("cut_rate_deg_s", 1.0e-5),
                ("end_angle_deg", 0.001),
                ("work_kJ", 0.001),
            ):
                assert m[k] == pytest.approx(half[k], abs=atol)
