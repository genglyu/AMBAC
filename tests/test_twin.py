"""Regression checks for the shared analytical vehicle and its optional skins."""

import csv
import json
from dataclasses import replace
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

pytest.importorskip("highspy", reason="Install requirements-twin.txt")
pytest.importorskip("fcl", reason="Install requirements-twin.txt")

from ambac.twin import OUT, VEHICLES, mechanical, rig  # noqa: E402
from ambac.twin.__main__ import parser, run  # noqa: E402
from ambac.twin.asset import Source  # noqa: E402
from ambac.twin.build import build_physics, compile_urdf  # noqa: E402
from ambac.twin.clearance import audit  # noqa: E402
from ambac.twin.common import G0, ISP, LEG_N, MAIN_N  # noqa: E402
from ambac.twin.effort import Vehicle  # noqa: E402
from ambac.twin.pace import T0, dynamics  # noqa: E402
from ambac.twin.path import Course, Path, demand, ready  # noqa: E402
from ambac.twin.slew import SCALE, Inverse, rotation_field  # noqa: E402
from ambac.twin.strategy import DIR, Loss, Planner  # noqa: E402
from ambac.twin.study import FLIGHTS, simulate  # noqa: E402


def read(f):
    return json.loads(f.read_text())


def test_shared_analytical_body_has_physical_mass_and_extent(tmp_path, monkeypatch):
    def artwork_is_forbidden(*args):
        raise AssertionError("Physics construction read the visual model")

    monkeypatch.setattr(Source, "load", artwork_is_forbidden)
    models = [build_physics(k, tmp_path) for k in VEHICLES]
    assert [m.nsite for m in models] == [35, 37]
    a, b = models
    for key, m in zip(VEHICLES, models, strict=True):
        f = tmp_path / key / (key + ".urdf")
        assert not ET.parse(f).findall(".//mesh")
        assert compile_urdf(f) == (OUT / key / (key + ".xml")).read_text()
        assert (m.nq, m.nv, m.nu, m.ngeom) == (27, 26, 20, 14)
        assert m.body_mass.sum() == pytest.approx(60000)
        assert np.all(m.body_inertia[1:] > 0)
        assert np.all(m.opt.gravity == 0) and m.jnt_type[0] == mj.mjtJoint.mjJNT_FREE
        q = mj.MjData(m)
        mj.mj_forward(m, q)
        assert max(q.geom_xpos[:, 2] + m.geom_size[:, 2]) - min(
            q.geom_xpos[:, 2] - m.geom_size[:, 2]
        ) == pytest.approx(18)
        assert [m.joint(i + 1).name for i in range(20)] == [j.name for j in mechanical.joints()]
    for attr in (
        "body_mass",
        "body_inertia",
        "body_ipos",
        "body_iquat",
        "body_pos",
        "jnt_range",
        "jnt_axis",
        "geom_size",
        "actuator_ctrlrange",
    ):
        np.testing.assert_array_equal(getattr(a, attr), getattr(b, attr))
    assert mechanical.load("rx78")["ports"] != mechanical.load("zaku")["ports"]


@pytest.mark.parametrize("key", VEHICLES)
def test_urdf_and_mjcf_and_independent_kinematics_agree(key):
    vehicle = Vehicle(key)
    m = mj.MjModel.from_xml_path(str(OUT / key / (key + ".urdf")))
    d = mj.MjData(m)
    q = ready() + np.linspace(-0.1, 0.12, 20)
    d.qpos[:] = q
    mj.mj_forward(m, d)
    x = vehicle.at(q)
    tree = mechanical.fk(q)
    for j in mechanical.joints():
        p, A = tree[j.link]
        np.testing.assert_allclose(d.body(j.link).xpos, p, atol=2e-12)
        np.testing.assert_allclose(vehicle.d.body(j.link).xmat.reshape(3, 3), A, atol=2e-12)
    for i, jet in enumerate(vehicle.ports):
        p, A = tree[jet["link"]]
        n = "jet_" + jet["name"]
        np.testing.assert_allclose(p + A @ jet["pos"], x.r[i], atol=2e-12)
        np.testing.assert_allclose(A @ jet["axis"], x.n[i], atol=2e-12)
        np.testing.assert_allclose(d.body(n).xpos, x.r[i], atol=2e-12)
        np.testing.assert_allclose(d.body(n).xmat[2::3], x.n[i], atol=2e-12)


@pytest.mark.parametrize("key", VEHICLES)
def test_visual_tree_skin_and_animation_channels(key):
    folder = OUT / key
    desc = rig.appearance(key)
    art = ET.parse(folder / (key + "_visual.urdf"))
    assert not art.findall(".//inertial") and not art.findall(".//collision")
    assert len(art.findall(".//mesh")) == 11
    assert all((folder / m.get("filename")).is_file() for m in art.findall(".//mesh"))
    assert [j.get("name") for j in art.findall("joint[@type='revolute']")] == [
        j.name for j in mechanical.joints()
    ]
    assert [x["name"] for x in desc["ports"]] == [x["name"] for x in mechanical.load(key)["ports"]]
    src = Source.__new__(Source)
    src.load(folder / "flight.glb")
    g = src.obj
    assert len(g["skins"][0]["joints"]) == 21 and len(g["animations"]) == (12 if key == "rx78" else 10)
    nodes = {n["name"]: n for n in g["nodes"]}
    for jet in desc["ports"]:
        node = nodes["jet_" + jet["name"]]
        np.testing.assert_allclose(node["translation"], rig.native(jet["pos"]))
        n = Rotation.from_quat(node["rotation"]).apply([0, 0, 1])
        np.testing.assert_allclose(n, rig.native(jet["axis"]), atol=5e-12)
    for p in g["meshes"][0]["primitives"]:
        a = p["attributes"]
        assert src.array(a["JOINTS_0"]).max() < 21
        np.testing.assert_allclose(src.array(a["WEIGHTS_0"]).sum(1), 1, atol=5e-6)
    for clip in g["animations"]:
        with np.load(FLIGHTS / (clip["name"] + ".npz")) as f:
            t = f["t"]
            q = f["qpos"]
            directions = f["gimbal"] if "gimbal" in f else None
        assert len(clip["channels"]) == 22 + (directions.shape[1] if directions is not None else 0)
        for i, ch in enumerate(clip["channels"]):
            sampler = clip["samplers"][ch["sampler"]]
            times = src.array(sampler["input"]).ravel()
            assert times[-1] == pytest.approx(t[-1])
            rows = np.rint(times / t[1]).astype(int)
            got = src.array(sampler["output"])
            if not i:
                np.testing.assert_allclose(got, rig.native(q[rows, :3]), atol=8e-6)
                continue
            if i >= 22:
                anchor = g["nodes"][ch["target"]["node"]]
                base = Rotation.from_quat(anchor["rotation"])
                jet = next(v for v in mechanical.layout(key) if "jet_" + v.name == anchor["name"])
                a = rig.native(jet.axis)
                b = rig.native(directions[rows, i - 22])
                q = Rotation.from_quat(got) * base.inv()
                np.testing.assert_allclose(q.apply(a), b, atol=2.0e-7)
                continue
            if i == 1:
                expected = Rotation.from_quat(q[rows][:, [5, 6, 4, 3]])
            else:
                joint = rig.joints(key)[i - 2]
                assert g["nodes"][ch["target"]["node"]]["name"] == joint.link
                angle = rig.retarget(key, q[rows, 7:])[:, i - 2]
                expected = Rotation.from_rotvec(angle[:, None] * rig.native(joint.axis))
            assert (Rotation.from_quat(got).inv() * expected).magnitude().max() < 2e-7
    assert all(
        not (s["body"] or s["plume"]) for s in read(folder / "surface_check.json")["flights"].values()
    )


@pytest.mark.parametrize(("key", "variant"), [("rx78", "native"), ("zaku", "native"), ("zaku", "kit")])
def test_feed_limits_lever_arms_and_jet_application(key, variant):
    v = Vehicle(key, variant)
    assert v.caps[v.main].sum() == 2 * MAIN_N
    assert v.caps[v.leg].sum() == pytest.approx(2 * LEG_N)
    if key == "zaku":
        assert v.caps[v.groups == "kit"].sum() == (LEG_N if variant == "kit" else 0)
    assert audit(key, ready(), v.usable)["passed"]
    assert set(a.split("/")[0] for a in audit(key, ready())["plume"]) == {"rcs_waist_l", "rcs_waist_r"}
    x = v.at(ready(), accel=[0.1, 0.02, 0.1])
    u, _ = v.allocate(x)
    assert (u >= 0).all() and (u <= v.caps + 0.00001).all() and u[v.aux].sum() <= v.bank + 0.001
    np.testing.assert_allclose(x.B @ u, x.w, atol=1e-7)
    levels = 0.39 * v.caps
    v.fire(v.d, levels)
    generalized = v.d.qfrc_applied.copy()
    np.testing.assert_allclose(generalized[6:], x.D @ levels, atol=1e-7)
    generalized[3:6] -= np.cross(x.c, generalized[:3])
    np.testing.assert_allclose(generalized[:6], x.B @ levels, atol=1e-7)
    v.fire(v.d, np.zeros_like(levels))
    assert not v.d.qfrc_applied.any()


@pytest.mark.parametrize("weave", [True, False])
def test_combined_body_rates_phase_affinity_and_lp_support(weave):
    v = Vehicle("rx78")
    path = Path(v.key, Course(weave=weave))
    h = 1e-4
    r = path.sample(T0 * 0.28 + np.arange(-1, 2) * h, T0)
    ref = r[1]
    np.testing.assert_allclose((r.p[2] - r.p[0]) / (2 * h), ref.v, atol=2e-8)
    np.testing.assert_allclose((r.R[0].inv() * r.R[2]).as_rotvec() / (2 * h), ref.w, atol=2e-8)
    np.testing.assert_allclose((r.w[2] - r.w[0]) / (2 * h), ref.alpha, atol=2e-8)
    x, dx = 0.92, -0.15
    ob = dynamics(v, ref)
    a = ob.at(x, dx)
    b = demand(
        v,
        replace(
            ref,
            dq=ref.dq * np.sqrt(x),
            ddq=ref.ddq * x + ref.dq * dx / (2 * T0),
            w=ref.w * np.sqrt(x),
            alpha=ref.alpha * x + ref.w * dx / (2 * T0),
            a=ref.a * x + ref.v * dx / (2 * T0),
        ),
    )
    np.testing.assert_allclose(a.w, b.w, atol=1e-7)
    np.testing.assert_allclose(a.tau, b.tau, atol=1e-7)
    c, d, peak = ob.support(v, x, dx)
    assert c * x + d * dx == pytest.approx(peak)
    assert c * 0.8 + d * 0.6 <= v.allocate(ob.at(0.8, 0.6), peak=True)[1] + 1e-6


def test_model_domains_and_zero_momentum_inverse():
    p = Planner()
    v = Vehicle("rx78")
    for c in (Course(turns=3), Course(weave=True), Course(length=124), Course(face=(1, 2, 3))):
        with pytest.raises(ValueError):
            p.predict(v, c)
    with pytest.raises(ValueError):
        p.predict(Vehicle("zaku", "rcs"), Course())
    with pytest.raises(ValueError):
        Loss(fuel=-1)
    v_inv = Inverse(v)
    with pytest.raises(ValueError):
        v_inv.solve(SCALE)
    for r in (np.array([0.32, -0.44, 0.24]), np.array([-0.8, 0.6, 0])):
        delta, _ = v_inv.solve(r * SCALE)
        assert (
            Rotation.from_rotvec(r * SCALE).inv() * rotation_field(v_inv.conn, delta, 96)
        ).magnitude() < 1e-6


def test_combined_forward_flight_terminal_stroke_and_drift():
    v = Vehicle("rx78")
    timed, meta = Planner().propose(v, Course(length=60, turns=1), allow_rigid=False)
    assert meta["style"] != "rigid"
    goal = timed.sample([1], 1).R[0] * Rotation.from_rotvec([3, -11, 19], degrees=True)
    prior = mj.get_mjcb_control()
    z, s = simulate(v, timed, goal=goal, resolution=3)
    assert mj.get_mjcb_control() is prior
    assert s["passed"] and s["reserve"] >= 0.10
    assert s["distance_m"] == pytest.approx(60, abs=0.002)
    assert s["net_m"] > 35 and s["min_cruise_m_s"] > 0.5
    assert s["leg_arc_deg"] > 15 and s["paired_burn_s"] > 2
    assert s["by_group"]["rcs"] > 0 and s["shoulder_kg"] > 0
    assert s["turn"]["closed_cycles"] == 0 and s["terminal_work_kJ"] > 100
    assert s["fuel_kg"] == pytest.approx(z["u"].sum() * s["step_s"] / (ISP * G0))
    assert s["work_kJ"] == pytest.approx(z["integrals"][-1, 7] * 0.001)
    assert not z["u"][z["t"] >= s["jet_cut_s"]].any()
    assert not z["tau"][z["t"] >= s["total_s"]].any()
    assert z["t"][-1] - s["total_s"] == pytest.approx(2)
    assert (Rotation.from_quat(s["final_wxyz"], scalar_first=True).inv() * goal).magnitude() < 1e-5


def test_cli_pure_goal_and_no_momentum_transfer(tmp_path):
    args = parser().parse_args(
        ["--vehicle", "zaku", "--pure", "--goal", "13", "-8", "3", "--output", str(tmp_path)]
    )
    s = run(args)
    assert s["passed"] and s["fuel_kg"] == 0 and s["net_m"] < 1e-6
    with np.load(tmp_path / "custom.npz") as data:
        assert not data["u"].any() and data["tau"].any()
        assert np.linalg.norm(data["H"], axis=1).max() < 0.15
    assert read(tmp_path / "custom.json")["goal_zyx"] == [13, -8, 3]


@pytest.mark.parametrize(
    "refs",
    [
        ("rx78_common", "zaku_common", "kit_common"),
        ("rx78_pair", "rx78_pair_locked"),
        ("zaku_pair", "zaku_pair_locked"),
    ],
)
def test_comparisons_use_identical_clocks_and_reference_poses(refs):
    with np.load(FLIGHTS / (refs[0] + ".npz")) as baseline:
        for item in refs[1:]:
            with np.load(FLIGHTS / (item + ".npz")) as other:
                for name in ("t", "p_cmd", "v_cmd", "r_cmd", "w_cmd"):
                    np.testing.assert_array_equal(baseline[name], other[name])
                if "common" in item:
                    np.testing.assert_array_equal(baseline["q_cmd"], other["q_cmd"])
                else:
                    assert np.ptp(other["q_cmd"], axis=0).max() < 1e-12
                    assert np.ptp(baseline["q_cmd"], axis=0).min() > 0.05


def test_held_out_data_are_disjoint_and_all_forward_replays_pass():
    for name, counts in [("teacher", [128, 16, 32]), ("slew_teacher", [8192, 512, 256])]:
        with np.load(DIR / (name + ".npz")) as d:
            np.testing.assert_array_equal(np.bincount(d["split"]), counts)
            assert len(np.unique(d["X"], axis=0)) == len(d["X"])
    with (DIR / "transfer_test.csv").open() as f:
        runs = list(csv.DictReader(f))
    assert len(runs) == 384 and all(r["passed"] == "True" for r in runs)
    assert {(r["method"], int(r["group"]), int(r["i"])) for r in runs} == {
        (m, g, i) for m in ("network", "search") for g in range(6) for i in range(144, 176)
    }
    for name in ("network", "search"):
        assert read(DIR / "transfer_test.json")[name]["passed"] == 192
    assert read(DIR / "slew_test.json")["passed"] == 256
    goals = read(OUT / "orientations.json")["results"]
    assert len(goals) == 48 and all(
        g["passed"] and g["fuel_kg"] == 0 and g["reserve"] >= 0.10 for g in goals
    )


def test_archive_conservation_and_convergence():
    rows = {s["id"]: s for s in read(OUT / "summary.json")}
    assert len(rows) == 92
    for s in rows.values():
        assert s["passed"] and s["hold_error_deg"] <= 0.001 and s["hold_error_m"] <= 0.0001
        assert s["H_error_Nms"] < 0.06 and s["P_error_Ns"] < 0.06 and s["energy_error_J"] < 2
        assert max(s["jet_frac"], s["torque_frac"], s["speed_frac"]) <= 1.000001
    for p in ["rx78", "zaku", "kit"]:
        a, b = rows[p + "_range"], rows[p + "_fine"]
        for metric in ("speed_m_s", "fuel_kg", "work_kJ", "distance_m"):
            assert a[metric] == pytest.approx(b[metric], rel=1e-5)
        assert a["min_cruise_m_s"] > 2 and a["distance_m"] == pytest.approx(84, abs=0.002)
        v = rows[p + "_vector"]
        fast, refined = rows[p + "_vector_fast"], rows[p + "_vector_fine"]
        assert fast["total_s"] < v["total_s"] and fast["fuel_kg"] > v["fuel_kg"]
        assert fast["j_fast"] < v["j_fast"]
        for metric in ("speed_m_s", "fuel_kg", "work_kJ", "distance_m"):
            assert fast[metric] == pytest.approx(refined[metric], rel=1.0e-5)
    assert rows["rx78_flip"]["total_s"] < rows["rx78_halfturn"]["total_s"]
    assert rows["rx78_flip_eco"]["work_kJ"] < rows["rx78_flip"]["work_kJ"]


def test_omni_force_ball_certificates_against_fresh_lp():
    from scipy.optimize import linprog
    from scipy.spatial import ConvexHull

    data = read(OUT / "authority.json")
    pulses = 0
    for r in data["trials"]:
        v = Vehicle(r["key"], r["variant"], r["blocked"])
        x = v.at(np.deg2rad(r["q_deg"]))
        f = np.asarray(r["vertices_kN"])
        u = np.asarray(r["levels_kN"])
        assert (u >= -1e-8).all() and (u <= v.cap + 1e-8).all()
        assert u[:, v.aux].sum(1).max() < v.bank * 0.001 + 1e-8
        np.testing.assert_allclose(f, u @ x.B[:3].T, atol=1e-8)
        np.testing.assert_allclose(u @ x.B[3:].T, 0, atol=1e-8)
        inertial = v.M[6:, :3] / v.mass
        assert np.max(abs(f @ inertial.T - u @ x.D.T) * 1000 / v.effort) <= 1.000001
        lower = -max(ConvexHull(f).equations[:, 3])
        assert lower == pytest.approx(r["radius_kN"])
        n = np.asarray(r["weak_normal"])
        assert np.linalg.norm(n) == pytest.approx(1.0)
        G = inertial @ x.B[:3] - x.D
        op = linprog(
            -n @ x.B[:3],
            A_ub=np.vstack([v.aux, G, -G]),
            b_ub=np.r_[v.bank, v.effort, v.effort] * 0.001,
            A_eq=x.B[3:],
            b_eq=np.zeros(3),
            bounds=np.column_stack((np.zeros(v.ng), v.cap)),
        )
        assert op.success and abs(-op.fun - lower) < 1e-6
        assert min(ray["kN"] for ray in r["rays"]) >= lower - 1e-8
        if r["pose"] == "omni" and not r["blocked"]:
            assert lower > 16.0
            for ray in r["rays"]:
                assert ray["velocity_error"] < 1e-6 and ray["measured"]["angle_deg"] < 1e-6
                pulses += 1
    assert pulses == 78


@pytest.mark.parametrize("key", ["rx78", "zaku", "kit"])
def test_transition_includes_departure_and_return(key):
    q = np.deg2rad(read(OUT / "authority.json")["search"]["pose_deg"])
    with np.load(FLIGHTS / (key + "_omni_deploy.npz")) as f:
        r = Rotation.from_quat(f["r_cmd"], scalar_first=True)
        goal = Rotation.from_euler("ZYX", [35, -15, 12], degrees=True)
        assert (goal.inv() * r).magnitude().max() < 1e-11
        np.testing.assert_allclose(f["qpos"][0, 7:], ready(), atol=1e-9)
        np.testing.assert_allclose(f["qpos"][-1, 7:], ready(), atol=1e-7)
        assert np.linalg.norm(f["qpos"][:, 7:] - q, axis=1).min() < 1e-7
    deploy = read(FLIGHTS / (key + "_omni_deploy.json"))
    base = read(FLIGHTS / (key + "_omni_ready.json"))
    assert deploy["total_s"] < base["total_s"]
    assert deploy["work_kJ"] > base["work_kJ"] and deploy["passed"]


def test_inward_visual_limit_only_affects_zaku():
    q = np.deg2rad(read(OUT / "authority.json")["search"]["pose_deg"])
    original = q.copy()
    np.testing.assert_array_equal(rig.retarget("rx78", q), q)
    z = rig.retarget("zaku", q)
    assert np.min(np.rad2deg(z[[10, 16]])) > -9
    np.testing.assert_array_equal(original, q)
    assert np.max(np.rad2deg(q[[10, 16]])) < -14


def test_extra_flight_time_has_a_measurable_optimum():
    w = Loss(1, 0.85, 0.65)
    m = np.array([14.0, 910.0, 110.0])
    a = w.dilation(m)
    assert a > 1 and Loss(1, 0.01, 0.01).dilation(m) == 1.0

    def cost(r):
        return w.value(m[0] * r, m[1] / r, m[2] / r**2)

    assert cost(a) < min(cost(a - 1.0e-3), cost(a + 1.0e-3))
    for p in ("rx78", "zaku", "kit"):
        fast = read(FLIGHTS / (p + "_short.json"))
        slow = read(FLIGHTS / (p + "_short_eco.json"))
        moving = read(FLIGHTS / (p + "_short_moving.json"))
        assert slow["j_saving"] < moving["j_saving"] < fast["j_saving"]
        assert moving["leg_arc_deg"] > 10 and slow["leg_arc_deg"] < 1.0e-7
        assert fast["fuel_kg"] > slow["fuel_kg"] > moving["fuel_kg"]
        assert fast["total_s"] < slow["total_s"] < moving["total_s"]


def test_mass_sensitivity_keeps_common_clock_and_total_mass():
    from ambac.twin.sensitivity import CASES, mass_split

    data = read(OUT / "sensitivity.json")
    rows = data["results"]
    assert len(rows) == len(CASES) == 63 and all(r["passed"] for r in rows)
    assert len({r["total_s"] for r in rows}) == 1
    assert max(abs(r["distance_m"] - 84) for r in rows) < 0.001
    for a, b in ((0.8, 0.7), (1.2, 1.3)):
        v = mass_split("rx78", "native", a, b)
        assert v.mass == pytest.approx(60000)
        assert v.m.body("fore_l").mass[0] == pytest.approx(2100 * a)
        assert v.m.body("shin_r").mass[0] == pytest.approx(4900 * b)
        assert v.m.body("hull").subtreemass[0] == pytest.approx(60000)


def test_browser_parameters_match_cli_and_do_not_change_supplied_data(tmp_path):
    from ambac.twin.lab import inputs

    request = {
        "mode": "arrival",
        "layout": "kit",
        "length": 75.5,
        "turns": 1,
        "face": [35, -15, 12],
        "stance": "deploy",
        "shoulder_off": True,
        "weights": [1, 0.85, 0.65],
        "relax_time": True,
        "target": "turn_vector",
        "angles": [3, -11, 19],
        "reset": True,
    }
    cli = parser().parse_args(
        (
            "--vehicle zaku --variant kit --length 75.5 --turns 1 --face 35 -15 12 "
            "--stance deploy --shoulder-off --weights 1 .85 .65 --relax-time "
            "--turn-vector 3 -11 19 --reset"
        ).split()
        + ["--output", str(tmp_path)]
    )
    before = json.dumps(request)
    assert inputs(request, tmp_path) == cli
    assert json.dumps(request) == before
    pure = inputs(dict(mode="pure", angles=[0, 2, -7]), tmp_path)
    assert pure.pure and pure.goal == [0, 2, -7] and pure.output == tmp_path


def test_browser_rejects_invalid_parameters_and_archive_names(tmp_path):
    from ambac.twin.lab import inputs, load_replay

    for p in (
        None,
        dict(mode="pure"),
        dict(mode="pure", angles=[0, float("nan"), 0]),
        dict(mode="arrival", angles=[0, 0, 0], reset=1),
        dict(turns=1.5),
        dict(length=113),
        dict(length=float("inf")),
        dict(weights=[0, 1, 2]),
        dict(layout="absent"),
        dict(output="/tmp/other"),
    ):
        with pytest.raises(ValueError):
            inputs(p, tmp_path)
    with pytest.raises(ValueError):
        load_replay(tmp_path, "../trial_4d4d4d4d4d4d")
    with pytest.raises(FileNotFoundError):
        load_replay(tmp_path, "trial_4d4d4d4d4d4d")


def test_optimal_open_stroke_is_smooth_and_has_a_cost_tradeoff():
    from ambac.twin.slew import trajectory
    from ambac.twin.strategy import PREFERENCES
    from ambac.twin.turn import Turn

    v = Vehicle("rx78")
    goal = Rotation.from_euler("ZYX", [17, -21, 33], degrees=True)
    plan = Turn(v, goal, turn_loss=PREFERENCES["fast"])
    assert len(plan.strokes) == 1 and plan.count == 0
    s = plan.strokes[0]
    assert s.keys.shape == (3, 20)
    q, dq, ddq = trajectory(ready(), s.keys, np.array([0.0, 1.0]))
    np.testing.assert_allclose(q[0], ready(), atol=1e-12)
    np.testing.assert_allclose(q[1], ready() + s.keys[2], atol=1e-12)
    assert abs(dq).max() < 1e-12 and abs(ddq).max() < 1e-12
    costs = [read(FLIGHTS / ("rx78_mixed_" + name + ".json")) for name in ["time", "fast", "mid", "eco"]]
    assert np.all(np.diff([r["total_s"] for r in costs]) > 0)
    assert np.all(np.diff([r["work_kJ"] for r in costs]) < 0)
    assert all(r["fuel_kg"] == 0 and r["reserve"] >= 0.10 for r in costs)
    assert costs[1]["j_fast"] == min(r["j_fast"] for r in costs)
    assert costs[-1]["j_saving"] == min(r["j_saving"] for r in costs)
    assert plan.T == pytest.approx(costs[1]["total_s"])
    assert plan.info["search"]["selected"] == "single"


def test_turn_search_full_sphere_and_integration_sensitivity():
    raw = read(OUT / "orientations_600.json")["results"]
    fine = read(OUT / "orientations_search.json")["results"]
    coarse = read(OUT / "orientations_search_400.json")["results"]
    assert len(raw) == len(fine) == len(coarse) == 48
    for a, b, c in zip(raw, fine, coarse, strict=True):
        assert a["goal_wxyz"] == b["goal_wxyz"] == c["goal_wxyz"]
        assert a["reset"] == b["reset"] == c["reset"]
        assert a["passed"] and b["passed"] and b["reserve"] >= 0.10
        assert b["J"] < a["total_s"] / 30 + 0.04 * a["work_kJ"] / 300
        assert b["J"] == pytest.approx(c["J"], rel=1e-5)
        assert b["J"] == pytest.approx(b["predicted"], rel=1e-4)
        if b["reset"]:
            assert b["posture_change_deg"] < 0.001
    assert sum(c["passed"] for c in coarse) == 45
    assert all(c["joint_drift_deg"] > 0.001 for c in coarse if not c["passed"])


@pytest.mark.parametrize("key", VEHICLES)
def test_successive_unpowered_stops_carry_the_measured_state(key):
    name = key + "_sequence"
    meta = read(FLIGHTS / (name + ".json"))
    goals = [meta["goal_zyx"], *meta["next_goals"]]
    assert len(goals) == len(meta["coasts"]) == 4
    assert meta["passed"] and meta["fuel_kg"] == 0 and meta["reserve"] > 0.10
    assert meta["hold_error_deg"] < 0.001 and meta["joint_drift_deg"] < 0.001
    with np.load(FLIGHTS / (name + ".npz")) as trace:
        t, q, u, tau = (trace[k] for k in ["t", "qpos", "u", "tau"])
        assert not u.any()
        dt = t[1]
        for goal, coast in zip(goals, meta["coasts"], strict=True):
            i, j = (int(round(coast[k] / dt)) for k in ["start_s", "end_s"])
            assert t[j] - t[i] == pytest.approx(2.0)
            assert not tau[i:j].any()
            assert np.rad2deg(np.max(abs(q[i, 7:] - q[0, 7:]))) > 42.0
            rot = Rotation.from_quat(q[i : j + 1, 3:7], scalar_first=True)
            delta = Rotation.from_euler("ZYX", goal, degrees=True).inv() * rot
            assert np.rad2deg(delta.magnitude()).max() < 0.001
            if j < len(t) - 1:
                assert tau[j : j + 10].any()
                assert abs(q[j + 1, 7:] - q[j, 7:]).max() < 0.001
        assert np.max(np.linalg.norm(trace["H"], axis=1)) < 0.01


def test_follow_up_cli_and_live_match(tmp_path):
    from ambac.twin.lab import inputs

    msg = dict(mode="pure", angles=[17, -21, 33], optimize_turn=True, follow=[[28, -12, 28]])
    a = inputs(msg, tmp_path)
    b = parser().parse_args(
        "--pure --goal 17 -21 33 --next-goal 28 -12 28 --optimize-turn".split()
        + ["--output", str(tmp_path)]
    )
    assert a == b
    s = run(a)
    assert s["passed"] and len(s["coasts"]) == 2
    assert s["total_s"] == pytest.approx(6.24)
    assert s["installation"] == "ambac.installation.2"
    assert s["turn"]["follow"][0]["method"] == "local_sqp"
    with pytest.raises(ValueError):
        inputs(dict(msg, follow=[[0.0, 0.0, 0.0]] * 4), tmp_path)
    with pytest.raises(ValueError):
        inputs(dict(msg, follow=[[0.0, 0.0, float("inf")]]), tmp_path)


@pytest.mark.parametrize("layout", ["rx78", "zaku", "kit"])
def test_vectored_replay_uses_real_mounts_and_slew_limits(layout):
    # Rebuild the wrench directly from the independent tree FK, without
    # using the simulator's site frames or the LP wrench matrix.
    key = "zaku" if layout == "kit" else layout
    ports = mechanical.layout(key)
    for kind in ("vector", "vector_common", "vector_limb", "vector_pack", "vector_short"):
        name = layout + "_" + kind
        meta = read(FLIGHTS / (name + ".json"))
        g = meta["gimbal"]
        ref = meta["fixed_reference"]
        ids = g["ids"]
        assert all(ports[i].group != "rcs" and meta["caps"][i] > 0 for i in ids)
        assert all(ports[i].name == g["names"][j] for j, i in enumerate(ids))
        assert meta["passed"] and meta["geometry"]["passed"]
        if kind == "vector":
            assert meta["fuel_kg"] < read(FLIGHTS / (ref + ".json"))["fuel_kg"] * 0.93
        with np.load(FLIGHTS / (name + ".npz")) as t, np.load(FLIGHTS / (ref + ".npz")) as raw:
            for k in ("t", "p_cmd", "r_cmd", "q_cmd"):
                np.testing.assert_allclose(t[k], raw[k], atol=1.0e-12, rtol=0.0)
            directions = t["gimbal"]
            np.testing.assert_allclose(np.linalg.norm(directions, axis=-1), 1.0, atol=1.0e-11)
            for j, i in enumerate(ids):
                initial = np.array(ports[i].axis)
                part = "main" if ports[i].group == "main" else "leg"
                actual = directions[:, j]
                ang = np.rad2deg(2 * np.arcsin(np.linalg.norm(actual - initial, axis=-1) * 0.5))
                omega = (
                    np.rad2deg(2 * np.arcsin(np.linalg.norm(np.diff(actual, axis=0), axis=-1) * 0.5))
                    / t["t"][1]
                )
                assert max(ang) <= g["limits"][part + "_deg"] + 1.0e-7
                assert (
                    max(omega) <= g["bound_deg_s"][j] + 1.0e-6 <= g["limits"][part + "_deg_s"] + 2.0e-6
                )
                assert max(ang[0], ang[-1]) < 1e-9
            # Subsample the complete resultant at 7 Hz, including cutoff.
            take = slice(None, None, 13)
            q = t["qpos"][take]
            tree = mechanical.fk(q[:, 7:])
            R = Rotation.from_quat(q[:, 3:7], scalar_first=True)
            force = np.zeros_like(q[:, :3])
            moment = force.copy()
            u = t["u"][take]
            assert u.min() >= 0 and np.max(u - np.array(meta["caps"])) < 0.001
            center = t["com"][take]
            for i, port in enumerate(ports):
                p, A = tree[port.link]
                n = (
                    directions[take, ids.index(i)]
                    if i in ids
                    else np.broadcast_to(port.axis, (len(p), 3))
                )
                arm = q[:, :3] + R.apply(p + A @ port.pos) - center
                f = R.apply((A @ n[..., None])[..., 0]) * u[:, i, None]
                force += f
                moment += np.cross(arm, f)
            np.testing.assert_allclose(force, t["force"][take], atol=1.0e-6)
            np.testing.assert_allclose(moment, t["moment"][take], atol=1.0e-6)


def test_vector_replay_backtracks_only_after_an_obstruction(tmp_path):
    args = parser().parse_args(
        "--reference-layout --vehicle zaku --length 48 --side .32 --turns 1 --gimbal 35 35 180 180".split()
        + ["--output", str(tmp_path)]
    )
    r = run(args)
    g = r["gimbal"]
    assert r["passed"] and r["geometry"]["passed"] and g["retries"]
    bad = {k.split("/")[0] for retry in g["retries"] for k in retry["plume"]}
    assert {k for k, x in zip(g["names"], g["gains"], strict=True) if x < 1.0} == bad
    assert min(g["gains"]) > 0.0 and max(g["gains"]) == 1.0


def test_hand_rig_preserves_digits_and_released_plate():
    from ambac.twin.common import fk
    from ambac.twin.equipment import frames
    from ambac.twin.hands import GEAR, skeleton, vertices
    from ambac.twin.payload import FOLDER

    tree = ET.parse(GEAR / "rx78_equipped.urdf").getroot()
    names = [n.get("name") for n in tree.findall("joint[@type='revolute']")]
    assert names == [j.name for j in skeleton()] and len(names) == 57
    assert names[4] == "elbow_roll_l"
    assert all((GEAR / n.get("filename")).is_file() for n in tree.findall("link/visual/geometry/mesh"))
    for name, side in [("shield", "l"), ("rifle", "r")]:
        assert tree.find(f"joint[@name='grip_{name}']/parent").get("link") == "palm_" + side
    src = Source.__new__(Source)
    src.load(GEAR / "equipped.glb")
    doc = src.obj
    skin = doc["skins"][0]
    ids = set()
    for prim in doc["meshes"][0]["primitives"]:
        a = prim["attributes"]
        ids.update(src.array(a["JOINTS_0"])[:, 0].tolist())
        np.testing.assert_allclose(src.array(a["WEIGHTS_0"]).sum(axis=1), 1.0)
    bound = {doc["nodes"][skin["joints"][i]]["name"] for i in ids}
    assert set(vertices()[17:32] + vertices()[36:51] + ["shield", "rifle"]) <= bound
    study = read(FOLDER / "study.json")
    assert len(study["cases"]) == 6
    study["cases"].update(read(FOLDER / "maneuvers/summary.json")["cases"])
    assert len(doc["animations"]) == len(study["cases"]) == 15
    for clip in doc["animations"]:
        name = clip["name"].removeprefix("rx78_")
        meta = study["cases"][name]
        t, q, x = frames(meta)
        tracks = {}
        for ch in clip["channels"]:
            bone = doc["nodes"][ch["target"]["node"]]["name"]
            s = clip["samplers"][ch["sampler"]]
            np.testing.assert_allclose(src.array(s["input"]).ravel(), t, atol=1.0e-6)
            tracks[bone, ch["target"]["path"]] = src.array(s["output"])
        for i, j in enumerate(skeleton()):
            R = Rotation.from_quat(tracks[j.link, "rotation"])
            expected = Rotation.from_rotvec(q[:, i, None] * rig.native(j.axis))
            assert (R.inv() * expected).magnitude().max() < 2.0e-7
        local = tracks["shield", "translation"][:, [2, 0, 1]]
        c = round(meta["mid_s"] / t[1]) if meta["release_s"] is not None else len(t) - 1
        np.testing.assert_allclose(local[: c + 1] - local[0], 0.0, atol=1e-6)
        assert x[0, 58] == 0 and x[-1, 59] == 1 and x[-1, 58] == (1 if meta["release_s"] is None else 0)
        # Once released, the artwork-to-plate registration is constant in
        # shield coordinates. A stationary hand may move independently.
        np.testing.assert_allclose(x[:, -4], q[:, 4])
        if meta["release_s"] is not None:
            p, A = fk(skeleton(), q)["palm_l"]
            B = Rotation.from_quat(x[:, 3:7], scalar_first=True)
            world = x[:, :3] + B.apply(p + (A @ local[..., None])[..., 0])
            S = Rotation.from_quat(x[:, 30:34], scalar_first=True)
            offset = S.inv().apply(world - x[:, 27:30])
            np.testing.assert_allclose(offset[c:] - offset[c], 0.0, atol=2.0e-6)
            L = Rotation.from_quat(tracks["shield", "rotation"][:, [2, 0, 1, 3]])
            rel = S.inv() * B * Rotation.from_matrix(A) * L
            assert (rel[c].inv() * rel[c:]).magnitude().max() < 3.0e-7


def test_payload_split_is_conservative_and_debris_is_integrated(tmp_path, monkeypatch):
    from ambac.twin.payload import Load, models, verification
    from ambac.twin.payload import simulate as sim

    def forbidden(*args):
        raise AssertionError("payload physics must never read art")

    monkeypatch.setattr(Source, "__init__", forbidden)
    cargo = Load(2840.0, 1290.0)
    plants = models(cargo, tmp_path)
    assert plants[0].mass == pytest.approx(64130.0)
    assert plants[1].mass == pytest.approx(61290.0)
    z, s = sim(plants, mode="balanced")
    verification(z, s, cargo)
    assert s["passed"] and s["stable"] and s["fuel_kg"] == 0
    assert max(s["release_error"].values()) < 1.0e-7
    assert s["shield_speed_m_s"] == pytest.approx(1.6, rel=1.0e-6)
    assert s["retained_speed_m_s"] == pytest.approx(2840.0 * 1.6 / 61290.0, rel=1.0e-6)
    a = round(s["mid_s"] / s["step_s"])
    p = z["shield"][a:, :3]
    np.testing.assert_allclose(
        p, p[0] + (z["t"][a:] - z["t"][a])[:, None] * z["twist"][a, :3], atol=1e-9
    )
    assert not z["tau"][round(s["cut_s"] / s["step_s"]) :].any() and not z["u"].any()
    assert np.linalg.norm(z["com"], axis=1).max() < 1e-6


def test_payload_comparison_and_rejections():
    from ambac.twin.payload import FOLDER

    results = read(FOLDER / "study.json")
    main = results["cases"]
    for s in [*main.values(), *results["half_step"].values(), *results["sensitivity"]]:
        assert s["passed"] and s["balance_Nms"] < 0.005 and s["balance_J"] < 0.01
        assert s["stable"] == (s["name"] != "swing")
        if s["release_error"]:
            assert max(s["release_error"].values()) < 1.0e-7
        if s["name"] != "brake":
            assert s["fuel_kg"] == 0
    for k, v in main.items():
        f = results["half_step"][k]
        for metric in ("work_kJ", "free_drift_deg", "fuel_kg", "shield_speed_m_s"):
            assert v[metric] == pytest.approx(f[metric], rel=1.0e-5, abs=2.0e-6)
    assert main["passive"]["separation_m"] == 0.0
    assert main["keep"]["release_error"] is None
    assert main["swing"]["free_drift_deg"] > 6.0
    assert main["balanced"]["work_kJ"] < 0.60 * main["radial"]["work_kJ"]
    assert main["balanced"]["joint_reserve"] > 0.10
    assert main["brake"]["fuel_kg"] > 4.0
    for v in results["rejected"].values():
        assert v["checks"]["body"] and not v["passed"] and v["invalid_from_s"] > v["mid_s"]
