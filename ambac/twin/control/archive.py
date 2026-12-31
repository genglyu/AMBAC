"""Read-only assessment of AMBAC recovery pairs, with no authority or simulated writes."""

import json
from hashlib import sha256
from math import isclose
from pathlib import Path
from zipfile import BadZipFile

import numpy as np

from ..common import HOLD
from ..fleet import verify_reference
from .evidence import CRITERION, Findings, readings
from .gate import encode, file_digest


def check_record(f, record, name):
    f.check(record, name + ".")
    if name == "feedback" and "source" in record:
        f.require("history", "feedback.source", record["source"] == "simulation")
    c = record["contact"]
    events = c["episodes"]
    work = sum(e["work_J"] for e in events) + c["limit_work_J"]
    normal = sum(e["normal_Ns"] for e in events)
    for key, passed in {
        "native": record["passed"] is True,
        "contact": record["self_contact"] == "allow",
        "coast": record["coast_s"] == HOLD,
        "cutoff": record["time_s"] == record["cutoff_s"],
        "control": record["control_s"] == 0.04,
        "speed": record["request"]["options"]["emergency"] or record["rated_speed_exceeded"] is False,
        "contact_impulse": np.linalg.norm(c["net_impulse_Ns"]) < 1e-6,
        "contact_moment": np.linalg.norm(c["net_moment_Nms"]) < 1e-6,
        "normal": isclose(normal, c["normal_Ns"], rel_tol=1e-6, abs_tol=1e-12),
        "work": isclose(work, c["work_J"], rel_tol=1e-6, abs_tol=1e-6),
    }.items():
        f.require("history", name + "." + key, passed)


def check_trace(f, record, z):
    request = record["request"]
    state = request["state"]
    r = readings(z, request["goal"], record["cutoff_s"], record["step_s"], record["mass_kg"])
    f.metrics["trace.coast_samples"] = r["coast_samples"]
    f.require("history", "trace.unpowered", r["unpowered"])
    for key in (
        "target_error_deg",
        "hold_rate_deg_s",
        "joint_drift_deg",
        "hold_position_m",
        "hold_speed_m_s",
    ):
        f.require(
            "history",
            "match." + key,
            isclose(r[key], record[key], rel_tol=1e-5, abs_tol=1e-9) if key in record else None,
        )
    # The archive stores peak substage loads only in the two native reports.
    f.check(r, "trace.", omit=("jet_frac", "torque_frac"))

    def near(a, b):
        return np.allclose(a, b, rtol=0, atol=1e-8)

    q = z["qpos"][0]
    dq = z["qvel"][0]
    joints = record["joint_names"]
    initial = state["joints"]
    f.require(
        "history",
        "trace.initial",
        near(z["com"][0], state["com_m"])
        and near(z["velocity"][0], state["velocity_m_s"])
        and (near(q[3:7], state["attitude_wxyz"]) or near(-q[3:7], state["attitude_wxyz"]))
        and near(np.rad2deg(dq[3:6]), state["omega_body_deg_s"])
        and near(np.rad2deg(q[7:]), [initial[j]["angle_deg"] for j in joints])
        and near(np.rad2deg(dq[6:]), [initial[j]["rate_deg_s"] for j in joints]),
    )
    contact = record["contact"]
    f.require(
        "history",
        "trace.contact",
        (np.diff(z["contact_Ns"]) >= 0).all()
        and isclose(z["contact_Ns"][-1], contact["normal_Ns"], abs_tol=1e-12)
        and isclose(z["contact_work_J"][-1], contact["work_J"], abs_tol=1e-12),
    )
    for joint in record["passive_joints"]:
        f.require("history", "passive." + joint, not z["tau"][:, joints.index(joint)].any())
    for event in record["failures"]:
        at = round(event["time_s"] / record["step_s"])
        for valve in event["valves"]:
            f.require(
                "history",
                "failed." + valve,
                not z["u"][at:, record["port_names"].index(valve)].any()
                and record["next_state"]["ports"][valve] == 0,
            )
    impulse = z["integrals"]
    work = impulse[:, 6] + impulse[:, 8] + z["contact_work_J"] + z["bearing_work_J"]
    residual = float(abs(z["energy"] - z["energy"][0] - work).max())
    f.require("history", "trace.energy", residual <= 0.5)
    if np.isfinite(residual):
        f.metrics["trace.energy_error_J"] = residual


def check_pair(folder):
    """Apply the 40 ms contact-recovery profile to both resolutions and the raw flight."""
    folder = Path(folder)
    f = Findings()
    records = {}
    hashes = {}
    for name in ("request.json", "feedback.json", "refined.json", "flight.npz", "model.json"):
        path = folder / name
        if not path.is_file():
            f.require("history", name, None)
            continue
        hashes[name] = file_digest(path)
        if name.endswith(".json"):
            try:
                record = json.loads(path.read_text())
                encode(record)
                if not isinstance(record, dict):
                    raise ValueError(name)
                records[name] = record
            except ValueError:
                f.require("history", name, False)
    req = records.get("request.json")
    a = records.get("feedback.json")
    b = records.get("refined.json")
    craft = None
    if req is not None and "model.json" in records:
        from .model import Request

        try:
            craft = Request.parse(req, online=True).craft
            verify_reference(folder, req, sha256(craft.plant.xml.encode()).hexdigest())
        except (KeyError, ValueError, TypeError, OSError, ArithmeticError):
            f.require("history", "installation", False)
            craft = None
    rig = craft.vehicle() if craft is not None else None
    for label, record in (("feedback", a), ("refined", b)):
        if record is None:
            continue
        try:
            if req is not None:
                f.require("history", label + ".request", encode(record["request"]) == encode(req))
            if rig is not None:
                f.require(
                    "history",
                    label + ".installation",
                    record["joint_names"] == [j.name for j in craft.table]
                    and record["port_names"] == rig.names
                    and isclose(record["mass_kg"], rig.mass, abs_tol=1e-8, rel_tol=1e-12),
                )
            check_record(f, record, label)
        except KeyError as exc:
            f.require("history", label + "." + str(exc.args[0]), None)
        except (TypeError, ValueError, IndexError):
            f.require("history", label + ".format", False)
    if a is not None and b is not None:
        for field in (
            "request",
            "failures",
            "cutoff_s",
            "mass_kg",
            "joint_names",
            "port_names",
            "passive_joints",
        ):
            known = field in a and field in b
            f.require(
                "history", "pair." + field, encode(a[field]) == encode(b[field]) if known else None
            )
        if type(a.get("step_s")) in (int, float) and type(b.get("step_s")) in (int, float):
            f.require("history", "pair.step_s", 0 < a["step_s"] == 2 * b["step_s"])
        else:
            f.require("history", "pair.step_s", None)
    if a is not None and "flight.npz" in hashes:
        try:
            with np.load(folder / "flight.npz", allow_pickle=False) as data:
                check_trace(f, a, dict(data))
        except KeyError as exc:
            f.require("history", "trace." + str(exc.args[0]), None)
        except (ValueError, TypeError, IndexError, ArithmeticError, BadZipFile, EOFError):
            f.require("history", "trace.format", False)
    return dict(
        source="replay",
        original_world="simulation",
        physical_outcome="unknown",
        criterion=CRITERION,
        profile="recovery.contact.40ms",
        files_sha256=hashes,
        request=req,
        cutoff_s=a.get("cutoff_s") if a else None,
        steps_s=[x.get("step_s") if x else None for x in (a, b)],
        **f.report(),
    )
