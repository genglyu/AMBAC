"""Execute one accepted continuous route on an independent simulated vehicle."""

import hashlib

import numpy as np

from ..build import write
from ..fleet import save_reference
from ..flight import HOLD, flight
from .evidence import LIMITS, Findings, coast_readings, readings
from .gate import ControlError, series_digest
from .platform import NS, FlightSession

CRITERION = "ambac.route.v1"


def arguments(args):
    return {k: v for k, v in vars(args).items() if k not in {"output", "html", "plan_only"}}


def contract(args, source, trajectory, forecast, targets, path):
    """Use commanded targets and times from the path, never achieved final poses."""
    step = forecast["step_s"]
    idle = [*getattr(path, "idle", ()), (forecast["total_s"], forecast["total_s"] + HOLD)]
    holds = []
    if targets and len(targets) != len(idle):
        raise ValueError("Goal count differs from the number of verification windows")
    for i, (start, end) in enumerate(idle):
        k = round(start / step)
        attitude = targets[i].as_quat(scalar_first=True) if targets else trajectory["r_cmd"][k]
        holds.append(
            dict(
                start_s=float(start),
                end_s=float(end),
                com_m=trajectory["p_cmd"][k].tolist(),
                velocity_m_s=[0.0, 0.0, 0.0],
                attitude_wxyz=attitude.tolist(),
            )
        )
    program = {k: v for k, v in trajectory.items() if k.endswith("_cmd") or k in ("t", "gimbal")}
    return dict(
        state=dict(
            vehicle=source.key,
            variant=source.variant,
            disabled=list(source.blocked),
            attitude_wxyz=trajectory["r_cmd"][0].tolist(),
            joint_rad=trajectory["q_cmd"][0].tolist(),
            omega_body_deg_s=[0.0] * 3,
            velocity_m_s=[0.0] * 3,
            com_m=[0.0] * 3,
        ),
        goal=dict(
            attitude_wxyz=holds[-1]["attitude_wxyz"],
            velocity_m_s=holds[-1]["velocity_m_s"],
            holds=holds,
            jet_cut_s=forecast["jet_cut_s"],
        ),
        options=dict(
            mode="ambac" if args.pure else "transfer",
            control_ms=round(forecast["period_s"] * 1000),
            self_contact="avoid",
            emergency=False,
            step_s=step,
            planner=forecast["planner"],
            arguments=arguments(args),
            reference_sha256=series_digest(program),
        ),
    )


def assess_route(z, report, request, rig):
    """Recheck every unpowered window and the original route conservation bounds."""
    result = Findings()
    goal = request["goal"]
    holds = goal["holds"]
    cut = holds[-1]["start_s"]
    dt = request["options"]["step_s"]
    final = readings(z, holds[-1], cut, dt, rig.mass)
    for i, hold in enumerate(holds):
        a = round(hold["start_s"] / dt)
        b = round(hold["end_s"] / dt)
        if (
            not 0 <= a < b < len(z["t"])
            or abs(z["t"][a] - hold["start_s"]) > 1e-9
            or abs(z["t"][b] - hold["end_s"]) > 1e-9
            or abs(z["t"][b] - z["t"][a] - HOLD) > 1e-9
        ):
            raise ValueError("Incomplete route coast")
        direct = final if i + 1 == len(holds) else coast_readings(z, hold, a, b)
        prefix = f"hold_{i + 1}."
        result.check(direct, prefix, omit=LIMITS["history"])
        result.require("history", prefix + "unpowered", direct["unpowered"])
        result.metrics[prefix + "samples"] = direct["coast_samples"]
    energy = z["energy"][:, 0] - z["energy"][0, 0] - z["integrals"][:, 6] - z["integrals"][:, 8]
    for name, value, upper in (
        ("P_error_Ns", final["P_error_Ns"], 0.06),
        ("H_error_Nms", final["H_error_Nms"], 0.06),
        ("energy_error_J", float(abs(energy).max()), 2.0),
    ):
        result.metrics[name] = max(value, report[name])
        result.require("history", name, result.metrics[name] < upper)
    load = np.divide(z["u"], rig.caps, out=np.zeros_like(z["u"]), where=rig.caps > 0)
    bank = z["u"][:, rig.aux].sum(axis=1).max() / max(1, rig.bank)
    for name, value in (
        ("jet_frac", max(load.max(), bank)),
        ("torque_frac", (abs(z["tau"]) / rig.effort).max()),
        ("speed_frac", (abs(z["qvel"][:, 6:]) / rig.speed).max()),
    ):
        result.metrics[name] = float(max(value, report[name]))
        result.require("history", name, result.metrics[name] <= 1.000001)
    result.require("history", "geometry", report["geometry"]["passed"])
    result.require("history", "native", report["passed"])
    result.require("history", "disabled", not z["u"][:, ~rig.usable].any())
    result.require("history", "jet_cut", not z["u"][round(goal["jet_cut_s"] / dt) :].any())
    result.metrics["unpowered"] = final["unpowered"]
    return result


class SelectedRoute:
    """Called once, after all retiming, nozzle and plume retries have ended."""

    def __init__(self, args, targets, supervision):
        self.args = args
        self.targets = targets
        self.supervision = supervision
        self.journal = None

    def __call__(self, source, path, duration, settings, metadata, trial, forecast):
        from ..study import annotate

        if self.journal is not None:
            raise ControlError("A route cannot be delegated twice")
        request = contract(self.args, source, trial, forecast, self.targets, path)
        from ..condition import assemble
        from ..installed import VERSION

        vehicle = assemble(source.key)
        if (
            source.data.get("installation") != VERSION
            or source.data.get("urdf_sha256") != vehicle.spec["urdf_sha256"]
            or source.data.get("survey_sha256") != vehicle.spec["survey_sha256"]
        ):
            raise ControlError("Route source differs from the installed vehicle")
        self.xml = vehicle.plant.xml.encode()
        rig = vehicle.vehicle(source.variant, blocked=source.blocked)
        rig.steering = source.steering
        runtime = FlightSession(
            rig,
            request,
            "ambac-route" if self.args.pure else "transfer",
            forecast["total_s"],
            task="route",
            criterion=CRITERION,
            verifier="ideal.route.v1",
            model_sha256=hashlib.sha256(self.xml).hexdigest(),
            supervision=self.supervision,
            experiment=dict(planner=forecast["planner"], forecast_passed=forecast["passed"]),
        )
        self.journal = runtime.journal
        with runtime.run():
            z, report = flight(rig, path, duration, **settings, execution=runtime)
            report.update(metadata)
            if "terminal_work_kJ" in report:
                k = round(report["jet_cut_s"] / report["step_s"])
                report["terminal_work_kJ"] = float(
                    (z["integrals"][-1, 7] - z["integrals"][k, 7]) * 0.001
                )
            annotate(rig, z, report, path.gates * duration)
            if runtime.gate.state["cause"] != "finished" or runtime.gate.now != round(
                report["total_s"] * NS
            ):
                raise ControlError("Missing route cutoff barrier")
            findings = assess_route(z, report, request, rig)
            runtime.gate.now = round(z["t"][-1] * NS)
            runtime.submit(findings, ready=findings.metrics["unpowered"])
            measured = {k: v for k, v in z.items() if k != "axes"}
            report["weftlark"] = runtime.summarize(series_sha256=series_digest(measured))
            report["passed"] = report["weftlark"]["outcome"] == "success"
            return z, report

    def save(self, folder):
        save_reference(folder, self.journal.manifest["request"], self.xml)
        write(folder / "request.json", self.journal.manifest["request"])
        self.journal.save(folder, artifacts=("custom.json", "custom.npz", "request.json", "model.json"))
