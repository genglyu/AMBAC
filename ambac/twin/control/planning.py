"""Compare numerical forecasts without a live simulation grant or an actuator channel."""

from dataclasses import dataclass, replace
from time import perf_counter

import numpy as np

from ..flight import PERIOD
from ..recovery import choose
from .model import NoSolution, Request, Snapshot, measured_momentum
from .tracking import (
    FREQ,
    Candidate,
    capture,
    evaluate,
    inverse,
    join_series,
    passive_candidate,
    powered_candidate,
    separated_candidate,
)


@dataclass
class Forecast:
    """Numerical comparison only. The selected skill still needs a new execution."""

    report: dict
    candidate: Candidate | None = None
    intervals: np.ndarray | None = None


def feedback_metrics(req, run):
    r = run.report
    data = {
        k: r[k]
        for k in (
            "score",
            "time_s",
            "fuel_kg",
            "work_kJ",
            "distance_m",
            "min_margin",
            "target_error_deg",
            "hold_rate_deg_s",
            "joint_drift_deg",
            "step_s",
            "coast_s",
            "fuel_by_group",
            "overspeed_until_s",
            "rated_speed_exceeded",
            "energy_error_J",
        )
    }
    data.update(
        name="feedback-" + req.self_contact,
        velocity_error_m_s=r["hold_speed_m_s"],
        peak_torque=r["torque_frac"],
        peak_jet=r["jet_frac"],
        peak_rate=r["speed_frac"],
        max_H_error_Nms=r["H_error_Nms"],
        max_P_error_Ns=r["P_error_Ns"],
        collision_impulse_Ns=r["contact"]["normal_Ns"] if r["contact"] else 0.0,
    )
    if "saturation" in r:
        data["saturation"] = r["saturation"]
    return data


def solve_contact(req):
    """Feedback prediction with force-transmitting contacts. Recompute the
    full causal control sequence at a second resolution before returning it.
    """
    from ..feedback_flight import predict

    begin = perf_counter()
    if req.strategy != "parallel":
        raise ValueError("Use parallel feedback with physical contacts")
    timeout = max(req.control_ms / 1000.0, req.bounds.get("time_s", 45.0))
    try:
        a = predict(req.export(), timeout=timeout)
        b = predict(req.export(), resolution=2, cut_at=a.report["cutoff_s"], timeout=timeout)
    except NoSolution as exc:
        if not exc.trials:
            exc.trials.append(dict(name="feedback-allow", passed=False, reason=str(exc)))
        raise

    chosen = feedback_metrics(req, a)
    report = dict(
        valid=True,
        request=req.export(),
        state=req.export()["state"],
        goal=req.export()["goal"],
        mode=req.mode,
        strategy=req.strategy,
        supply=req.supply,
        bounds=req.bounds,
        weights=req.weights,
        initial_momentum=a.report["initial_momentum"],
        **({"posture_search": a.report["posture_search"]} if "posture_search" in a.report else {}),
        chosen=chosen,
        refined=feedback_metrics(req, b),
        trials=[dict(passed=True, **chosen)],
        contact=a.report["contact"],
        refined_contact=b.report["contact"],
        **(
            {"gimbal": a.report["gimbal"], "refined_gimbal": b.report["gimbal"]}
            if req.nozzle_axes is not None
            else {}
        ),
        **(
            {
                "plume_exposure": a.report["plume_exposure"],
                "refined_plume_exposure": b.report["plume_exposure"],
            }
            if req.plume == "brief"
            else {}
        ),
        control=dict(
            period_s=a.report["control_s"],
            joint_names=a.report["joint_names"],
            port_names=a.report["port_names"],
            initial_torque_Nm=a.series["tau"][0].tolist(),
            initial_thrust_N=a.series["u"][0].tolist(),
            median_ms=a.report["median_ms"],
            p95_ms=a.report["p95_ms"],
        ),
        next_state=a.report["next_state"],
        wall_ms=(perf_counter() - begin) * 1000,
    )
    return Forecast(report)


def plan(job):
    """Return a numerical forecast only. Never delegate or command the plant."""
    return dict(select(Request.parse(job), perf_counter()).report, source="forecast")


def select(req, begin):
    if req.search == "spline":
        if (
            req.mode != "ambac"
            or req.emergency
            or req.posture != "free"
            or req.rear_deploy
            or req.plume_used is not None
            or req.self_contact != "allow"
            or req.strategy != "parallel"
            or req.passive_policy != "reserve"
            or req.allocation != "bounded"
        ):
            raise ValueError("Use spline only for AMBAC with registered physical pairs")
        return smooth_plan(req, begin)
    if (
        req.emergency
        or req.craft.passive.any()
        or req.posture != "free"
        or req.nozzle_axes is not None
        or req.plume_used is not None
    ):
        return solve_contact(req)
    if req.self_contact == "avoid":
        return smooth_plan(req, begin)
    if req.strategy != "parallel":
        raise ValueError("Physical contact uses parallel feedback")
    # A latched joint can change the body rate without imparting angular
    # momentum. Don't discard a free stroke just because the hull is turning.
    analytic = None
    rejected = []
    x = Snapshot.start(req, req.craft.vehicle(req.supply))
    if req.mode in ("auto", "ambac") and np.linalg.norm(x.H) < 0.002 and np.linalg.norm(x.v) < 1.0e-7:
        try:
            analytic = smooth_plan(replace(req, mode="ambac"), begin)
        except (ValueError, ArithmeticError) as exc:
            rejected.append(dict(name="ambac-smooth", passed=False, reason=str(exc)[:180]))
    if analytic is not None:
        from ..contact import Ledger

        a = analytic.report
        a.update(request=req.export(), mode=req.mode, contact=Ledger(req.craft.vehicle()).summary())
        a["refined_contact"] = a["contact"]
        for record in (a["chosen"], a["refined"]):
            record["collision_impulse_Ns"] = 0.0
        if req.mode == "ambac" or req.search == "fast":
            return analytic
    try:
        feedback = solve_contact(req)
    except (ValueError, ArithmeticError) as exc:
        if analytic is None:
            if rejected:
                failed = dict(name="feedback-allow", passed=False, reason=str(exc))
                raise NoSolution(
                    rejected[0]["reason"] + " / " + str(exc), trials=[*rejected, failed]
                ) from exc
            raise
        analytic.report["trials"].append(
            dict(name="feedback-allow", passed=False, reason=str(exc)[:180])
        )
        analytic.report["wall_ms"] = (perf_counter() - begin) * 1000
        return analytic
    result = feedback
    if analytic is not None:
        if analytic.report["chosen"]["score"] <= feedback.report["chosen"]["score"]:
            result = analytic
        result.report["trials"] = analytic.report["trials"] + feedback.report["trials"]
    else:
        result.report["trials"] = rejected + result.report["trials"]
    result.report["wall_ms"] = (perf_counter() - begin) * 1000
    return result


def smooth_plan(req, begin):
    """Candidate search for a path with no impulse events."""
    craft = req.craft
    unfiltered = craft.vehicle(req.supply)
    start = Snapshot.start(req, unfiltered)
    check = capture(craft, unfiltered, start)
    x = check.x
    rig = craft.vehicle(req.supply, q=x.q)
    inv = inverse(craft, rig, x.q)
    actual = measured_momentum(rig, start)
    reduced = measured_momentum(rig, x)
    # This is a numerical admission gate, not the final accuracy test.
    moving = np.linalg.norm(x.w) > 2e-7 or np.linalg.norm(x.v) > 1.0e-7
    tested = []
    valid = []
    best = None
    planning_s = perf_counter() - begin
    failures = (ArithmeticError, ValueError)

    def reject(name, exc):
        msg = str(exc)
        if "Contact" in msg:
            msg = "Self-contact"
        tested.append(dict(name=name, passed=False, reason=msg[:145]))

    def attempt(name, make):
        nonlocal planning_s, best
        start_time = perf_counter()
        try:
            p = make()
        except failures as ex:
            reject(name, ex)
            return False
        finally:
            planning_s += perf_counter() - start_time
        try:
            if check.T + p.T + p.settle > req.bounds.get("time_s", np.inf) + 1e-7:
                raise NoSolution("Exceeded time_s constraint")
            m, z = evaluate(req, check, p)
        except failures as ex:
            if str(ex) == "Free coast exceeded tolerance" and not p.passive:
                p = replace(p, settle=p.settle + 0.8)
                try:
                    m, z = evaluate(req, check, p)
                except failures as exc:
                    reject(name, exc)
                    return False
            else:
                reject(name, ex)
                return False
        tested.append(dict(passed=True, **m))
        valid.append((m, p))
        if best is None or m["score"] < best[0]["score"]:
            best = m, p, z
        return True

    if req.mode in ("auto", "ambac"):
        if moving:
            reject("ambac", "Remaining angular momentum or linear momentum requires external impulse")
        elif req.search == "spline":
            from .spline import candidate

            attempt("ambac-spline", lambda: candidate(req, check, inv))
        else:
            single = not req.closed and attempt(
                "ambac-single", lambda: passive_candidate(req, check, rig, inv)
            )
            if not single and (req.closed or req.mode == "ambac" or req.search == "extended"):
                separated = (
                    craft.plant.model.npair
                    and req.allocation == "bounded"
                    and attempt("ambac-separated", lambda: separated_candidate(req, check, rig, inv))
                )
                if not separated:
                    attempt("ambac-loop", lambda: passive_candidate(req, check, rig, inv, loop=True))

    if req.mode != "ambac" and not (valid and req.search == "fast"):
        strategies = (
            [True, False] if req.strategy == "compare" and moving else [req.strategy != "serial"]
        )
        for parallel in strategies:
            ref = None
            if moving:
                started = perf_counter()
                try:
                    ref = choose(
                        rig, x.q, parallel, omega=x.w, velocity=x.v, initial=x.R, target=req.target
                    )
                except failures as ex:
                    reject("recovery-" + ("parallel" if parallel else "serial"), ex)
                    continue
                finally:
                    planning_s += perf_counter() - started
            gains = [] if req.mode == "assist" else [0.0]
            if req.mode in ("auto", "assist") and not req.closed and inv is not None:
                gains.extend(req.gains)
            for gain in gains:

                def build(dilation, parallel=parallel, gain=gain, ref=ref):
                    return powered_candidate(
                        req,
                        check,
                        rig,
                        inv,
                        parallel=parallel,
                        gain=gain,
                        dilation=dilation,
                        reference=ref,
                    )

                for dilation in (1.0, 1.12, 1.35, 1.7):
                    name = f"{'parallel' if parallel else 'serial'}-{gain:g}-{dilation:g}"
                    if attempt(name, lambda d=dilation, make=build: make(d)):
                        break
                    if tested[-1]["reason"].startswith(
                        ("Exceeded", "Self-contact", "Collision", "No admissible")
                    ):
                        break
                    if gain and req.search != "extended":
                        break
                if valid and req.search == "fast":
                    break
    if not valid:
        if not tested:
            raise NoSolution("No candidate fits requested mode and mechanism")
        raise NoSolution(
            "No verified plan. " + " / ".join(dict.fromkeys(r["reason"] for r in tested)), trials=tested
        )
    fine_check = capture(craft, unfiltered, start, intervals=check.intervals, res=FREQ * 2)
    for _candidate, p in sorted(valid, key=lambda item: item[0]["score"]):
        try:
            refined, _ = evaluate(req, fine_check, p, fine=True)
            if best[1] is p:
                chosen, _, z = best
            else:
                chosen, z = evaluate(req, check, p)
        except failures as ex:
            reject("refine-" + p.name, ex)
            continue
        break
    else:
        raise NoSolution("Final integration at half step failed", trials=tested)
    series = join_series(req, check, z)
    T = chosen["time_s"] + chosen["coast_s"]
    input_info = craft.info(craft.vehicle(req.supply, q=start.q), start.q)
    post_info = craft.info(p.rig, x.q)
    final = Snapshot.last(z)
    report = dict(
        valid=True,
        request=req.export(),
        state=start.export(req, 0),
        goal=dict(
            attitude_wxyz=req.target.as_quat(scalar_first=True).tolist(),
            velocity_m_s=req.cruise.tolist(),
        ),
        before=input_info,
        after_capture=post_info,
        initial_momentum=actual,
        captured_momentum=reduced,
        after_capture_state=x.export(req, check.T),
        capture_intervals_s=[] if check.intervals is None else check.intervals.tolist(),
        capture_work_kJ=check.stats["work_kJ"],
        capture_step_s=0 if check.z is None else check.stats["step_s"],
        strategy=req.strategy,
        mode=req.mode,
        search=req.search,
        weights=req.weights,
        bounds=req.bounds,
        supply=req.supply,
        chosen=chosen,
        refined=refined,
        trials=tested,
        control=dict(
            period_s=PERIOD,
            joint_names=post_info["joint_names"],
            port_names=p.rig.names,
            enabled=p.rig.usable.tolist(),
            initial_torque_Nm=series["tau"][0].tolist(),
            initial_thrust_N=series["u"][0].tolist(),
            limits_N=p.rig.caps.tolist(),
        ),
        next_state=final.export(req, T),
        plan_ms=planning_s * 1e3,
        wall_ms=(perf_counter() - begin) * 1e3,
    )
    return Forecast(report, p, check.intervals)
