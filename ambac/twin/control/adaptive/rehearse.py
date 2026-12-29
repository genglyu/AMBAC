"""One frozen sensor history, isolated prediction branches, a checked advice token."""

import hashlib
import uuid
from time import perf_counter

import mujoco as mj
import numpy as np

from ..gate import ControlError, digest, series_digest
from ..records import verify
from .audit import Trace, evaluate
from .body import PERIOD, Sample
from .identify import InsufficientEvidence
from .policy import Feedback, inertial_projection, repertoire

MODEL_STEP = 0.01


def forecast(body, state, goal, choice, force):
    """No handles to the execution body, clock, receiver or random generator."""
    b = body.replica(step=MODEL_STEP)
    b.reset(inertial_projection(b, state))
    # The proposal will need a post-advice measurement. Model the same
    # passive interval that follows expiry of the last probe.
    start = b.step(np.zeros(b.n))
    controller = Feedback(b, start, goal, choice, force=force)
    trace = Trace(b)
    x = start
    for i in range(choice.ticks):
        tau = controller.action(i, x)
        if not np.isfinite(tau).all() or (abs(tau) > b.effort).any():
            raise InsufficientEvidence(f"Torque envelope at tick {i}")
        if (abs(x.v[6 : 6 + b.n]) > b.speed).any():
            raise InsufficientEvidence(f"Joint speed at tick {i}")
        b.d.ctrl[:] = tau
        trace.advance()
        x = Sample.read(b.d)
    cutoff = x.t
    z = trace.complete(fine=False)
    result = evaluate(b, z, goal, cutoff, step=PERIOD, kind=b.fixture.kind, force_goal=force).report()
    metrics = result["metrics"]
    # Seconds plus the equivalent cost of positive joint work, peak
    # torque and joint travel. A failed hard constraint is never scored.
    cost = (
        choice.ticks * PERIOD
        + metrics["positive_work_J"] / 20_000
        + metrics["torque_frac"]
        + 0.1 * metrics["joint_travel_rad"]
    )
    return dict(
        outcome=result["outcome"],
        failed=result["failed"],
        cost=float(cost),
        metrics=metrics,
        series_sha256=series_digest(z),
        handoff=dict(q=start.q.tolist(), v=start.v.tolist(), time_s=start.t),
    )


def attempt(body, state, goal, choice, force):
    try:
        return forecast(body, state, goal, choice, force)
    except (InsufficientEvidence, ArithmeticError, np.linalg.LinAlgError) as exc:
        return dict(outcome="failure", reason=str(exc))


def batch(query, *, now, current, predictions, selected):
    packet = dict(
        query=query,
        now_ns=str(now),
        current=current,
        reply=dict(forecast="1", query=digest(query), choice=selected, predictions=predictions),
    )
    result = verify("forecast", packet)
    if result != dict(error=None, stage="review", hint=selected):
        raise ControlError("Incorrect forecast decision")
    return packet


def rehearse(scope, snapshot, estimate, state, goal, suggested, force, *, pool=None, primary=None):
    start = perf_counter()
    strategies = {c.name: c for c in repertoire(estimate.body.fixture.contact)}
    if primary is not None:
        strategies[primary.name] = primary
    method = dict(
        version="ambac.rehearse.5",
        forecast_workers=pool.count if pool else 1,
        single_branch="local",
        settling="Free body: fade attitude correction over 15 ticks then damp for 10 ticks",
        shortlist="validated prior plus matched-duration energy allocation",
        engine="MuJoCo",
        engine_version=mj.__version__,
        step_s=MODEL_STEP,
        feedback_s=PERIOD,
        randomness=None,
        score="duration_s+positive_work_J/20000+torque_frac+0.1*joint_travel_rad",
        prediction="One passive interval then full state feedback on the estimated model",
        expiry="revoke",
        max_branches=len(strategies),
        choices=list(strategies),
    )
    model = hashlib.sha256(estimate.body.xml.encode()).hexdigest()
    snapshot = snapshot | dict(
        model_xml_sha256=model,
        q=state.q.tolist(),
        v=state.v.tolist(),
        estimate={k: v for k, v in estimate.record.items() if k != "fit_ms"},
    )
    groups = [list(strategies)]
    if primary is not None:
        method["shortlist"] = "one proposed action, then all untested catalogue actions on rejection"
        groups = [[primary.name], [name for name in strategies if name != primary.name]]
        suggested = primary.name
    elif suggested in strategies:
        # A small change of target can reverse the work/trajectory trade-off.
        # Keep the kinetic-energy allocation as an independent comparator.
        rank = strategies[suggested]
        first = [
            name
            for name, c in strategies.items()
            if name == suggested or (c.allocation == "energy" and c.slew_ticks == rank.slew_ticks)
        ]
        groups = [first, [name for name in strategies if name not in first]]
    packets = []
    predictions = []
    chosen = None
    for group in groups:
        jobs = [dict(branch=uuid.uuid4().hex, candidate=name, condition="identified") for name in group]
        query = dict(**scope, forecast="1", snapshot=digest(snapshot), method=digest(method), jobs=jobs)
        current = digest(query)
        choices = [strategies[name] for name in group]
        if pool and len(choices) > 1:
            results = pool.predict(estimate.body, state, goal, choices, force)
        else:
            results = [attempt(estimate.body, state, goal, choice, force) for choice in choices]
        rows = [job | result for job, result in zip(jobs, results, strict=True)]
        passing = [row for row in rows if row["outcome"] == "success"]
        selected = min(passing, key=lambda row: row["cost"]) if passing else None
        chosen = selected["candidate"] if selected else None
        grades = {"success": "pass", "failure": "fail", "unknown": "unknown"}
        replies = [
            dict(branch=row["branch"], grade=grades[row["outcome"]], trace=digest(row)) for row in rows
        ]
        packets.append(
            batch(query, now=scope["issued_ns"], current=current, predictions=replies, selected=chosen)
        )
        predictions.extend(rows)
        if chosen:
            break
    if not chosen:
        refusal = InsufficientEvidence("No admissible model prediction")
        refusal.trials = predictions
        raise refusal
    return strategies[chosen], dict(
        snapshot=snapshot,
        method=method,
        packets=packets,
        predictions=predictions,
        selected=chosen,
        suggested=suggested,
        forecast_ms=(perf_counter() - start) * 1000,
    )
