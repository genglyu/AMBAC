"""One frozen sensor history, isolated prediction branches, a checked advice token."""

import hashlib
import uuid
from time import perf_counter

import mujoco as mj
import numpy as np

from ..gate import ControlError, digest, series_digest
from ..records import verify
from ..spline import SETTINGS
from .audit import Trace, evaluate, sampled_clearance
from .body import PERIOD, STEP, Sample
from .identify import Estimate, InsufficientEvidence
from .path import MARGIN, Motion, feedback
from .policy import inertial_projection, repertoire
from .sensors import Instruments, Tracker

MODEL_STEP = 0.01


def forecast(body, state, goal, choice, force, *, observed=None):
    """No handles to the execution body, clock, receiver or random generator."""
    detailed = observed is not None or body.craft.name in SETTINGS
    b = body.replica(step=STEP if detailed else MODEL_STEP)
    b.reset(inertial_projection(b, state))
    # The proposal will need a post-advice measurement. Model the same
    # passive interval that follows expiry of the last probe.
    if observed is None:
        start = b.step(np.zeros(b.n))
        controller = feedback(b, start, goal, choice, force=force)
    else:
        # Only the plant varies between hypotheses. All controllers start
        # with the same estimate, then receive their own marker readings.
        model = observed.replica(step=STEP)
        tracker = Tracker(
            Estimate(model, np.arange(b.n), {}), state, tracking_window=choice.tracking_window
        )
        camera = Instruments(b, model)
        images = []
        Trace(b).advance(steps=b.stride, camera=lambda: images.append(camera.picture()))
        start = tracker.advance(images, np.zeros(b.n))
        controller = feedback(model, start, goal, choice, force=force)
    trace = Trace(b)
    x = start
    for i in range(choice.ticks):
        tau = controller.action(i, x)
        if not np.isfinite(tau).all() or (abs(tau) > b.effort).any():
            raise InsufficientEvidence(f"Torque envelope at tick {i}")
        if (abs(x.v[6 : 6 + b.n]) > b.speed).any():
            raise InsufficientEvidence(f"Joint speed at tick {i}")
        b.d.ctrl[:] = tau
        if observed is None:
            trace.advance(steps=b.stride if detailed else None)
            x = Sample.read(b.d)
        else:
            images.clear()
            trace.advance(steps=b.stride, camera=lambda: images.append(camera.picture()))
            settling = 0 if b.fixture.contact else i + 1 - choice.slew_ticks
            x = tracker.advance(images, tau, settling=settling)
    cutoff = x.t
    z = trace.complete(fine=detailed)
    result = evaluate(
        b, z, goal, cutoff, step=STEP if detailed else PERIOD, kind=b.fixture.kind, force_goal=force
    ).report()
    metrics = result["metrics"]
    if isinstance(choice, Motion) and choice.dense and result["outcome"] == "success":
        # Cubic Hermite interpolation on the prediction branch only.
        q = z["qpos"][:, 7:]
        dq = z["qvel"][:, 6:]
        mid = 0.5 * (q[:-1] + q[1:]) + (STEP / 8) * (dq[:-1] - dq[1:])
        distance = min(metrics["box_gap_capped_m"], sampled_clearance(b.craft, mid))
        metrics["interleaved_gap_capped_m"] = distance
        if distance < MARGIN:
            result["outcome"] = "failure"
            result["failed"] = [*result["failed"], "advice.clearance_reserve"]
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


def rehearse(
    scope,
    snapshot,
    estimate,
    state,
    goal,
    suggested,
    force,
    *,
    pool=None,
    primary=None,
    search=None,
    common=False,
):
    start = perf_counter()
    rollouts = {}
    reused = []

    def review(body, x, target, choice, load):
        # The cache has no public setter and exists only inside this invocation.
        # Never share a permission, command, observation or acceptance decision.
        if body is not estimate.body or x is not state or target is not goal or load != force:
            raise ControlError("A rollout belongs to a different query")
        if search is None or not isinstance(choice, Motion):
            return attempt(body, x, target, choice, load)
        key = choice.name
        if key not in rollouts:
            rollouts[key] = attempt(body, x, target, choice, load)
        else:
            reused.append(key)
        return rollouts[key]

    if search is not None:
        from .neighbour import SinglePassBook

        book, turn = search
        if type(book) is not SinglePassBook or primary is not None or suggested is not None:
            raise ControlError("Invalid query-local search")
        primary, record = book.suggest(estimate, state, goal, force, turn, examine=review)
        snapshot = snapshot | dict(adviser=record)
        now = perf_counter()
        proposal_ms = 1000 * (now - start)
        start = now
    strategies = {c.name: c for c in repertoire(estimate.body.fixture.contact)}
    if primary is not None:
        strategies[primary.name] = primary
    reserve = primary.slower(state) if isinstance(primary, Motion) else None
    if reserve is not None:
        strategies[reserve.name] = reserve
    method = dict(
        version="ambac.rehearse.5",
        forecast_workers=pool.count if pool else 1,
        single_branch="local",
        settling="Free body: fade attitude correction over 15 ticks then damp for 10 ticks",
        shortlist="validated prior plus matched-duration energy allocation",
        engine="MuJoCo",
        engine_version=mj.__version__,
        step_s=STEP if estimate.body.craft.name in SETTINGS else MODEL_STEP,
        evidence_step_s=STEP if estimate.body.craft.name in SETTINGS else PERIOD,
        feedback_s=PERIOD,
        randomness=None,
        score="duration_s+positive_work_J/20000+torque_frac+0.1*joint_travel_rad",
        prediction="One passive interval then full state feedback on the estimated model",
        expiry="revoke",
        max_branches=len(strategies),
        choices=list(strategies),
    )
    if isinstance(primary, Motion):
        method.update(
            version="ambac.rehearse.shape.1",
            shape_step_s=STEP,
            reserve_clock=reserve.name if reserve else None,
            clearance_reserve_m=MARGIN if primary.dense else None,
            shape_ticks=primary.count,
            shape_trim_ticks=primary.slew_ticks - primary.count,
            shape_settle_ticks=primary.ticks - primary.slew_ticks,
            shape="Measured joint feedback, then hull trim and damping",
        )
    if search is not None:
        method.update(local_rollouts=True)
    model = hashlib.sha256(estimate.body.xml.encode()).hexdigest()
    snapshot = snapshot | dict(
        model_xml_sha256=model,
        q=state.q.tolist(),
        v=state.v.tolist(),
        estimate={k: v for k, v in estimate.record.items() if k != "fit_ms"},
    )
    if common:
        from .common import evaluate_grid, rank

        if pool or primary or search:
            raise ValueError("Common review uses the serial feedback catalogue")
        method, predictions = evaluate_grid(estimate, state, goal, force, strategies)
        jobs = []
        for row in predictions:
            job = dict(branch=uuid.uuid4().hex, candidate=row["candidate"], condition=row["condition"])
            jobs.append(job)
            row.update(job)
        decision = rank(method, predictions)
        chosen = decision["selected"]
        query = dict(**scope, forecast="1", snapshot=digest(snapshot), method=digest(method), jobs=jobs)
        replies = [
            dict(branch=row["branch"], grade=grade, trace=digest(row))
            for row, grade in zip(predictions, decision["grades"], strict=True)
        ]
        packet = batch(
            query, now=scope["issued_ns"], current=digest(query), predictions=replies, selected=chosen
        )
        plan = dict(
            snapshot=snapshot,
            method=method,
            packets=[packet],
            predictions=predictions,
            selected=chosen,
            suggested=None,
            self_model=decision,
            forecast_ms=(perf_counter() - start) * 1000,
        )
        if not chosen:
            refusal = InsufficientEvidence("No common forecast across the sampled conditions")
            refusal.trials = predictions
            refusal.review = plan
            raise refusal
        return strategies[chosen], plan
    groups = [list(strategies)]
    if primary is not None:
        method["shortlist"] = "one proposed action, then all untested catalogue actions on rejection"
        priority = [primary.name] + ([reserve.name] if reserve else [])
        groups = [[name] for name in priority] + [[name for name in strategies if name not in priority]]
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
            results = [review(estimate.body, state, goal, choice, force) for choice in choices]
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
        **(
            dict(proposal_ms=proposal_ms, unique_shapes=len(rollouts), reused=reused)
            if search is not None
            else {}
        ),
    )
