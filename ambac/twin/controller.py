"""State-aware AMBAC and jet control for the calibrated free-floating plants.

Public requests use degrees, metres, seconds, kg and scalar-first quaternions.
The solver operates in a Galilean frame following the requested final velocity.
No state component is reset between capture and the main manoeuvre.
"""

import argparse
import json
from dataclasses import dataclass, replace
from pathlib import Path
from time import perf_counter

import numpy as np

from .build import write
from .control.adaptive.adviser import Adviser
from .control.adaptive.execution import adapt
from .control.adaptive.parallel import ForecastPool
from .control.gate import ControlError, Journal, record_rejection
from .control.model import (
    NoSolution,
    Request,
    Snapshot,
    measured_momentum,
    performance,
    record_state,
    vector,
)
from .control.planning import Forecast, feedback_metrics, plan, select, smooth_plan, solve_contact
from .control.platform import Execution
from .control.tracking import (
    Candidate,
    Checkpoint,
    Shape,
    capture,
    evaluate,
    inverse,
    join_series,
    passive_candidate,
    powered_candidate,
    separated_candidate,
)
from .fleet import save_reference

# Preserve the study entry points while keeping the model and planning layers
# independent of the execution facade.
__all__ = [
    "Request",
    "Solution",
    "plan",
    "solve",
    "adapt",
    "ForecastPool",
    "Adviser",
    "NoSolution",
    "Snapshot",
    "measured_momentum",
    "record_state",
    "vector",
    "performance",
    "Forecast",
    "smooth_plan",
    "solve_contact",
    "Candidate",
    "Checkpoint",
    "Shape",
    "capture",
    "evaluate",
    "inverse",
    "join_series",
    "passive_candidate",
    "powered_candidate",
    "separated_candidate",
]


@dataclass
class Solution:
    report: dict
    trajectory: dict
    xml: str
    execution: Journal | None = None

    def save(self, folder):
        folder = Path(folder)
        folder.mkdir(exist_ok=True, parents=True)
        save_reference(folder, self.report["request"], self.xml)
        write(folder / "solution.json", self.report)
        write(folder / "request.json", self.report["request"])
        write(folder / "next_state.json", self.report["next_state"])
        np.savez_compressed(folder / "flight.npz", **self.trajectory)
        if self.execution:
            self.execution.save(
                folder,
                artifacts=(
                    "request.json",
                    "solution.json",
                    "flight.npz",
                    "model.json",
                    "next_state.json",
                ),
            )


def _execute_tracking(req, route, supervision):
    """Run only the selected local reference. Both phases share a single grant."""
    report, candidate = route.report, route.candidate
    craft = req.craft
    rig = craft.vehicle(req.supply, blocked=candidate.rig.blocked)
    program = replace(candidate, rig=rig)
    duration = report["chosen"]["time_s"]
    execution = Execution(
        req,
        rig,
        candidate.name,
        duration,
        supervision=supervision,
        step_s=report["chosen"]["step_s"],
        capture_step_s=report["capture_step_s"],
        capture_intervals_s=report["capture_intervals_s"],
        selected=report["chosen"],
    )
    with execution.run():
        # Capture is unpowered at the valves and shares the selected port map.
        # Changing the axis list mid-grant would invalidate the very first slice.
        start = Snapshot.start(req, rig)
        check = capture(craft, rig, start, intervals=route.intervals, execution=execution)
        measured, z = evaluate(req, check, program, execution=execution)
        series = join_series(req, check, z)
        if "contact" in report:
            measured["collision_impulse_Ns"] = 0.0
        report["chosen"] = measured
        report["after_capture_state"] = check.x.export(req, check.T)
        report["capture_work_kJ"] = check.stats["work_kJ"]
        report["next_state"] = Snapshot.last(z).export(req, duration + measured["coast_s"])
        report["weftlark"] = execution.verify(series, measured, capture_step_s=report["capture_step_s"])
        return Solution(report, series, craft.plant.xml, execution.journal)


def _execute_feedback(req, route, supervision):
    from .feedback_flight import rollout

    timeout = max(req.control_ms / 1000.0, req.bounds.get("time_s", 45.0))
    live = rollout(req.export(), timeout=timeout, supervision=supervision)
    report = route.report
    report.update(
        request=live.report["request"],
        state=live.report["request"]["state"],
        goal=live.report["request"]["goal"],
        chosen=feedback_metrics(req, live),
        next_state=live.report["next_state"],
        weftlark=live.report["weftlark"],
    )
    for key in ("contact", "gimbal", "plume_exposure", "posture_search"):
        if key in live.report:
            report[key] = live.report[key]
    report["control"].update(median_ms=live.report["median_ms"], p95_ms=live.report["p95_ms"])
    return Solution(report, live.series, live.xml, live.execution)


def solve(job, *, supervision=None):
    """Compare in the model, then delegate one skill on a fresh simulation.

    No grant exists during search or step refinement. After delegation a
    rejection stops this execution and cannot fall through to another route.
    """
    begin = perf_counter()
    req = Request.parse(job)
    route = select(req, begin)
    forecast = route.report["chosen"]
    execute = _execute_feedback if route.candidate is None else _execute_tracking
    try:
        result = execute(req, route, supervision)
    except (ValueError, ArithmeticError, ControlError) as exc:
        exc.trials = route.report["trials"]
        raise
    report = result.report
    report["source"] = "simulation"
    report["forecast"] = forecast
    report["control"].update(
        initial_torque_Nm=result.trajectory["tau"][0].tolist(),
        initial_thrust_N=result.trajectory["u"][0].tolist(),
    )
    report["wall_ms"] = (perf_counter() - begin) * 1000
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("request", type=Path, help="JSON containing state, goal and optional controls")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument(
        "--plan-only", action="store_true", help="Save a numerical forecast without delegation"
    )
    args = parser.parse_args()
    job = None
    try:
        job = json.loads(args.request.read_text())
        if args.plan_only:
            forecast = plan(job)
            args.output.mkdir(parents=True, exist_ok=True)
            write(args.output / "forecast.json", forecast)
            print(json.dumps(dict(forecast=forecast["chosen"]), indent=2, ensure_ascii=False))
            return
        result = solve(job)
    except (ValueError, ArithmeticError, ControlError) as ex:
        path = record_rejection(args.output, ex, job)
        parser.error(f"{ex} (see {path})")
    result.save(args.output)
    print(
        json.dumps(
            dict(result.report["chosen"], weftlark=result.report["weftlark"]),
            indent=2,
            ensure_ascii=False,
        )
    )


if __name__ == "__main__":
    main()
