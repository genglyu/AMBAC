"""Offline Lock 1, Forecast 1 and Learning 1 evidence for simulation experiments."""

import hashlib
import json
import subprocess
from pathlib import Path

from .gate import PROTOCOL, RESOURCE, ControlError, digest, encode, file_digest, runtime


def checker(kind):
    if kind not in ("lock", "forecast", "learn"):
        raise ValueError("Unknown verification record")
    path = runtime().with_name("weftlark-" + kind)
    if not path.is_file():
        raise ControlError(f"Build the Weftlark workspace including weftlark-{kind}")
    return path


def verify(kind, data):
    command = checker(kind)
    try:
        proc = subprocess.run(
            [str(command)], input=encode(data) + b"\n", capture_output=True, timeout=10, check=True
        )
        result = json.loads(proc.stdout)
    except (subprocess.SubprocessError, ValueError) as exc:
        raise ControlError(f"Invalid Weftlark {kind} response") from exc
    if not isinstance(result, dict) or result.get("error", "missing") is not None:
        raise ControlError(f"Weftlark {kind} refused {result}")
    return result


def sources(*paths):
    return {path: file_digest(Path(__file__).parent / path) for path in paths}


def fingerprint(data):
    return hashlib.sha256(data).hexdigest() if isinstance(data, bytes) else digest(data)


def preflight(session, behavior, environment):
    """Build an offline simulation inventory. No trusted deployment authority is implied."""
    configuration = dict(v=PROTOCOL, op="configure", resource=RESOURCE, **session.configuration())
    contract = {
        k: v
        for k, v in configuration.items()
        if k not in ("v", "op", "resource", "clock", "context", "epoch", "floor", "axes")
    }
    contract["axes"] = [
        {k: v for k, v in axis.items() if k != "initial"} for axis in configuration["axes"]
    ]
    parts = {key: (None if value is None else fingerprint(value)) for key, value in behavior.items()}
    artifacts = {key: fingerprint(value) for key, value in environment.items()}
    release = dict(lock="1", base=PROTOCOL, scope="1", parent=None, contract=contract, artifacts=parts)
    seed = None
    if parts["memory"] is not None:
        seed = release | dict(artifacts=parts | dict(memory=None))
        release["parent"] = digest(seed)
    binding = dict(
        lock="1",
        release_id=digest(release),
        world="simulation",
        run=session.gate.scope["run"],
        configure=configuration,
        artifacts=artifacts,
    )
    record = dict(release=release, binding=binding, pin=digest(binding), installed=parts | artifacts)
    accepted = verify("lock", record)
    if accepted != dict(error=None, release_id=digest(release), binding_id=digest(binding)):
        raise ControlError("Wrong offline installation identity")
    session.journal.manifest.update(
        simulation_preflight=record,
        checker_sha256={kind: file_digest(checker(kind)) for kind in ("lock", "forecast")},
    )
    return record


def check_preflight(manifest):
    record = manifest["simulation_preflight"]
    result = verify("lock", record)
    if (
        result.get("binding_id") != record["pin"]
        or record["binding"]["run"] != manifest["run"]
        or record["binding"]["world"] != manifest["world"]
        or record["binding"]["artifacts"]["plant"] != manifest["model_sha256"]
    ):
        raise ValueError("Mismatched simulation binding")
    return record["binding"]["configure"]


def check_review(folder, manifest):
    """Resolve all saved prediction rows and recheck each independent query."""
    plan = json.loads((folder / "forecast.json").read_text())
    snapshot = plan["snapshot"]
    if (
        digest(json.loads((folder / "observations.json").read_text())) != snapshot["observations"]
        or file_digest(folder / "estimate.xml") != snapshot["model_xml_sha256"]
    ):
        raise ValueError("Mismatched prediction snapshot")
    rows = iter(plan["predictions"])
    grades = {"success": "pass", "failure": "fail", "unknown": "unknown"}
    for i, packet in enumerate(plan["packets"]):
        answer = verify("forecast", packet)
        query = packet["query"]
        if (
            query["run"] != manifest["run"]
            or query["task"] != manifest["task"]
            or query["goal"] != manifest["goal"]
            or query["pin"] != manifest["simulation_preflight"]["pin"]
            or query["method"] != digest(plan["method"])
            or query["snapshot"] != digest(snapshot)
            or answer["stage"] != "review"
        ):
            raise ValueError("Mismatched prediction scope")
        predictions = []
        for job in query["jobs"]:
            row = next(rows, None)
            if row is None or any(row[k] != v for k, v in job.items()):
                raise ValueError("Missing model branch")
            predictions.append(
                dict(branch=row["branch"], grade=grades[row["outcome"]], trace=digest(row))
            )
        if packet["reply"]["predictions"] != predictions:
            raise ValueError("Mismatched model branch")
        expected = plan["selected"] if i == len(plan["packets"]) - 1 else None
        if answer["hint"] != expected:
            raise ValueError("Unexpected model advice")
    if next(rows, None) is not None or not plan["packets"]:
        raise ValueError("Incomplete model forecast")
    return plan["selected"], digest(plan["packets"][-1])
