"""Simulation-only Weftlark 0.2 / Scope 1 transport and audit log.

The receiver is the unmodified native weftlark-replay process. The only
source of time is the local integration clock, frozen during the exchange.
"""

import gzip
import hashlib
import json
import os
import socket
import subprocess
import sys
import tempfile
import uuid
import weakref
from contextlib import contextmanager
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from .. import ROOT
from ..fleet import verify_reference

FRAMEWORK = ROOT.parent / "weftlark"
PROTOCOL = "0.2"
CLOCK = "mujoco.ns"
RESOURCE = "ambac.body"
CHANNELS = {
    "configure": ("local", None),
    "tick": ("local", "platform"),
    "veto": ("local", "platform"),
    "context": ("local", "platform"),
    "reconnect": ("local", "platform"),
    "delegate": ("local", "issuer"),
    "revoke": ("local", "issuer"),
    "ask": ("local", "provider"),
    "advise": ("forecast", "advisor"),
    "resume": ("local", "provider"),
    "observe": ("measurement", "observer"),
    "propose": ("local", "provider"),
    "commit": ("local", "writer"),
    "ack": ("receipt", "device"),
    "finish": ("local", "provider"),
    "effect": ("measurement", "observer"),
    "violation": ("assessment", "verifier"),
    "verify": ("assessment", "verifier"),
    "exit": ("local", "platform"),
}


def encode(obj):
    return json.dumps(obj, allow_nan=False, sort_keys=True, separators=(",", ":")).encode()


def digest(obj):
    return hashlib.sha256(encode(obj)).hexdigest()


def file_digest(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def series_digest(series):
    """Bind the actual measured arrays, independent of ZIP compression or file dates."""
    checksum = hashlib.sha256()
    for key in sorted(series):
        a = np.ascontiguousarray(series[key])
        checksum.update(encode([key, a.dtype.str, a.shape]))
        checksum.update(a.tobytes())
    return checksum.hexdigest()


def check_series(folder, artifacts, summary):
    for name in ("flight.npz", "course.npz", "custom.npz", "trace.npz"):
        if name in artifacts:
            with np.load(folder / name, allow_pickle=False) as series:
                if series_digest(series) != summary["series_sha256"]:
                    raise ValueError(f"{name} differs from assessed measurements")


class ControlError(RuntimeError):
    """A refused or uncertain write must never trigger an ungated retry."""


def runtime(path=None):
    default = FRAMEWORK / "target/release/weftlark-replay"
    program = Path(path or os.environ.get("WEFTLARK_REPLAY", default)).expanduser().resolve()
    if not program.is_file():
        raise ControlError(
            f"Missing Weftlark receiver {program}. Build the sibling framework with "
            "'cargo build --manifest-path crates/Cargo.toml --target-dir target "
            "--locked --release -p weftlark-replay -p weftlark-wire --bins' or set WEFTLARK_REPLAY."
        )
    return program


@contextmanager
def receiver(program, run):
    """One synchronous receiver per fresh simulated body. No retry on lost replies."""
    command = [str(program), "--scope", run]
    if program.suffix == ".py":
        command[:0] = [sys.executable, "-B"]
    with _channel(command) as channel, channel.makefile("rb") as stream:
        limit = 4096

        def exchange(packet):
            nonlocal limit
            if packet["event"]["op"] == "configure":
                # Allow a full i32 vector plus whitespace and the scoped reply.
                limit = max(limit, 4096 + 16 * len(packet["event"].get("axes", ())))
            channel.sendall(encode(packet) + b"\n")
            line = stream.readline(limit)
            if not line.endswith(b"\n"):
                raise ControlError("Missing or incomplete Weftlark reply")
            return json.loads(line)

        yield exchange


@contextmanager
def _channel(command):
    parent, child = socket.socketpair()
    with parent, child:
        parent.settimeout(10)
        try:
            process = subprocess.Popen(command, stdin=child, stdout=child)
        except OSError as exc:
            raise ControlError("Cannot start Weftlark receiver") from exc
        with process as proc:
            child.close()
            try:
                yield parent
            finally:
                parent.close()
                try:
                    proc.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
                    raise ControlError("Receiver shutdown timeout") from None
            if proc.returncode:
                raise ControlError(f"Weftlark receiver exited {proc.returncode}")


class EventStream:
    """Keep long high-rate simulations out of the Python object heap."""

    def __init__(self):
        self.file = tempfile.TemporaryFile()
        self.close = weakref.finalize(self, self.file.close)
        self.count = 0

    def append(self, row):
        self.file.write(encode(row) + b"\n")
        self.count += 1

    def __len__(self):
        return self.count

    def lines(self):
        self.file.seek(0)
        yield from self.file

    def __iter__(self):
        return map(json.loads, self.lines())


@dataclass
class Journal:
    manifest: dict
    events: list | EventStream = field(default_factory=list)
    summary: dict = field(default_factory=dict)

    def lines(self):
        if isinstance(self.events, EventStream):
            yield from self.events.lines()
        else:
            for row in self.events:
                yield encode(row) + b"\n"

    def save(self, folder, *, artifacts=()):
        path = Path(folder)
        path.mkdir(parents=True, exist_ok=True)
        check_series(path, artifacts, self.summary)
        header = dict(
            manifest=self.manifest,
            summary=self.summary,
            artifacts={name: file_digest(path / name) for name in artifacts},
        )
        checksum = hashlib.sha256(encode(header))
        for line in self.lines():
            checksum.update(line[:-1])
        with gzip.open(path / "weftlark.jsonl.gz", "wb", compresslevel=2) as f:
            f.write(encode(dict(**header, sha256=checksum.hexdigest())) + b"\n")
            f.writelines(self.lines())


def record_rejection(folder, exc, job):
    """Keep failed attempts distinct from the last completed solution."""
    journal = getattr(exc, "execution", None)
    name = journal.manifest["run"] if journal else uuid.uuid4().hex
    path = Path(folder) / "rejected" / name
    path.mkdir(parents=True)
    failure = dict(
        valid=False,
        reason=str(exc),
        error=type(exc).__name__,
        request=job,
        trials=getattr(exc, "trials", []),
        weftlark=journal.summary if journal else None,
    )
    if hasattr(exc, "review"):
        failure["review"] = exc.review
    try:
        data = encode(failure)
    except ValueError:
        data = encode(dict(failure, request=None))
    (path / "failure.json").write_bytes(data + b"\n")
    if journal:
        journal.save(path, artifacts=["failure.json"])
    return path


class Gate:
    def __init__(self, manifest, *, stream=False):
        self.scope = dict(scope="1", world="simulation", run=uuid.uuid4().hex)
        self.journal = Journal(dict(**manifest, **self.scope), EventStream() if stream else [])
        self.now = 0
        self.state = None
        self.uncertain = False

    @contextmanager
    def connected(self, path=None):
        program = runtime(path)
        self.journal.manifest.update(receiver=program.name, receiver_sha256=file_digest(program))
        with receiver(program, self.scope["run"]) as self._exchange:
            yield self

    def send(self, op, *, data=None, since_ns=None, **fields):
        source, role = CHANNELS[op]
        e = dict(v=PROTOCOL, op=op, resource=RESOURCE, **fields)
        if role:
            e.update(at_ns=str(self.now), by=role)
        if op not in {"configure", "tick", "veto", "context", "reconnect"}:
            e.update(task=self.journal.manifest["task"], generation=1)
        if op in {"observe", "effect"}:
            begin = self.now if since_ns is None else since_ns
            if type(begin) is not int or not 0 <= begin <= self.now or (self.now - begin) % 2:
                raise ControlError("Invalid measurement interval on the local clock")
            mid = (self.now + begin) // 2
            e.update(
                clock=self.journal.manifest["clock"],
                context=self.journal.manifest["binding"]["context"],
                sampled_ns=str(mid),
                error_ns=str(self.now - mid),
            )
        elif since_ns is not None:
            raise ControlError("Only measurements have sampling intervals")
        packet = dict(**self.scope, source=source, event=e)
        row = dict(packet=packet, reply=None)
        if data is not None:
            row["data"] = data
        self.uncertain = True
        try:
            reply = row["reply"] = self._exchange(packet)
            if any(reply[k] != v for k, v in self.scope.items()) or reply["error"] is not None:
                raise ControlError(f"{op}: wrong receiver scope or origin")
            state = reply["result"]
            if (
                type(state["ok"]) is not bool
                or state["ok"] != (state["code"] == "ok")
                or state["phase"] not in ("idle", "running", "review", "waiting", "retiring", "closed")
                or state["outcome"] not in ("unknown", "success", "failure")
                or type(state["cause"]) is not str
                or type(state["generation"]) is not int
            ):
                raise ControlError(f"{op}: malformed receiver decision")
            if state["ok"] is False:
                if state["write"] is not None:
                    raise ControlError(f"{op}: write after rejection")
                self.state = state
                self.uncertain = False
                if state["code"] == "unsupported_version":
                    raise ControlError(f"{op}: unsupported_version, expected Weftlark {PROTOCOL}")
                raise ControlError(f"{op}: {state['code']}")
            if (state["write"] is not None) != (op == "commit"):
                raise ControlError(f"{op}: unexpected write status")
            if state["generation"] != (0 if op == "configure" else 1):
                raise ControlError(f"{op}: wrong generation")
        except (OSError, ValueError, KeyError, TypeError) as exc:
            raise ControlError(f"{op}: invalid or missing response") from exc
        finally:
            self.journal.events.append(row)
        self.uncertain = False
        self.state = state
        return state["write"]


def replay(path, program=None):
    """Compare every input/output pair in order, without advancing a plant."""
    path = Path(path)
    if path.is_dir():
        path = path / "weftlark.jsonl.gz"
    with gzip.open(path, "rb") as f:
        header = json.loads(f.readline())
        expected = header.pop("sha256")
        checksum = hashlib.sha256(encode(header))
        manifest = header["manifest"]
        run = manifest["run"]
        if manifest["world"] != "simulation" or manifest["scope"] != "1":
            raise ValueError("Not a scoped simulation")
        for name, value in header["artifacts"].items():
            if not name or Path(name).name != name or file_digest(path.parent / name) != value:
                raise ValueError(f"Mismatched artifact {name}")
        if "request.json" in header["artifacts"]:
            if encode(json.loads((path.parent / "request.json").read_text())) != encode(
                manifest["request"]
            ):
                raise ValueError("Mismatched request")
        # Rejected requests may have no model. Every saved physical
        # trial must identify the current registry and simulated instance.
        artifacts = header["artifacts"]
        if set(artifacts) - {"failure.json"}:
            if "model.json" not in artifacts or "request.json" not in artifacts:
                raise ValueError("Missing installed model or request reference")
            estimate = None
            if "forecast.json" in artifacts:
                plan = json.loads((path.parent / "forecast.json").read_bytes())
                estimate = plan["snapshot"]["model_xml_sha256"]
            verify_reference(
                path.parent, manifest["request"], manifest["model_sha256"], estimate_sha256=estimate
            )
        check_series(path.parent, header["artifacts"], header["summary"])
        config = advice = None
        if "simulation_preflight" in manifest:
            from .records import check_preflight, check_review

            config = check_preflight(manifest)
            if "failure.json" in artifacts:
                failure = json.loads((path.parent / "failure.json").read_bytes())
                if "review" in failure:
                    from .adaptive.common import check

                    review = failure["review"]
                    check(review, manifest["experiment"].get("common"))
                    if review["selected"] is not None or review["predictions"] != failure["trials"]:
                        raise ValueError("Inconsistent rejected common forecast")
            if "forecast.json" in header["artifacts"]:
                advice = check_review(path.parent, manifest)
        count = writes = 0
        with receiver(runtime(program), run) as exchange:
            for line in f:
                row = json.loads(line)
                checksum.update(encode(row))
                event = row["packet"]["event"]
                if not count and config is not None and event != config:
                    raise ValueError("Configuration differs from version binding")
                if event["op"] in ("ask", "advise") and advice is not None:
                    entry = advice.get(event["request"])
                    if (
                        entry is None
                        or entry["offset"] != writes
                        or entry["at_ns"] != int(event["at_ns"])
                    ):
                        raise ValueError("Unexpected model review")
                    if event["op"] == "ask":
                        if (
                            digest(row["data"]) != entry["evidence"]
                            or event["until_ns"] != entry["until_ns"]
                        ):
                            raise ValueError("Different model review evidence")
                    else:
                        if (
                            entry["hint"] != event["hint"]
                            or entry["forecast"] != row["data"]["forecast"]
                        ):
                            raise ValueError("Forecast and delivered advice differ")
                        del advice[event["request"]]
                if row["reply"] is None:
                    raise ValueError("Unconfirmed receiver response")
                actual = exchange(row["packet"])
                count += 1
                if encode(actual) != encode(row["reply"]):
                    raise ValueError(f"Receiver disagreement at event {count}")
                writes += actual["result"]["write"] is not None
        if checksum.hexdigest() != expected:
            raise ValueError("Mismatched journal checksum")
        if advice:
            raise ValueError("Undelivered model advice")
        if count != header["summary"]["events"] or writes != header["summary"]["writes"]:
            raise ValueError("Incomplete Weftlark transcript")
        return header["summary"]
