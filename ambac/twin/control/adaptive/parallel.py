"""Optional workers for numerical forecasts. No plant, authority or experience is shared."""

from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
from hashlib import sha256
from itertools import repeat
from multiprocessing import get_context
from time import perf_counter

from ...condition import limb_roots
from ..gate import ControlError
from .body import Body, Fixture, _calibration
from .identify import InsufficientEvidence
from .rehearse import attempt


@dataclass(frozen=True)
class InferredModel:
    vehicle: str
    missing: tuple[str, ...]
    fixture: Fixture
    payload: float
    damage: tuple | None
    fingerprint: str

    @classmethod
    def freeze(cls, body):
        craft = body.craft
        missing = tuple(
            limb
            for limb, joint in limb_roots(craft.plant).items()
            if craft.joints[joint]["state"] == "missing"
        )
        return cls(
            craft.name,
            missing,
            body.fixture,
            body.payload,
            body.damage,
            sha256(body.xml.encode()).hexdigest(),
        )

    def instantiate(self):
        # Only fixed calibration is cached. Create a fresh fitted model on every job.
        craft = _calibration(self.vehicle, self.missing).craft
        body = Body(craft, self.fixture, self.payload, damage=self.damage)
        if sha256(body.xml.encode()).hexdigest() != self.fingerprint:
            raise ValueError("Forecast calibration or model mismatch")
        return body


def _work(model, state, goal, force, choice):
    return choice.name, attempt(model.instantiate(), state, goal, choice, force)


def _ready(vehicles, barrier):
    try:
        for name in vehicles:
            template = _calibration(name, ())
            for limb in limb_roots(template.craft.plant):
                _calibration(name, (limb,))
        barrier.wait(timeout=40)
    except BaseException:
        barrier.abort()
        raise


class ForecastPool:
    """Start once outside the simulated timeline. Batches preserve repertoire order."""

    def __init__(self, count, vehicles=()):
        if type(count) is not int or not 2 <= count <= 6:
            raise ValueError("Use two to six forecast workers")
        self.count = count
        self.vehicles = tuple(vehicles)
        if any(name not in ("rx78", "zaku", "ball", "zeong", "oggo") for name in self.vehicles):
            raise ValueError("Unknown calibration")
        self._executor = None
        self.setup_ms = None

    def __enter__(self):
        if self._executor is not None:
            raise RuntimeError("Forecast workers already started")
        begin = perf_counter()
        # Avoid inheriting an active session, open receiver or mutable model.
        context = get_context("spawn")
        barrier = context.Barrier(self.count + 1)
        executor = ProcessPoolExecutor(
            max_workers=self.count,
            mp_context=context,
            initializer=_ready,
            initargs=(self.vehicles, barrier),
        )
        try:
            ready = [executor.submit(int, i) for i in range(self.count)]
            barrier.wait(timeout=45)
            for result in ready:
                result.result(timeout=10)
        except BaseException as exc:
            barrier.abort()
            executor.shutdown(wait=True, cancel_futures=True)
            if not isinstance(exc, Exception):
                raise
            raise ControlError("Could not start forecast workers") from exc
        self._executor = executor
        self.setup_ms = 1000 * (perf_counter() - begin)
        return self

    def __exit__(self, *args):
        executor, self._executor = self._executor, None
        executor.shutdown(wait=True, cancel_futures=True)

    def check(self):
        if self._executor is None:
            raise ValueError("Start the forecast workers with a context manager")

    def predict(self, body, state, goal, choices, force):
        self.check()
        model = InferredModel.freeze(body)
        try:
            answers = self._executor.map(
                _work, repeat(model), repeat(state), repeat(goal), repeat(force), choices, timeout=30
            )
            rows = []
            for expected, (name, result) in zip(choices, answers, strict=True):
                if expected.name != name:
                    raise ValueError("Unexpected forecast branch")
                rows.append(result)
            return rows
        except Exception as exc:
            # Never rank a partial batch or substitute a different branch.
            raise InsufficientEvidence("Incomplete or inconsistent forecast batch") from exc
