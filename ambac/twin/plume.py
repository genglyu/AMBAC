"""Optional short, low-load *edge* impingement in the surveyed flight lab.

Exposure is a deliberately conservative proxy. No heat-transfer coefficient,
exhaust reflection or material limit can be inferred from the user's meshes.
All time and full-throttle equivalents accumulate over the entire manoeuvre.
"""

from collections import defaultdict

import numpy as np

OUTER_DEG = 5.0
CORE_DEG = 3.0
SECONDS = 0.12
EQUIVALENT = 0.020
PEAK = 0.25
EPS = 1.0e-7


def spent(value):
    if value is None:
        return (0.0, 0.0)
    if not isinstance(value, dict) or set(value) != {"jet_s", "full_s"}:
        raise ValueError("plume_used requires jet_s and full_s")
    a, b = value["jet_s"], value["full_s"]
    if (
        any(isinstance(x, bool) or not isinstance(x, (float, int)) or not np.isfinite(x) for x in (a, b))
        or not 0.0 <= a <= SECONDS + 1.0e-9
        or not 0.0 <= b <= min(a * PEAK, EQUIVALENT) + 1.0e-9
    ):
        raise ValueError("Invalid cumulative plume exposure")
    return float(a), float(b)


class Budget:
    """Per-controller burn allowance, with no implicit cooling between ticks."""

    def __init__(self, initial=None):
        self.seconds, self.full = spent(initial)

    def available(self, dt):
        if self.seconds + dt > SECONDS + 1.0e-10:
            return 0.0
        return max(0.0, min(PEAK, (EQUIVALENT - self.full) / dt))

    def commit(self, dt, grazing, thrust, cap):
        selected = grazing & (thrust > EPS)
        if not selected.any():
            return True
        fraction = thrust[selected] / cap[selected]
        seconds = self.seconds + dt * float(selected.sum())
        full = self.full + dt * float(fraction.sum())
        if seconds > SECONDS + 1.0e-9 or full > EQUIVALENT + 1.0e-9 or fraction.max() > PEAK + 1.0e-9:
            return False
        self.seconds = seconds
        self.full = full
        return True

    def export(self):
        return dict(jet_s=self.seconds, full_s=self.full)


class Exposure:
    """Charge a complete integration step when either endpoint touches.

    A jet touching two pieces is counted once for the global budget. Its
    full valve impulse is listed for each pair, never interpreted as delivered
    impulse or an estimate of heating.
    """

    def __init__(self, t, initial=None):
        self.t = t
        self.initial = spent(initial)
        self.samples = defaultdict(dict)
        self.excluded = False

    def touch(self, port, part, i, u, cap, *, core=False, protected=False):
        for j in (i - 1, i):
            if j < 0 or j >= len(self.t) - 1 or u[j] <= EPS:
                continue
            if cap <= 0:
                raise ArithmeticError("Inhibited valve fired")
            old = self.samples[(port, part)].get(j, (0, 0, False))
            self.samples[(port, part)][j] = (float(u[j]), float(u[j] / cap), bool(core or old[2]))
            self.excluded |= bool(protected or core)

    def history(self):
        """Prefix totals at each state, counting a jet once per interval."""
        increments = np.zeros((len(self.t), 2))
        increments[0] = self.initial
        visited = set()
        for (port, _), series in self.samples.items():
            for i, (_, fraction, _) in series.items():
                if (port, i) in visited:
                    continue
                visited.add((port, i))
                dt = self.t[i + 1] - self.t[i]
                increments[i + 1] += (dt, dt * fraction)
        return increments.cumsum(axis=0)

    def report(self):
        distinct = {}
        pairs = {}
        peak = 0.0
        dt = np.diff(self.t)
        for (port, part), series in self.samples.items():
            series = dict(sorted(series.items()))
            longest = window = duration = impulse = core = maximum = 0.0
            prev = -2
            for i, (force, fraction, inner) in series.items():
                duration += dt[i]
                impulse += force * dt[i]
                core += dt[i] * inner
                maximum = max(maximum, force)
                peak = max(peak, fraction)
                window = (window if i == prev + 1 else 0.0) + dt[i]
                longest = max(window, longest)
                prev = i
                distinct[port, i] = fraction
            pairs[port + "/" + part] = dict(
                first_s=float(self.t[min(series)]),
                last_s=float(self.t[max(series) + 1]),
                seconds=float(duration),
                longest_s=float(longest),
                core_s=float(core),
                peak_N=maximum,
                valve_impulse_Ns=float(impulse),
            )
        used = self.initial[0] + sum(dt[i] for _, i in distinct)
        equivalent = self.initial[1] + sum(dt[i] * v for (_, i), v in distinct.items())
        allowed = (
            not self.excluded
            and used <= SECONDS + 1.0e-9
            and equivalent <= EQUIVALENT + 1.0e-9
            and peak <= PEAK + 1.0e-9
        )
        return dict(
            clear=not pairs,
            brief_ok=bool(allowed),
            core_or_protected=self.excluded,
            peak_fraction=peak,
            jet_s=float(used),
            full_s=float(equivalent),
            pairs=pairs,
        )
