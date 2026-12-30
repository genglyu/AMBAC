"""Compare fully verified biped programs at the same power and target.

The raw paired optimization outcome is deliberately separate from the best
available control, which may include passive stretching or a successful
counterfactual. Do all comparisons on integer command counts.
"""

from collections import Counter

from scripts.conference import power_shutoff, power_transfer, supply
from scripts.conference.atlas_data import HZ, valid_ticks


def clock(t):
    if t is None:
        return None
    n = valid_ticks(round(t * HZ))
    if t != n / HZ:
        raise ValueError("Inconsistent time")
    return n


def gain(r):
    ltime, active = (clock(r[k]) for k in ("limbs_s", "both_s"))
    if ltime is None or active is None:
        return None
    return ltime - active


def combine(*reports):
    if not reports:
        raise ValueError("Missing comparison")
    slots = [
        (r["budget"], r["vehicle"], r["axis"], r["cap_kW"], r["jets_source"], r["jets_s"])
        for r in reports
    ]
    if len(set(slots)) != 1 or len({r["seed"] for r in reports}) != len(reports):
        raise ValueError("Mismatched budget, reference or repeated start")
    joint = []
    active = []
    for r in reports:
        passive = [clock(r[k + "_s"]) for k in ("dilate", "limbs")]
        joint.extend(t for t in passive if t is not None)
        t = clock(r["both_s"])
        tests = (r["shutoff_ok"], r["repair_ok"])
        if t is None:
            if tests != (None, None):
                raise ValueError("Counterfactual without verified original")
        else:
            if not all(s in (0, 1) for s in tests):
                raise ValueError("Missing passive control test")
            active.append(t)
            if any(tests):
                joint.append(t)
    ref = reports[0]
    single = min(*joint, clock(ref["jets_s"])) if joint else clock(ref["jets_s"])
    both = min(active, default=None)
    allow = min(active + [single])
    return dict(
        vehicle=ref["vehicle"],
        axis=ref["axis"],
        budget=ref["budget"],
        cap_kW=ref["cap_kW"],
        limbs_ticks=min(joint, default=None),
        jets_ticks=clock(ref["jets_s"]),
        both_ticks=both,
        single_ticks=single,
        allow_ticks=allow,
        gain_ticks=single - allow,
    )


def paired():
    rows = power_shutoff.table()
    follow = power_transfer.table()
    first = {(r["budget"], r["vehicle"], r["axis"]): r for r in rows}
    second = {(r["budget"], r["vehicle"], r["axis"]): r for r in follow}
    if (
        list(first) != list(supply.design())
        or list(second) != power_transfer.tasks()
        or len(rows) != len(first)
        or len(follow) != len(second)
    ):
        raise ValueError("Missing power observation")
    return [
        (r, second.get(slot), combine(r, second[slot]) if slot in second else combine(r))
        for slot, r in first.items()
    ]


if __name__ == "__main__":
    pairs = paired()
    for level in supply.LEVELS:
        subset = [x for x in pairs if x[0]["budget"] == level]
        print(level, "unrestricted seed", Counter(gain(x[0]) for x in subset))
        print("rated seed", Counter(gain(x[1]) for x in subset if x[1]))
        print("retained", Counter(x[-1]["gain_ticks"] for x in subset))
