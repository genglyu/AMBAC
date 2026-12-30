"""A frame timestamp can denote the initial pose. An executed slew always takes time."""

import math


def duration(seconds):
    if isinstance(seconds, bool) or not math.isfinite(seconds) or seconds <= 0:
        raise ValueError("A nonzero slew must have a positive finite duration")
    return "<0.01 s" if seconds < 0.005 else f"{seconds:.2f} s"


def stamp(elapsed):
    if isinstance(elapsed, bool):
        raise ValueError("Expected time in seconds")
    return "初态" if elapsed == 0 else duration(elapsed)
