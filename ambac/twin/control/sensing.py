"""Body measurements and their independent Weftlark 0.2 input channels."""

from dataclasses import dataclass

import numpy as np

from .gate import ControlError
from .packet import MICRO, WORD, frozen


class Inputs:
    """An ordered channel map. Quantization never feeds numerical control."""

    def __init__(self, names, *extra):
        groups = (
            extra
            if names is None
            else (
                ("attitude", "wxyz", "ppb", 1_000_000_000),
                ("omega", "xyz", "urad_s", MICRO),
                ("com", "xyz", "mm", 1000),
                ("velocity", "xyz", "um_s", MICRO),
                ("position", names, "urad", MICRO),
                ("rate", names, "urad_s", MICRO),
                *extra,
            )
        )
        self.channels = []
        scales = []
        for prefix, keys, unit, scale in groups:
            for key in keys:
                self.channels.append(dict(name=f"{prefix}.{key}", unit=unit))
                scales.append(scale)
        self.scales = np.array(scales, dtype=float)

    @classmethod
    def optical(cls, names):
        return cls(
            None,
            ("attitude", "wxyz", "ppb", 1_000_000_000),
            ("base", "xyz", "um", MICRO),
            ("acceleration", "xyz", "um_s2", MICRO),
            ("position", names, "urad", MICRO),
            ("visible", names, "bool", 1),
            ("tracked", ["tip", "object"], "bool", 1),
            ("tip", "xyz", "um", MICRO),
            ("object", "xyz", "um", MICRO),
        )

    @classmethod
    def flight(cls, capability):
        steering = [f"{name}.{axis}" for name in capability["steering"] for axis in "xyz"]
        return cls(
            capability["joint_names"],
            ("contact", ["recent_pairs"], "count", 1),
            ("enabled", capability["port_names"], "bool", 1),
            ("direction", steering, "ppm", MICRO),
        )

    @classmethod
    def ground(cls, names, *, pressure=False, inertial=False):
        extra = (
            (("foot_load", ["left", "right"], "dN", 10), ("pressure", ["valid"], "bool", 1))
            if pressure
            else ()
        )
        contact = (("contact", ["current"], "count", 1),)
        if inertial:
            if not pressure:
                raise ValueError("Biped observation requires foot load channels")
            contact = ()
            extra += (
                ("specific_force", "xyz", "um_s2", MICRO),
                ("optical", ["used"], "bool", 1),
                ("optical", ["age"], "us", 1),
            )
        return cls(
            names,
            ("base", "xyz", "mm", 1000),
            ("base_velocity", "xyz", "um_s", MICRO),
            *contact,
            *extra,
        )

    def read(self, *parts):
        raw = np.concatenate(parts)
        if raw.shape != self.scales.shape:
            raise ControlError("Measurement does not match the input profile")
        values = np.rint(raw * self.scales)
        if not (values.min() >= -WORD - 1 and values.max() <= WORD):
            raise ControlError("Measurement exceeds declared integer range")
        return values.astype(np.int32).tolist()


@dataclass(frozen=True)
class Observation:
    # Linear quantities here are in AMBAC's translating integration frame.
    attitude: np.ndarray
    omega: np.ndarray
    com: np.ndarray
    velocity: np.ndarray
    q: np.ndarray
    dq: np.ndarray
    disabled: tuple
    touches: tuple

    @classmethod
    def read(cls, d, *, disabled=(), touches=()):
        values = (
            d.qpos[3:7],
            d.qvel[3:6],
            d.subtree_com[1],
            d.subtree_linvel[1],
            d.qpos[7:],
            d.qvel[6:],
        )
        if not all(np.isfinite(v).all() for v in values):
            raise ControlError("Nonfinite state observation")
        return cls(
            *(frozen(v, v.shape) for v in values), tuple(sorted(disabled)), tuple(map(tuple, touches))
        )

    def clear(self, rig, *, contact, emergency):
        lo, hi = rig.range
        guard = 0.02 if contact else 1e-7
        return bool(
            abs(np.linalg.norm(self.attitude) - 1) < 1e-6
            and (self.q >= lo - guard).all()
            and (self.q <= hi + guard).all()
            and (emergency or (abs(self.dq) <= rig.speed * 1.00001).all())
        )

    def export(self, time_s, cruise):
        return dict(
            attitude_wxyz=self.attitude.tolist(),
            omega_body_rad_s=self.omega.tolist(),
            com_m=(self.com + time_s * cruise).tolist(),
            velocity_m_s=(self.velocity + cruise).tolist(),
            joint_rad=self.q.tolist(),
            joint_rad_s=self.dq.tolist(),
            disabled=list(self.disabled),
            touches=self.touches,
        )
