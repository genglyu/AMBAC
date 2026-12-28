"""Rate-limited main engines on the surveyed MSN-02, RX-78 and MS-06.

The fan is only a look-ahead for pointing. Each physical valve subsequently
fires once along its own continuously slewing axis. All axes are *reaction*
directions in the mounting link. Neither a virtual wrench nor an additional
thrust allowance is applied. A measured axis is part of the controller state.
"""

import numpy as np

from .common import D2R, unit
from .condition import checked
from .ms_model import OUTER_PROFILES, SHOULDER_PROFILES, WIRE_PROFILES
from .vector import Limits, clips

SUPPORTED = {
    *WIRE_PROFILES,
    *SHOULDER_PROFILES,
    *OUTER_PROFILES,
    "zeong_ms",
    "zeong_ms_free_l",
    "zeong_ms_free_r",
    "zeong_ms_free_lr",
    "rx78_ms",
    "zaku_ms",
    "rx78_ms_cant",
    "zaku_ms_cant",
}
# Contract the swept-cone limits of 3.99 / 8.08 degrees. The seven skirt
# exits use flow deflection at a fixed lip. A backpack rotates the whole bell.
SKIRT = (3.9, 8.0)
# Lower pitch bounds leave room for the body and legs in the prepared pose.
# Actual geometry, including moving limbs, can still inhibit the valve.
BACKPACK = {"rx78": 13.0, "zaku": 12.0}
# A vertical ignition threshold alone misses the skirt at large sideways
# deflections. Limit the slope to a convex subset of the sampled clearance
# maps on both sides. Recheck all actual firings on the moving triangle mesh.
SIDE_SLOPE = np.tan(2.0 * D2R)
SIDE_GAIN = 2.0
RATE = Limits().main_deg_s
TORSO = ("chest_l", "chest_r", "back_l", "back_r")
REAR_HINGE = 48.0
TRIM = 12.0
CHEST = 15.0


def turn_z(n, v):
    """Minimal swing +Z -> n applied to an offset v (broadcasting)."""
    k = np.stack((-n[..., 1], n[..., 0], np.zeros_like(n[..., 0])), axis=-1)
    u = np.cross(k, v)
    return v + u + np.cross(k, u) / (1.0 + n[..., 2:])


def degrees(n):
    return np.arctan2(np.linalg.norm(n[..., :2], axis=-1), n[..., 2]) / D2R


def validate(craft, value, deploy=False):
    if craft.name not in SUPPORTED:
        raise ValueError("Main vectoring requires a surveyed RX-78, MS-06 or MSN-02")
    if deploy and craft.name not in WIRE_PROFILES:
        raise ValueError("Only zeong_ms_wire has the two deployable rear housings")
    ports = [j for j in craft.plant.ports if j.group == "main" or j.name in TORSO]
    axes = checked(value, [j.name for j in ports], "nozzle_axes")
    measured = {}
    for j in ports:
        n = np.array(axes.get(j.name, j.axis))
        half = limit(craft.plant.name, j.name, deploy)
        if n.shape != (3,) or n.dtype.kind not in "fiu" or not np.isfinite(n).all():
            raise ValueError(f"{j.name} needs three finite numbers")
        if j.name in TORSO:
            angle = (np.arctan2(n[0], n[2]) - np.arctan2(j.axis[0], j.axis[2])) / D2R
            if abs(n[1]) > 1e-10 or angle < -TRIM - 1e-7 and j.name.startswith("back"):
                raise ValueError(f"{j.name} only allows pitch")
        else:
            angle = degrees(n)
        if abs(np.linalg.norm(n) - 1) > 1e-6 or abs(angle) > half + 1e-7:
            raise ValueError(f"{j.name} needs a unit vector within its travel")
        measured[j.name] = unit(n).tolist()
    return measured


def limit(key, name, deploy=False):
    if name in TORSO:
        if name.startswith("back"):
            return TRIM + (REAR_HINGE if deploy else 0.0)
        return CHEST
    if key == "zeong":
        return SKIRT[0] if name.startswith("front") else SKIRT[1]
    return Limits().main_deg


def from_slope(s):
    return unit(np.concatenate((s, np.ones_like(s[..., :1])), axis=-1))


def to_slope(n):
    return n[..., :2] / n[..., 2:]


class MainDrive:
    """Plan from the current axes once per valve tick, then interpolate.

    Convex tangent coordinates make both the total cone and speed bounds
    hold between samples. Normalizing (u,v,1) is a contraction on this plane.
    """

    def __init__(self, rig, axes, deploy=False):
        self.deploy = deploy
        self.moving = rig.main | np.isin(rig.names, TORSO)
        self.ids = I = np.flatnonzero(self.moving)
        self.key = rig.key
        self.rig = rig
        self.names = [rig.names[i] for i in I]
        poses = {v["name"]: v for v in rig.data["registration"]}
        self.half = np.array([limit(rig.key, k, deploy) for k in self.names])
        self.pitch = np.flatnonzero(np.isin(self.names, TORSO))
        self.aft = np.flatnonzero(np.isin(self.names, ("back_l", "back_r")))
        self.front = np.flatnonzero(np.isin(self.names, ("chest_l", "chest_r")))
        self.initial = np.array([axes[k] for k in self.names])
        self.rest = np.array([rig.ports[i]["pos"] for i in I])
        self.offset = np.array([poses[k]["center_m"] for k in self.names])
        self.pivot = np.array([poses[k]["pivot_m"] for k in self.names])
        self.offset -= self.pivot
        self.zero = np.array([np.arctan2(poses[k]["axis"][0], poses[k]["axis"][2]) for k in self.names])
        self.start = self.end = self.coordinates(self.initial)
        self.rate = np.full(len(I), RATE * D2R)
        self.fan()
        rig.steering = self
        rig.swivel = self
        self.set_at(0.0)

    def sites(self, n):
        """Local lip centres. The +Z reference is always the original GLB."""
        if self.key in BACKPACK:
            return self.pivot + turn_z(n, self.offset)
        result = np.broadcast_to(self.rest, n.shape)
        if len(self.aft):
            result = result.copy()
            k = self.aft
            angle = np.arctan2(n[..., k, 0], n[..., k, 2]) - self.zero[k]
            c, s = np.cos(angle), np.sin(angle)
            x, _, z = self.offset[k].T
            result[..., k, 0] = self.pivot[k, 0] + c * x + s * z
            result[..., k, 2] = self.pivot[k, 2] - s * x + c * z
        return result

    def coordinates(self, n):
        y = to_slope(n)
        k = self.pitch
        if len(k):
            # Exact angular coordinates for single-axis actuators.
            y[..., k, 0] = np.arctan2(n[..., k, 0], n[..., k, 2]) - self.zero[k]
            y[..., k, 1] = 0.0
        return y

    def directions(self, y):
        n = from_slope(y)
        k = self.pitch
        if len(k):
            angle = self.zero[k] + y[..., k, 0]
            n[..., k, 0] = np.sin(angle)
            n[..., k, 1] = 0.0
            n[..., k, 2] = np.cos(angle)
        return n

    def set_at(self, fraction):
        self.rig.steering_axes = self.directions(self.start + (self.end - self.start) * fraction)
        return self.rig.steering_axes

    def enabled(self):
        # A cold backpack has to rotate past the skirt/leg keep-out before
        # ignition. Impose the gate at both ends, even if already clear at mid.
        return self.clear(self.start) & self.clear(self.end)

    def clear(self, y):
        if self.key in BACKPACK:
            margin = y[..., 0] - np.tan(BACKPACK[self.key] * D2R)
            return (margin >= -1e-9) & (abs(y[..., 1]) <= SIDE_SLOPE + SIDE_GAIN * margin + 1e-9)
        ok = np.ones(y.shape[:-1], bool)
        ok[..., self.front] = y[..., self.front, 0] <= -12.5 * D2R + 1e-9
        ok[..., self.aft] = self.deploy & (y[..., self.aft, 0] >= (REAR_HINGE - TRIM) * D2R - 1e-9)
        return ok

    def fan(self):
        """Permissible endpoint rays for the anticipatory linear program."""
        r = self.rig
        cols, home = [], []
        for i, half in enumerate(self.half):
            cap = np.tan(half * D2R)
            if i in self.pitch:
                if i in self.front:
                    lo, hi = -CHEST, -12.5
                elif self.deploy:
                    lo, hi = REAR_HINGE - TRIM, REAR_HINGE + TRIM
                else:
                    lo = hi = 0.0
                home.append([0.5 * (lo + hi) * D2R, 0.0])
                cols.append(np.column_stack((np.linspace(lo, hi, 13) * D2R, np.zeros(13))))
                continue
            if self.key in BACKPACK:
                low = np.tan(BACKPACK[self.key] * D2R)
                # Intersection of y=side+gain*(x-low) with the cone.
                half = np.arctan(SIDE_GAIN)
                width = half + np.arcsin((SIDE_SLOPE - SIDE_GAIN * low) * np.cos(half) / cap)
                theta = np.linspace(-width, width, 10)
                middle = [low, 0.0]
            else:
                theta = np.arange(12) * np.pi / 6.0
                middle = [0.0, 0.0]
            spokes = np.column_stack((np.cos(theta), np.sin(theta))) * cap
            if self.key in BACKPACK:
                spokes = np.vstack((spokes, [low, SIDE_SLOPE], [low, -SIDE_SLOPE]))
            cols.append(np.vstack([middle, spokes]))
            # Park the MS-06 slightly above the floor. A shin rotating
            # inboard during a combined turn can graze the low neutral ray.
            home.append([np.tan(13.0 * D2R), 0.0] if self.key == "zaku" else middle)
        self.home = np.array(home)
        self.fan_axes = F = self.directions(np.stack(cols, axis=1)).transpose(1, 0, 2)
        self.fan_sites = self.sites(F.transpose(1, 0, 2)).transpose(1, 0, 2)
        self.static = np.flatnonzero(~self.moving)
        self.lab = np.r_[self.static, np.repeat(self.ids, F.shape[1])]
        self.select = self.lab[None, :] == self.ids[:, None]
        self.constraints = np.vstack([r.aux[self.lab], self.select])
        self.ceiling = np.r_[r.bank, r.caps[self.ids]] * 0.001
        # slack for tracking only. The true rigid/multibody inverse
        # dynamics re-allocates real throttlable jets at actual directions.
        self.slack = np.vstack([np.eye(6), np.zeros((len(self.ids) + 1, 6))])
        self.cost = np.r_[r.cost[self.lab], np.tile([90.0] * 3 + [24.0] * 3, 2)]

    def aim(self, x, demand, allowed, dt):
        """Advance toward a minimum-impulse look-ahead, return tick-mean aim."""
        r = self.rig
        self.start = self.end.copy()
        target = self.home.copy()
        if not self.deploy and len(self.aft):
            allowed = allowed.copy()
            allowed[self.ids[self.aft]] = False
        if np.any(allowed[self.ids]) and np.max(abs(demand)) > 1e-6:
            n = np.vstack([x.n[self.static], self.fan_axes.reshape(-1, 3)])
            pos = np.vstack([x.r[self.static], self.fan_sites.reshape(-1, 3)])
            wrench = np.hstack((n, np.cross(pos - x.c, n)))
            A = np.column_stack((np.vstack([wrench.T, self.constraints]), self.slack, -self.slack))
            rhs = 0.001 * demand
            lo = np.r_[rhs, np.full(len(self.ceiling), -np.inf)]
            hi = np.r_[rhs, self.ceiling]
            cap = np.r_[r.cap[self.lab] * allowed[self.lab], np.full(12, np.inf)]
            y = r.lp.solve(self.cost, A, lo, hi, cap)
            levels = np.maximum(0.0, y[len(self.static) : -12]).reshape(self.fan_axes.shape[:2])
            v = np.einsum("ij,ijk->ik", levels, self.fan_axes)
            active = v[:, 2] > 1.0e-6
            solution = self.coordinates(np.where(active[:, None], v, self.initial))
            target[active] = solution[active]
        self.end = self.start + clips(target - self.start, self.rate * dt)
        self.end[~allowed[self.ids]] = self.start[~allowed[self.ids]]
        return self.set_at(0.5)

    def export(self, axes=None):
        return dict(
            zip(self.names, (self.directions(self.end) if axes is None else axes).tolist(), strict=True)
        )

    def audit(self, z):
        n = z["gimbal"]
        beta = degrees(n)
        coord = self.coordinates(n)
        beta[:, self.pitch] = abs(coord[:, self.pitch, 0]) / D2R
        rate = np.linalg.norm(np.diff(coord, axis=0), axis=2) / np.diff(z["t"])[:, None] / D2R
        powered = z["u"][:, self.ids] > 1e-7
        if np.max(beta - self.half) > 1e-6 or rate.max(initial=0.0) > RATE + 1e-6:
            raise ArithmeticError("Gimbal exceeded its envelope")
        mask = powered.copy()
        mask[1:] |= powered[:-1]
        if np.any(mask & ~self.clear(coord)) or np.any(n[:, self.pitch, 1]):
            raise ArithmeticError("Illegal ignition or out-of-plane torso steering")
        return dict(
            ids=self.ids.tolist(),
            names=self.names,
            half_deg=self.half.tolist(),
            pitch_only_indices=self.pitch.tolist(),
            rear_deployment=self.deploy,
            rate_limit_deg_s=RATE,
            angle_deg=beta.max(0).tolist(),
            powered_angle_deg=np.where(powered, beta, 0.0).max(0).tolist(),
            rate_bound_deg_s=rate.max(0, initial=0.0).tolist(),
            peak_lip_motion_m=np.linalg.norm(self.sites(n) - self.rest, axis=2).max(0).tolist(),
            next_axes=self.export(n[-1]),
        )
