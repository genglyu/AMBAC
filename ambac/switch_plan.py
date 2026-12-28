"""Interactive or batch selection of physically verified mid-swing edits."""

from dataclasses import dataclass
from itertools import chain

import numpy as np
from scipy.spatial.transform import Rotation

from .course import read
from .curved import Curve
from .experiment import save_csv
from .mission import Weights
from .origin import dexterous
from .origin_data import accumulate, rows
from .origin_study import write_json
from .overlap import find
from .retarget import OUT, Window, archive, clearance_bound, solve_at, target_vector
from .retarget_audit import use
from .spatial import quaternion, rotation


@dataclass
class Answer:
    method: str
    record: dict
    stats: dict
    runs: list
    hold: np.ndarray
    old: list
    shift: np.ndarray

    def viewer(self):
        m = dexterous()
        frames = []
        for r in self.runs:
            a = r.data
            part = rows(
                m,
                a["t"],
                a["qpos"],
                a["qvel"],
                integral=a["integral"],
                power=a["power"],
                forces=a["jet_force"],
                count=250,
            )
            frames = accumulate(frames, part)
        h = self.hold
        frames = accumulate(frames, rows(m, h[:, 0], h[:, 1 : m.nq + 1], h[:, m.nq + 1 :]))
        return dict(
            method=self.method,
            first=self.old,
            goal=self.record["goal"],
            stats=self.stats,
            frames=frames,
            custom_axis=(self.shift / np.linalg.norm(self.shift)).tolist(),
        )


def known_command(window, shift):
    """Use an existing pure path only at exactly the same start and target."""
    if abs(window.p.duration - 3.2) > 1.0e-10 or not (OUT / "verified").is_dir():
        return None
    pattern = "*_" + str(round(100 * window.fraction)) + ".json"
    for f in (OUT / "verified").glob(pattern):
        a = read(f)
        if abs(a["stats"]["switch_fraction"] - window.fraction) > 1.0e-9:
            continue
        p = a["proposal"]
        if np.linalg.norm((window.old.inv() * rotation(p["goal"])).as_rotvec() - shift) < 1.0e-10:
            return use(window, a["method"], p), a["method"], p
    return None


def propose(window, shift, mode="auto", fast=False):
    """Enumerate the archived solution, retimed tails and overlapping edits."""
    if mode not in ("ambac", "hybrid", "jets", "auto"):
        raise ValueError("Unknown correction mode")
    pure = mode in ("auto", "ambac")
    stored = known_command(window, shift) if pure else None
    if stored is not None:
        yield stored
    include_pure = pure and stored is None
    shares = []
    if include_pure:
        shares.append(1.0)
    if mode in ("auto", "hybrid"):
        shares.extend((0.95, 0.75, 0.5) if fast else (0.95, 0.85, 0.75, 0.5, 0.25))
    if mode in ("auto", "jets"):
        shares.append(0.0)
    if not shares:
        return
    plans, _ = solve_at(window, shift, shares=shares, refine=3 if fast else 6)
    for p in plans:
        yield window, "tail", p
    for u in shares:
        cur = next((p["stats"]["extra_s"] for p in plans if p["stats"]["share"] == u), None)
        if cur == 0.0 or (fast and u != 1.0 and plans):
            continue
        try:
            w, p = find(window, shift, u, refine=3 if fast else 5)
            yield w, "overlap", p
        except ValueError:
            continue


def curves(window, shift):
    """More expensive fallback, only if no pure candidate passed verification."""
    for k, tail in ((4, 1.9), (4, 2.3), (5, 2.92), (4, 3.5), (6, 3.5), (5, 4.6), (6, 5.4), (4, 6.1)):
        w = Curve(window, max(0.0, round(tail - window.remaining, 7)), k)
        try:
            yield w, "curve", w.evaluate(shift)
        except (ValueError, np.linalg.LinAlgError):
            continue


def solve(params, *, interactive=False, folder=None):
    f = float(params.get("switch", 0.35))
    nominal = float(params.get("nominal", 3.2))
    angle = float(params.get("angle", 3.0))
    axis = params.get("axis", [1.0, -1.0, 1.0])
    mode = params.get("mode", "auto")
    if not 0.02 <= f <= 0.98 or not 0.0 < angle <= 180.0 or not 2.52 <= nominal <= 30.0:
        raise ValueError("请检查切换时刻、角度和原动作时长")
    w = Window(f, nominal)
    shift = target_vector(axis, angle)
    values = np.asarray(params.get("weights", [1.0, 1.0, 1.0]), float)
    if values.shape != (3,):
        raise ValueError("需要耗剂、正功与时间三个权重。")
    weights = Weights(*values.tolist())
    failures = []
    choices = []
    pure_ok = False
    base = list(quaternion(w.old))

    def fallback():
        if not pure_ok and mode in ("auto", "ambac"):
            yield from curves(w, shift)

    for z, method, p in chain(propose(w, shift, mode, interactive), fallback()):
        try:
            expected = w.old * Rotation.from_rotvec(shift)
            if (expected.inv() * rotation(p["goal"])).magnitude() > 1e-8:
                raise ValueError("Candidate does not match the requested target")
            stats, runs, hold = z.verify(p)
            stats["tail_bound_m"] = (
                z.bound(p["delta"], stats["clearance_m"])
                if method == "curve"
                else clearance_bound(z, p["delta"], stats["clearance_m"])
            )
        except (ValueError, AssertionError) as e:
            failures.append(dict(reason=str(e), method=method))
            continue
        s = stats
        s.update(
            loss=weights.loss(s["propellant_kg"], s["work_J"], s["total_s"]),
            angle_deg=angle,
            axis="custom",
            method=method,
        )
        name = f"switch_{method}_{round(100 * s['share'])}_{len(choices) + 1}"
        if folder is not None:
            archive(name, z, shift, p, s, runs, hold, folder)
        choices.append((name, Answer(method, p, s, runs, hold, base, shift)))
        pure_ok |= s["share"] == 1.0
        if (interactive and mode == "ambac") or (method == "curve" and pure_ok):
            break
    if not choices:
        raise ValueError("此时刻和转角没有找到通过积分、限位、间隙和断控验证的动作。")
    choices.sort(key=lambda pair: pair[1].stats["loss"])
    if folder is not None:
        data = [dict(name=k, **v.stats) for k, v in choices]
        save_csv(folder / "summary.csv", data)
        write_json(
            folder / "index.json",
            dict(
                cases=[k for k, _ in choices],
                weights=[weights.fuel, weights.work, weights.time],
                rejected=failures,
            ),
        )
    return choices


def web(params):
    return solve(params, interactive=True)[0][1].viewer()
