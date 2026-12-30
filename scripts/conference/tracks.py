"""Sample verified whole-body support, aiming and lunar trajectories for print and film."""

import argparse
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from scipy.spatial.transform import Rotation

from ambac.twin.control.gate import file_digest
from ambac.twin.ms_carrier import CASES, loaded
from ambac.twin.ms_carry import samples
from ambac.twin.ms_course import motion
from ambac.twin.ms_stride import vehicle
from scripts.conference.media import FILM, OUT, ROOT, pack, read
from scripts.documentary.pack import arr

ARMED = ROOT / "results/motion/armed"
BEFORE, AFTER = 0.12, 0.30


def course(root, out):
    trials = {}
    for name, case in CASES.items():
        for on in [False, True]:
            tag = name + ("-on" if on else "-off")
            folder = root / (name + "-250" + ("" if on else "-control"))
            original = ARMED / (name + ("-checks.json" if on else "-control.json"))
            report = read(original)[0] if on else read(original)
            under_gate = read(folder / "course.json")
            proof = under_gate.pop("weftlark")
            if under_gate != report or not report["passed"] or proof["physical_outcome"] != "unknown":
                raise ValueError("Unexpected course or receipt")
            with np.load(folder / "course.npz", allow_pickle=False) as archive:
                z = {k: archive[k] for k in ("qpos", "t", "com", "force", "velocity", "feet")}
            m = vehicle(case)
            aim, shift, brace = samples(case, m, z)
            dt = report["dt_ms"] * 0.001
            t = z["t"]
            np.testing.assert_allclose(np.diff(t), dt)
            hurdle = report["hurdle"]
            e = report["equipment"]
            np.testing.assert_allclose(
                [aim.max(), t[aim.argmax()]], [e["peak_deg"], e["peak_s"]], atol=1e-10, rtol=0
            )
            if not np.isclose(np.linalg.norm(shift, axis=1).max(), e["peak_shift_m"]):
                raise ValueError("Mismatched mass model")
            if brace is not None:
                np.testing.assert_allclose(np.max(brace) * 0.001, e["brace_kN"][-1])
            land = hurdle["land_s"]
            w = (t >= land - BEFORE - 1e-8) & (t <= land + AFTER + 1e-8)
            at = np.flatnonzero(w)[int(np.argmax(aim[w]))]
            load = z["force"][:, :, 2].sum(1) / 1000
            # Display samples retain the exact angular and load peaks.
            idx = np.unique(
                np.r_[
                    np.arange(0, len(t), 16),
                    np.flatnonzero(w)[::2],
                    at,
                    aim.argmax(),
                    load.argmax(),
                    len(t) - 1,
                ]
            )
            label = ARMED / (name + ".json") if on else out / "replay" / (tag + ".json")
            with TemporaryDirectory() as tmp:
                path = Path(tmp) / "course.json"
                motion(case.key, z, m=m, path=path, mount=loaded(case)[1])
                if on:
                    if read(path) != read(label):
                        raise ValueError("Mismatched 120 Hz motion")
                else:
                    pack(label, read(path))
            trials[tag] = dict(
                report=file_digest(original),
                trajectory=file_digest(folder / "course.npz"),
                replay=file_digest(label),
                enabled=on,
                land_s=land,
                lift_s=hurdle["lift_s"],
                dt_s=dt,
                peak_deg=e["peak_deg"],
                peak_s=e["peak_s"],
                peak_near_s=float(t[at]),
                peak_near_deg=float(aim[at]),
                rms_near_deg=float(np.mean(aim[w] ** 2) ** 0.5),
                at_landing_deg=float(aim[round(land / dt)]),
                t=arr(t[idx], 7),
                deviation=arr(aim[idx], 6),
                normal_kN=arr(load[idx], 3),
                shift=arr(np.linalg.norm(shift[idx], axis=1), 5),
                equipment=e,
                gate=proof["outcome"],
            )
            print(tag, "peak", round(aim.max(), 5), "near", round(aim[at], 5), "at", round(t[at], 5))
    pack(out / "data" / "course.json", dict(window_s=[-BEFORE, AFTER], trials=trials))


def lunar(out):
    source = FILM / "gravity/contact.json"
    for row in read(source):
        if row["id"] != "lunar" or row["step_s"] != 0.00025:
            continue
        key = row["vehicle"]
        path = FILM / "gravity" / (key + "_lunar.npz")
        with np.load(path, allow_pickle=False) as raw:
            z = {
                k: raw[k]
                for k in ("t", "contact", "qpos", "feet", "com", "velocity", "force_l", "force_r")
            }
        t = z["t"]
        dt = row["step_s"]
        np.testing.assert_allclose(np.diff(t), dt)
        yaw = Rotation.from_quat(z["qpos"][:, 3:7], scalar_first=True).as_euler("ZYX", degrees=True)[
            :, 0
        ]
        a, b = [round(row[x] / dt) for x in ("takeoff_s", "touchdown_s")]
        if z["contact"][a:b].any() or not z["contact"][a - 1].any() or not z["contact"][b].any():
            raise ValueError("Missing or mismatched foot support")
        normal = np.stack([z["force_" + s][:, 2] for s in "lr"], axis=1)
        peak = int(normal.sum(1).argmax())
        np.testing.assert_allclose(
            [yaw[b] - yaw[a], normal[peak].sum() * 0.001],
            [row["turn_in_air_deg"], row["peak_normal_kN"]],
            atol=1e-8,
        )
        idx = np.unique(
            np.r_[np.arange(0, len(t), 32), a, b, peak, np.argmax(z["com"][:, 2]), len(t) - 1]
        )
        pack(
            out / "replay" / (key + "-lunar.json"),
            dict(
                key=key,
                t=arr(t[idx], 7),
                q=arr(z["qpos"][idx], 9),
                com=arr(z["com"][idx]),
                v=arr(z["velocity"][idx]),
                soles=arr(z["feet"][idx].reshape(-1, 2, 3)),
                loads=arr(normal[idx] / (row["gravity_m_s2"] * row["mass_kg"]), 6),
                yaw=arr(yaw[idx], 7),
                summary=row,
                raw=file_digest(path),
                report=file_digest(source),
            ),
        )
        print(key, "lunar", row["air_s"], round(yaw[b] - yaw[a], 5))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--courses", type=Path, default=ROOT / ".local-study/weftlark/course-weftlark")
    p.add_argument("--output", type=Path, default=OUT)
    a = p.parse_args()
    lunar(a.output)
    course(a.courses, a.output)


if __name__ == "__main__":
    main()
