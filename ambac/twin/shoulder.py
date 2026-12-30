"""Register the MS-06 launcher against the right hand and shoulder guard.

The old free-flight grip was chosen for clearance with the arm hanging.
Keep the measured socket and raw longitudinal sections. The new grip uses
the armature in the supplied weapon file, with +X at the muzzle and +Z up.
"""

import json

import numpy as np
from scipy.spatial.transform import Rotation

from . import OUT
from .ms_model import FOLDER

FILE = OUT / "installed/zaku/shoulder.json"
# shoulder pitch, abduction, twist, elbow flexion in the installed arm.
CARRY = [70.0, 16.0, 1.0, 60.0]
HAND = (35, 36, 37, 38, 39)


def measure(source):
    from .ms_cargo import equipment, proxies

    reg, raw = equipment(source, "zaku")
    launcher = raw["launcher"]
    old = json.loads((FOLDER / "gear/zaku/registration.json").read_text())
    if reg["sha256"] != old["sha256"] or reg["socket"] != old["socket"]:
        raise ValueError("Unrecognised launcher socket")
    # Use the neutral asset once, including its original grip point.
    # Both shoulder carry and stowage rotate these same six sections.
    launcher.meta.update(axis=np.eye(3), held_m=np.zeros(3))
    v = launcher.vertices
    i, j, k = int(v[:, 0].argmax()), int(v[:, 0].argmin()), int(v[:, 2].argmax())
    if not (v[i, 0] > 8 and v[j, 0] < -6 and v[k, 0] < -3 and v[k, 2] > 4):
        raise ValueError("Check muzzle, exhaust and top-feed magazine in the supplied model")
    return dict(
        member=reg["member"],
        sha256=reg["sha256"],
        root=launcher.meta["root"],
        grip=reg["socket"],
        markers={"muzzle": i, "rear": j, "magazine": k},
        landmarks={str(a): v[a].tolist() for a in [i, j, k]},
        boxes=proxies(launcher, old["load_kg"]),
    )


def mount(reg):
    record = json.loads(FILE.read_text())
    item = reg["items"]["launcher"]
    if (record["member"], record["sha256"], record["root"], record["grip"]) != (
        reg["member"],
        reg["sha256"],
        item["root"],
        reg["socket"],
    ):
        raise ValueError("Wrong shoulder calibration")
    # Body-from-forearm rotation for the actual right arm's four joint axes.
    fore = Rotation.from_euler("YXZ", [-a for a in CARRY[:3]], degrees=True) * Rotation.from_euler(
        "y", -CARRY[3], degrees=True
    )
    # R_f R_h = I, and +X on the weapon follows the grip frame’s -Z.
    axis = fore.inv()
    wrist = axis * Rotation.from_euler("y", -90, degrees=True)
    center = np.array(reg["wrist_m"])
    grip = center + wrist.apply(np.subtract(reg["anchor_m"], center))
    return record["boxes"], dict(
        root=item["root"],
        origin=item["origin"],
        scale=item["scale"],
        axis=np.eye(3).tolist(),
        held_axis=axis.as_matrix().tolist(),
        wrist_rotation=wrist.as_matrix().tolist(),
        wrist_deg=0,
        held_m=grip.tolist(),
        arm_deg=list(CARRY),
        markers=record["markers"],
        landmarks=record["landmarks"],
        wrist_bones=list(HAND),
    )


if __name__ == "__main__":
    from .build import write
    from .ms_inputs import UNPACKED

    FILE.parent.mkdir(parents=True, exist_ok=True)
    write(FILE, measure(UNPACKED))
