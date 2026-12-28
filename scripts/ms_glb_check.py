"""Check the repaired GLB in unmodified GLTFLoader, without any viewer transforms.

Measure all 32 hand outlet corners against the ready MJCF frames. Rotate just
one elbow's native glTF node, then verify the four rigid outlines on that side
and the absence of movement on the other side.
"""

import argparse
import hashlib
import json
import shutil
import subprocess
from pathlib import Path

import mujoco as mj
import numpy as np
from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / "results/twin/profiles/ms"
DEFAULT = ROOT / ".local-study/registered/MSN-02-mounted.glb"

CHECK = """
import * as T from "three"
import {GLTFLoader} from "three/addons/loaders/GLTFLoader.js"
window.measure = async config => {
  const raw = await document.querySelector('input').files[0].arrayBuffer()
  const doc = await new GLTFLoader().parseAsync(raw, '')
  const scene = doc.scene
  scene.updateMatrixWorld(true)
  const surfaces = new Map()
  scene.traverse(m => {
    if (!m.isSkinnedMesh) return
    const tag = doc.parser.associations.get(m)
    surfaces.set(tag.meshes + '-' + tag.primitives, m)
  })
  function points(unit) {
    return unit.ids.map(([m, p, i]) => {
      const g = surfaces.get(m + '-' + p)
      return g.getVertexPosition(i, new T.Vector3()).applyMatrix4(g.matrixWorld)
    })
  }
  const out = []
  for (const [index, unit] of config.entries()) {
    const pin = scene.getObjectByName('Bone_' + unit.elbow)
    const hand = scene.getObjectByName('Bone_' + unit.bone)
    if (hand.parent !== pin) throw Error('Hand is not attached to its elbow')
    const other = config[1-index]
    const ready = points(unit)
    const fixed = points(other)
    const A = pin.matrixWorld.clone().invert()
    const rot = pin.quaternion.clone()
    pin.rotateX(.8)
    scene.updateMatrixWorld(true)
    const rotation = pin.matrixWorld.clone().multiply(A)
    const moved = points(unit)
    const offside = points(other)
    const delta = ready.map((x,i) => x.clone().applyMatrix4(rotation).distanceTo(moved[i]))
    out.push({
      side: unit.side,
      parent: pin.name,
      child: hand.name,
      corners: ready.length,
      original: ready.map(v=>v.toArray()),
      local_rotation_rad: .8,
      rigid_error_m: Math.max(...delta),
      opposite_drift_m: Math.max(...fixed.map((x,i)=>x.distanceTo(offside[i]))),
      max_displacement_m: Math.max(...ready.map((x,i)=>x.distanceTo(moved[i])))
    })
    pin.quaternion.copy(rot)
    scene.updateMatrixWorld(true)
  }
  return out
}
"""


def run(model):
    src = json.loads((ROOT / "ambac/twin/ms_points.json").read_text())["models"]["zeong"]
    m = mj.MjModel.from_xml_path(str(BASE / "plants/zeong_ms/physical.xml"))
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    inputs = []
    targets = {}
    for side, unit in src["mounts"].items():
        body = d.body("fore_" + side)
        anchor = src["pivots"]["elbow_" + side]["body_m"]
        corners = np.vstack([a["corners_m"] for a in unit["outlets"]])
        targets[side] = (corners - anchor) @ body.xmat.reshape(3, 3).T + body.xpos
        inputs.append(
            dict(
                elbow=unit["elbow_bone"],
                bone=unit["bone"],
                side=side,
                ids=[a for jet in unit["outlets"] for a in jet["samples"]],
            )
        )
    js = subprocess.run(
        [str(ROOT / "node_modules/.bin/esbuild"), "--bundle", "--log-level=error", "--format=iife"],
        cwd=ROOT,
        capture_output=True,
        check=True,
        input=CHECK,
        text=True,
    ).stdout
    with sync_playwright() as pw:
        browser = pw.chromium.launch(
            executable_path=shutil.which("google-chrome") or shutil.which("chromium"),
            args=["--disable-dev-shm-usage"],
        )
        page = browser.new_page(offline=True)
        page.set_content('<input type="file">')
        page.add_script_tag(content=js)
        page.set_input_files("input", str(model.resolve()))
        rows = page.evaluate("a=>window.measure(a)", inputs)
        browser.close()
    for r in rows:
        observed = (np.array(r.pop("original")) - src["origin_glb_m"])[:, [2, 0, 1]] * src["scale"]
        r["ready_error_m"] = float(np.max(np.linalg.norm(observed - targets[r["side"]], axis=1)))
        r["sha256"] = hashlib.sha256(model.read_bytes()).hexdigest()
        if (
            r["corners"] != 16
            or r["ready_error_m"] >= 2e-6
            or r["rigid_error_m"] >= 1e-9
            or r["opposite_drift_m"] >= 1e-9
            or r["max_displacement_m"] < 0.5
        ):
            raise ArithmeticError(r)
    return rows


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--mounted", type=Path, default=DEFAULT)
    args = p.parse_args()
    results = run(args.mounted)
    print(json.dumps(results, indent=2))
    if args.mounted.resolve() == DEFAULT.resolve():
        (BASE / "native_glb_checks.json").write_text(json.dumps(results, indent=2) + "\n")
