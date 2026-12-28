// Export the procedural test articles alone. No skins, animation or source GLBs.
import * as T from 'three';
import { GLTFExporter } from 'three/addons/exporters/GLTFExporter.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { assembly } from './hardware.js';

const vector = (p) => new T.Vector3().fromArray(p);
function cleanPoles(g) {
  // Welding the hemispherical end caps of cylinders can collapse two
  // pole vertices to the same position. Avoid degenerate OBJ faces.
  const a = new T.Vector3(), b = new T.Vector3(), c = new T.Vector3();
  const pos = g.attributes.position, ix = g.index.array, keep = [];
  for (let i=0; i<ix.length; i+=3) {
    a.fromBufferAttribute(pos, ix[i]);
    b.fromBufferAttribute(pos, ix[i+1]).sub(a);
    c.fromBufferAttribute(pos, ix[i+2]).sub(a);
    if (b.cross(c).lengthSq()>1e-19) keep.push(ix[i],ix[i+1],ix[i+2]);
  }
  if (keep.length!==ix.length) g.setIndex(keep);
}
function shareHardware(root) {
  // Reuse identical nozzle parts without sharing the movable parent frames.
  const groups = new Map();
  root.traverse((obj) => {
    if (!obj.isMesh) return;
    const g = obj.geometry;
    cleanPoles(g);
    const arrays = [g.index.array, g.attributes.position.array, g.attributes.normal.array];
    const signature = arrays.map((a) => a.length).join('/');
    const pool = groups.get(signature) || [];
    const found = pool.find((item) =>
      item.arrays.every((array, i) => array.every((v, j) => v === arrays[i][j])),
    );
    if (found) obj.geometry = found.geometry;
    else pool.push({ geometry: g, arrays });
    groups.set(signature, pool);
  });
}

function base64(bytes) {
  return new Promise((resolve, reject) => {
    const r = new FileReader();
    r.addEventListener('load', () => resolve(r.result.split(',')[1]));
    r.addEventListener('error', () => reject(r.error));
    r.readAsDataURL(new Blob([bytes]));
  });
}

function thumbnailer() {
  const renderer = new T.WebGLRenderer({ antialias: true, alpha: true, preserveDrawingBuffer: true });
  renderer.setSize(1040, 880, false);
  renderer.setClearColor(0, 0);
  renderer.toneMapping = T.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 0.92;
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = T.PCFShadowMap;
  const scene = new T.Scene(),
    camera = new T.OrthographicCamera(-1, 1, 1, -1, 0.01, 200);
  const env = new RoomEnvironment(),
    gen = new T.PMREMGenerator(renderer);
  scene.environment = gen.fromScene(env, 0.03).texture;
  scene.environmentIntensity = 0.32;
  gen.dispose();
  env.dispose();
  scene.add(new T.HemisphereLight(0xf1f9ff, 0x8aa7bd, 0.71));
  for (const [p, color, power] of [
    [[-7, 13, 9], 0xffefd9, 2.64],
    [[8, 5, -9], 0xc0e7ff, 2.26],
    [[6, 6, 3], 0xd1eafb, 0.37],
    [[-4, -7, -6], 0xe3eef8, 0.83],
  ]) {
    const key = new T.DirectionalLight(color, power);
    key.position.copy(vector(p).multiplyScalar(2.7));
    scene.add(key);
    if (p[1] === 13) {
      key.castShadow = true;
      Object.assign(key.shadow.camera, { left: -19, right: 19, bottom: -19, top: 19, near: 4, far: 90 });
      key.shadow.camera.updateProjectionMatrix();
      key.shadow.mapSize.set(2048, 2048);
      key.shadow.bias = -0.00016;
      key.shadow.normalBias = 0.028;
    }
  }
  return (body, dir) => {
    scene.add(body);
    body.traverse((o) => {
      if (o.isMesh) {
        o.castShadow = true;
        o.receiveShadow = true;
      }
    });
    body.updateMatrixWorld(true);
    // Fit vertices in camera space, excluding no visible part of the assembly.
    camera.position.copy(vector([dir[1], dir[2], dir[0]]).normalize().multiplyScalar(60));
    camera.lookAt(0, 0, 0);
    camera.updateMatrixWorld(true);
    const bounds = new T.Box3(),
      v = new T.Vector3();
    body.traverse((o) => {
      if (!o.isMesh) return;
      const pos = o.geometry.attributes.position;
      const matrix = new T.Matrix4().multiplyMatrices(camera.matrixWorldInverse, o.matrixWorld);
      for (let i = 0; i < pos.count; i++)
        bounds.expandByPoint(v.fromBufferAttribute(pos, i).applyMatrix4(matrix));
    });
    const size = bounds.getSize(new T.Vector3()),
      center = bounds.getCenter(new T.Vector3());
    const aspect = 1040 / 880,
      half = 0.535 * Math.max(size.y, size.x / aspect);
    Object.assign(camera, {
      top: center.y + half,
      bottom: center.y - half,
      left: center.x - half * aspect,
      right: center.x + half * aspect,
    });
    camera.updateProjectionMatrix();
    renderer.render(scene, camera);
    scene.remove(body);
    return renderer.domElement.toDataURL('image/webp', 0.94).split(',')[1];
  };
}

let preview;
window.exportArticle = async (rig) => {
  const article = assembly(rig);
  shareHardware(article);
  const outer = new T.Group();
  outer.name = 'SI_to_glTF';
  outer.userData = {
    units: 'metres',
    source: 'procedural laboratory assembly',
    bodyAxes: ['forward', 'left', 'up'],
    jetAxis: 'local +Z is reaction force',
    orderedJointNames: rig.joints.map((j) => j.name),
    referencePoseDeg: rig.reference_pose_deg,
  };
  outer.quaternion.set(-0.5, -0.5, -0.5, 0.5);
  outer.add(article);
  outer.updateMatrixWorld(true);
  const glb = await new GLTFExporter().parseAsync(outer, { binary: true, trs: true });
  // The preview uses only geometry read back from the binary.
  const imported = (await new GLTFLoader().parseAsync(glb, '')).scene;
  if (imported.getObjectByName('hull') === undefined) throw Error('No hull in round trip');
  preview ??= thumbnailer();
  const front = preview(imported, rig.key === 'ball' ? [0.51, 1, 0.37] : [1, 0.83, 0.43]);
  const aft = preview(imported, [-0.73, -0.85, -0.62]);
  imported.traverse((o) => {
    if (o.isMesh) {
      o.geometry.dispose();
      o.material.dispose();
    }
  });
  return { front, aft, glb: await base64(glb) };
};
